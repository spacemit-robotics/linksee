#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Read, teach and position the Linksee camera pitch servo."""

import argparse
from collections import deque
import json
import os
from pathlib import Path
import signal
import struct
import sys
import tempfile
import time

MODEL_REGISTER = 3
LIMIT_REGISTER = 9
TORQUE_REGISTER = 40
ACCEL_REGISTER = 41
TORQUE_LIMIT_REGISTER = 48
STS3215_MODEL = 777
TEACH_SPEED_TICKS_S = 50
MAX_SPEED_TICKS_S = 300
TORQUE_LIMIT_PERMILLE = 300
PRESET_NAMES = ("up", "down", "far", "near")
POSITION_REGISTER = 56
MOVING_REGISTER = 66
TICKS_PER_TURN = 4096
SETTLE_TOLERANCE_TICKS = 3
# Calibration stores measured positions and checks their stability separately.
CALIBRATION_TARGET_TOLERANCE_TICKS = 12
REPLY_TIMEOUT_S = 0.15


class PitchTimeoutStopped(RuntimeError):
    """A pitch motion timed out and the controller confirmed the stop."""


def status_packet(buffer, request, servo_id):
    """Find a valid status packet while ignoring serial adapter echo and line noise."""
    marker = bytes((255, 255, servo_id))
    start = buffer.find(marker)
    while start != -1 and len(buffer) - start >= 6:
        size = buffer[start + 3]
        frame = buffer[start : start + 4 + size]
        if (
            2 <= size <= 32
            and len(frame) == 4 + size
            and frame != request
            and sum(frame[2:]) % 256 == 255
        ):
            return frame[4], bytes(frame[5:-1])
        start = buffer.find(marker, start + 1)
    return None


class PitchServo:
    """Dedicated, read-only serial connection for a 12-bit Feetech STS servo."""

    def __init__(self, port, servo_id, baud):
        if not Path(port).is_absolute():
            raise ValueError("camera pitch requires an absolute serial port path")
        self.port, self.servo_id, self.baud = str(port), int(servo_id), int(baud)
        if not 0 <= self.servo_id <= 253 or not 0 < self.baud <= 2_000_000:
            raise ValueError("camera pitch requires a unicast ID (0–253) and baud rate")
        self.stream = None
        self.model_number = None

    def __enter__(self):
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("camera pitch feedback requires pyserial") from error
        self.stream = serial.Serial(
            self.port,
            self.baud,
            timeout=REPLY_TIMEOUT_S,
            write_timeout=REPLY_TIMEOUT_S,
            exclusive=True,
        )
        try:
            self.model_number = int.from_bytes(self._read(MODEL_REGISTER, 2), "little")
            if self.model_number in (0, 65535):
                raise ValueError("camera pitch servo reported an invalid model number")
        except BaseException:
            self.stream.close()
            raise
        return self

    def __exit__(self, *_error):
        self.stream.close()

    def _read(self, address, count):
        return self._exchange(self.servo_id, 2, (address, count), count)

    def _exchange(
        self,
        servo_id,
        operation,
        parameters,
        count,
        *,
        required=True,
        timeout=REPLY_TIMEOUT_S,
    ):
        fields = bytes((servo_id, len(parameters) + 2, operation, *parameters))
        request = b"\xff\xff" + fields + bytes((~sum(fields) & 255,))
        stream = self.stream
        stream.reset_input_buffer()
        if stream.write(request) != len(request):
            raise OSError("camera pitch request was incomplete")
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while (remaining := deadline - time.monotonic()) > 0:
            stream.timeout = remaining
            chunk = stream.read(min(max(stream.in_waiting, 1), 64))
            if not chunk:
                break
            buffer.extend(chunk)
            status = status_packet(buffer, request, servo_id)
            if status is not None:
                flags, payload = status
                if flags != 0:
                    raise ValueError(f"camera pitch servo status 0x{flags:02x}")
                if len(payload) != count:
                    raise ValueError(
                        "camera pitch response length does not match the register"
                    )
                return payload
            # Keep enough bytes to reconstruct any partial packet across reads.
            del buffer[:-36]
        if required:
            raise TimeoutError(
                f"no valid Feetech reply from {self.port} (ID {servo_id}, baud {self.baud})"
            )
        return None

    def identity(self):
        return {
            "port": self.port,
            "servo_id": self.servo_id,
            "baud": self.baud,
            "model_number": self.model_number,
        }

    def read(self):
        data = self._read(POSITION_REGISTER, MOVING_REGISTER - POSITION_REGISTER + 1)
        ticks = int.from_bytes(data[:2], "little")
        if ticks >= TICKS_PER_TURN:
            raise ValueError(
                "camera pitch feedback is outside the 12-bit single-turn range"
            )
        return ticks, data[-1] != 0

    def stationary_ticks(self, *references):
        ticks, moving = self.read()
        if moving or any(
            abs(ticks - ref) > SETTLE_TOLERANCE_TICKS for ref in references
        ):
            raise ValueError(
                "camera pitch moved; keep the same stationary pitch for this session"
            )
        return ticks


class PitchController(PitchServo):
    """Explicit single-axis position control on the dedicated Linksee pitch bus."""

    def __enter__(self):
        super().__enter__()
        try:
            if self.model_number != STS3215_MODEL:
                raise ValueError("camera pitch motion requires an STS3215")
            # Refuse a multi-servo SO101 bus, including when it shares the selected ID.
            for servo_id in range(1, 7):
                if (
                    servo_id != self.servo_id
                    and self._exchange(servo_id, 1, (), 0, required=False, timeout=0.05)
                    is not None
                ):
                    raise ValueError(
                        "camera pitch motion requires a dedicated single-servo bus"
                    )
            settings = self._read(LIMIT_REGISTER, 25)
            self.hardware_limits = struct.unpack_from("<HH", settings)
            low, high = self.hardware_limits
            if not (0 <= low < high < TICKS_PER_TURN) or settings[24] != 0:
                raise ValueError("camera pitch requires single-turn position mode")
            # The unit is selected by the STS phase register, not the serial baud rate.
            self.speed_unit = 1 if settings[9] & 4 else 50
            return self
        except BaseException:
            self.stream.close()
            raise

    def position(self):
        data = self._read(POSITION_REGISTER, MOVING_REGISTER - POSITION_REGISTER + 1)
        ticks = int.from_bytes(data[:2], "little")
        if ticks >= TICKS_PER_TURN or data[-2]:
            raise ValueError("invalid camera pitch position or servo fault")
        return ticks, bool(data[-1])

    def stable_position(self):
        ticks, moving = self.position()
        if moving:
            raise ValueError("camera pitch is moving")
        return ticks

    def torque_released(self):
        return self._read(TORQUE_REGISTER, 1) == b"\x00"

    def holding_ticks(self, target, bounds, *references):
        if self._read(TORQUE_REGISTER, 1) != b"\x01":
            raise ValueError("camera pitch torque hold was lost")
        ticks = self.stationary_ticks(*references)
        if (
            not bounds[0] <= ticks <= bounds[1]
            or abs(ticks - target) > CALIBRATION_TARGET_TOLERANCE_TICKS
        ):
            raise ValueError("camera pitch is outside the target tolerance")
        return ticks

    def _write(self, address, payload):
        # Some response levels suppress WRITE acks. Always verify via a separate read.
        self._exchange(self.servo_id, 3, (address, *payload), 0, required=False)
        if self._read(address, len(payload)) != payload:
            raise OSError(f"camera pitch register {address} did not read back")

    def _target(self, ticks, speed):
        # STS WritePosEx packet: acceleration, position, time=0, speed.
        self._write(ACCEL_REGISTER, struct.pack("<BHHH", 10, ticks, 0, speed))

    def _wait(self, target, bounds, timeout, *, tolerance=SETTLE_TOLERANCE_TICKS):
        deadline = time.monotonic() + timeout
        samples = deque(maxlen=3)
        ticks = None
        while time.monotonic() < deadline:
            ticks, moving = self.position()
            if not bounds[0] <= ticks <= bounds[1]:
                raise ValueError("camera pitch left its configured travel")
            if moving or abs(ticks - target) > tolerance:
                samples.clear()
            else:
                samples.append(ticks)
                if (
                    len(samples) == 3
                    and max(samples) - min(samples) <= SETTLE_TOLERANCE_TICKS
                ):
                    if self._read(TORQUE_REGISTER, 1) != b"\x01":
                        raise ValueError("camera pitch torque hold was not confirmed")
                    return ticks
            time.sleep(0.05)
        observed = (
            f"last position {ticks} ticks" if ticks is not None else "no feedback"
        )
        raise TimeoutError(
            f"camera pitch did not settle at the target {target} ticks "
            f"({observed}, tolerance ±{tolerance} ticks)"
        )

    def _halt(self, bounds, speed):
        ticks, moving = self.position()
        torque = self._read(TORQUE_REGISTER, 1)
        if torque == b"\x00" and not moving:
            return "servo is stationary with torque off"
        if torque != b"\x01" or not bounds[0] <= ticks <= bounds[1]:
            raise ValueError("safe hold position unavailable")
        self._target(ticks, speed)
        self._wait(ticks, bounds, 2.0)
        return "hold confirmed"

    def move(self, start, target, bounds, speed_ticks_s, *, hold=False, tolerance=None):
        if tolerance is None:
            tolerance = (
                CALIBRATION_TARGET_TOLERANCE_TICKS if hold else SETTLE_TOLERANCE_TICKS
            )
        if not 0 < tolerance <= CALIBRATION_TARGET_TOLERANCE_TICKS:
            raise ValueError("invalid camera pitch target tolerance")
        hardware_min, hardware_max = self.hardware_limits
        low, high = bounds
        if not hardware_min <= low < high <= hardware_max:
            raise ValueError("configured pitch travel must fit the servo limits")
        if not (low <= start <= high and low <= target <= high):
            raise ValueError(
                "current position or target is outside the configured pitch travel"
            )
        if abs(target - start) >= TICKS_PER_TURN // 2:
            raise ValueError("camera pitch commands must travel less than half a turn")
        if self.stable_position() != start:
            raise ValueError("camera pitch changed before dispatch")
        if not hold and abs(target - start) <= SETTLE_TOLERANCE_TICKS:
            return start
        speed = speed_ticks_s // self.speed_unit
        if not 1 <= speed <= MAX_SPEED_TICKS_S // self.speed_unit:
            raise ValueError(
                f"pitch speed must be {self.speed_unit}..{MAX_SPEED_TICKS_S} ticks/s"
            )
        current_limit = int.from_bytes(self._read(TORQUE_LIMIT_REGISTER, 2), "little")
        if not 0 < current_limit <= 1000:
            raise ValueError("unknown camera pitch torque limit")
        if current_limit > TORQUE_LIMIT_PERMILLE:
            self._write(TORQUE_LIMIT_REGISTER, struct.pack("<H", TORQUE_LIMIT_PERMILLE))
        try:
            if hold:
                torque = self._read(TORQUE_REGISTER, 1)
                if torque not in (b"\x00", b"\x01"):
                    raise ValueError("unknown camera pitch torque state")
                if torque == b"\x00":
                    # Replace any previous goal before applying torque.
                    self._target(start, speed)
                    self.stationary_ticks(start)
                    self._write(TORQUE_REGISTER, b"\x01")
            self._target(target, speed)
            timeout = 2 + 2 * abs(target - start) / (speed * self.speed_unit)
            return self._wait(target, bounds, timeout, tolerance=tolerance)
        except (OSError, ValueError, KeyboardInterrupt) as error:
            try:
                stop_result = self._halt(bounds, speed)
            except (OSError, ValueError, KeyboardInterrupt) as stop_error:
                raise RuntimeError(
                    f"{error or 'interrupted'}; stop unconfirmed: {stop_error}"
                ) from error
            detail = f"{error or 'interrupted'}; {stop_result}"
            if isinstance(error, TimeoutError):
                raise PitchTimeoutStopped(detail) from error
            raise RuntimeError(detail) from error


def load_config(path):
    import yaml

    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ValueError(f"invalid camera pitch profile: {error}") from error
    required = {"port", "servo_id", "baud", "min_ticks", "max_ticks"}
    if not isinstance(config, dict) or not required <= config.keys():
        raise ValueError(
            "profile requires port, servo_id, baud, min_ticks and max_ticks"
        )
    if not isinstance(config["port"], str):
        raise ValueError("profile port must be an absolute path")
    if any(
        type(config[key]) is not int
        for key in ("servo_id", "baud", "min_ticks", "max_ticks")
    ):
        raise ValueError("profile ID, baud and travel limits must be integers")
    low, high = config["min_ticks"], config["max_ticks"]
    if not (0 <= low < high < TICKS_PER_TURN) or high - low >= TICKS_PER_TURN // 2:
        raise ValueError(
            "pitch travel must be a single-turn interval shorter than half a turn"
        )
    speed = config.get("speed_ticks_s", TEACH_SPEED_TICKS_S)
    if type(speed) is not int or not 1 <= speed <= MAX_SPEED_TICKS_S:
        raise ValueError(f"profile speed_ticks_s must be 1..{MAX_SPEED_TICKS_S}")
    presets = config.get("presets", {})
    if not isinstance(presets, dict) or any(
        name not in PRESET_NAMES or type(ticks) is not int or not low <= ticks <= high
        for name, ticks in presets.items()
    ):
        raise ValueError(
            "pitch presets must be integer positions within the pitch travel"
        )
    return config, (low, high), speed, presets


def capture_manual_position(servo, prompt, *, bounds=None):
    low, high = bounds if bounds is not None else servo.hardware_limits
    while True:
        answer = input(prompt).strip().lower()
        if answer == "q":
            return None
        if answer:
            print("保持相机静止后按回车，或输入 q 退出。")
            continue
        try:
            samples = []
            for _ in range(3):
                if not servo.torque_released():
                    raise RuntimeError(
                        "camera pitch torque is on; stop manual adjustment"
                    )
                ticks = servo.stable_position()
                if not low <= ticks <= high:
                    raise ValueError("当前位置超出舵机限位")
                samples.append(ticks)
                time.sleep(0.08)
            if max(samples) - min(samples) > SETTLE_TOLERANCE_TICKS:
                raise ValueError("相机仍在移动")
        except ValueError as error:
            print(f"位置未记录：{error}。保持相机静止后再按回车。")
            continue
        return sorted(samples)[1]


def confirm_torque_release(servo, *, allow_release=False):
    torque = servo._read(TORQUE_REGISTER, 1)
    if torque != b"\x00":
        if torque != b"\x01" or not allow_release:
            raise ValueError(
                "torque is on; support the camera and rerun with --allow-motion"
            )
        answer = input(
            "云台正在保持。先托住相机，再输入 release 后回车卸力，或输入 q 退出："
        )
        if answer.strip().lower() != "release":
            return False
        servo.stable_position()
        servo._write(TORQUE_REGISTER, b"\x00")
        print("扭矩已解除。")
    return True


def teach(servo, output, *, allow_release=False):
    print(f"当前位置 {servo.stable_position()} ticks。")
    if not confirm_torque_release(servo, allow_release=allow_release):
        return
    print("手动轻移相机，给支架和线缆留出余量。按 q 后回车可退出。")
    while True:
        up = capture_manual_position(servo, "仰头到安全上沿，保持静止后按回车：")
        if up is None:
            return
        print(f"仰头上沿 {up} ticks")
        down = capture_manual_position(servo, "俯头到安全下沿，保持静止后按回车：")
        if down is None:
            return
        print(f"俯头下沿 {down} ticks")
        low, high = sorted((up, down))
        if SETTLE_TOLERANCE_TICKS < high - low < TICKS_PER_TURN // 2:
            break
        print("两端读数须相差超过 3 ticks 且小于半圈，请重新记录。")
    config = dict(
        port=servo.port,
        servo_id=servo.servo_id,
        baud=servo.baud,
        min_ticks=low,
        max_ticks=high,
        speed_ticks_s=TEACH_SPEED_TICKS_S,
        presets={"up": up, "down": down},
    )
    with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as handle:
        pending = Path(handle.name)
    try:
        pending.write_text(
            json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        os.link(pending, output)
    finally:
        pending.unlink()
    print(f"已保存 {output}，安全行程 {low}–{high} ticks。")
    print("手眼标定前，托住相机，把云台放回示教行程内并给两端留出余量。")


def _interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="Dedicated camera pitch serial port")
    parser.add_argument("servo_id", nargs="?", type=int)
    parser.add_argument("baud", nargs="?", type=int)
    parser.add_argument(
        "--config", type=Path, help="Installation profile saved by --teach"
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="Permit pitch motion or a confirmed torque release",
    )
    action = parser.add_mutually_exclusive_group()
    action.add_argument(
        "--teach", type=Path, metavar="OUTPUT", help="Teach safe travel interactively"
    )
    action.add_argument(
        "--move", type=int, metavar="TICKS", help="Move to an absolute position"
    )
    action.add_argument(
        "--jog", type=int, metavar="TICKS", help="Move by up to 32 ticks"
    )
    action.add_argument(
        "--preset", choices=PRESET_NAMES, help="Move to a taught position"
    )
    action.add_argument("--calibrated-move", type=int, metavar="TICKS")
    parser.add_argument("--calibrated-travel", type=int, nargs=2, metavar=("MIN", "MAX"))
    args = parser.parse_args()
    mapped = args.calibrated_move is not None
    moving = mapped or any(value is not None for value in (args.move, args.jog, args.preset))
    if moving and not args.allow_motion:
        parser.error("pitch motion requires --allow-motion")
    if mapped != (args.calibrated_travel is not None) or (mapped and args.config):
        parser.error("--calibrated-move requires explicit PORT ID BAUD and --calibrated-travel")
    if mapped and not (
        0 <= args.calibrated_travel[0] < args.calibrated_travel[1] < TICKS_PER_TURN
        and args.calibrated_travel[1] - args.calibrated_travel[0] < TICKS_PER_TURN // 2
    ):
        parser.error("invalid calibrated pitch travel")
    if args.teach:
        if args.config or not sys.stdin.isatty():
            parser.error("--teach requires PORT ID BAUD and an interactive terminal")
        if args.teach.exists() or args.teach.is_symlink():
            parser.error("--teach output already exists")
    elif moving and not (args.config or mapped):
        parser.error("pitch motion requires a profile saved by --teach")
    try:
        connection = (args.port, args.servo_id, args.baud)
        if args.config:
            if any(value is not None for value in connection):
                parser.error("use --config or PORT ID BAUD")
            config, bounds, speed, presets = load_config(args.config)
            connection = (config["port"], config["servo_id"], config["baud"])
            if args.preset and args.preset not in presets:
                parser.error(f"no {args.preset} preset in the profile")
        elif any(value is None for value in connection):
            parser.error("provide PORT ID BAUD")
        if args.jog is not None and not 0 < abs(args.jog) <= 32:
            parser.error("--jog must be between -32 and 32 ticks, excluding zero")
        if moving:
            signal.signal(signal.SIGTERM, _interrupt)
        with (PitchController if moving or args.teach else PitchServo)(
            *connection
        ) as servo:
            if args.teach:
                teach(servo, args.teach, allow_release=args.allow_motion)
            elif moving:
                start = servo.stable_position()
                if mapped:
                    bounds = tuple(args.calibrated_travel)
                    speed = TEACH_SPEED_TICKS_S
                    target = args.calibrated_move
                elif args.jog is not None:
                    target = start + args.jog
                elif args.preset:
                    target = presets[args.preset]
                else:
                    target = args.move
                arrived = servo.move(start, target, bounds, speed, hold=True) if mapped else (
                    servo.move(start, target, bounds, speed)
                )
                print(
                    json.dumps(
                        dict(
                            servo.identity(),
                            target_ticks=target,
                            position_ticks=arrived,
                        )
                    )
                )
            else:
                ticks, moving = servo.read()
                print(
                    json.dumps(
                        dict(servo.identity(), position_ticks=ticks, moving=moving)
                    )
                )
    except (OSError, ValueError, RuntimeError, EOFError) as error:
        parser.exit(1, f"Camera pitch: {error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "Camera pitch: interrupted\n")


if __name__ == "__main__":
    main()
