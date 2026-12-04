# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the installed core on two emulated serial links, with real wheel feedback parsing."""

import os
from pathlib import Path
import pty
import re
import runpy
import select
import struct
import subprocess
import sys
import threading
import time
import tty

import yaml

from test_config_validation import write_test_pitch


def wheel_bus(master, done, moved, commands, turn_speeds=None):
    wheels = [(0, 0.0), (0, 0.0)]
    buf = b""
    while not done.wait(0.01):
        if select.select([master], [], [], 0)[0]:
            buf += os.read(master, 4096)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                match = re.fullmatch(
                    rb"([012]),([0-9.]+);([012]),([0-9.]+)", raw.strip()
                )
                if match:
                    ld, ls, rd, rs = match.groups()
                    wheels = [(int(ld), float(ls)), (int(rd), float(rs))]
                    commands.append((int(ld), int(rd)))
                    if turn_speeds is not None and {int(ld), int(rd)} == {1, 2}:
                        turn_speeds.append((float(ls), float(rs)))
                    if int(ld) or int(rd):
                        moved.set()
        feedback = ";".join(f"{s:.2f},{d},0" for d, s in wheels)
        os.write(master, f"imu;{feedback}\n".encode())


def main(binary, fixture):
    os.environ.setdefault("MANIPULATION_DEVICE", "manipulation-device")
    os.environ.setdefault("MANIPULATION_FEETECH_BUS", "libmanipulation_feetech_bus.so")
    sdk = Path(fixture).resolve().parents[1]
    sys.path.insert(0, str(sdk / "bindings/python"))
    import spacemit_manipulation

    spacemit_manipulation.__path__.append(str(sdk / "capabilities/diagnostics/cli"))
    rig = runpy.run_path(fixture)["So101Tests"]()
    rig.setUp()
    master, slave = pty.openpty()
    tty.setraw(slave)
    moved, done = threading.Event(), threading.Event()
    commands = []
    turn_speeds = []
    uart = threading.Thread(target=wheel_bus, args=(master, done, moved, commands, turn_speeds))
    uart.start()
    try:
        rig.gripper()
        assert rig.bus.port.startswith("/dev/pts/")
        source = Path(__file__).resolve().parents[1] / "config/grasp_pipeline.yaml"
        profile = yaml.safe_load(source.read_text())
        profile["manipulator"].update(
            device_plan=str(rig.filename),
            model=str((source.parent / profile["manipulator"]["model"]).resolve()),
        )
        profile["mobile_base"].update(
            enabled=True, driver="drv_uart_esp32", dev_path=os.ttyname(slave),
            angular_speed=1.2, wheel_base=0.183, wheel_diameter=0.067, left_wheel_gain=1.0,
        )
        profile["camera"]["realsense"]["serial"] = "test-pitch-camera"
        profile["camera"]["pitch_calibration"] = "pitch.yaml"
        write_test_pitch(profile, rig.directory)
        profile["mobile_pickup"] = dict(
            enabled=True,
            approach_mode="automatic",
            search_ticks=[1766, 1710],
            near_ticks=1710,
        )
        config = rig.directory / "console.yaml"
        config.write_text(yaml.safe_dump(profile))
        rig.bus.word(6, 56, rig.gripper_calibration["closed_ticks"])
        for direction, expected, cancel in [
            ("forward", (1, 1), False),
            ("reverse", (2, 2), False),
            ("left", (2, 1), False),
            ("right", (1, 2), False),
            ("forward", (1, 1), True),
        ]:
            moved.clear()
            commands.clear()
            turn_speeds.clear()
            with subprocess.Popen(
                [binary, "--config", config, "--console-base-step", direction],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            ) as proc:
                proc.stdin.write("run\n")
                proc.stdin.flush()
                if cancel and moved.wait(3):
                    proc.stdin.close()
                code = proc.wait(timeout=8)
                log = proc.stdout.read()
            if (
                (code == 0) == cancel
                or expected not in commands
                or commands[-1] != (0, 0)
            ):
                raise AssertionError(f"{direction}: {commands}\n{log}")
            if cancel and "stop confirmed" not in log:
                raise AssertionError(log)
            if direction in ("left", "right"):
                # 1.2 rad/s at a 183 mm track and 67 mm wheel diameter, in rev/s on the wire.
                assert set(turn_speeds) == {(0.52, 0.52)}, (direction, set(turn_speeds))
                peaks = re.search(r"left_peak_mps=([-\d.]+) right_peak_mps=([-\d.]+)", log)
                assert peaks, log
                left, right = map(float, peaks.groups())
                sign = 1 if direction == "left" else -1
                assert left * sign < -0.10 and right * sign > 0.10, log
        for direction, expected, release, angular_limit in [
            ("forward", (1, 1), True, 3.14), ("reverse", (2, 2), True, 3.14),
            ("left", (2, 1), True, 3.14), ("right", (1, 2), False, 3.14),
            ("right", (1, 2), True, 0.8),
        ]:
            profile["mobile_base"]["max_angular"] = angular_limit
            config.write_text(yaml.safe_dump(profile))
            moved.clear()
            commands.clear()
            turn_speeds.clear()
            with subprocess.Popen(
                [binary, "--config", config, "--console-base-hold", direction],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            ) as proc:
                until = time.monotonic() + 1.6
                while time.monotonic() < until:
                    proc.stdin.write(struct.pack("=q", time.monotonic_ns() + 450_000_000))
                    proc.stdin.flush()
                    time.sleep(0.09)
                first = commands.index(expected)
                assert commands[first:] == [expected] * (len(commands) - first)
                assert len(commands) - first >= 5, commands
                if release:
                    proc.stdin.close()
                # With the pipe still open, the native watchdog must also brake on its own.
                stop_by = time.monotonic() + (0.35 if release else 0.65)
                while commands[-1] != (0, 0) and time.monotonic() < stop_by:
                    time.sleep(0.01)
                assert commands[-1] == (0, 0), commands
                stopped_at = len(commands) - 1
                code = proc.wait(timeout=4)
                output = proc.stdout.read().decode()
                assert code == 0 and "result=SUCCESS" in output, output
                assert all(c == (0, 0) for c in commands[stopped_at:])
                if direction in ("left", "right"):
                    expected_rps = 0.35 if angular_limit == 0.8 else 0.52
                    assert set(turn_speeds) == {(expected_rps, expected_rps)}, (direction, set(turn_speeds))
        commands.clear()
        result = subprocess.run(
            [binary, "--config", config, "--console-base-hold", "forward"],
            input=struct.pack("=q", time.monotonic_ns() - 1), capture_output=True, timeout=4,
        )
        assert result.returncode == 0 and all(c == (0, 0) for c in commands), commands
        assert not rig.bus.writes, (
            "driving the wheels must never command the simulated servos"
        )
    finally:
        done.set()
        uart.join()
        os.close(slave)
        os.close(master)
        rig.doCleanups()


if __name__ == "__main__":
    main(*sys.argv[1:])
