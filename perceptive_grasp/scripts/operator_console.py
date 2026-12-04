#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Linksee manual operator console. One leased writer, finite commands, camera-only preview."""

import argparse
from collections import deque
import contextlib
import hmac
import json
import math
import os
import re
from pathlib import Path
import secrets
import shutil
import signal
import struct
import subprocess
import tempfile
import threading
import time
from urllib.parse import quote, urlsplit

import yaml

from camera_view_server import CameraViewHandler, CameraViewServer, file_timestamp


LEASE_S = 8
FRESH_S = 2
DRIVE_PERMIT_NS = 450_000_000
ACTIONS = {
    "jog",
    "jaw",
    "arm_on",
    "arm_off",
    "jaw_on",
    "jaw_off",
    "hold",
    "reconnect",
    "home",
    "at-place",
    "place-home",
    "grasp",
    "plan",
    "base",
    "base-hold",
}


def executable(name):
    sibling = Path(__file__).resolve().with_name(name)
    found = shutil.which(name)
    if sibling.is_file() and os.access(sibling, os.X_OK):
        return str(sibling)
    if not found:
        raise ValueError(f"找不到 {name}，请加载 SDK 环境")
    return found


class JogFeedbackError(RuntimeError):
    """Require an explicit reconnect before accepting another motion."""


def file_revision(path):
    stat = path.stat()
    return stat.st_dev, stat.st_ino, stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size


class Device:
    def check_profile(self):
        for path, revision in self.loaded_files.items():
            try:
                if file_revision(path) == revision:
                    continue
            except OSError:
                pass
            raise ValueError(f"配置已变化或不可读，请停稳后重启操作台加载 {path.name}")

    def __init__(self, config):
        from spacemit_manipulation.operator_cli import effector_timeout, point_timeout

        self.config = Path(config).resolve(strict=True)
        self.loaded_files = {self.config: file_revision(self.config)}
        profile = yaml.safe_load(self.config.read_text())
        self.aliases = profile.get("voice", {}).get("target_aliases", {})
        base = profile.get("mobile_base", {})
        pickup = profile.get("mobile_pickup", {})
        self.mobile = base.get("enabled") is True
        self.base_steps = (
            self.mobile
            and pickup.get("enabled") is True
            and pickup.get("approach_mode") == "automatic"
        )
        arm = profile["manipulator"]
        self.fast_cycle = (
            pickup.get("enabled") is True
            and pickup.get("fast_cycle") is True
            and profile.get("camera", {}).get("type") == "realsense"
            and arm.get("driver", "so101") == "so101"
        )
        plan_path = self.config.parent / arm["device_plan"]
        self.loaded_files[plan_path] = file_revision(plan_path)
        self.plan = plan_path.resolve(strict=True)
        self.binary = executable("manipulation-device")
        self.recovery = executable("debug_execute_safe")
        self.pose_check = bool(profile.get("place", {}).get("verify_wrist_by_pose"))
        desc = subprocess.run(
            [self.binary, "describe", self.plan],
            check=True,
            capture_output=True,
            text=True,
            timeout=8,
        )
        desc = json.loads(desc.stdout)
        self.jog_timeout = point_timeout(desc["arm_timeout_s"])
        self.jaw_timeout = effector_timeout(desc["effector_timeout_s"])
        if desc["arm_driver"] != "so101" or desc["effector_driver"] != "so101_gripper":
            raise ValueError("此操作台需要 SO101 机械臂和原配夹爪的设备计划")
        self.names = desc["joints"]
        self.limits = desc["joint_limits_rad"]
        if len(self.names) != 5 or len(self.limits) != 5 or len(desc["channels"]) != 1:
            raise ValueError("设备关节或夹爪通道数量不匹配")
        for limit in arm.get("joint_limits", []):
            i = limit["joint"]
            if type(i) is not int or not 0 <= i < len(self.names):
                raise ValueError("配置的关节编号无效")
            lo, hi = self.limits[i]
            self.limits[i] = [max(lo, limit["min"]), min(hi, limit["max"])]
        if any(
            not (math.isfinite(lo) and math.isfinite(hi) and lo < hi)
            for lo, hi in self.limits
        ):
            raise ValueError("配置和设备的关节行程不一致")
        self.jaw_open = float(profile.get("place", {}).get("release_open", 0.5))
        if not 0 < self.jaw_open <= 1:
            raise ValueError("夹爪张开度无效")
        self.client = None

    def close(self):
        if self.client:
            self.client.close()
            self.client = None

    def connect(self):
        from spacemit_manipulation import DeviceClient

        self.close()
        self.client = DeviceClient(
            self.binary,
            self.plan,
            allow_enable=True,
            allow_disable=True,
            allow_effector_enable=True,
            allow_effector_disable=True,
        )

    def state(self):
        if self.client is None:
            raise ValueError("设备未连接，请重新连接")
        return self.client.state(timeout=2)

    def hold(self):
        if not self.client:
            raise ValueError("无法确认保持，设备未连接")
        errors = []
        for hold in (self.client.hold_arm, self.client.hold_effector):
            try:
                hold(timeout=4)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError("保持未确认：" + " / ".join(errors))

    def recover(self, action, cancelled):
        # The guarded native executor needs the same exclusive device lease.
        self.close()
        if cancelled():
            raise ValueError("恢复已取消")
        with tempfile.TemporaryFile(mode="w+b") as log:
            proc = subprocess.Popen(
                [
                    self.recovery,
                    "--console-recovery",
                    action,
                    "--config",
                    str(self.config),
                ],
                stdin=subprocess.PIPE,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                if not cancelled():
                    proc.stdin.write(b"run\n")
                    proc.stdin.flush()
                deadline = time.monotonic() + 75
                while proc.poll() is None:
                    if cancelled() or time.monotonic() >= deadline:
                        proc.stdin.close()  # EOF latches the executor and requests a verified hold.
                    time.sleep(0.05)
            finally:
                proc.stdin.close()
                proc.wait()
            if proc.returncode:
                log.seek(0)
                lines = log.read().decode(errors="replace").strip().splitlines()
                raise ValueError(lines[-1] if lines else "恢复未完成，请检查现场")
        if cancelled():
            raise ValueError("恢复已中断，请复核设备反馈")
        self.connect()  # No enable, homing or command replay.

    def jog(self, state, index, degrees, cancelled):
        speed = 0.15
        start = state["joints_rad"][index]
        delta = math.radians(degrees)
        if not self.limits[index][0] <= start + delta <= self.limits[index][1]:
            raise ValueError("该步会超过关节行程")
        rate = state["controller_limits"][index]["max_velocity_rad_s"] * speed
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError("缺少有效的关节速度反馈")
        # Allow twice the nominal travel time and one second for starting and settling.
        stop_at = time.monotonic() + 2 * abs(delta) / rate + 1
        timed_hold = False

        def stop_requested():
            nonlocal timed_hold
            if cancelled():
                return True
            timed_hold = time.monotonic() >= stop_at
            return timed_hold

        try:
            self.client.jog_arm(
                index, delta, speed, timeout=self.jog_timeout, is_cancelled=stop_requested
            )
            return
        except RuntimeError as exc:
            result = getattr(exc, "result", None)
            if isinstance(result, dict) and result.get("status") == "stop_unknown":
                raise JogFeedbackError(f"点动停止未确认，请核对现场并重新连接：{exc}") from exc
            if not (
                timed_hold and not cancelled() and isinstance(result, dict)
                and result.get("status") == "cancelled"
                and result.get("detail") == "cancel requested"
                and not getattr(exc, "latched", False)
            ):
                raise

        # SO101 reports this cancellation only after Hold succeeds. Check fresh feedback
        # before allowing another click, including drift of joints outside this jog.
        try:
            after = self.state()
            positions = after["joints_rad"]
            verified = (
                after["arm_sample_id"] > state["arm_sample_id"] and after["enabled"] and after["position_mode"]
                and after["joint_reference_verified"] is True and not after["moving"]
                and not after["fault"] and not after["latched"] and not after.get("effector_fault")
                and len(positions) == len(self.names) and all(map(math.isfinite, positions))
            )
        except Exception as exc:
            raise JogFeedbackError("点动后的关节反馈不可用，请检查设备并重新连接") from exc
        if not verified:
            raise JogFeedbackError("点动后的停稳状态未确认，请检查设备并重新连接")
        moved = math.degrees(positions[index] - start)
        error = abs(degrees - moved)
        note = (f"{self.names[index]} 已停止并保持，指令 {degrees:+d}°，实际移动 {moved:+.2f}°，"
                f"距目标 {error:.2f}°")
        other_drift = max(abs(math.degrees(q - state["joints_rad"][i]))
                          for i, q in enumerate(positions) if i != index)
        # Two encoder counts show directional progress; a one-count twitch is insufficient.
        if math.copysign(1, degrees) * moved < 0.17 or error > 1 or other_drift > 1:
            raise JogFeedbackError(note + "。运动反馈异常，请检查关节和负载后重新连接")
        return note

    def execute(self, action, value, index, cancelled):
        if action == "reconnect":
            self.connect()
            return
        if action == "hold":
            self.hold()
            return
        state = self.state()
        if cancelled():
            raise ValueError("操作已取消")
        if state["latched"] or state["fault"] or state.get("effector_fault"):
            raise ValueError("设备反馈故障或锁定，请排除原因并重新连接")
        if (
            state["moving"]
            or state.get("effector_moving")
            or state.get("effector_command_active")
        ):
            raise ValueError("设备仍在运动，请先保持或等待停稳")
        if action in ("home", "at-place", "place-home"):
            if action != "home" and not self.pose_check:
                raise ValueError("此配置未启用放置位姿核验")
            if action == "place-home" and (
                not state["enabled"]
                or not state.get("effector_enabled")
                or state.get("joint_reference_verified") is not True
            ):
                raise ValueError("请先使能机械臂和夹爪，并确认关节参考系")
            self.recover(action, cancelled)
        elif action == "jog":
            if (
                not state["enabled"]
                or state.get("joint_reference_verified") is not True
            ):
                raise ValueError("请先使能机械臂并确认关节参考系")
            return self.jog(state, index, value, cancelled)
        elif action == "jaw":
            if state.get("effector_enabled") is not True:
                raise ValueError("请先使能夹爪")
            self.client.move_effector(
                [self.jaw_open if value == "open" else 0.0],
                duration_s=1,
                timeout=self.jaw_timeout,
                is_cancelled=cancelled,
            )
        else:
            torque = {
                "arm_on": self.client.enable_arm,
                "arm_off": self.client.disable_arm,
                "jaw_on": self.client.enable_effector,
                "jaw_off": self.client.disable_effector,
            }
            torque[action](timeout=8, is_cancelled=cancelled)


class TaskRunner:
    """Transfer exclusive camera/arm ownership between the preview and one CLI task."""

    def __init__(self, device, directory, preview_target=None):
        self.device = device
        self.directory = directory
        self.binary = executable("perceptive_grasp_core")
        self.command = [self.binary, "--config", str(device.config)]
        self.env = dict(os.environ, PERCEPTIVE_GRASP_VIEW_DIR=str(directory))
        self.preview_target = preview_target
        self.preview = self.task = None
        self.preview_reader = self.preview_config = None
        self.preview_ready = threading.Event()
        self.lock = threading.Lock()
        self.lines = deque(maxlen=120)
        self.target = self.mode = self.result = self.detail = ""
        self.elapsed_ms = None
        self.alignment_blocked = False

    def launch_task(self, cmd):
        return subprocess.Popen(
            cmd, env=self.env, start_new_session=True, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
        )

    def config_revision(self):
        return file_revision(self.device.config)

    def start_preview(self):
        warm = getattr(self.device, "fast_cycle", False)
        cmd = [*self.command, "--console-standby" if warm else "--camera-preview"]
        if self.preview_target:
            cmd += ["--target", self.preview_target]
        if warm:
            self.preview_config = self.config_revision()
            self.preview = self.launch_task(cmd)
            self.preview_reader = threading.Thread(target=self.read_log, args=(self.preview, True))
            self.preview_reader.start()
        else:
            self.preview = subprocess.Popen(
                cmd, env=self.env, stdin=subprocess.DEVNULL, start_new_session=True
            )

    def stop_preview(self):
        proc = self.preview
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                proc.kill()  # This process only owns the camera.
                proc.wait()
        if self.preview_reader:
            self.finish_task(proc, self.preview_reader)
            self.preview_reader = None
        self.preview = None

    def poll(self):
        producer = self.preview or self.task
        return producer.poll() if producer else 0

    def snapshot(self):
        with self.lock:
            return dict(
                target=self.target,
                mode=self.mode,
                result=self.result,
                detail=self.detail,
                lines=list(self.lines),
                elapsed_ms=self.elapsed_ms,
            )

    def read_log(self, proc, standby=False):
        with proc.stdout:
            for line in proc.stdout:
                line = line.strip()
                if not line.startswith(
                    (
                        "[Stage ",
                        "[Init]",
                        "[Action]",
                        "[Timing]",
                        "result=",
                        "message=",
                        "[Main]",
                        "[Pipeline] Failed",
                        "Error",
                        "Supervised pickup",
                    )
                ):
                    continue
                with self.lock:
                    if standby and self.task is not proc:
                        continue
                    if standby and line == "[Main] Console preview ready":
                        self.preview_ready.set()
                        continue
                    self.lines.append(line[:600])
                    if line.startswith("result="):
                        self.result = line.split()[0][7:]
                        self.alignment_blocked = line.endswith(" outcome=alignment_blocked")
                    if line.startswith(
                        ("message=", "[Pipeline] Failed", "Error", "Supervised pickup")
                    ):
                        self.detail = line.removeprefix("message=")[:600]

    @staticmethod
    def finish_task(proc, reader):
        with contextlib.suppress(BrokenPipeError):
            proc.stdin.close()
        proc.wait()
        reader.join()

    def run_warm(self, action, value, cancelled):
        # A summary may precede device teardown. Only the explicit handoff
        # permits reconnecting the manual controls while the child stays alive.
        if action not in ("plan", "grasp") or not value or "\n" in value or "\r" in value:
            raise ValueError("无效的抓取任务")
        proc, reader = self.preview, self.preview_reader
        self.preview = self.preview_reader = None
        self.preview_ready.clear()
        self.task = proc
        deadline = None
        try:
            if not cancelled():
                proc.stdin.write(f"reuse {action} {value}\n")
                proc.stdin.flush()
            while proc.poll() is None and not cancelled():
                if self.preview_ready.wait(0.025):
                    if self.result != "SUCCESS":
                        raise ValueError("操作台未收到任务成功记录")
                    self.preview, self.preview_reader = proc, reader
                    return
                # If the handoff message was lost, close the channel and wait
                # for normal shutdown. Never resend a possibly completed grasp.
                if self.result == "SUCCESS":
                    deadline = deadline or time.monotonic() + 5
                    if time.monotonic() >= deadline:
                        raise ValueError("等待设备释放超时，请核对设备状态")
                if not reader.is_alive():
                    break
        finally:
            if self.preview is None:
                self.finish_task(proc, reader)

    def run(self, action, value, cancelled, drive_permit=None):
        started = time.monotonic()
        held = action == "base-hold"
        camera_task = action not in ("base", "base-hold")
        with self.lock:
            self.mode, self.target = action, value
            self.result, self.detail = "RUNNING", ""
            self.alignment_blocked = False
            self.lines.clear()
            self.elapsed_ms = None
        cmd = (
            [*self.command, "--console-base-hold" if held else "--console-base-step", value]
            if not camera_task
            else [*self.command, "--console-task", "--target", value]
        )
        if action == "plan":
            cmd.append("--plan-only")
        warm = False
        try:
            if camera_task:
                warm = (
                    self.preview_reader is not None
                    and self.preview.poll() is None
                    and self.config_revision() == self.preview_config
                )
                if not warm:
                    self.stop_preview()
                (self.directory / "plan.jpg").unlink(missing_ok=True)
            self.device.close()
            if cancelled():
                raise ValueError("操作已取消")
            self.device.check_profile()
            if warm:
                self.run_warm(action, value, cancelled)
                proc = self.task
            else:
                proc = self.launch_task(cmd)
                self.task = proc
                reader = threading.Thread(target=self.read_log, args=(proc,))
                reader.start()
                try:
                    if held:
                        os.set_blocking(proc.stdin.fileno(), False)
                    elif not cancelled():
                        proc.stdin.write("run\n")
                        proc.stdin.flush()
                    last_permit = 0
                    while proc.poll() is None:
                        if held and not proc.stdin.closed:
                            expiry = drive_permit()
                            if not expiry:
                                proc.stdin.close()
                            elif expiry != last_permit:
                                try:
                                    os.write(proc.stdin.fileno(), struct.pack("=q", expiry))
                                except (BlockingIOError, BrokenPipeError):
                                    proc.stdin.close()
                                last_permit = expiry
                        elif cancelled():
                            proc.stdin.close()  # EOF requests the same controlled shutdown as the CLI.
                        time.sleep(0.05)
                finally:
                    self.finish_task(proc, reader)
            if cancelled() and not held:
                raise ValueError("操作已中断，请核对设备状态")
            if action == "grasp" and proc.returncode == 1 and self.result == "FAILED" and self.alignment_blocked:
                return "底盘已停稳，目标仍偏在侧面。可手动调整方向后重新抓取。"
            if (warm and self.preview is None) or proc.returncode or self.result != "SUCCESS":
                raise ValueError(
                    self.detail or f"程序退出码 {proc.returncode}，未确认完成"
                )
        except Exception as exc:
            with self.lock:
                self.result = "CANCELLED" if cancelled() else "FAILED"
                self.detail = str(exc)
            raise
        finally:
            self.task = None
            elapsed = round((time.monotonic() - started) * 1000)
            with self.lock:
                self.elapsed_ms = elapsed
                self.lines.append(
                    f"[Timing] stage=CONSOLE_TASK elapsed_ms={elapsed} standby={int(warm)}"
                    f" reused={int(warm and self.preview is not None)}"
                )
            try:
                if camera_task and self.preview is None:
                    self.start_preview()
            finally:
                self.device.connect()  # Fresh feedback only; never replay a task.


class Controller:
    """The worker alone owns the device. The HTTP threads never queue a second motion."""

    def __init__(self, device, runner=None):
        self.device = device
        self.runner = runner
        self.interlocked = False
        self.press_id = None
        self.press_until_ns = 0
        self.press_confirmed = False
        self.cv = threading.Condition()
        self.owner = None
        self.deadline = self.seq = self.sample_time = 0
        self.sample = None
        self.job = None
        self.busy = ""
        self.note = "等待接管"
        self.stop = threading.Event()
        self.stop_warning = ""
        self.revoked = self.stopping = self.failed = self.hold_pending = False
        self.worker = threading.Thread(target=self.run, name="Linksee device owner")
        self.worker.start()

    def submit(self, action, owner, data):
        with self.cv:
            if self.stopping:
                raise ValueError("服务已关闭")
            if action == "acquire":
                if self.owner or self.busy:
                    raise ValueError("设备已被接管，请等待释放")
                self.stop_warning = ""
                self.owner = secrets.token_urlsafe(24)
                self.deadline = time.monotonic() + LEASE_S
                self.seq = 0
                self.schedule("reconnect")
                return {"lease": self.owner}
            if (
                not owner
                or owner != self.owner
                or self.revoked
                or time.monotonic() >= self.deadline
            ):
                raise PermissionError("控制权已失效，请重新接管")
            if action == "heartbeat":
                self.deadline = time.monotonic() + LEASE_S
                return {}
            if action in ("base-keep", "base-end"):
                press = data.get("press")
                if type(press) is not int or press <= 0:
                    raise ValueError("长按编号无效")
                if action == "base-end":
                    self.seq = max(self.seq, press)  # A release may arrive before the start.
                    if self.press_id == press:
                        self.press_id = None
                        self.cv.notify_all()
                    return {}
                now = time.monotonic_ns()
                if self.press_id != press or self.busy != "base-hold" or now >= self.press_until_ns:
                    raise ValueError("长按已结束，请松开后重新按住")
                self.press_confirmed = True
                self.press_until_ns = now + DRIVE_PERMIT_NS
                self.cv.notify_all()
                return {}
            if action == "release":
                self.revoked = True
                self.stop.set()
            elif action == "hold" and self.busy:
                if self.busy == "base-hold":
                    self.press_id = None
                    self.cv.notify_all()
                    return {}
                self.hold_pending = True
                self.stop.set()
                self.note = "正在中断操作，请等待停止反馈"
            else:
                seq = data.get("seq")
                if type(seq) is not int or seq <= self.seq:
                    raise ValueError("重复或过期的操作")
                self.seq = seq
                if self.busy or action not in ACTIONS:
                    raise ValueError("操作执行中或指令无效")
                if action not in ("reconnect", "hold") and (
                    self.failed
                    or self.interlocked
                    or self.sample is None
                    or time.monotonic() - self.sample_time > FRESH_S
                ):
                    raise ValueError("缺少新鲜反馈，请检查设备连接")
                if action != "hold":
                    self.device.check_profile()
                index, value = data.get("joint"), data.get("value")
                if action == "jog" and (
                    type(index) is not int
                    or not 0 <= index < len(self.device.names)
                    or type(value) is not int
                    or abs(value) not in (1, 3, 5)
                ):
                    raise ValueError("请选择有效关节和点动步长")
                if action == "jaw" and value not in ("open", "close"):
                    raise ValueError("夹爪指令无效")
                if action in ("grasp", "plan", "base", "base-hold") and not self.runner:
                    raise ValueError("任务执行器不可用")
                if action in ("grasp", "plan"):
                    if not isinstance(value, str) or not 1 <= len(value.strip()) <= 48:
                        raise ValueError("请输入目标类别")
                    value = self.device.aliases.get(value.strip(), value.strip())
                    if not re.fullmatch(r"[\w][\w -]{0,47}", value):
                        raise ValueError("目标类别无效")
                if action in ("base", "base-hold") and (
                    not self.device.base_steps
                    or value not in ("forward", "reverse", "left", "right")
                ):
                    raise ValueError("底盘配置或方向无效")
                if action == "base-hold":
                    self.press_id = seq
                    self.press_until_ns = time.monotonic_ns() + DRIVE_PERMIT_NS
                    self.press_confirmed = False
                self.schedule(action, value, index)
            self.cv.notify_all()
            return {}

    def schedule(self, action, value=None, index=None):
        self.busy = action
        self.job = (action, value, index)
        self.stop.clear()
        self.note = f"{self.device.names[index]} 正在点动 {value:+d}°" if action == "jog" else "正在执行"
        self.cv.notify_all()

    def cancelled(self):
        return self.stop.is_set() or time.monotonic() >= self.deadline

    def drive_permit(self):
        with self.cv:
            if (not self.press_id or not self.press_confirmed or self.cancelled()
                    or time.monotonic_ns() >= self.press_until_ns):
                return 0
            return self.press_until_ns

    def snapshot(self, lease):
        with self.cv:
            return {
                "owned": bool(self.owner),
                "mine": bool(
                    lease
                    and lease == self.owner
                    and not self.revoked
                    and time.monotonic() < self.deadline
                ),
                "busy": self.busy,
                "message": self.note,
                "state": self.sample,
                "fault": self.failed or self.interlocked,
                "mobile": getattr(self.device, "mobile", False),
                "base_steps": getattr(self.device, "base_steps", False),
                "task": self.runner.snapshot() if self.runner else None,
                "fresh": self.sample is not None
                and time.monotonic() - self.sample_time < FRESH_S,
                "joints": self.device.names,
                "limits": self.device.limits,
                "release_at_place": self.device.pose_check,
                "jaw_open": self.device.jaw_open,
            }

    def run(self):
        while True:
            with self.cv:
                if not self.owner and not self.stopping:
                    self.cv.wait_for(lambda: self.owner or self.stopping)
                releasing = (
                    self.stopping or self.revoked or time.monotonic() >= self.deadline
                )
                job, self.job = self.job, None
            if releasing:
                try:
                    self.device.close()
                    message = "控制权已释放"
                except Exception as exc:
                    message = f"断开异常，请核对现场：{exc}"
                with self.cv:
                    self.owner = self.sample = None
                    self.revoked = self.failed = self.hold_pending = False
                    self.busy = ""
                    self.note = self.stop_warning or message
                    if self.stopping:
                        return
                continue
            try:
                action_note = None
                if job:
                    if job[0] != "hold":
                        self.device.check_profile()
                    if self.cancelled() and job[0] not in ("hold", "base-hold"):
                        raise ValueError("操作已取消")
                    if job[0] == "base-hold":
                        # Starting a press alone never moves the chassis. Wait for the browser
                        # to acknowledge the start while its pointer/key is still held.
                        with self.cv:
                            self.cv.wait_for(lambda: self.press_confirmed or not self.press_id or self.cancelled(),
                                             max(0, self.press_until_ns - time.monotonic_ns()) / 1e9)
                        if self.drive_permit():
                            self.runner.run(job[0], job[1], self.cancelled, self.drive_permit)
                            action_note = "底盘已确认停车"
                        else:
                            action_note = "长按已结束，底盘未启动"
                    elif job[0] in ("grasp", "plan", "base"):
                        action_note = self.runner.run(job[0], job[1], self.cancelled)
                    else:
                        action_note = self.device.execute(*job, self.cancelled)
                        if job[0] == "reconnect":
                            self.interlocked = False
                            self.stop_warning = ""
                if not job and self.device.client is None:
                    continue  # Keep the original connect/recovery error visible.
                sample = self.device.state()
                if job and job[0] == "grasp" and self.runner.alignment_blocked:
                    if (sample.get("moving") is not False or sample.get("effector_moving") is not False
                            or sample.get("effector_command_active") or sample.get("deadline_operation")
                            or sample["latched"] or sample["fault"] or sample.get("effector_fault")):
                        raise ValueError("对齐已结束，机械臂或夹爪反馈异常，请核对后重新连接")
                with self.cv:
                    self.sample, self.sample_time = sample, time.monotonic()
                    self.failed = bool(
                        sample["latched"]
                        or sample["fault"]
                        or sample.get("effector_fault")
                    )
                    if sample.get("deadline_operation"):
                        self.note = (
                            f"设备请求 {sample['deadline_operation']} 超时，运动已锁定。"
                            "确认设备停稳后点「重新连接」。"
                        )
                    elif job and job[0] == "jog" and not self.failed:
                        joint = job[2]
                        angle = math.degrees(sample["joints_rad"][joint])
                        self.note = action_note or (
                            f"{self.device.names[joint]} 点动 {job[1]:+d}° 已完成，实测 {angle:.1f}°"
                        )
                    elif job:
                        self.note = (
                            (action_note or "操作已完成") if not self.failed else "设备反馈故障或锁定"
                        )
            except Exception as exc:
                with self.cv:
                    if isinstance(exc, JogFeedbackError) or (job and job[0] in ("grasp", "base", "base-hold")):
                        self.interlocked = True
                        if job and job[0] == "base-hold":
                            self.stop_warning = str(exc)
                    self.note = str(exc)
                    self.sample = None
                    self.failed = True
            finally:
                if (
                    job
                    and self.cancelled()
                    and (not self.hold_pending or self.stopping or self.revoked)
                    and job[0] not in ("reconnect", "hold", "plan", "base-hold")
                ):
                    try:
                        if self.device.client:
                            self.device.hold()
                            note = "已中断，机械臂与夹爪均已确认保持"
                        else:
                            note = "恢复已中断，请重新连接并确认停止状态"
                    except Exception as exc:
                        note = f"停止未确认，请使用现场急停：{exc}"
                        self.stop_warning = note
                    with self.cv:
                        self.note = note
                with self.cv:
                    if job:
                        if job[0] == "base-hold":
                            self.press_id = None
                        self.busy = ""
                    if self.hold_pending and not self.revoked and not self.stopping:
                        self.hold_pending = False
                        self.schedule("hold")
                    if not self.revoked and not self.stopping and self.owner:
                        self.cv.wait_for(
                            lambda: self.job or self.revoked or self.stopping,
                            timeout=0.4,
                        )

    def close(self):
        with self.cv:
            self.stopping = True
            self.stop.set()
            self.cv.notify_all()
        self.worker.join()


class ConsoleHandler(CameraViewHandler):
    def paired(self):
        return any(
            hmac.compare_digest(part.strip(), "linksee_session=" + self.server.cookie)
            for part in self.headers.get("Cookie", "").split(";")
            if part.isascii()
        )

    def json_reply(self, status, obj, cookie=False):
        body = json.dumps(obj, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        if cookie:
            self.send_header(
                "Set-Cookie",
                "linksee_session="
                + self.server.cookie
                + "; Path=/; HttpOnly; SameSite=Strict",
            )
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        self.send_header("X-Frame-Options", "DENY")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self'; "
            "style-src 'self' 'unsafe-inline'; script-src 'self' 'unsafe-inline'; "
            "frame-ancestors 'none'; base-uri 'none'; form-action 'self'",
        )
        super().end_headers()

    def do_GET(self):
        route = urlsplit(self.path).path
        if route == "/":
            self.respond("text/html; charset=utf-8", self.server.page)
        elif not self.paired():
            self.json_reply(401, {"error": "请从 K3 终端打开本次连接链接"})
        elif route == "/api/state":
            info = self.server.control.snapshot(self.headers.get("X-Control-Lease"))
            stamp = file_timestamp(self.server.directory / "live.jpg")
            info["plan_version"] = str(
                file_timestamp(self.server.directory / "plan.jpg") or ""
            )
            info["camera"] = (
                "实时"
                if stamp and time.time_ns() - stamp < 2_500_000_000
                else "预览进程已退出"
                if self.server.preview.poll() is not None
                else "画面暂停"
                if stamp
                else "等待相机"
            )
            self.json_reply(200, info)
        elif route in ("/stream", "/plan.jpg"):
            super().do_GET()
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get("Origin") != "http://" + self.headers.get("Host", ""):
            self.json_reply(403, {"error": "来源不匹配"})
            return
        if self.headers.get_content_type() != "application/json":
            self.json_reply(415, {"error": "需要 JSON 请求"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024:
                raise ValueError("请求长度无效")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("请求格式无效")
            if self.path == "/api/pair":
                key = data.get("key", "")
                if (
                    not isinstance(key, str)
                    or not key.isascii()
                    or not hmac.compare_digest(key, self.server.key)
                ):
                    raise PermissionError("连接密钥不正确")
                self.json_reply(200, {}, cookie=True)
            elif not self.paired():
                self.json_reply(401, {"error": "请重新连接操作台"})
            elif self.path == "/api/action":
                result = self.server.control.submit(
                    data.get("action"), self.headers.get("X-Control-Lease"), data
                )
                self.json_reply(200, result)
            else:
                self.send_error(404)
        except PermissionError as exc:
            self.json_reply(403, {"error": str(exc)})
        except (ValueError, TypeError) as exc:
            self.json_reply(409, {"error": str(exc)})


def pairing_key():
    config_dir = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    path = config_dir / "linksee-console" / "pairing-key"
    try:
        key = path.read_text(encoding="utf-8").strip()
    except FileNotFoundError:
        return secrets.token_urlsafe(24)
    if not key or not key.isascii() or not key.isprintable() or len(key) > 128:
        raise ValueError(f"{path} 需要一行 1–128 个可打印 ASCII 字符作为配对密钥")
    return key


class ConsoleServer(CameraViewServer):
    def __init__(self, address, directory, control, preview):
        self.key = pairing_key()
        super().__init__(address, directory)
        self.RequestHandlerClass = ConsoleHandler
        self.control, self.preview = control, preview
        self.cookie = secrets.token_urlsafe(32)
        self.page = (
            Path(__file__).resolve().with_name("operator_console.html").read_bytes()
        )


def main():
    parser = argparse.ArgumentParser(description="Linksee 机械臂操作台")
    parser.add_argument(
        "--config", default="calibration/config/grasp_pipeline_mobile_pickup.yaml"
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--target", help="在相机预览中标注指定类别")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口必须在 1–65535 范围内")
    with contextlib.ExitStack() as stack:
        if not Path(args.config).is_file():
            parser.error(f"找不到 {args.config}。用 --config 指定配置，或运行 linksee-calibrate mobile --help")
        device = Device(args.config)
        directory = Path(
            stack.enter_context(
                tempfile.TemporaryDirectory(
                    prefix="linksee-console-",
                    dir="/dev/shm" if os.access("/dev/shm", os.W_OK) else None,
                )
            )
        )
        runner = TaskRunner(device, directory, args.target)
        stack.callback(runner.stop_preview)
        control = Controller(device, runner)
        stack.callback(control.close)
        server = stack.enter_context(
            ConsoleServer((args.host, args.port), directory, control, runner)
        )
        stack.callback(server.finished.set)
        runner.start_preview()
        print(
            f"Linksee 操作台 http://{args.host}:{server.server_port}/#key={quote(server.key, safe='')}",
            flush=True,
        )

        # Raising in the serving thread unwinds ExitStack and cancels the operator lease.
        def stop_server(_signum, _frame):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop_server)
        try:
            server.serve_forever(poll_interval=0.2)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        raise SystemExit(f"操作台启动失败：{error}")
