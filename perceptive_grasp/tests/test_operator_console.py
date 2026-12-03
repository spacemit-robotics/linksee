# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""The operator console never opens a physical device in these checks."""

import http.client
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import operator_console as console


class Rig(console.Device):
    def __init__(self):
        self.client = None
        self.loaded_files = {}
        self.hw = Mock()
        self.hw.state.return_value = dict(
            enabled=True,
            moving=False,
            latched=False,
            fault=False,
            joint_reference_verified=True,
            controller_limits=[{"max_velocity_rad_s": 1.0}] * 5,
            joints_rad=[0.0] * 5,
            effector_enabled=True,
            effector_positions=[0.5],
        )
        self.names = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ]
        self.limits = [[-1, 1]] * 5
        self.pose_check = True
        self.jog_timeout = 35
        self.jaw_timeout = 10
        self.jaw_open = 0.5

    def connect(self):
        self.client = self.hw

    def close(self):
        self.client = None


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.rig = Rig()
        self.ctrl = console.Controller(self.rig)
        self.addCleanup(self.ctrl.close)
        self.lease = None

    def wait(self, check):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if check():
                return
            time.sleep(0.01)
        self.fail(str(self.ctrl.snapshot(self.lease)))

    def acquire(self):
        self.lease = self.ctrl.submit("acquire", None, {})["lease"]
        self.wait(
            lambda: self.ctrl.snapshot(self.lease)["fresh"] and not self.ctrl.busy
        )

    def test_changed_configuration_blocks_motion_but_not_stop_or_release(self):
        self.acquire()
        with tempfile.TemporaryDirectory() as directory:
            paths = [Path(directory) / name for name in ("pipeline.yaml", "device.yaml")]
            for seq, path in enumerate(paths, 1):
                path.write_text("original")
                self.rig.loaded_files = {p: console.file_revision(p) for p in paths if p.exists()}
                path.write_text("changed profile")
                with self.assertRaisesRegex(ValueError, "重启操作台"):
                    self.ctrl.submit("jog", self.lease, {"seq": seq, "joint": 0, "value": 1})
            paths[-1].unlink()
            self.ctrl.submit("hold", self.lease, {"seq": 3})
            self.wait(lambda: not self.ctrl.busy)
            self.ctrl.submit("release", self.lease, {})
            self.wait(lambda: self.ctrl.owner is None)

    def test_control_owner_and_finite_steps(self):
        self.assertIsNone(self.rig.client)
        self.acquire()
        self.rig.hw.enable_arm.assert_not_called()
        with self.assertRaises(ValueError):
            self.ctrl.submit("acquire", None, {})
        with self.assertRaises(PermissionError):
            self.ctrl.submit(
                "jog", "different browser", {"joint": 0, "value": 1, "seq": 1}
            )
        for i, value in enumerate([0, True, 0.5, 180], 1):
            with self.assertRaises(ValueError):
                self.ctrl.submit(
                    "jog", self.lease, {"joint": 0, "value": value, "seq": i}
                )
        self.ctrl.submit("jog", self.lease, {"joint": 2, "value": -3, "seq": 5})
        self.wait(lambda: not self.ctrl.busy)
        self.assertAlmostEqual(self.rig.hw.jog_arm.call_args.args[1], -0.052359878)
        self.assertEqual(self.rig.hw.jog_arm.call_args.kwargs["timeout"], 35)
        self.assertIn("elbow_flex 点动 -3° 已完成", self.ctrl.snapshot(self.lease)["message"])
        with self.assertRaises(ValueError):
            self.ctrl.submit("jog", self.lease, {"joint": 2, "value": -3, "seq": 5})
        self.ctrl.submit("jaw", self.lease, {"value": "open", "seq": 6})
        self.wait(lambda: not self.ctrl.busy)
        self.assertEqual(self.rig.hw.move_effector.call_args.args, ([0.5],))
        self.assertEqual(self.rig.hw.move_effector.call_args.kwargs["timeout"], 10)
        self.ctrl.submit("release", self.lease, {})
        self.wait(lambda: self.rig.client is None)
        with self.assertRaises(PermissionError):
            self.ctrl.submit("heartbeat", self.lease, {})

    def test_deadline_latch_stays_visible_on_fresh_feedback_until_reconnected(self):
        self.rig.hw.state.return_value.update(latched=True, deadline_operation="arm_jog")
        self.acquire()
        state = self.ctrl.snapshot(self.lease)
        self.assertTrue(state["fresh"] and state["fault"])
        self.assertIn("重新连接", state["message"])
        with self.assertRaises(ValueError):
            self.ctrl.submit("jog", self.lease, dict(seq=1, joint=0, value=1))
        self.rig.hw.state.return_value.update(latched=False, deadline_operation=None)
        self.ctrl.submit("reconnect", self.lease, dict(seq=2))
        self.wait(lambda: not self.ctrl.busy and not self.ctrl.snapshot(self.lease)["fault"])
        self.rig.hw.jog_arm.assert_not_called()

    def test_jog_unknown_stop_remains_interlocked_on_fresh_feedback(self):
        self.acquire()
        error = RuntimeError("hold failed")
        error.result = {"status": "stop_unknown"}
        self.rig.hw.jog_arm.side_effect = error
        self.ctrl.submit("jog", self.lease, dict(seq=1, joint=0, value=1))
        self.wait(lambda: not self.ctrl.busy and self.ctrl.snapshot(self.lease)["fresh"])
        state = self.ctrl.snapshot(self.lease)
        self.assertTrue(state["fault"])
        self.assertIn("停止未确认", state["message"])
        with self.assertRaises(ValueError):
            self.ctrl.submit("jog", self.lease, dict(seq=2, joint=0, value=1))
        self.rig.hw.jog_arm.assert_called_once()

    def test_limits_stale_reference_and_torque(self):
        self.acquire()
        state = self.rig.hw.state.return_value
        state["joints_rad"][0] = 1
        for changes, action in [
            ({}, "jog"),
            ({"joint_reference_verified": False}, "jog"),
            ({"effector_enabled": False}, "jaw"),
            ({"fault": True}, "jaw"),
        ]:
            state.update(changes)
            with self.assertRaises(ValueError):
                self.rig.execute(
                    action, 5 if action == "jog" else "open", 0, lambda: False
                )
        self.rig.hw.jog_arm.assert_not_called()
        self.rig.hw.move_effector.assert_not_called()

    def test_active_motion_cancel_and_expiry(self):
        entered = threading.Event()

        def move(*args, is_cancelled, **kwargs):
            entered.set()
            while not is_cancelled():
                time.sleep(0.01)

        self.rig.hw.jog_arm.side_effect = move
        self.acquire()
        self.ctrl.submit("jog", self.lease, dict(seq=1, joint=0, value=1))
        self.assertTrue(entered.wait(1))
        with self.assertRaises(ValueError):
            self.ctrl.submit("jog", self.lease, dict(seq=2, joint=0, value=1))
        self.ctrl.submit("hold", self.lease, {})
        self.wait(lambda: self.rig.hw.hold_effector.called and not self.ctrl.busy)
        self.rig.hw.hold_arm.assert_called_once()
        entered.clear()
        self.ctrl.submit("jog", self.lease, dict(seq=3, joint=0, value=1))
        self.assertTrue(entered.wait(1))
        with self.ctrl.cv:
            self.ctrl.deadline = time.monotonic()
        self.wait(lambda: self.ctrl.owner is None)
        self.assertEqual(self.rig.hw.hold_arm.call_count, 2)

    def test_continuous_drive_requires_live_press_and_cannot_replay(self):
        self.rig.base_steps = True
        self.ctrl.runner = Mock()
        moving = threading.Event()

        def run(action, direction, cancelled, permit):
            self.assertEqual((action, direction), ("base-hold", "left"))
            moving.set()
            while permit():
                time.sleep(0.01)

        self.ctrl.runner.run.side_effect = run
        self.acquire()
        self.ctrl.submit("base-end", self.lease, dict(press=1))
        with self.assertRaises(ValueError):
            self.ctrl.submit("base-hold", self.lease, dict(seq=1, value="left"))
        self.ctrl.submit("base-hold", self.lease, dict(seq=2, value="left"))
        self.ctrl.submit("base-end", self.lease, dict(press=2))
        self.wait(lambda: not self.ctrl.busy)
        self.ctrl.runner.run.assert_not_called()
        for seq, release in [(3, True), (4, False)]:
            moving.clear()
            self.ctrl.submit("base-hold", self.lease, dict(seq=seq, value="left"))
            self.ctrl.submit("base-keep", self.lease, dict(press=seq))
            self.assertTrue(moving.wait(1))
            self.ctrl.submit("base-end", self.lease, dict(press=seq - 1))
            self.assertGreater(self.ctrl.drive_permit(), time.monotonic_ns())
            if release:
                self.ctrl.submit("base-end", self.lease, dict(press=seq))
            else:
                self.ctrl.submit("heartbeat", self.lease, {})
            self.wait(lambda: not self.ctrl.busy)
            with self.assertRaises(ValueError):
                self.ctrl.submit("base-keep", self.lease, dict(press=seq))
            self.assertFalse(self.ctrl.interlocked)

    def test_stopped_alignment_keeps_manual_control_only_with_healthy_feedback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            core = root / "perceptive_grasp_core"
            core.write_text(
                "#!/usr/bin/env python3\n"
                "import sys\n"
                "assert input() == 'run'\n"
                "if '--console-base-step' in sys.argv: print('result=SUCCESS'); sys.exit()\n"
                "tag = ' outcome=alignment_blocked' if 'banana' in sys.argv else ''\n"
                "print('result=FAILED base_align_attempts=2' + tag)\n"
                "print('message=Alignment stopped')\n"
                "sys.exit(1)\n"
            )
            core.chmod(0o700)
            self.rig.config = root / "config.yaml"
            self.rig.aliases = {}
            self.rig.base_steps = True
            self.rig.hw.state.return_value.update(effector_moving=False)
            with patch.object(console, "executable", return_value=str(core)):
                runner = console.TaskRunner(self.rig, root)
            runner.start_preview = Mock()
            self.ctrl.runner = runner
            self.acquire()
            self.ctrl.submit("grasp", self.lease, dict(seq=1, value="banana"))
            self.wait(lambda: not self.ctrl.busy)
            self.assertEqual(runner.snapshot()["result"], "FAILED")
            self.assertFalse(self.ctrl.snapshot(self.lease)["fault"])
            self.ctrl.submit("base", self.lease, dict(seq=2, value="left"))
            self.wait(lambda: not self.ctrl.busy)
            self.assertEqual(runner.snapshot()["result"], "SUCCESS")
            self.rig.hw.state.return_value.update(effector_moving=True)
            self.ctrl.submit("grasp", self.lease, dict(seq=3, value="banana"))
            self.wait(lambda: not self.ctrl.busy)
            self.assertTrue(self.ctrl.interlocked)
            self.rig.hw.state.return_value.update(effector_moving=False)
            self.ctrl.submit("reconnect", self.lease, dict(seq=4))
            self.wait(lambda: not self.ctrl.busy)
            self.ctrl.submit("grasp", self.lease, dict(seq=5, value="carrot"))
            self.wait(lambda: not self.ctrl.busy)
            self.assertTrue(self.ctrl.interlocked)

    def test_standby_handoff_cancellation_and_changed_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            core = root / "perceptive_grasp_core"
            core.write_text(
                "#!/usr/bin/env python3\n"
                "import os, sys\n"
                "from pathlib import Path\n"
                "for line in sys.stdin:\n"
                "    request = line.strip()\n"
                "    with Path(__file__).with_name('requests').open('a') as log:\n"
                "        print(os.getpid(), request, *sys.argv[1:], file=log)\n"
                "    if request == 'reuse grasp wait': sys.stdin.read(); sys.exit(1)\n"
                "    if request == 'reuse plan missing':\n"
                "        print('result=FAILED'); print('message=missing target'); sys.exit(1)\n"
                "    print('result=SUCCESS', flush=True)\n"
                "    if request == 'run': sys.exit(0)\n"
                "    if request == 'reuse plan lost': sys.exit(0)\n"
                "    print('[Main] Console preview ready', flush=True)\n"
            )
            core.chmod(0o700)
            self.rig.config = root / "config.yaml"
            self.rig.config.write_text("v1")
            self.rig.fast_cycle = True
            with patch.object(console, "executable", return_value=str(core)):
                runner = console.TaskRunner(self.rig, root)
            runner.start_preview()
            requests = root / "requests"
            try:
                for action in ("plan", "grasp"):
                    pid = runner.preview.pid
                    runner.run(action, "red apple", lambda: False)
                    self.assertTrue(requests.read_text().splitlines()[-1].startswith(
                        f"{pid} reuse {action} red apple "
                    ))
                    self.assertEqual(pid, runner.preview.pid)
                    self.assertIn("reused=1", runner.snapshot()["lines"][-1])
                    self.assertEqual(runner.snapshot()["lines"].count("result=SUCCESS"), 1)
                with self.assertRaisesRegex(ValueError, "无效"):
                    runner.run("plan", "banana\ngrasp banana", lambda: False)
                with self.assertRaisesRegex(ValueError, "missing target"):
                    runner.run("plan", "missing", lambda: False)
                self.assertNotEqual(pid, runner.preview.pid)
                pid = runner.preview.pid
                # A summary alone cannot hand control back to the operator.
                with self.assertRaisesRegex(ValueError, "未确认完成"):
                    runner.run("plan", "lost", lambda: False)
                self.assertNotEqual(pid, runner.preview.pid)
                pid = runner.preview.pid
                with self.assertRaisesRegex(ValueError, "中断"):
                    runner.run("grasp", "wait", lambda: "grasp wait" in requests.read_text())
                self.assertEqual(runner.snapshot()["result"], "CANCELLED")
                self.assertNotEqual(pid, runner.preview.pid)
                self.rig.loaded_files = {self.rig.config: console.file_revision(self.rig.config)}
                before = requests.read_text()
                with patch.object(self.rig, "close", side_effect=lambda: self.rig.config.write_text("changed")):
                    with self.assertRaisesRegex(ValueError, "重启操作台"):
                        runner.run("plan", "banana", lambda: False)
                self.assertEqual(requests.read_text(), before)
            finally:
                runner.stop_preview()

    def test_grasp_plan_and_chassis_handoff(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            core = root / "perceptive_grasp_core"
            core.write_text(
                "#!/usr/bin/env python3\n"
                "import json, sys, time\n"
                "from pathlib import Path\n"
                "root = Path(__file__).parent\n"
                "if '--camera-preview' in sys.argv: time.sleep(15); sys.exit()\n"
                "assert input() == 'run'\n"
                "(root / 'args').write_text(json.dumps(sys.argv[1:]))\n"
                "print('[Stage 1] START DETECTING', flush=True)\n"
                "if 'wait' in sys.argv: sys.stdin.read(); sys.exit(1)\n"
                "if 'absent' in sys.argv: print('message=Target not found'); sys.exit(1)\n"
                "print('result=SUCCESS target=banana')\n"
            )
            core.chmod(0o700)
            self.rig.config = root / "config.yaml"
            self.rig.aliases = {"香蕉": "banana"}
            self.rig.mobile = self.rig.base_steps = True
            with patch.object(console, "executable", return_value=str(core)):
                runner = console.TaskRunner(self.rig, root)
            self.ctrl.runner = runner
            runner.start_preview()
            try:
                self.acquire()
                for seq, action, value, args in [
                    (1, "grasp", "香蕉", ["--console-task", "--target", "banana"]),
                    (
                        2,
                        "plan",
                        "carrot",
                        ["--console-task", "--target", "carrot", "--plan-only"],
                    ),
                    (3, "base", "reverse", ["--console-base-step", "reverse"]),
                ]:
                    previous = runner.preview
                    self.ctrl.submit(action, self.lease, dict(seq=seq, value=value))
                    self.wait(lambda: not self.ctrl.busy)
                    self.assertEqual(json.loads((root / "args").read_text())[2:], args)
                    self.assertEqual(runner.snapshot()["result"], "SUCCESS")
                    self.assertIsNotNone(self.rig.client)
                    self.assertEqual(runner.preview is previous, action == "base")
                for seq, action, value in [
                    (4, "base", "invalid"),
                    (5, "grasp", "--loop"),
                ]:
                    with self.assertRaises(ValueError):
                        self.ctrl.submit(action, self.lease, dict(seq=seq, value=value))
                self.ctrl.submit("plan", self.lease, dict(seq=6, value="absent"))
                self.wait(lambda: not self.ctrl.busy)
                self.assertEqual(runner.snapshot()["detail"], "Target not found")
                self.wait(lambda: self.ctrl.snapshot(self.lease)["fresh"])
                self.ctrl.submit("grasp", self.lease, dict(seq=7, value="wait"))
                self.wait(
                    lambda: (
                        any(
                            line.startswith("[Stage")
                            for line in runner.snapshot()["lines"]
                        )
                        and runner.target == "wait"
                    )
                )
                with self.assertRaises(ValueError):
                    self.ctrl.submit("base", self.lease, dict(seq=8, value="forward"))
                self.ctrl.submit("release", self.lease, {})
                self.wait(lambda: not self.ctrl.owner)
                self.assertEqual(runner.snapshot()["result"], "CANCELLED")
                self.assertIsNone(runner.task)
                self.assertIsNone(runner.preview.poll())
            finally:
                self.ctrl.close()
                runner.stop_preview()

    def test_pairing_key_persists_between_starts(self):
        with tempfile.TemporaryDirectory() as tmp,\
                patch.dict(console.os.environ, {"XDG_CONFIG_HOME": tmp}):
            self.assertNotEqual(console.pairing_key(), console.pairing_key())
            path = Path(tmp, "linksee-console", "pairing-key")
            path.parent.mkdir()
            path.write_text("site-test-key\n")
            self.assertEqual(console.pairing_key(), "site-test-key")
            self.assertEqual(console.pairing_key(), "site-test-key")
            path.write_text("\n")
            with self.assertRaises(ValueError):
                console.pairing_key()

    def test_pairing_and_read_only_camera_routes(self):
        with tempfile.TemporaryDirectory() as tmp:
            preview = Mock()
            preview.poll.return_value = None
            server = console.ConsoleServer(
                ("127.0.0.1", 0), Path(tmp), self.ctrl, preview
            )
            service = threading.Thread(target=server.serve_forever)
            service.start()
            try:
                host = f"127.0.0.1:{server.server_port}"

                def request(method, route, body=None, cookie="", origin=None):
                    conn = http.client.HTTPConnection(host, timeout=2)
                    conn.request(
                        method,
                        route,
                        json.dumps(body) if body is not None else None,
                        {
                            "Origin": origin or "http://" + host,
                            "Content-Type": "application/json",
                            "Cookie": cookie,
                        },
                    )
                    response = conn.getresponse()
                    result = (
                        response.status,
                        response.getheader("Set-Cookie"),
                        response.read(),
                    )
                    conn.close()
                    return result

                self.assertEqual(request("GET", "/stream")[0], 401)
                self.assertEqual(request("POST", "/api/pair", {"key": "wrong"})[0], 403)
                ok, cookie, _ = request("POST", "/api/pair", {"key": server.key})
                self.assertEqual(ok, 200)
                cookie = cookie.split(";")[0]
                self.assertFalse(
                    json.loads(request("GET", "/api/state", cookie=cookie)[2])["owned"]
                )
                self.assertEqual(
                    request(
                        "POST",
                        "/api/action",
                        {"action": "acquire"},
                        cookie,
                        "http://example.invalid",
                    )[0],
                    403,
                )
                self.assertIsNone(self.rig.client)
            finally:
                server.finished.set()
                server.shutdown()
                service.join()
                server.server_close()


if __name__ == "__main__":
    unittest.main()
