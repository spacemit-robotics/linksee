# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Native console recovery using the SDK's SO101 six-servo pseudo-terminal fixture."""

import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import time

import yaml


def main(binary, fixture):
    # The SDK fixture declares these variables even when only its in-memory bus is used.
    os.environ.setdefault("MANIPULATION_DEVICE", "manipulation-device")
    os.environ.setdefault("MANIPULATION_FEETECH_BUS", "libmanipulation_feetech_bus.so")
    sdk = Path(fixture).resolve().parents[1]
    sys.path.insert(0, str(sdk / "bindings/python"))
    import spacemit_manipulation

    spacemit_manipulation.__path__.append(
        str(Path(fixture).resolve().parents[1] / "capabilities/diagnostics/cli")
    )
    test = runpy.run_path(fixture)["So101Tests"]()
    test.setUp()
    try:
        test.gripper()
        assert test.bus.port.startswith("/dev/pts/")
        root = Path(__file__).resolve().parents[1]
        profile = yaml.safe_load((root / "config/grasp_pipeline.yaml").read_text())
        model = root / "config/devices/so101_model.json"
        profile["manipulator"].update(device_plan=str(test.filename), model=str(model))
        profile["place"]["verify_wrist_by_pose"] = True
        config = test.directory / "console.yaml"
        config.write_text(yaml.safe_dump(profile))

        def pose(joints):
            for motor, rad in enumerate(joints, 1):
                test.bus.word(motor, 56, round((rad + math.pi) * 4095 / (2 * math.pi)))

        def recover(mode, permit, code, message, interrupt_on_release=False):
            with tempfile.TemporaryFile() as output:
                with subprocess.Popen(
                    [binary, "--config", str(config), "--console-recovery", mode],
                    stdin=subprocess.PIPE,
                    stdout=output,
                    stderr=subprocess.STDOUT,
                ) as proc:
                    if permit:
                        proc.stdin.write(b"run\n")
                        proc.stdin.flush()
                    else:
                        proc.stdin.close()
                    if interrupt_on_release:
                        deadline = time.monotonic() + 8
                        while not any(
                            m == 6 and a == 42 for m, a, _ in test.bus.writes
                        ):
                            if time.monotonic() >= deadline or proc.poll() is not None:
                                proc.stdin.close()
                                raise AssertionError(
                                    "expected a release command on the pseudo-terminal"
                                )
                            time.sleep(0.005)
                        proc.stdin.close()
                    actual = proc.wait(timeout=24)
                output.seek(0)
                log = output.read().decode()
            if actual != code or message not in log:
                raise RuntimeError(log)

        pose(profile["manipulator"]["home_joints"])
        recover("home", False, 2, "torque untouched")
        recover("home", True, 1, "home blocked")  # Open jaw.
        recover("at-place", True, 1, "release blocked")  # Wrong pose.
        assert not test.bus.writes
        test.bus.word(6, 56, test.gripper_calibration["closed_ticks"])
        recover("home", True, 0, "torque untouched")
        place = profile["place"]["place_joints"]
        interrupted = list(place)
        interrupted[0] += 1.397965  # shoulder_pan offset seen after an interrupted lift
        pose(interrupted)
        test.bus.writes.clear()
        recover("place-home", False, 2, "torque untouched")
        assert not test.bus.writes
        recover("place-home", True, 0, "held-object recovery completed successfully")
        goals = [
            (motor, int.from_bytes(data[:2], "little"))
            for motor, addr, data in test.bus.writes if addr == 42
        ]
        first_jaw = next(i for i, (motor, _) in enumerate(goals) if motor == 6)
        shoulder_ticks = round((place[0] + math.pi) * 4095 / (2 * math.pi))
        assert any(
            motor == 1 and abs(ticks - shoulder_ticks) <= 1
            for motor, ticks in goals[:first_jaw]
        )
        home = profile["manipulator"]["home_joints"]
        for motor, rad in enumerate(home, 1):
            ticks = int.from_bytes(test.bus.registers[motor][56:58], "little")
            assert abs(ticks * 2 * math.pi / 4095 - math.pi - rad) < 0.01

        pose(interrupted)
        test.bus.writes.clear()
        test.bus.drop_goals = True
        recover("place-home", True, 1, "Gripper kept holding")
        assert not any(motor == 6 and addr == 42 for motor, addr, _ in test.bus.writes)
        test.bus.drop_goals = False
        pose(profile["place"]["place_joints"])
        recover("at-place", True, 0, "held-object recovery completed successfully")
        assert any(motor == 6 and addr == 42 for motor, addr, *_ in test.bus.writes)
        pose(profile["place"]["place_joints"])
        test.bus.writes.clear()
        recover(
            "at-place", True, 1, "recovery release failed", interrupt_on_release=True
        )
        for motor, rad in enumerate(profile["place"]["place_joints"], 1):
            ticks = int.from_bytes(test.bus.registers[motor][56:58], "little")
            assert abs(ticks * 2 * math.pi / 4095 - math.pi - rad) < 0.01

        # Exercise the public Python jog and jaw bindings on the same emulated bus.
        arm = test.plan["device"]["arm"]
        jaw = test.plan["device"]["effector"]
        base = test.plan["device"].pop("options")
        test.plan["device"].pop("driver")
        arm.update(
            driver="so101",
            tolerance_rad=0.01,
            timeout_s=30,
            options={"port": base["port"], "arm_calibration": "arm.json", "recover_start_position": True},
        )
        arm["joints"][4].update(minimum_rad=-2.7, maximum_rad=2.8)
        test.arm_calibration["wrist_roll"].update(range_min=0, range_max=4095)
        test.bus.word(5, 9, 0)
        test.bus.word(5, 11, 4095)
        jaw.update(
            driver="so101_gripper",
            resource_id=arm["resource_id"],
            options={"port": base["port"], "gripper_calibration": "gripper.json"},
        )
        test.save()
        sys.path.insert(0, str(root / "scripts"))
        from operator_console import Device, JogFeedbackError

        dev = Device(config)
        dev.recovery = binary
        try:
            pose(interrupted)
            test.bus.word(5, 56, 3965)  # 168.6 degrees, beyond the configured roll target limit.
            for motor in range(1, 6):
                test.bus.registers[motor][40] = 0
            dev.connect()
            dev.execute("arm_on", None, None, lambda: False)
            state = dev.state()
            assert state["enabled"] and abs(math.degrees(state["joints_rad"][4]) - 168.6) < 0.1
            dev.execute("place-home", None, None, lambda: False)
            assert all(abs(actual - target) < 0.01 for actual, target
                       in zip(dev.state()["joints_rad"], home))
            before = dev.state()["joints_rad"][0]
            dev.execute("jog", 3, 0, lambda: False)
            assert abs(dev.state()["joints_rad"][0] - before - math.radians(3)) < 0.01
            # Simulate the reported 0.82-degree residual with two encoder counts of travel.
            wrist = 4
            start = int.from_bytes(test.bus.registers[wrist][56:58], "little")
            test.bus.stall[wrist] = start + 2
            started = time.monotonic()
            note = dev.execute("jog", 1, wrist - 1, lambda: False)
            assert "保持" in note and "0.82°" in note, note
            assert time.monotonic() - started < 4
            assert not dev.state()["latched"]
            del test.bus.stall[wrist]
            before = dev.state()["joints_rad"][wrist - 1]
            dev.execute("jog", -3, wrist - 1, lambda: False)
            assert abs(dev.state()["joints_rad"][wrist - 1] - before + math.radians(3)) < 0.01
            test.bus.stall[wrist] = int.from_bytes(test.bus.registers[wrist][56:58], "little")
            try:
                dev.execute("jog", 1, wrist - 1, lambda: False)
            except JogFeedbackError as exc:
                assert "实际移动 +0.00°" in str(exc), exc
            else:
                raise AssertionError("stationary wrist accepted a jog without moving")
            del test.bus.stall[wrist]
            dev.execute("jaw", "open", None, lambda: False)
            assert abs(dev.state()["effector_positions"][0] - dev.jaw_open) < 0.02
            dev.execute("jaw", "close", None, lambda: False)
            assert dev.state()["effector_positions"][0] < 0.02
            dev.hold()
        finally:
            dev.close()
    finally:
        test.doCleanups()


if __name__ == "__main__":
    main(*sys.argv[1:])
