#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Recorded calibration contracts without a physical camera or serial device."""

import importlib.util
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
SPEC = importlib.util.spec_from_file_location(
    "calibrate_hand_eye", ROOT / "scripts/calibrate_hand_eye.py"
)
calibration = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = calibration
SPEC.loader.exec_module(calibration)

MANIPULATION = next(
    (
        parent / "components/control/manipulation"
        for parent in ROOT.parents
        if (parent / "components/control/manipulation").is_dir()
    ),
    None,
)
if MANIPULATION is not None:
    sys.path.insert(0, str(MANIPULATION / "bindings/python"))
    import spacemit_manipulation

    for module in (
        "capabilities/calibration/python",
        "capabilities/calibration/cli",
        "capabilities/kinematics/python",
    ):
        spacemit_manipulation.__path__.append(str(MANIPULATION / module))

import hand_eye_collection as collection  # noqa: E402
import calibrate_camera_pitch as pitch_calibration  # noqa: E402
from camera_pitch import (  # noqa: E402
    CALIBRATION_TARGET_TOLERANCE_TICKS,
    PitchController,
    PitchServo,
    PitchTimeoutStopped,
    load_config,
    status_packet,
    teach,
)
from spacemit_manipulation.calibration_session import read_dataset  # noqa: E402
from spacemit_manipulation.sampling import FeedbackPort  # noqa: E402

JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]


class CameraPitchFeedbackContracts(unittest.TestCase):
    @staticmethod
    def frame(fields):
        return b"\xff\xff" + fields + bytes((~sum(fields) & 255,))

    def test_readback_ignores_echo_and_corrupt_status(self):
        servo = PitchServo("/dev/ttyACM2", 1, 1000000)
        request = self.frame(bytes((1, 4, 2, 3, 2)))
        reply = self.frame(bytes((1, 4, 0, 9, 3)))
        bad_checksum = reply[:-1] + bytes((reply[-1] ^ 1,))
        self.assertIsNone(status_packet(request + bad_checksum, request, 1))
        servo.stream = Mock(in_waiting=1)
        servo.stream.write.return_value = len(request)
        servo.stream.read.side_effect = [request + bad_checksum, reply[:4], reply[4:]]
        self.assertEqual(servo._read(3, 2), b"\x09\x03")
        servo.stream.write.assert_called_once_with(request)

    def test_stationary_window_rejects_movement_and_displacement(self):
        servo = PitchServo("/dev/ttyACM2", 1, 1000000)
        with patch.object(
            servo, "read", side_effect=[(1520, True), (1524, False), (1521, False)]
        ):
            with self.assertRaisesRegex(ValueError, "camera pitch moved"):
                servo.stationary_ticks(1520)
            with self.assertRaisesRegex(ValueError, "camera pitch moved"):
                servo.stationary_ticks(1520)
            self.assertEqual(servo.stationary_ticks(1520, 1522), 1521)

    def test_motion_checks_travel_before_writing_and_waits_for_a_fresh_arrival(self):
        servo = PitchController("/dev/ttyACM2", 3, 1000000)
        servo.hardware_limits = (0, 4095)
        servo.speed_unit = 1
        servo._read = Mock(side_effect=[b"\xe8\x03", b"\x01"])
        servo._write = Mock()
        servo.position = Mock(
            side_effect=[
                (3649, False),
                (3652, True),
                (3657, False),
                (3657, False),
                (3657, False),
            ]
        )
        with self.assertRaisesRegex(ValueError, "outside the configured pitch travel"):
            servo.move(3649, 3701, (3600, 3700), 50)
        servo._write.assert_not_called()
        with patch("camera_pitch.time.sleep"):
            self.assertEqual(servo.move(3649, 3657, (3600, 3700), 50), 3657)
        self.assertEqual(
            [call.args for call in servo._write.call_args_list],
            [(48, b"\x2c\x01"), (41, b"\x0a\x49\x0e\x00\x00\x32\x00")],
        )

    def test_motion_failure_holds_the_measured_position(self):
        servo = PitchController("/dev/ttyACM2", 3, 1000000)
        servo.hardware_limits = (0, 4095)
        servo.speed_unit = 1
        servo._read = Mock(side_effect=[b"\x2c\x01", b"\x01"])
        servo.position = Mock(side_effect=[(3649, False), (3652, True)])
        servo._target = Mock()
        servo._wait = Mock(side_effect=[TimeoutError("did not settle"), 3652])
        with self.assertRaisesRegex(
            PitchTimeoutStopped, "did not settle; hold confirmed"
        ):
            servo.move(3649, 3657, (3600, 3700), 50)
        self.assertEqual(
            [call.args for call in servo._target.call_args_list],
            [(3657, 50), (3652, 50)],
        )

    def test_motion_timeout_without_confirmed_hold_remains_fatal(self):
        servo = PitchController("/dev/ttyACM2", 1, 1000000)
        servo.hardware_limits = (0, 4095)
        servo.speed_unit = 1
        servo.stable_position = Mock(return_value=1500)
        servo._read = Mock(return_value=b"\x2c\x01")
        servo._target = Mock()
        servo._wait = Mock(side_effect=TimeoutError("did not settle"))
        servo._halt = Mock(side_effect=OSError("no feedback"))
        with self.assertRaisesRegex(RuntimeError, "stop unconfirmed") as failure:
            servo.move(1500, 1550, (1490, 2327), 50)
        self.assertNotIsInstance(failure.exception, PitchTimeoutStopped)

    def test_mapping_arrival_accepts_the_measured_position_near_the_target(self):
        servo = PitchController("/dev/ttyACM2", 1, 1000000)
        servo.hardware_limits = (0, 4095)
        servo.speed_unit = 1
        servo.position = Mock(
            side_effect=[(1500, False), (1545, False), (1545, False), (1545, False)]
        )
        servo._read = Mock(side_effect=[b"\x2c\x01", b"\x01"])
        servo._target = Mock()
        with patch("camera_pitch.time.sleep"):
            actual = servo.move(
                1500,
                1550,
                (1490, 2327),
                50,
                tolerance=CALIBRATION_TARGET_TOLERANCE_TICKS,
            )
        self.assertEqual(actual, 1545)
        servo._target.assert_called_once_with(1550, 50)

    def test_hold_sets_current_goal_before_enabling_torque_even_near_target(self):
        servo = PitchController("/dev/ttyACM2", 3, 1000000)
        servo.hardware_limits = (0, 4095)
        servo.speed_unit = 1
        servo._read = Mock(side_effect=[b"\x2c\x01", b"\x00"])
        servo._write = Mock()
        servo.stable_position = Mock(return_value=3559)
        servo.stationary_ticks = Mock(return_value=3559)
        servo._wait = Mock(return_value=3560)
        self.assertEqual(servo.move(3559, 3561, (3416, 3706), 50, hold=True), 3560)
        self.assertEqual(
            [call.args for call in servo._write.call_args_list],
            [
                (41, b"\x0a\xe7\x0d\x00\x00\x32\x00"),
                (40, b"\x01"),
                (41, b"\x0a\xe9\x0d\x00\x00\x32\x00"),
            ],
        )
        servo.stationary_ticks.assert_called_once_with(3559)
        self.assertEqual(
            servo._wait.call_args.kwargs,
            {"tolerance": CALIBRATION_TARGET_TOLERANCE_TICKS},
        )

    def test_midpoint_tolerance_allows_offset_without_allowing_sample_drift(self):
        servo = PitchController("/dev/ttyACM2", 3, 1000000)
        servo._read = Mock(return_value=b"\x01")
        servo.position = Mock(return_value=(1899, False))
        bounds = (1490, 2327)
        with patch("camera_pitch.time.sleep"):
            arrived = servo._wait(
                1908, bounds, 1, tolerance=CALIBRATION_TARGET_TOLERANCE_TICKS
            )
        self.assertEqual(arrived, 1899)
        servo.read = Mock(side_effect=[(1899, False), (1903, False), (1895, False)])
        self.assertEqual(servo.holding_ticks(1908, bounds, arrived), arrived)
        with self.assertRaisesRegex(ValueError, "camera pitch moved"):
            servo.holding_ticks(1908, bounds, arrived)
        with self.assertRaisesRegex(ValueError, "outside the target tolerance"):
            servo.holding_ticks(1908, bounds)

    def test_midpoint_wait_rejects_drifting_feedback_inside_the_target_band(self):
        servo = PitchController("/dev/ttyACM2", 1, 1000000)
        servo.position = Mock(side_effect=[(1897, False), (1901, False), (1905, False)])
        servo._read = Mock()
        with patch("camera_pitch.time.monotonic", side_effect=[0, 0, 0.05, 0.10, 1.0]),\
                patch("camera_pitch.time.sleep"),\
                self.assertRaisesRegex(TimeoutError, "1908 ticks.*1905 ticks"):
            servo._wait(
                1908, (1490, 2327), 1, tolerance=CALIBRATION_TARGET_TOLERANCE_TICKS
            )
        servo._read.assert_not_called()

    def test_holding_feedback_rejects_torque_loss(self):
        servo = PitchController("/dev/ttyACM2", 3, 1000000)
        servo._read = Mock(return_value=b"\x00")
        servo.stationary_ticks = Mock()
        with self.assertRaisesRegex(ValueError, "torque hold was lost"):
            servo.holding_ticks(3561, (3416, 3706))
        servo.stationary_ticks.assert_not_called()

    def test_center_waits_until_released_pitch_is_back_in_travel(self):
        servo = PitchController("/dev/ttyACM2", 1, 1000000)
        servo.stable_position = Mock(side_effect=[1488, 1489, 1505])
        servo._read = Mock(return_value=b"\x00")
        servo._write = Mock()
        with patch.object(sys.stdin, "isatty", return_value=True),\
                patch("builtins.input", return_value="") as prompt:
            self.assertEqual(
                collection.camera_pitch_center_start(servo, (1490, 2327)), 1505
            )
        self.assertEqual(prompt.call_count, 2)
        self.assertIn("1488 ticks", prompt.call_args_list[0].args[0])
        self.assertIn("1490–2327 ticks", prompt.call_args_list[0].args[0])
        servo._write.assert_not_called()

    def test_center_will_not_prompt_to_move_when_holding_torque(self):
        servo = PitchController("/dev/ttyACM2", 1, 1000000)
        servo.stable_position = Mock(return_value=1488)
        servo._read = Mock(return_value=b"\x01")
        servo._write = Mock()
        with patch.object(sys.stdin, "isatty", return_value=True),\
                patch("builtins.input") as prompt,\
                self.assertRaisesRegex(ValueError, "1488 ticks.*1490–2327 ticks"):
            collection.camera_pitch_center_start(servo, (1490, 2327))
        prompt.assert_not_called()
        servo._write.assert_not_called()

    def test_teach_records_feedback_and_reuses_the_site_profile(self):
        servo = Mock(
            port="/dev/ttyACM2", servo_id=3, baud=1000000, hardware_limits=(0, 4095)
        )
        servo._read.return_value = b"\x00"
        servo.torque_released.return_value = True
        servo.stable_position.side_effect = [3657, 3666, 3665, 3665, 3648, 3649, 3649]
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory) / "camera-pitch.yaml"
            with patch("builtins.input", side_effect=["", ""]),\
                    patch("camera_pitch.time.sleep"):
                teach(servo, profile)
            loaded, bounds, speed, presets = load_config(profile)
            self.assertEqual(loaded["servo_id"], 3)
            self.assertEqual(
                (bounds, speed, presets), ((3649, 3665), 50, {"up": 3665, "down": 3649})
            )
        servo.move.assert_not_called()
        servo._write.assert_not_called()

    def test_manual_teach_requires_explicit_torque_release_confirmation(self):
        servo = Mock(hardware_limits=(0, 4095))
        servo.stable_position.return_value = 3706
        servo._read.return_value = b"\x01"
        output = Path("unused-pitch-profile.yaml")
        with self.assertRaisesRegex(ValueError, "torque is on"):
            teach(servo, output)
        with patch("builtins.input", return_value="q"):
            teach(servo, output, allow_release=True)
        servo._write.assert_not_called()
        with patch("builtins.input", side_effect=["release", "q"]):
            teach(servo, output, allow_release=True)
        servo._write.assert_called_once_with(40, b"\x00")
        servo.move.assert_not_called()

    def test_manual_teach_retries_an_unstable_endpoint(self):
        servo = Mock(
            port="/dev/ttyACM2", servo_id=3, baud=1000000, hardware_limits=(0, 4095)
        )
        servo._read.return_value = b"\x00"
        servo.torque_released.return_value = True
        servo.stable_position.side_effect = [
            3657,
            3665,
            3670,
            3672,
            3666,
            3665,
            3665,
            3649,
            3649,
            3649,
        ]
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "camera-pitch.yaml"
            with patch("builtins.input", side_effect=["", "", ""]),\
                    patch("camera_pitch.time.sleep"):
                teach(servo, output)
            self.assertEqual(load_config(output)[3], {"up": 3665, "down": 3649})
        servo._write.assert_not_called()


class ExistingCalibrationContracts(unittest.TestCase):
    def test_existing_dataset_transform_and_units_roundtrip(self):
        with tempfile.TemporaryDirectory(prefix="grasp-calibration-") as directory:
            root = Path(directory)
            (root / "samples").mkdir()
            (root / "images").mkdir()
            base = calibration._make_transform([0.23, -0.11, 0.36], [0.4, -0.3, 0.2])
            camera = calibration._make_transform([0.02, 0.08, 0.31], [-0.2, 0.1, 0.3])
            calibration._json_dump(
                root / "manifest.json", {"camera": {"backend": "realsense"}}
            )
            image = np.zeros((8, 8, 3), np.uint8)
            calibration._save_sample(root, 1, image, image, [0.1] * 5, base, camera, {})
            _, _, rotations, positions, boards, translations = (
                calibration._load_dataset(root)
            )
            np.testing.assert_allclose(
                calibration._T_from_rt(rotations[0], positions[0]), base
            )
            np.testing.assert_allclose(
                calibration._T_from_rt(boards[0], translations[0]), camera
            )

    def test_las2_keeps_rectified_logical_left_view(self):
        camera = calibration.Las2CalibrationCamera.__new__(
            calibration.Las2CalibrationCamera
        )
        camera.eye_width, camera.eye_height = 12, 8
        camera.map_x = camera.map_y = None
        frame = np.zeros((8, 184, 3), np.uint8)
        frame[:, 160:172] = 20
        frame[:, 172:] = 70
        camera.capture_device = Mock()
        camera.capture_device.read.return_value = (True, frame)
        with patch.object(
            calibration.cv2, "remap", side_effect=lambda image, *a, **kw: image
        ):
            result = camera.capture()
        self.assertEqual(result.shape, (8, 12, 3))
        self.assertTrue(np.all(result == 70))

    def test_apply_preserves_other_backend_and_creates_backup(self):
        with tempfile.TemporaryDirectory(prefix="grasp-calibration-") as directory:
            path = Path(directory) / "pipeline.yaml"
            original = (
                "camera:\n  type: realsense\ncalibration:\n"
                "  spacemit_las2:\n    T_base_camera:\n"
                "      translation: [1, 2, 3]\n      rotation: [0, 0, 0]\n"
            )
            path.write_text(original)
            backup = calibration._apply_to_grasp_config(
                path, "realsense", [0.1, 0.2, 0.3], [0, 0, 0]
            )
            self.assertEqual(Path(backup).read_text(), original)
            result = calibration.yaml.safe_load(path.read_text())
            self.assertEqual(
                result["calibration"]["spacemit_las2"]["T_base_camera"]["translation"],
                [1, 2, 3],
            )
            self.assertEqual(
                result["calibration"]["realsense"]["T_base_camera"]["translation"],
                [0.1, 0.2, 0.3],
            )


class CollectionContracts(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="grasp-readonly-calibration-")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.plan = {
            "schema_version": 3,
            "device": {"arm": {"joints": [{"name": name} for name in JOINT_NAMES]}},
        }
        self.model = {
            "urdf": str(ROOT / "urdf/so101.urdf"),
            "base": "base_link",
            "tip": "gripper_frame_link",
            "joints": JOINT_NAMES,
        }
        self.pipeline = {
            "manipulator": {
                "device_plan": "device.json",
                "model": "model.json",
                "calibration_resources": ["encoder.json"],
            },
            "camera": {"type": "realsense", "realsense": {"width": 640, "height": 480}},
        }
        (self.root / "device.json").write_text(json.dumps(self.plan))
        (self.root / "model.json").write_text(json.dumps(self.model))
        (self.root / "encoder.json").write_text('{"verified_test_fixture": true}')
        self.save_pipeline()
        self.args = SimpleNamespace(
            config=str(self.root / "pipeline.json"),
            device_plan=None,
            model=None,
            camera_type="auto",
            las2_calib_path=None,
            las2_video_device=None,
            calibration_resource=[],
            installation_id="table-one",
            num_poses=12,
            no_quality_gate=False,
            capture_settle_ms=0,
            board_type="aruco",
            aruco_dict="4x4_50",
            marker_length=0.04,
            marker_id=0,
            device_executable="manipulation-device",
            dataset_dir=str(self.root / "session"),
            output=None,
            save_images=None,
            confirm_joint_reference=False,
            min_relative_rotation_deg=0,
            min_poses=12,
            max_reproj_error=2.0,
            min_marker_size_px=40,
            min_distance=0.1,
            max_distance=0.4,
        )

    def save_pipeline(self):
        (self.root / "pipeline.json").write_text(json.dumps(self.pipeline))

    def test_capture_answer_accepts_enter_and_keeps_quit(self):
        self.assertEqual(collection.parse_capture_answer(""), "capture")  # Enter alone.
        self.assertEqual(collection.parse_capture_answer("   "), "capture")
        self.assertEqual(collection.parse_capture_answer("CAPTURE"), "capture")
        self.assertEqual(collection.parse_capture_answer("capture"), "capture")
        self.assertEqual(collection.parse_capture_answer(" q "), "quit")
        self.assertEqual(collection.parse_capture_answer("Q"), "quit")
        self.assertIsNone(collection.parse_capture_answer("x"))  # Still not a capture.

    def test_small_marker_is_a_warning_not_a_rejection(self):
        """A small but precise board still contributes: the far poses constrain depth."""
        args = SimpleNamespace(
            min_marker_size_px=40.0,
            min_distance=0.10,
            max_distance=0.40,
            max_reproj_error=2.0,
            min_relative_rotation_deg=0.0,
            min_poses=1,
            no_quality_gate=False,
        )
        info = {
            "marker_size_px": 20.2,
            "reprojection_error_px": 0.4,
            "distance_m": 0.28,
            "detected_frames": 3,
            "num_frames": 3,
        }
        accepted, quality = calibration.check_capture_quality(
            np.eye(4), np.eye(4), info, [], args
        )
        self.assertTrue(accepted)
        self.assertEqual(quality["reject_reasons"], [])
        self.assertTrue(any("marker small" in text for text in quality["warnings"]))
        # The size reading stays in the record, so the distribution is still inspectable.
        self.assertEqual(quality["marker_size_px"], 20.2)

    def test_reprojection_error_still_rejects_a_small_marker(self):
        args = SimpleNamespace(
            min_marker_size_px=40.0,
            min_distance=0.10,
            max_distance=0.40,
            max_reproj_error=2.0,
            min_relative_rotation_deg=0.0,
            min_poses=1,
            no_quality_gate=False,
        )
        info = {
            "marker_size_px": 20.2,
            "reprojection_error_px": 3.5,
            "distance_m": 0.28,
            "detected_frames": 3,
            "num_frames": 3,
        }
        accepted, quality = calibration.check_capture_quality(
            np.eye(4), np.eye(4), info, [], args
        )
        self.assertFalse(accepted)
        self.assertTrue(
            any("reprojection error" in text for text in quality["reject_reasons"])
        )

    def test_a_partially_seen_board_is_flagged_but_still_accepted(self):
        """Fewer corners still solve a pose, so warn: the residual it adds is the issue.

        Measured on one 15-pose set, 7-8 corner samples averaged 7 mm against 4 mm for a
        fully seen board, which alone decides whether the default gate passes.
        """
        args = SimpleNamespace(
            min_marker_size_px=40.0,
            min_distance=0.10,
            max_distance=0.60,
            max_reproj_error=2.0,
            min_relative_rotation_deg=0.0,
            min_poses=1,
            min_charuco_corners=9,
            no_quality_gate=False,
        )
        base = {
            "marker_size_px": 16.3,
            "reprojection_error_px": 0.08,
            "distance_m": 0.507,
            "detected_frames": 3,
            "num_frames": 3,
        }
        partial, quality = calibration.check_capture_quality(
            np.eye(4), np.eye(4), dict(base, max_charuco_corners=8), [], args
        )
        self.assertTrue(partial)
        self.assertEqual(quality["reject_reasons"], [])
        self.assertTrue(
            any("charuco corners 8" in text for text in quality["warnings"])
        )

        full, quality = calibration.check_capture_quality(
            np.eye(4), np.eye(4), dict(base, max_charuco_corners=12), [], args
        )
        self.assertTrue(full)
        self.assertFalse(any("charuco corners" in text for text in quality["warnings"]))

    def test_paths_are_relative_to_owner_and_joint_order_is_exact(self):
        plan, model, fk, _, _, files, _ = collection.load_resources(self.args)
        self.assertEqual(plan, self.root / "device.json")
        self.assertEqual(model, self.root / "model.json")
        self.assertIn(self.root / "encoder.json", files)
        pose = np.asarray(fk.forward([0.0] * 5)).reshape(4, 4)
        self.assertTrue(np.isfinite(pose).all())
        self.plan["device"]["arm"]["joints"].reverse()
        plan.write_text(json.dumps(self.plan))
        with self.assertRaisesRegex(ValueError, "joint order"):
            collection.load_resources(self.args)

    def test_missing_plan_does_not_fall_back_to_serial_or_model_guess(self):
        del self.pipeline["manipulator"]["device_plan"]
        self.save_pipeline()
        with patch.object(collection, "DeviceClient") as connect:
            with self.assertRaisesRegex(ValueError, "explicit"):
                collection.load_resources(self.args)
        connect.assert_not_called()

    def test_old_ticks_formula_is_not_applied_to_public_joint_feedback(self):
        _, _, model, _, _, _, _ = collection.load_resources(self.args)
        client = Mock()
        client.state.return_value = dict(
            arm_sample_id=1,
            moving=False,
            fault=False,
            joints_rad=[0.0] * 5,
            source_time_s=1.0,
        )
        result = FeedbackPort(client, model).read_joints()
        self.assertEqual(result["joints_rad"], [0.0] * 5)
        self.assertEqual([call[0] for call in client.method_calls], ["state"])
        self.assertFalse(hasattr(calibration, "init_so101"))
        self.assertFalse(hasattr(calibration, "_ticks_to_rad"))

    def test_public_fk_matches_recorded_legacy_so101_poses(self):
        # Recorded from the pre-migration URDFForwardKinematics with the existing app URDF.
        _, _, model, _, _, _, _ = collection.load_resources(self.args)
        fixtures = [
            (
                [0.2, -0.3, 0.4, -0.5, 0.6],
                [
                    [0.221054622249, 0.369144579030, 0.902699913457, 0.339665268270],
                    [-0.579272040252, 0.794332167705, -0.182976257290, -0.065572880864],
                    [-0.784588272513, -0.482461073167, 0.389425930715, 0.280036947006],
                    [0.0, 0.0, 0.0, 1.0],
                ],
            ),
            (
                [-0.4, 0.2, -0.7, 0.3, -0.2],
                [
                    [0.081517636966, -0.422486785730, 0.902695846200, 0.363992226175],
                    [0.301687184628, 0.873680761965, 0.381663161444, 0.139164619815],
                    [-0.949915637041, 0.241219489378, 0.198679240107, 0.314679328171],
                    [0.0, 0.0, 0.0, 1.0],
                ],
            ),
        ]
        for joints, expected in fixtures:
            np.testing.assert_allclose(
                np.asarray(model.forward(joints)).reshape(4, 4),
                expected,
                atol=1e-11,
                rtol=0,
            )

    def test_reference_false_is_never_overridden_and_unknown_is_explicit(self):
        client = Mock()
        client.state.return_value = {"joint_reference_verified": False}
        with self.assertRaisesRegex(ValueError, "uncalibrated"):
            collection.check_joint_reference(client, True)
        client.state.return_value = {"joint_reference_verified": None}
        with self.assertRaisesRegex(ValueError, "confirm-joint-reference"):
            collection.check_joint_reference(client, False)
        self.assertEqual(
            collection.check_joint_reference(client, True),
            {"driver_verified": None, "operator_confirmed": True},
        )
        client.state.return_value = {"joint_reference_verified": True}
        self.assertEqual(
            collection.check_joint_reference(client, False),
            {"driver_verified": True, "operator_confirmed": False},
        )

    def test_resource_changes_reject_mixed_collection(self):
        files = collection.load_resources(self.args)[-2]
        fingerprints = {path: collection.digest(path) for path in files}
        (self.root / "encoder.json").write_text('{"changed": true}')
        with self.assertRaisesRegex(ValueError, "changed"):
            collection.check_resources(fingerprints)

    def test_empty_calibration_resources_are_not_implicitly_trusted(self):
        self.pipeline["manipulator"]["calibration_resources"] = []
        self.save_pipeline()
        with self.assertRaisesRegex(ValueError, "calibration_resources"):
            collection.load_resources(self.args)

    def test_retargeted_calibration_symlink_is_detected(self):
        link = self.root / "encoder_link.json"
        link.symlink_to(self.root / "encoder.json")
        self.pipeline["manipulator"]["calibration_resources"] = [link.name]
        self.save_pipeline()
        files = collection.load_resources(self.args)[-2]
        fingerprints = {path: collection.digest(path) for path in files}
        alternate = self.root / "encoder_other.json"
        alternate.write_text('{"another_encoder_reference": true}')
        link.unlink()
        link.symlink_to(alternate)
        with self.assertRaisesRegex(ValueError, "resource changed"):
            collection.check_resources(fingerprints)

    def test_tool_attachment_must_not_change_between_samples(self):
        client = Mock()
        client.state.return_value = {
            "effector_feedback": "position",
            "effector_positions": [0.4],
        }
        self.assertEqual(collection.read_tool_position(client, [0.4]), [0.4])
        with self.assertRaisesRegex(collection.ToolPositionChanged, "40.000%.*20.000%"):
            collection.read_tool_position(client, [0.2])
        client.state.return_value["effector_command_active"] = True
        with self.assertRaisesRegex(ValueError, "stationary"):
            collection.read_tool_position(client, [0.4])

    def test_marker_coordinates_and_legacy_quality_gate_are_preserved(self):
        transform = calibration._make_transform([0.02, -0.01, 0.25], [0.2, -0.1, 0.3])
        image = np.zeros((8, 8, 3), np.uint8)
        detector = collection.BoardDetector(self.args)
        with patch.object(
            calibration,
            "detect_board",
            return_value=(
                transform,
                image,
                {
                    "reprojection_error_px": 0.4,
                    "marker_size_px": 50,
                    "marker_id": 0,
                },
            ),
        ):
            observed, quality, _ = detector.detect(image, np.eye(3), np.zeros(5))
        np.testing.assert_allclose(observed, transform)
        self.assertEqual(quality["reprojection_rms_px"], 0.4)
        self.assertEqual(detector.cfg["marker_length_m"], 0.04)
        with patch.object(
            calibration,
            "detect_board",
            return_value=(
                transform,
                image,
                {
                    "reprojection_error_px": 20,
                    "marker_size_px": 50,
                    "marker_id": 0,
                },
            ),
        ):
            with self.assertRaisesRegex(ValueError, "reprojection"):
                detector.detect(image, np.eye(3), np.zeros(5))

    def test_marker_identity_is_not_silently_changed(self):
        detector = collection.BoardDetector(self.args)
        with patch.object(
            calibration,
            "detect_board",
            return_value=(
                np.eye(4),
                None,
                {
                    "marker_id": 1,
                    "reprojection_error_px": 0.1,
                    "marker_size_px": 60,
                },
            ),
        ):
            with self.assertRaisesRegex(ValueError, "fixed calibration target"):
                detector.detect(None, np.eye(3), np.zeros(5))
        self.args.marker_id = None
        with self.assertRaisesRegex(ValueError, "marker-id"):
            collection.BoardDetector(self.args)

    def test_faulted_or_moving_tool_and_invalid_joint_feedback_are_refused(self):
        _, _, model, _, _, _, _ = collection.load_resources(self.args)
        state = dict(
            arm_sample_id=1,
            moving=False,
            fault=False,
            joints_rad=[0.0] * 5,
            source_time_s=1.0,
        )
        client = Mock()
        for field in (
            "latched",
            "effector_moving",
            "effector_command_active",
            "effector_fault",
        ):
            client.state.return_value = dict(state, **{field: True})
            with self.assertRaisesRegex(RuntimeError, "stationary"):
                FeedbackPort(client, model).read_joints()
        for joints in ([0.0] * 4, [float("nan")] * 5):
            client.state.return_value = dict(state, joints_rad=joints)
            with self.assertRaises(RuntimeError):
                FeedbackPort(client, model).read_joints()

    def test_public_session_collection_has_readonly_handoffs_and_cleanup(self):
        self.exercise_public_collection()

    def test_gripper_drift_rejects_the_sample_and_keeps_the_first_opening(self):
        step = 1 / 1463
        openings = [2 * step, step, 0.0] + [2 * step] * 10
        self.exercise_public_collection(gripper_openings=openings)
        _, samples = read_dataset(self.root / "session")
        self.assertEqual(
            [sample["effector_positions"][0] for sample in samples],
            openings[:2] + openings[3:],
        )

    def test_camera_pitch_is_bound_to_the_sample_and_result(self):
        self.args.camera_pitch = ["/dev/serial/by-id/test-pitch", "1", "1000000"]
        self.exercise_public_collection()

    def use_pitch_profile(self):
        self.args.camera_pitch_center = self.root / "pitch.yaml"
        self.args.camera_pitch_center.write_text(
            json.dumps(
                {
                    "port": "/dev/serial/by-id/test-pitch",
                    "servo_id": 1,
                    "baud": 1000000,
                    "min_ticks": 1490,
                    "max_ticks": 1552,
                    "speed_ticks_s": 50,
                }
            )
        )

    def test_camera_pitch_center_holds_the_midpoint_and_records_actual_ticks(self):
        self.use_pitch_profile()
        self.exercise_public_collection(target_ticks=1521)

    def test_camera_pitch_can_hold_an_explicit_target(self):
        self.use_pitch_profile()
        self.args.camera_pitch_target = 1524
        self.exercise_public_collection(target_ticks=1524)

    def test_camera_pitch_can_hold_the_manually_selected_position(self):
        self.use_pitch_profile()
        self.args.camera_pitch_target = "manual"
        self.exercise_public_collection(target_ticks=1500, measured_ticks=1501)

    def test_camera_pitch_refuses_an_explicit_target_outside_taught_travel(self):
        self.use_pitch_profile()
        self.args.camera_pitch_target = 1553
        with patch.object(collection.shutil, "which", return_value="test-device"),\
                patch.object(calibration, "_create_pipeline_camera") as camera,\
                patch.object(collection, "open_camera_pitch") as open_pitch,\
                self.assertRaisesRegex(ValueError, "1553 ticks.*1490–1552 ticks"):
            collection.collect(self.args)
        camera.assert_not_called()
        open_pitch.assert_not_called()

    def test_camera_pitch_rejects_a_shared_serial_port(self):
        port = self.root / "arm-port"
        alias = self.root / "pitch-port"
        port.touch()
        alias.symlink_to(port)
        self.plan["device"]["arm"]["options"] = {"port": str(port)}
        plan = self.root / "device.json"
        plan.write_text(json.dumps(self.plan))
        self.args.camera_pitch = [str(alias), "1", "1000000"]
        with patch.object(collection, "PitchServo") as factory,\
                patch.object(collection, "PitchController") as controller:
            with self.assertRaisesRegex(ValueError, "dedicated port"):
                collection.open_camera_pitch(Mock(), self.args, plan)
            profile = {"port": str(alias), "servo_id": 1, "baud": 1000000}
            with self.assertRaisesRegex(ValueError, "dedicated port"):
                collection.open_camera_pitch(Mock(), self.args, plan, profile=profile)
        factory.assert_not_called()
        controller.assert_not_called()

    def exercise_public_collection(
        self, *, target_ticks=None, measured_ticks=1520, gripper_openings=()
    ):
        self.pipeline["camera"]["realsense"].update(
            width=8, height=8, fps=30, serial="test-camera"
        )
        self.save_pipeline()
        _, _, model, _, _, _, _ = collection.load_resources(self.args)
        random = np.random.default_rng(1801)
        attempts = len(gripper_openings) or 12
        targets = iter(random.uniform(-0.7, 0.7, (attempts, 5)))
        openings = iter(gripper_openings)
        gripper_opening = None
        joints = [0.0] * 5
        base_camera = calibration._make_transform([0.3, -0.2, 0.5], [0.2, -0.3, 0.4])
        flange_board = calibration._make_transform([0.03, 0.02, 0.08], [-0.4, 0.2, 0.1])
        image = np.zeros((8, 8, 3), np.uint8)
        camera = Mock()
        camera.metadata = {
            "serial": "test-camera",
            "backend": "realsense",
            "width": 8,
            "height": 8,
            "fps": 30,
        }
        camera.camera_matrix, camera.dist_coeffs = np.eye(3), np.zeros(5)
        camera.capture.return_value = image
        client = Mock()
        counter = iter(range(1, 2000))
        client.state.side_effect = lambda **kw: dict(
            arm_sample_id=next(counter),
            joints_rad=list(joints),
            source_time_s=1.0,
            moving=False,
            fault=False,
            joint_reference_verified=True,
            effector_feedback="position" if gripper_opening is not None else None,
            effector_positions=[gripper_opening],
        )
        owner = Mock()

        def next_pose():
            nonlocal gripper_opening
            joints[:] = next(targets)
            gripper_opening = next(openings, None)
            return client

        def board_observation(*unused):
            pose = np.asarray(model.forward(joints)).reshape(4, 4)
            transform = np.linalg.inv(base_camera) @ pose @ flange_board
            return (
                transform,
                {
                    "reprojection_rms_px": 0.2,
                    "reprojection_error_px": 0.2,
                    "marker_size_px": 50,
                    "distance_m": 0.25,
                },
                image,
            )

        owner.__enter__ = Mock(side_effect=next_pose)
        owner.__exit__ = Mock()
        pitch = Mock()
        pitch.__enter__ = Mock(return_value=pitch)
        pitch.__exit__ = Mock()
        pitch.stationary_ticks.return_value = measured_ticks
        pitch.holding_ticks.return_value = measured_ticks
        pitch.stable_position.return_value = 1500
        pitch.move.return_value = measured_ticks
        pitch._read.return_value = b"\x01"
        pitch.torque_released.return_value = True
        pitch.identity.return_value = {
            "port": "/dev/serial/by-id/test-pitch",
            "servo_id": 1,
            "baud": 1000000,
            "model_number": 777,
        }
        manual = getattr(self.args, "camera_pitch_target", None) == "manual"
        answers = (["release", ""] if manual else []) + ["CAPTURE"] * attempts
        with patch.object(collection.shutil, "which", return_value="test-device"),\
                patch.object(calibration, "_create_pipeline_camera", return_value=camera),\
                patch.object(collection, "DeviceClient", return_value=owner) as factory,\
                patch.object(
                collection.BoardDetector,
                "detect",
                side_effect=board_observation,
            ),\
                patch("spacemit_manipulation.sampling.time.sleep"),\
                patch.object(sys.stdin, "isatty", return_value=True),\
                patch("builtins.input", side_effect=answers),\
                patch.object(collection, "solve_collection") as solve,\
                patch.object(collection, "PitchServo", return_value=pitch) as pitch_factory,\
                patch.object(
                collection, "PitchController", return_value=pitch
            ) as controller_factory:
            collection.collect(self.args)
        self.assertEqual(factory.call_count, attempts)
        self.assertTrue(
            all(
                call.kwargs == {"allow_motion": False}
                for call in factory.call_args_list
            )
        )
        self.assertTrue(all(call[0] == "state" for call in client.method_calls))
        self.assertEqual(owner.__exit__.call_count, attempts)
        camera.stop.assert_called_once()
        solve.assert_not_called()
        manifest, samples = read_dataset(self.root / "session")
        self.assertEqual(len(samples), 12)
        self.assertEqual(
            manifest["session_identity"]["device"]["installation_id"], "table-one"
        )
        np.testing.assert_allclose(manifest["T_flange_tcp"], np.eye(4))
        self.assertEqual(
            samples[0]["joint_reference"],
            {"driver_verified": True, "operator_confirmed": False},
        )
        self.assertFalse((self.root / "session/result.json").exists())
        self.args.apply_config = self.args.config
        center = getattr(self.args, "camera_pitch_center", None)
        if center or getattr(self.args, "camera_pitch", None):
            if center:
                pitch_factory.assert_not_called()
                controller_factory.assert_called_once_with(
                    "/dev/serial/by-id/test-pitch", 1, 1000000
                )
                pitch.move.assert_called_once_with(
                    1500, target_ticks, (1490, 1552), 50, hold=True
                )
                if manual:
                    pitch._write.assert_called_once_with(40, b"\x00")
                else:
                    pitch._write.assert_not_called()
                self.assertEqual(pitch.holding_ticks.call_count, 25)
                self.assertEqual(
                    pitch.holding_ticks.call_args_list[0].args,
                    (target_ticks, (1490, 1552), measured_ticks),
                )
                self.assertEqual(
                    pitch.holding_ticks.call_args_list[-1].args,
                    (target_ticks, (1490, 1552), measured_ticks, measured_ticks),
                )
                pitch.stationary_ticks.assert_not_called()
            else:
                controller_factory.assert_not_called()
                pitch_factory.assert_called_once_with(*self.args.camera_pitch)
                self.assertEqual(pitch.stationary_ticks.call_count, 25)
                pitch.move.assert_not_called()
            pitch.__exit__.assert_called_once()
            self.assertEqual(samples[0]["camera_pitch_ticks"], [measured_ticks] * 2)
            self.assertEqual(
                manifest["camera"]["pitch"]["reference_ticks"], measured_ticks
            )
            with self.assertRaisesRegex(ValueError, "pitch-specific calibration"):
                collection.solve_collection(self.args, self.root / "session")
            self.args.apply_config = None
            collection.solve_collection(self.args, self.root / "session")
            report = json.loads((self.root / "session/result.json").read_text())
            self.assertEqual(report["camera"]["pitch"], manifest["camera"]["pitch"])
            np.testing.assert_allclose(report["T_base_camera"], base_camera, atol=1e-7)
            self.assertFalse(
                (self.root / "session/perceptive_calibration.json").exists()
            )
            return
        pitch_factory.assert_not_called()
        controller_factory.assert_not_called()
        collection.solve_collection(self.args, self.root / "session")
        report = json.loads((self.root / "session/result.json").read_text())
        np.testing.assert_allclose(report["T_base_camera"], base_camera, atol=1e-7)
        applied = calibration.yaml.safe_load(Path(self.args.config).read_text())
        exported = applied["calibration"]["realsense"]["T_base_camera"]
        np.testing.assert_allclose(
            calibration._make_transform(exported["translation"], exported["rotation"]),
            base_camera,
            atol=1e-5,
        )
        self.pipeline["camera"]["realsense"]["serial"] = "other-camera"
        self.save_pipeline()
        with self.assertRaisesRegex(ValueError, "camera serial"):
            collection.validate_apply_target(self.args, report, "realsense")
        self.pipeline["camera"]["realsense"].update(serial="test-camera", width=16)
        self.save_pipeline()
        with self.assertRaisesRegex(ValueError, "image profile"):
            collection.validate_apply_target(self.args, report, "realsense")
        (self.root / "encoder.json").write_text('{"changed_after_capture": true}')
        with self.assertRaisesRegex(ValueError, "joint calibration"):
            collection.validate_apply_target(self.args, report, "realsense")

    def test_writing_back_an_extrinsic_does_not_invalidate_the_next_run(self):
        self.args.apply_config = self.args.config
        self.pipeline["camera"]["realsense"].update(
            width=8, height=8, fps=30, serial=""
        )
        self.save_pipeline()
        plan_path, model_path, _, _, _, _, calibration_files = (
            collection.load_resources(self.args)
        )
        device = collection.device_identity(
            plan_path, model_path, installation_id=self.args.installation_id
        )
        device["calibration_resources_sha256"] = sorted(
            collection.digest(path) for path in calibration_files
        )
        # A session captured before the input fingerprint existed recorded the whole file,
        # which any write-back changes; that stale hash must not block publication.
        device["pipeline_sha256"] = collection.digest(self.args.apply_config)
        report = {
            "camera": {"serial": "test-camera", "width": 8, "height": 8, "fps": 30},
            "session_identity": {"device": device},
        }
        # A blank serial is reported, not refused: the image profile still pins the camera.
        collection.validate_apply_target(self.args, report, "realsense")
        calibration._apply_to_grasp_config(
            self.args.apply_config, "realsense", [0.1, 0.2, 0.3], [0, 0, 0]
        )
        # The write-back only touches the calibration block, so the next solve still passes.
        collection.validate_apply_target(self.args, report, "realsense")
        self.pipeline = calibration.yaml.safe_load(Path(self.args.config).read_text())
        self.pipeline["camera"]["realsense"]["fps"] = 15
        self.save_pipeline()
        with self.assertRaisesRegex(ValueError, "image profile"):
            collection.validate_apply_target(self.args, report, "realsense")

    def test_abort_keeps_incomplete_marker_and_closes_camera(self):
        camera = Mock(
            metadata={"serial": "test-camera"},
            camera_matrix=np.eye(3),
            dist_coeffs=np.zeros(5),
        )
        with patch.object(collection.shutil, "which", return_value="test-device"),\
                patch.object(calibration, "_create_pipeline_camera", return_value=camera),\
                patch("builtins.input", return_value="q"),\
                patch.object(collection, "DeviceClient") as factory:
            with self.assertRaisesRegex(RuntimeError, "incomplete"):
                collection.collect(self.args)
        factory.assert_not_called()
        camera.stop.assert_called_once()
        with self.assertRaisesRegex(ValueError, "incomplete"):
            read_dataset(self.root / "session")


class CameraPitchCalibrationContracts(unittest.TestCase):
    PORT = "/dev/serial/by-id/test-pitch"
    AXIS = np.array([0.0, -1.0, 0.0])
    PIVOT = np.array([0.1, 0.2, 0.3])
    RATE = 2 * np.pi / 4096
    REFERENCE_TICKS = 3550
    REFERENCE = np.array(
        [
            [0.0, -1.0, 0.0, 0.4],
            [1.0, 0.0, 0.0, 0.1],
            [0.0, 0.0, 1.0, 0.6],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    TICKS = (3610, 3416, 3490, 3550, 3640, 3706)

    @classmethod
    def expected_transform(cls, ticks):
        return (
            pitch_calibration.rotate_about_axis(
                cls.AXIS, cls.PIVOT, cls.RATE * (ticks - cls.REFERENCE_TICKS)
            )
            @ cls.REFERENCE
        )

    @classmethod
    def samples(cls):
        base_board = np.eye(4)
        base_board[:3, 3] = [0.25, 0.15, 0.95]
        return [
            {
                "ticks": ticks,
                "T_camera_board": (
                    np.linalg.inv(cls.expected_transform(ticks)) @ base_board
                ).tolist(),
            }
            for ticks in cls.TICKS
        ]

    @classmethod
    def report(cls, camera):
        camera = dict(
            camera,
            pitch={
                "port": cls.PORT,
                "servo_id": 3,
                "baud": 1000000,
                "model_number": 777,
                "reference_ticks": cls.REFERENCE_TICKS,
            },
        )
        board = {
            "type": "charuco",
            "dictionary": "4x4_50",
            "squares_x": 4,
            "squares_y": 5,
            "square_length_m": 0.020,
            "marker_length_m": 0.014,
        }
        return {
            "schema": 1,
            "mode": "eye_to_hand",
            "quality_passed": True,
            "T_base_camera": cls.REFERENCE.tolist(),
            "T_flange_tcp": np.eye(4).tolist(),
            "thresholds": {"position_m": 0.005, "angle_deg": 2.0},
            "holdout_errors_m_deg": [[0, 0]] * 3,
            "all_sample_errors_m_deg": [[0, 0]] * 12,
            "camera": camera,
            "board": board,
            "session_identity": {
                "board": board,
                "camera": camera,
                "device": {
                    "installation_id": "pitch-fixture",
                    "installation_id_explicit": True,
                    "base_frame": "base_link",
                },
            },
        }

    def test_failed_reference_preserves_the_report_and_stops_publication(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            report = self.report(
                {
                    "backend": "realsense",
                    "serial": "test-camera",
                    "frame": "color_optical",
                }
            )
            (root / "manifest.json").write_text(
                json.dumps({"camera": report["camera"]})
            )
            report["quality_passed"] = False
            report["holdout_errors_m_deg"][1] = [0.01077, 1.50]
            args = SimpleNamespace(
                installation_id="pitch-fixture",
                apply_config=None,
                output=None,
                camera_type="auto",
            )
            with patch.object(collection, "solve_session", return_value=report),\
                    self.assertRaisesRegex(ValueError, "worst residual 10.77 mm"):
                collection.solve_collection(args, root)
            self.assertFalse((root / "result.json").exists())
            self.assertEqual(
                json.loads((root / "result.rejected.json").read_text()), report
            )

    def test_fit_reconstructs_motion_with_capture_anchor_away_from_reference(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            report = self.report(
                {
                    "backend": "realsense",
                    "serial": "test-camera",
                    "frame": "color_optical",
                }
            )
            (root / "manifest.json").write_text(
                json.dumps(
                    {
                        "schema": 1,
                        "hand_eye": report,
                        "limits_ticks": [3416, 3706],
                    }
                )
            )
            for index, sample in enumerate(self.samples()):
                (root / f"sample_{index:03d}.json").write_text(json.dumps(sample))
            model_path = root / "model.json"
            pitch_calibration.fit(SimpleNamespace(dataset_dir=root, output=model_path))
            model = json.loads(model_path.read_text())
        self.assertEqual(sum(row["held_out"] for row in model["residuals"]), 1)
        self.assertEqual((model["min_ticks"], model["max_ticks"]), (3416, 3706))
        for ticks in (3416, 3450, self.REFERENCE_TICKS, 3706):
            predicted = (
                pitch_calibration.rotate_about_axis(
                    model["axis_base"],
                    np.array(model["pivot_base_m"]),
                    model["radians_per_tick"] * (ticks - model["reference_ticks"]),
                )
                @ model["T_base_camera_reference"]
            )
            np.testing.assert_allclose(
                predicted, self.expected_transform(ticks), atol=1e-10
            )

    def test_fit_rejects_board_moving_with_camera_and_outlier(self):
        samples = self.samples()
        for sample in samples:
            sample["T_camera_board"] = samples[0]["T_camera_board"]
        with self.assertRaisesRegex(ValueError, "observed pitch rotation"):
            pitch_calibration.fit_axis(samples)
        samples = self.samples()
        samples[3]["T_camera_board"][2][3] += 0.025
        with self.assertRaisesRegex(ValueError, "pitch model exceeds"):
            pitch_calibration.fit_axis(samples)

    def test_collect_requires_15_pixels_9_corners_and_stationary_feedback(self):
        self.collect_samples(move_pitch=False)

    def test_collect_keeps_samples_after_a_confirmed_timeout_and_uses_measured_ticks(
        self,
    ):
        self.collect_samples(move_pitch=True)

    def collect_samples(self, *, move_pitch):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            camera = Mock(
                metadata={"serial": "test-camera"},
                camera_matrix=np.eye(3),
                dist_coeffs=np.zeros(5),
            )
            camera_config = {"type": "realsense", "realsense": {}}
            identity = collection.camera_identity(camera, camera_config, "realsense")
            (root / "reference.json").write_text(json.dumps(self.report(identity)))
            (root / "profile.yaml").write_text(
                json.dumps(
                    {
                        "port": self.PORT,
                        "servo_id": 3,
                        "baud": 1000000,
                        "min_ticks": 3416,
                        "max_ticks": 3706,
                    }
                )
            )
            (root / "config.yaml").write_text(
                json.dumps(
                    {
                        "camera": camera_config,
                        "manipulator": {"device_plan": "so101.yaml"},
                    }
                )
            )
            servo = Mock(model_number=777)
            servo.stable_position.return_value = 3500
            image = np.zeros((32, 32, 3), dtype=np.uint8)

            def detection(size, corners):
                return (
                    np.eye(4),
                    {"marker_size_px": size, "num_charuco_corners": corners},
                    image,
                )

            detector = Mock()
            if move_pitch:
                servo.stationary_ticks.side_effect = [3500, 3500, 3545, 3545]
                servo.move.side_effect = [PitchTimeoutStopped("hold confirmed"), 3545]
                detector.detect.return_value = detection(26.3, 12)
            else:
                servo.stationary_ticks.side_effect = [
                    3500,
                    3500,
                    3500,
                    3503,
                    3550,
                    3550,
                ]
                detector.detect.side_effect = [
                    detection(14.9, 12),
                    detection(26.3, 8),
                ] + [detection(15.0, 9)] * 10
            dataset = root / "samples"
            answers = (
                ["", "3000", "3520", "3550", "q"]
                if move_pitch
                else ["", "", "", "", "q"]
            )
            with patch("builtins.input", side_effect=answers),\
                    patch.object(
                    calibration, "_create_pipeline_camera", return_value=camera
                ),\
                    patch.object(
                    pitch_calibration, "validate_apply_target"
                ) as validate_target,\
                    patch.object(
                    pitch_calibration, "open_camera_pitch", return_value=servo
                ),\
                    patch.object(
                    pitch_calibration, "board_detector", return_value=detector
                ):
                pitch_calibration.collect(
                    SimpleNamespace(
                        reference=root / "reference.json",
                        pitch_profile=root / "profile.yaml",
                        config=root / "config.yaml",
                        dataset_dir=dataset,
                        move_pitch=move_pitch,
                    )
                )
            validate_target.assert_called_once()
            samples = [
                json.loads(path.read_text())
                for path in sorted(dataset.glob("sample*.json"))
            ]
            self.assertEqual(
                [sample["ticks"] for sample in samples],
                [3500, 3545] if move_pitch else [3550],
            )
            self.assertTrue(
                all((dataset / sample["image"]).is_file() for sample in samples)
            )
            self.assertEqual(camera.capture.call_count, 16 if move_pitch else 24)
            camera.stop.assert_called_once()
            if move_pitch:
                self.assertEqual(
                    [call.args[:3] for call in servo.move.call_args_list],
                    [(3500, 3520, (3416, 3706)), (3500, 3550, (3416, 3706))],
                )
                self.assertEqual(
                    servo.move.call_args.kwargs,
                    {"tolerance": CALIBRATION_TARGET_TOLERANCE_TICKS},
                )
            else:
                servo.move.assert_not_called()


class LinkseeCalibrationCommandContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.calibration_class = runpy.run_path(ROOT / "scripts/linksee-calibrate")[
            "Calibration"
        ]

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.work = Path(directory.name)
        working_directory = patch.object(Path, "cwd", return_value=self.work)
        working_directory.start()
        self.addCleanup(working_directory.stop)
        source = ROOT / "config/grasp_pipeline.yaml"
        self.cli = self.calibration_class(ROOT, source)

    def test_move_pitch_respects_active_calibration(self):
        with self.cli.session_lock():
            result = subprocess.run(
                [sys.executable, ROOT / "scripts/linksee-calibrate", "move-pitch", "1700"],
                cwd=self.work,
                capture_output=True,
                text=True,
                timeout=5,
            )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("已有标定正在进行", result.stderr)

    def test_mobile_validates_before_publish_and_preserves_site_edits(self):
        self.cli.prepare("/dev/arm")
        config = self.cli.read_yaml(self.cli.config)
        config["camera"]["pitch_calibration"] = "../pitch-extrinsics.json"
        config["mobile_base"]["dev_path"] = "/dev/base"
        self.cli.write_yaml(self.cli.mapped_config, config)
        output = self.cli.config.with_name("grasp_pipeline_mobile_pickup.yaml")
        args = SimpleNamespace(near=1710, views=[1766, 1820], automatic=False)

        def validate(core, flag, draft, check):
            self.assertEqual((core, flag, check), ("perceptive_grasp_core", "--config", "--validate-config"))
            self.assertEqual(draft.parent, output.parent)
            self.assertFalse(output.exists())
            self.assertEqual(self.cli.read_yaml(draft)["manipulator"], config["manipulator"])

        with patch.object(self.cli, "run", side_effect=ValueError("invalid views")):
            with self.assertRaisesRegex(ValueError, "invalid views"):
                self.cli.mobile(args)
        self.assertFalse(output.exists())
        with patch.object(self.cli, "run", side_effect=validate):
            self.cli.mobile(args)
            first = self.cli.read_yaml(output)
            self.assertFalse(first["mobile_base"]["enabled"])
            self.assertEqual(first["mobile_pickup"]["search_ticks"], [1710, 1766, 1820])
            args.automatic = True
            with self.assertRaisesRegex(ValueError, "保留已有配置"):
                self.cli.mobile(args)
            self.assertEqual(self.cli.read_yaml(output), first)
            output.unlink()
            self.cli.mobile(args)
            second = self.cli.read_yaml(output)
            self.assertTrue(second["mobile_base"]["enabled"])
            self.assertTrue(second["mobile_pickup"]["auto_turn"])
            self.assertEqual(second["mobile_pickup"]["approach_mode"], "automatic")

    def test_installed_status_finds_its_scripts_from_another_working_directory(self):
        prefix = self.work / "prefix"
        commands = prefix / "bin"
        commands.mkdir(parents=True)
        launcher = commands / "linksee-calibrate"
        shutil.copy2(ROOT / "scripts/linksee-calibrate", launcher)
        motor_tool = commands / "so101-calibrate"
        motor_tool.write_text("#!/bin/sh\nprintf 'arm read only\\n'\n")
        motor_tool.chmod(0o755)
        app = prefix / "share/perceptive_grasp"
        scripts = app / "scripts"
        scripts.mkdir(parents=True)
        shutil.copytree(ROOT / "config", app / "config")
        (scripts / "calibrate_camera_pitch.py").touch()
        (scripts / "camera_pitch.py").write_text(
            "def load_config(path):\n"
            "    raise AssertionError(path)\n\n"
            "if __name__ == '__main__':\n"
            "    print('pitch read only')\n"
        )
        port = self.work / "pitch-port"
        port.touch()

        result = subprocess.run(
            [sys.executable, str(launcher), "status", "--port", str(port)],
            cwd=self.work,
            check=True,
            capture_output=True,
            text=True,
            env={**os.environ, "MANIPULATION_LOCK_DIRECTORY": str(self.work / "locks")},
        )

        self.assertEqual(
            result.stdout.splitlines(), ["arm read only", "pitch read only"]
        )
        self.assertFalse((self.work / "calibration").exists())

    def test_arm_routes_the_existing_tool_and_assets_to_the_working_directory(self):
        with patch.object(self.cli, "arm_lock"),\
                patch.object(self.cli, "run") as run,\
                patch.object(self.cli, "verify_arm") as verify:
            self.cli.arm(SimpleNamespace(port="/dev/test-arm", resume=False))
        run.assert_called_once_with(
            "so101-calibrate",
            "--port",
            "/dev/test-arm",
            "--site",
            self.work / "calibration",
            "all",
        )
        verify.assert_called_once_with()
        arm = self.cli.read_yaml(self.cli.config)["manipulator"]
        self.assertEqual(self.cli.plan_for(self.cli.config), self.cli.device_plan)
        for name, path in zip(
            arm["calibration_resources"], (self.cli.arm_file, self.cli.gripper_file)
        ):
            self.assertEqual((self.cli.config.parent / name).resolve(), path)
        self.assertNotEqual(self.cli.read_yaml(self.cli.source)["manipulator"], arm)

    def test_hand_eye_retry_keeps_samples_and_map_runs_the_real_fitter(self):
        self.cli.prepare(None)
        self.cli.pitch_profile.touch()
        fixture = CameraPitchCalibrationContracts
        report = fixture.report(
            {"backend": "realsense", "serial": "test-camera", "frame": "color_optical"}
        )
        previous = self.cli.hand_eye.parent / "previous-attempt/samples/result.json"
        previous.parent.mkdir(parents=True)
        previous.write_text(json.dumps(dict(report, quality_passed=False)))
        self.cli.hand_eye.symlink_to(previous.relative_to(self.cli.hand_eye.parent))
        with self.assertRaisesRegex(ValueError, "当前手眼报告未达标"):
            self.cli.map_pitch(None)
        self.assertFalse((self.cli.root / "pitch-samples").exists())
        attempts = []

        def run_script(program, *arguments):
            if program == "calibrate_hand_eye.py":
                dataset = arguments[arguments.index("--dataset-dir") + 1]
                if "--solve-only" in arguments:
                    self.assertNotIn("--camera-pitch-target", arguments)
                    (dataset / "result.json").write_text(json.dumps(report))
                    return
                self.assertIn("--camera-pitch-center", arguments)
                dataset.mkdir()
                (dataset / "manifest.json").touch()
                attempts.append(dataset)
                if len(attempts) == 1:
                    self.assertNotIn("--camera-pitch-target", arguments)
                    raise subprocess.CalledProcessError(1, program)
                self.assertEqual(
                    arguments[arguments.index("--camera-pitch-target") + 1], "manual"
                )
                return
            dataset = arguments[arguments.index("--dataset-dir") + 1]
            if arguments[0] == "collect":
                self.assertIn("--move-pitch", arguments)
                dataset.mkdir()
                (dataset / "manifest.json").write_text(
                    json.dumps(
                        {
                            "schema": 1,
                            "hand_eye": json.loads(self.cli.hand_eye.read_text()),
                            "limits_ticks": [3416, 3706],
                        }
                    )
                )
                for index, sample in enumerate(fixture.samples()):
                    (dataset / f"sample_{index:03d}.json").write_text(
                        json.dumps(sample)
                    )
            else:
                output = arguments[arguments.index("--output") + 1]
                pitch_calibration.fit(
                    SimpleNamespace(dataset_dir=dataset, output=output)
                )

        args = SimpleNamespace(square_mm=21.5, marker_mm=15, pitch=None)
        with patch.object(self.cli, "verify_arm"),\
                patch.object(self.cli, "script", side_effect=run_script) as script:
            with self.assertRaises(subprocess.CalledProcessError):
                self.cli.capture_hand_eye(args)
            self.assertFalse(self.cli.hand_eye.exists())
            args.pitch = "manual"
            self.cli.capture_hand_eye(args)
            with self.assertRaises(FileExistsError):
                self.cli.capture_hand_eye(args)
            self.cli.map_pitch(None)
            script.reset_mock()
            self.cli.map_pitch(None)
            script.assert_not_called()
        self.assertTrue((attempts[0] / "manifest.json").is_file())
        self.assertFalse(json.loads(previous.read_text())["quality_passed"])
        self.assertFalse(self.cli.hand_eye.readlink().is_absolute())
        self.assertEqual(self.cli.hand_eye.resolve(), attempts[1] / "result.json")
        self.assertFalse(self.cli.pitch_model.readlink().is_absolute())
        model = self.cli.read_yaml(self.cli.mapped_config)["camera"][
            "pitch_calibration"
        ]
        self.assertEqual(
            (self.cli.mapped_config.parent / model).resolve(),
            self.cli.pitch_model.resolve(),
        )
        self.assertTrue(self.cli.pitch_model.resolve().is_relative_to(self.work))
        self.assertEqual(
            json.loads(self.cli.pitch_model.read_text())["reference_ticks"],
            fixture.REFERENCE_TICKS,
        )


if __name__ == "__main__":
    unittest.main()
