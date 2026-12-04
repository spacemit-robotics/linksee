#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Contracts for the bounded pitch move used by mobile pickup."""

import contextlib
import io
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import camera_pitch


class CalibratedMoveTest(unittest.TestCase):
    def test_helper_holds_the_measured_position_within_the_calibrated_travel(self):
        args = [
            "linksee-camera-pitch", "/dev/fake-pitch", "1", "1000000",
            "--calibrated-move", "1710", "--calibrated-travel", "1680", "1841",
            "--allow-motion",
        ]
        with patch.object(sys, "argv", args),\
                patch.object(camera_pitch, "PitchController") as controller,\
                patch.object(camera_pitch.signal, "signal"),\
                contextlib.redirect_stdout(io.StringIO()):
            servo = controller.return_value.__enter__.return_value
            servo.stable_position.return_value = 1767
            servo.move.return_value = 1714
            servo.identity.return_value = {"servo_id": 1}
            camera_pitch.main()
        controller.assert_called_once_with("/dev/fake-pitch", 1, 1000000)
        servo.move.assert_called_once_with(1767, 1710, (1680, 1841), 50, hold=True)

    def test_helper_rejects_unbounded_or_unapproved_movement_before_opening(self):
        base = ["linksee-camera-pitch", "/dev/fake-pitch", "1", "1000000"]
        for options in (
            ["--calibrated-move", "1710", "--allow-motion"],
            ["--calibrated-move", "1710", "--calibrated-travel", "1680", "1841"],
            ["--calibrated-move", "1710", "--calibrated-travel", "2000", "1000", "--allow-motion"],
        ):
            with self.subTest(options=options),\
                    patch.object(sys, "argv", base + options),\
                    patch.object(camera_pitch, "PitchController") as controller,\
                    contextlib.redirect_stderr(io.StringIO()),\
                    self.assertRaises(SystemExit):
                camera_pitch.main()
            controller.assert_not_called()


if __name__ == "__main__":
    unittest.main()
