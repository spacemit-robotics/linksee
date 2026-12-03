#!/usr/bin/env python3

# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Exercise runtime YAML validation without initializing hardware."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import yaml


def run(binary, config):
    return subprocess.run(
        [binary, "--config", str(config), "--validate-config"],
        check=False,
        capture_output=True,
        text=True,
    )


def write_test_pitch(root, directory):
    pitch = {
        "schema": 1,
        "camera_backend": "realsense",
        "camera_serial": "test-pitch-camera",
        "base_frame": root["manipulator"].get("base_link", "base_link"),
        "port": "/dev/test-pickup-pitch",
        "servo_id": 1,
        "baud": 1000000,
        "model_number": 777,
        "min_ticks": 1680,
        "reference_ticks": 1766,
        "max_ticks": 1841,
        "radians_per_tick": 0.00165,
        "axis_base": [0, 1, 0],
        "pivot_base_m": [0, 0, 0],
        "T_base_camera_reference": [[int(i == j) for j in range(4)] for i in range(4)],
    }
    (directory / "pitch.yaml").write_text(yaml.safe_dump(pitch), encoding="utf-8")


def verify_pickup_modes(binary, source):
    root = yaml.safe_load(source.read_text(encoding="utf-8"))
    root["mobile_base"].update(enabled=True, driver="drv_uart_esp32")
    root["camera"]["realsense"]["serial"] = "test-pitch-camera"
    root["camera"]["pitch_calibration"] = "pitch.yaml"
    for key in ("device_plan", "model"):
        root["manipulator"][key] = str((source.parent / root["manipulator"][key]).resolve())
    pickup = {"enabled": True, "search_ticks": [1820, 1766, 1710], "near_ticks": 1710}
    with tempfile.TemporaryDirectory() as directory:
        directory = Path(directory)
        write_test_pitch(root, directory)
        profile = directory / "pickup.yaml"

        def set_mode(mode, **settings):
            root["mobile_pickup"] = dict(pickup, approach_mode=mode, **settings)
            profile.write_text(yaml.safe_dump(root), encoding="utf-8")
            return run(binary, profile)

        result = set_mode("scan")
        if result.returncode == 0 or "requires scan configuration" not in result.stderr:
            raise RuntimeError(result.stdout + result.stderr)
        base_port = root["mobile_base"]["dev_path"]
        plan = directory / "device.yaml"
        arm_port = directory / "arm"
        arm_port.touch()
        alias = directory / "base"
        alias.symlink_to(arm_port)
        device_plan = root["manipulator"]["device_plan"]
        device = yaml.safe_load(Path(device_plan).read_text())
        for role in ("arm", "effector"):
            device["device"][role]["options"]["port"] = str(arm_port)
        plan.write_text(yaml.safe_dump(device))
        root["manipulator"]["device_plan"] = str(plan)
        root["mobile_base"]["dev_path"] = str(alias)
        result = set_mode("automatic")
        if result.returncode == 0 or "separate serial ports" not in result.stderr:
            raise RuntimeError(result.stdout + result.stderr)
        root["mobile_base"]["dev_path"] = base_port
        root["manipulator"]["device_plan"] = device_plan
        result = set_mode("unknown")
        if result.returncode == 0 or "must be scan, supervised or automatic" not in result.stderr:
            raise RuntimeError(result.stdout + result.stderr)
        for mode in ("supervised", "automatic"):
            result = set_mode(mode, initial_braking_travel_m=0.075,
                              stationary_recheck_margin_m=0.02)
            if result.returncode != 0 or "[Config] valid" not in result.stdout:
                raise RuntimeError(result.stdout + result.stderr)
        result = set_mode("automatic", travel_limit_from_target=True, auto_turn=True)
        if result.returncode != 0 or "[Config] valid" not in result.stdout:
            raise RuntimeError(result.stdout + result.stderr)
        result = set_mode("automatic", auto_turn=True, turn_speed=1.65)
        if result.returncode != 0 or "[Config] valid" not in result.stdout:
            raise RuntimeError(result.stdout + result.stderr)
        for speed in (0, -1, float("inf"), float("nan")):
            result = set_mode("automatic", auto_turn=True, turn_speed=speed)
            if result.returncode == 0 or "mobile_pickup.turn_speed" not in result.stderr:
                raise RuntimeError(result.stdout + result.stderr)
        for mode in ("supervised", "scan"):
            result = set_mode(mode, auto_turn=True)
            if result.returncode == 0 or "auto_turn requires automatic" not in result.stderr:
                raise RuntimeError(result.stdout + result.stderr)
            result = set_mode(mode, travel_limit_from_target=True)
            if result.returncode == 0 or "travel_limit_from_target requires automatic" not in result.stderr:
                raise RuntimeError(result.stdout + result.stderr)
        for invalid_braking in (-0.075, float("inf"), float("nan")):
            result = set_mode("supervised", initial_braking_travel_m=invalid_braking)
            if result.returncode == 0 or "must be finite and non-negative" not in result.stderr:
                raise RuntimeError(result.stdout + result.stderr)
        result = set_mode("supervised", initial_braking_travel_m=0.075,
                          stationary_recheck_margin_m=0.02)
        if result.returncode != 0 or "[Config] valid" not in result.stdout:
            raise RuntimeError(result.stdout + result.stderr)
        result = subprocess.run(
            [binary, "--config", str(profile), "--target", "banana"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=10,
        )
        if (result.returncode == 0 or "requires a terminal" not in result.stderr
                or "[Init]" in result.stdout):
            raise RuntimeError("supervised pickup started hardware without a terminal")
        result = set_mode("supervised", stationary_recheck_margin_m=0.25)
        if result.returncode == 0 or "stationary_recheck_margin_m must be between" not in result.stderr:
            raise RuntimeError(result.stdout + result.stderr)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", required=True)
    parser.add_argument("--config", action="append", required=True)
    args = parser.parse_args()

    help_result = subprocess.run(
        [args.binary, "--help"], check=True, capture_output=True, text=True
    )
    if (
        "--no-enable       Skip startup enable" not in help_result.stdout
        or "For no motion use --plan-only." not in help_result.stdout
    ):
        raise RuntimeError("--help must distinguish skipping enable from preventing motion")

    for config in args.config:
        result = run(args.binary, config)
        if result.returncode != 0 or "[Config] valid" not in result.stdout:
            raise RuntimeError(
                f"valid config rejected: {config}\n{result.stdout}{result.stderr}"
            )

    for config in args.config:
        simulation = yaml.safe_load(Path(config).read_text(encoding="utf-8"))
        if simulation.get("manipulator", {}).get("driver") != "mujoco_ur5e":
            continue
        with tempfile.TemporaryDirectory() as directory:
            invalid = Path(directory) / "wrist_place.yaml"
            profile = {**simulation, "place": {**simulation["place"], "verify_wrist_by_pose": True}}
            invalid.write_text(yaml.safe_dump(profile), encoding="utf-8")
            result = run(args.binary, invalid)
        if result.returncode == 0 or "verify_wrist_by_pose requires the SO101" not in result.stderr:
            raise RuntimeError(f"unexpected simulation wrist-place validation: {result.stderr}")
        simulation["manipulator"]["mujoco"].pop("device_plan", None)
        with tempfile.TemporaryDirectory() as directory:
            invalid = Path(directory) / "missing_plan.yaml"
            invalid.write_text(yaml.safe_dump(simulation), encoding="utf-8")
            result = run(args.binary, invalid)
        if result.returncode == 0 or "device_plan is required" not in result.stderr:
            raise RuntimeError("local simulation accepted a missing device plan")

    source = Path(args.config[0])
    verify_pickup_modes(args.binary, source)
    with tempfile.TemporaryDirectory() as directory:
        profile = Path(directory) / "timing.yaml"
        settings = yaml.safe_load(source.read_text(encoding="utf-8"))
        for key in ("device_plan", "model"):
            settings["manipulator"][key] = str((source.parent / settings["manipulator"][key]).resolve())
        settings["place"]["verify_wrist_by_pose"] = True
        profile.write_text(yaml.safe_dump(settings), encoding="utf-8")
        result = run(args.binary, profile)
        if result.returncode != 0:
            raise RuntimeError(f"valid SO101 wrist-place configuration rejected: {result.stderr}")
        settings["place"].pop("verify_wrist_by_pose")
        top = settings["grasp"]["top"]
        for offset in (None, -0.003, 0.0, 0.001, 0.006, -0.006, float("nan")):
            if offset is None:
                top.pop("fixed_jaw_edge_offset_m", None)
            else:
                top["fixed_jaw_edge_offset_m"] = offset
            profile.write_text(yaml.safe_dump(settings), encoding="utf-8")
            result = run(args.binary, profile)
            valid = offset is None or -0.005 <= offset <= 0.005
            if (result.returncode == 0) != valid or (
                not valid and "fixed_jaw_edge_offset_m" not in result.stderr
            ):
                raise RuntimeError(f"unexpected fixed jaw offset validation for {offset}: {result.stderr}")
        top.pop("fixed_jaw_edge_offset_m", None)
        for limit in (-0.001, 0.006, float("nan")):
            top["fixed_jaw_contour_limit_m"] = limit
            profile.write_text(yaml.safe_dump(settings), encoding="utf-8")
            result = run(args.binary, profile)
            if result.returncode == 0 or "fixed_jaw_contour_limit_m" not in result.stderr:
                raise RuntimeError(f"invalid contour limit accepted: {limit}")
        top.pop("fixed_jaw_contour_limit_m", None)
        for values, rejection in (
            ({"arm_initial_wait_ms": 0, "arm_settle_samples": 3}, None),
            ({"arm_initial_wait_ms": -1}, "timing.arm_initial_wait_ms"),
            ({"arm_settle_samples": 0}, "timing.arm_settle_samples"),
            ({"arm_settle_samples": 2}, "timing.arm_settle_samples"),
        ):
            settings["timing"] = values
            profile.write_text(yaml.safe_dump(settings), encoding="utf-8")
            result = run(args.binary, profile)
            if rejection is None and result.returncode != 0:
                raise RuntimeError(f"valid arm timing rejected: {result.stderr}")
            if rejection and (result.returncode == 0 or rejection not in result.stderr):
                raise RuntimeError(f"invalid arm timing accepted: {values}")
    root = yaml.safe_load(source.read_text(encoding="utf-8"))
    root["manipulator"]["joint_limits"] = [[-1.0, 1.0]]
    with tempfile.TemporaryDirectory() as directory:
        invalid = Path(directory) / "invalid_joint_limits.yaml"
        invalid.write_text(yaml.safe_dump(root), encoding="utf-8")
        result = run(args.binary, invalid)
    if result.returncode == 0 or "must contain joint, min and max" not in result.stderr:
        raise RuntimeError(
            "invalid joint limit schema was accepted\n" +
            result.stdout + result.stderr
        )

    root = yaml.safe_load(source.read_text(encoding="utf-8"))
    root.setdefault("grasp", {}).setdefault("top", {})[
        "sparse_projected_center_blend"
    ] = 1.1
    with tempfile.TemporaryDirectory() as directory:
        invalid = Path(directory) / "invalid_sparse_center_blend.yaml"
        invalid.write_text(yaml.safe_dump(root), encoding="utf-8")
        result = run(args.binary, invalid)
    if (
        result.returncode == 0
        or "sparse_projected_center_blend must be in [0, 1]"
        not in result.stderr
    ):
        raise RuntimeError(
            "invalid sparse projected-center blend was accepted\n"
            + result.stdout
            + result.stderr
        )


if __name__ == "__main__":
    main()
