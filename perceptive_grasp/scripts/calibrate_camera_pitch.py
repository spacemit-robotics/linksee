#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Fit Linksee's pitch axis from a fresh hand-eye result and a fixed board."""

import argparse
import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import calibrate_hand_eye as hand_eye
from camera_pitch import (
    CALIBRATION_TARGET_TOLERANCE_TICKS,
    PitchTimeoutStopped,
    load_config,
)
from hand_eye_collection import (
    BoardDetector,
    camera_identity,
    open_camera_pitch,
    resolve_file,
    validate_apply_target,
)
from spacemit_manipulation.charuco_sampler import write_image_new
from spacemit_manipulation.hand_eye import matrix, validate_report
from spacemit_manipulation.workbench import save_new

MIN_MARKER_SIZE_PX = 15
MIN_CHARUCO_CORNERS = 9


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def reference(result):
    validate_report(result)
    camera = result["camera"]
    device = result["session_identity"]["device"]
    if not device.get("installation_id_explicit") or not camera.get("pitch"):
        raise ValueError(
            "use a fresh hand-eye report captured with --camera-pitch or "
            "--camera-pitch-center, and --installation-id"
        )
    if (
        camera != result["session_identity"]["camera"]
        or result["board"] != result["session_identity"]["board"]
    ):
        raise ValueError("hand-eye reference is inconsistent with the capture session")
    if (
        camera["backend"] not in ("realsense", "spacemit_las2")
        or camera["frame"] != "color_optical"
    ):
        raise ValueError("unsupported hand-eye camera or optical frame")
    return camera, device


def board_detector(board):
    return BoardDetector(
        SimpleNamespace(
            board_type=board["type"],
            aruco_dict=board["dictionary"],
            charuco_squares_x=board.get("squares_x"),
            charuco_squares_y=board.get("squares_y"),
            charuco_square_length=board.get("square_length_m"),
            charuco_marker_length=board.get("marker_length_m"),
            marker_length=board.get("marker_length_m"),
            marker_id=board.get("marker_id"),
            min_distance=0.10,
            max_distance=1.0,
            min_charuco_corners=MIN_CHARUCO_CORNERS,
            max_reproj_error=2.0,
            min_marker_size_px=MIN_MARKER_SIZE_PX,
            min_relative_rotation_deg=0,
            min_poses=0,
            no_quality_gate=False,
        )
    )


def collect(args):
    from contextlib import ExitStack

    allow_pitch_move = getattr(args, "move_pitch", False)
    result = read_json(args.reference)
    serial_camera, device = reference(result)
    profile, limits, speed, _ = load_config(args.pitch_profile)
    if profile["baud"] not in (38400, 57600, 115200, 500000, 1000000):
        raise ValueError("unsupported camera pitch feedback baud rate")
    pitch = serial_camera["pitch"]
    keys = ("port", "servo_id", "baud")
    if any(profile[key] != pitch[key] for key in keys):
        raise ValueError(
            "pitch profile and hand-eye reference identify different connections"
        )
    if not limits[0] <= pitch["reference_ticks"] <= limits[1]:
        raise ValueError("hand-eye reference is outside the taught pitch travel")
    camera_config = copy.deepcopy(hand_eye._read_pipeline_camera_config(args.config))
    backend = hand_eye._resolve_camera_type(camera_config)
    if backend != serial_camera["backend"]:
        raise ValueError(
            "pipeline camera and hand-eye reference use different backends"
        )
    validate_apply_target(
        SimpleNamespace(
            apply_config=args.config, installation_id=device["installation_id"]
        ),
        result,
        backend,
    )
    if backend == "spacemit_las2":
        settings = camera_config[backend]
        settings["calib_path"] = str(
            resolve_file(settings["calib_path"], args.config.resolve().parent)
        )
    connection = [profile[key] for key in keys]
    # Reuse the existing arm/chassis path exclusion without opening either device.
    pipeline = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    plan = args.config.resolve().parent / hand_eye.expand_config_path(
        pipeline["manipulator"]["device_plan"]
    )
    detector = board_detector(result["board"])
    with ExitStack() as cleanup:
        camera = hand_eye._create_pipeline_camera(camera_config, backend)
        cleanup.callback(camera.stop)
        observed_identity = camera_identity(camera, camera_config, backend)
        if observed_identity != {
            key: value for key, value in serial_camera.items() if key != "pitch"
        }:
            raise ValueError(
                "camera identity or intrinsics differ from the hand-eye capture"
            )
        args.dataset_dir.mkdir()
        save_new(
            args.dataset_dir / "manifest.json",
            {
                "schema": 1,
                "hand_eye": result,
                "limits_ticks": list(limits),
            },
        )
        recorded = []
        instruction = (
            f"输入目标 ticks（{limits[0]}–{limits[1]}）移动并采集，按 Enter 采集当前位置"
            if allow_pitch_move
            else "云台停稳后按 Enter"
        )
        while True:
            answer = input(f"已采集 {len(recorded)} 组。{instruction}，输入 q 结束：")
            answer = answer.strip().lower()
            if answer == "q":
                return
            if answer and not allow_pitch_move:
                continue
            try:
                target = int(answer) if answer else None
                if target is not None and not limits[0] <= target <= limits[1]:
                    raise ValueError("目标 ticks 超出示教行程")
                with ExitStack() as capture:
                    settings = SimpleNamespace(
                        config=args.config, camera_pitch=connection
                    )
                    servo = open_camera_pitch(
                        capture,
                        settings,
                        plan,
                        profile=profile if target is not None else None,
                    )
                    if servo.model_number != pitch["model_number"]:
                        raise ValueError(
                            "pitch servo model differs from the hand-eye reference"
                        )
                    if target is not None:
                        arrived = servo.move(
                            servo.stable_position(),
                            target,
                            limits,
                            speed,
                            tolerance=CALIBRATION_TARGET_TOLERANCE_TICKS,
                        )
                        before = servo.stationary_ticks(arrived)
                    else:
                        before = servo.stationary_ticks()
                    if not limits[0] <= before <= limits[1]:
                        raise ValueError("pitch feedback is outside the taught travel")
                    for _ in range(3):
                        camera.capture()
                    # Average several board poses after the camera queue has advanced.
                    transforms = []
                    for _ in range(5):
                        frame = camera.capture()
                        pose, info, annotated = detector.detect(
                            frame, camera.camera_matrix, camera.dist_coeffs
                        )
                        if info["marker_size_px"] < MIN_MARKER_SIZE_PX or (
                            result["board"]["type"] == "charuco"
                            and info["num_charuco_corners"] < MIN_CHARUCO_CORNERS
                        ):
                            raise ValueError(
                                f"标定板太小或可见角点不足（marker {info['marker_size_px']:.1f} px，"
                                f"角点 {info['num_charuco_corners']}）。"
                            )
                        transforms.append(pose)
                    after = servo.stationary_ticks(before)
                    if abs(after - before) > 1 or not limits[0] <= after <= limits[1]:
                        raise ValueError(
                            "pitch changed during capture or left the taught travel"
                        )
                q = int(round((before + after) / 2))
                if any(abs(q - previous) < 8 for previous in recorded):
                    raise ValueError(
                        "choose an angle at least 8 ticks from earlier captures"
                    )
                transform = hand_eye._average_transforms(transforms)
                name = f"sample_{len(recorded):03d}"
                image = args.dataset_dir / f"{name}.png"
                write_image_new(image, annotated)
                try:
                    save_new(
                        args.dataset_dir / f"{name}.json",
                        {
                            "ticks": q,
                            "T_camera_board": transform.tolist(),
                            "image": image.name,
                        },
                    )
                except OSError:
                    image.unlink()
                    raise
                recorded.append(q)
                print(f"已记录 {q} ticks。")
            except PitchTimeoutStopped as error:
                print(f"未采集：{error}。可输入另一个目标，或按 Enter 采集当前位置。")
            except (OSError, ValueError) as error:
                print(f"未采集：{error}")


def rotate_about_axis(axis, pivot, angle):
    rotation = Rotation.from_rotvec(np.asarray(axis) * angle).as_matrix()
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = pivot - rotation @ pivot
    return transform


def fit_axis(samples):
    q = np.asarray([sample["ticks"] for sample in samples], dtype=float)
    if len(q) < 5 or not np.isfinite(q).all() or np.any(q != np.floor(q)):
        raise ValueError("at least five distinct integer pitch positions are required")
    if np.min(np.diff(np.sort(q))) < 8 or np.ptp(q) < 64:
        raise ValueError(
            "samples must be at least 8 ticks apart and span at least 64 ticks"
        )
    poses = [matrix(sample["T_camera_board"]) for sample in samples]
    relative = [poses[0] @ np.linalg.inv(pose) for pose in poses]
    delta = q - q[0]
    interior = [i for i in range(1, len(q)) if q.min() < q[i] < q.max()]
    holdout = min(interior, key=lambda i: abs(q[i] - (q.min() + q.max()) / 2))
    train = [i for i in range(1, len(q)) if i != holdout]
    rotvecs = Rotation.from_matrix([relative[i][:3, :3] for i in train]).as_rotvec()
    slope = delta[train] @ rotvecs / (delta[train] @ delta[train])
    radians_per_tick = float(np.linalg.norm(slope))
    rotation_span = radians_per_tick * np.ptp(q)
    if not np.deg2rad(5) <= rotation_span < np.pi or radians_per_tick > 0.01:
        raise ValueError(
            "observed pitch rotation must span at least 5 and less than 180 degrees"
        )
    axis = slope / radians_per_tick
    # For a pure rotation about p, t = p - R p. Fix the arbitrary origin along the axis.
    rotations = Rotation.from_rotvec(delta[train, None] * slope).as_matrix()
    design = np.vstack([*(np.eye(3) - rotations), axis])
    offsets = np.concatenate([*[relative[i][:3, 3] for i in train], [0.0]])
    pivot = np.linalg.lstsq(design, offsets, rcond=None)[0]
    residuals = []
    for i, actual in enumerate(relative):
        predicted = rotate_about_axis(axis, pivot, radians_per_tick * delta[i])
        position = float(np.linalg.norm(predicted[:3, 3] - actual[:3, 3]))
        angle = float(
            np.degrees(
                Rotation.from_matrix(predicted[:3, :3].T @ actual[:3, :3]).magnitude()
            )
        )
        residuals.append(
            dict(
                ticks=int(q[i]),
                position_m=position,
                angle_deg=angle,
                held_out=i == holdout,
            )
        )
    if any(row["position_m"] > 0.005 or row["angle_deg"] > 1 for row in residuals):
        raise ValueError(f"pitch model exceeds 5 mm or 1 degree: {residuals}")
    return axis, pivot, radians_per_tick, residuals


def fit(args):
    manifest = read_json(args.dataset_dir / "manifest.json")
    if manifest["schema"] != 1:
        raise ValueError("unsupported pitch dataset")
    result = manifest["hand_eye"]
    camera, device = reference(result)
    pitch = camera["pitch"]
    samples = [
        read_json(path) for path in sorted(args.dataset_dir.glob("sample_*.json"))
    ]
    axis, pivot, radians_per_tick, residuals = fit_axis(samples)
    lower = min(sample["ticks"] for sample in samples)
    upper = max(sample["ticks"] for sample in samples)
    ref = pitch["reference_ticks"]
    if (
        not manifest["limits_ticks"][0]
        <= lower
        <= ref
        <= upper
        <= manifest["limits_ticks"][1]
    ):
        raise ValueError(
            "captures must bracket the hand-eye reference inside the taught travel"
        )
    baseline = matrix(result["T_base_camera"])
    # The hinge line is invariant when expressed in the camera at any pitch.
    # Convert it from the anchor image frame using the absolute hand-eye reference.
    axis_base = baseline[:3, :3] @ axis
    pivot_base = baseline[:3, :3] @ pivot + baseline[:3, 3]
    save_new(
        args.output,
        {
            "schema": 1,
            "camera_backend": camera["backend"],
            "camera_serial": camera["serial"],
            "installation_id": device["installation_id"],
            "base_frame": device["base_frame"],
            "port": pitch["port"],
            "servo_id": pitch["servo_id"],
            "baud": pitch["baud"],
            "model_number": pitch["model_number"],
            "reference_ticks": ref,
            "min_ticks": lower,
            "max_ticks": upper,
            "T_base_camera_reference": baseline.tolist(),
            "axis_base": axis_base.tolist(),
            "pivot_base_m": pivot_base.tolist(),
            "radians_per_tick": radians_per_tick,
            "residuals": residuals,
        },
    )
    print(f"云台转轴标定已保存到 {args.output}。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("collect")
    capture.add_argument("--reference", type=Path, required=True)
    capture.add_argument("--config", type=Path, required=True)
    capture.add_argument("--pitch-profile", type=Path, required=True)
    capture.add_argument("--dataset-dir", type=Path, required=True)
    capture.add_argument(
        "--move-pitch", action="store_true", help="Allow explicitly entered pitch moves"
    )
    solve = commands.add_parser("fit")
    solve.add_argument("--dataset-dir", type=Path, required=True)
    solve.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        (collect if args.command == "collect" else fit)(args)
    except (OSError, ValueError, RuntimeError, KeyError, EOFError) as error:
        parser.exit(1, f"Camera pitch calibration: {error}\n")


if __name__ == "__main__":
    main()
