#!/usr/bin/env python3

# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
#
# SPDX-License-Identifier: Apache-2.0

"""Regression checks for mobile-base-assisted grasp alignment."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_H = ROOT / "include" / "grasp_pipeline.h"
PIPELINE_CPP = ROOT / "src" / "grasp_pipeline.cpp"
PICKUP_CPP = ROOT / "src" / "grasp_pipeline_pickup.cpp"
EXECUTOR_RUNTIME_CPP = ROOT / "src" / "grasp_executor_runtime.cpp"
MAIN_CPP = ROOT / "src" / "main.cpp"
MOBILE_BASE_CPP = ROOT / "src" / "mobile_base_controller.cpp"
CMAKE = ROOT / "CMakeLists.txt"
CONFIG = ROOT / "config" / "grasp_pipeline.yaml"


def _function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[brace + 1:index]
    raise AssertionError(f"unterminated function: {signature}")


class MobileBaseAlignmentSourceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.header = PIPELINE_H.read_text(encoding="utf-8")
        cls.pipeline = PIPELINE_CPP.read_text(encoding="utf-8")
        cls.main = MAIN_CPP.read_text(encoding="utf-8")
        cls.mobile_base = MOBILE_BASE_CPP.read_text(encoding="utf-8")
        cls.cmake = CMAKE.read_text(encoding="utf-8")
        cls.config = CONFIG.read_text(encoding="utf-8")

    def test_pipeline_has_base_alignment_state_and_handler(self):
        self.assertIn("BASE_ALIGNING", self.header)
        self.assertIn("void HandleBaseAligning()", self.header)
        self.assertIn("std::unique_ptr<MobileBaseController>", self.header)

    def test_pickup_drive_checks_arm_state_without_a_home_pose_requirement(self):
        device = ROOT / "src" / "executor_device.cpp"
        guard = _function_body(device.read_text(encoding="utf-8"), "std::string ExecutorDevice::PickupDriveBlocker")
        self.assertNotIn("home_joints", guard)
        pickup = _function_body(PICKUP_CPP.read_text(encoding="utf-8"),
                                "void GraspPipeline::HandlePickupPositioning")
        self.assertIn("mobile_base_->Execute", pickup)
        self.assertLess(pickup.index("executor_->PickupDriveBlocker()"),
                        pickup.index("mobile_base_->Execute"))

    def test_planning_schedules_base_alignment_before_arm_motion(self):
        body = _function_body(self.pipeline, "void GraspPipeline::HandlePlanning")
        align_index = body.find("PlanMobileBaseAlignment")
        approach_index = body.find('SetState(PipelineState::APPROACHING')
        self.assertGreaterEqual(align_index, 0)
        self.assertGreaterEqual(approach_index, 0)
        self.assertLess(align_index, approach_index)
        self.assertIn("PipelineState::BASE_ALIGNING", body)

    def test_pickup_reassesses_range_before_another_step_or_arm_motion(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        position = _function_body(pickup, "bool GraspPipeline::PositionForPickup")
        self.assertNotIn("PickupTargetConsistent", position)
        self.assertLess(position.index("pickup_recheck_pending_ = true"),
                        position.index("StartPickupApproach(point)"))
        self.assertLess(position.index("switching to the near pitch"),
                        position.index("StartPickupApproach(point)"))
        motion = _function_body(pickup, "void GraspPipeline::HandlePickupPositioning")
        self.assertLess(motion.index("if (*result != GraspResult::SUCCESS)"),
                        motion.index('FlushCameraAfterMotion(moved_pitch'))
        self.assertLess(motion.index('FlushCameraAfterMotion(moved_pitch'),
                        motion.index('SetState(PipelineState::DETECTING'))
        approach = _function_body(pickup, "void GraspPipeline::StartPickupApproach")
        self.assertIn("base.max_total_travel_m - base_align_travel_m_", approach)
        self.assertIn("pickup_braking_travel_m_", approach)
        self.assertLess(approach.index("pickup_drive_limit_m_ = proposed_limit"),
                        approach.index("pickup_drive_confirmed_ = false"))
        for method in ("void GraspPipeline::HandlePlanning", "void GraspPipeline::HandleTopPlanning"):
            planning = _function_body(self.pipeline, method)
            self.assertLess(planning.index("executor_->ValidateGraspPoses"),
                            planning.index("ObserveAfterPickupRecheck"))
            self.assertLess(planning.index("executor_->ValidateGraspPoses"), planning.index(
                "RetryPickupPlanning(true)", planning.index("executor_->ValidateGraspPoses")))

    def test_boundary_grasp_recheck_uses_post_stop_view_before_another_drive(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        position = _function_body(pickup, "bool GraspPipeline::PositionForPickup")
        gate = position[position.index("const bool stationary_recheck"):position.index(
            "StartPickupApproach(point)")]
        self.assertIn("ShouldRecheckPickupAtRest(", gate)
        self.assertIn("point[0], far_edge, last_pitch_ticks_, pickup_near_recheck_done_", gate)
        self.assertIn("pickup_failed_to_see_near_", gate)
        self.assertIn("if (point[0] > far_edge && !stationary_recheck)", gate)
        self.assertIn("pickup_recheck_pending_ = stationary_recheck || chassis_has_approached", position)
        self.assertIn("const bool plan_first_after_stop = chassis_has_approached &&\n"
                      "        !config_.mobile_pickup.travel_limit_from_target", position)
        legacy_stop = position.index("if (plan_first_after_stop && !lateral_turn_needed) {")
        self.assertLess(legacy_stop, position.index("const bool outside_pickup"))
        self.assertIn("if (chassis_has_approached && at_near_pitch) pickup_near_recheck_done_ = true",
                      position[legacy_stop:position.index("const bool outside_pickup")])
        self.assertIn("if ((!plan_first_after_stop || lateral_turn_needed) &&", position)

    def test_direct_top_grasp_requires_a_validated_path_and_keeps_observation_fallback(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        direct = _function_body(pickup, "bool GraspPipeline::CanStartDirectTopGrasp")
        for guard in ("direct_top_grasp", "step_mode", "plan_only", "fixed_jaw_sections",
                      "GraspStrategy::TOP", "pickup_grasp_pitch_ticks_",
                      "target_stationary_confirmed_", "object_may_be_held_",
                      "PrepareDirectTopGrasp"):
            self.assertIn(guard, direct)
        for case in ("HandlePlanning", "HandleTopPlanning"):
            planning = _function_body(self.pipeline, f"void GraspPipeline::{case}")
            validated = planning.index("if (ObserveAfterPickupRecheck") if case == "HandleTopPlanning" else (
                planning.index("SelectSectionTopGrasp")
            )
            self.assertLess(validated, planning.index("CanStartDirectTopGrasp"))
        fallback = _function_body(pickup, "bool GraspPipeline::ObserveAfterPickupRecheck")
        self.assertLess(fallback.index("CanStartDirectTopGrasp"), fallback.index("PipelineState::OBSERVING"))
        alignment = _function_body(self.pipeline, "bool GraspPipeline::ConfirmTopAlignmentPoint")
        self.assertLess(alignment.index("config_.mobile_pickup.enabled"), alignment.index("PipelineState::DETECTING"))

    def test_pickup_checks_near_view_before_using_an_out_of_range_detection(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        position = _function_body(pickup, "bool GraspPipeline::PositionForPickup")
        near_recheck = position.index(
            "if (outside_pickup && !pickup_near_recheck_done_ && !pickup_failed_to_see_near_)")
        next_drive = position.index("StartPickupApproach(point)")
        self.assertLess(position.index("if (measure_only) return false;", position.index("PICKUP_TARGET")),
                        near_recheck)
        self.assertLess(near_recheck, position.index("if (outside_approach)"))
        self.assertLess(near_recheck, next_drive)
        self.assertIn("pickup_near_recheck_done_ = true", position[near_recheck:next_drive])
        self.assertIn("pickup_pitch_target_ = near_ticks", position[near_recheck:next_drive])
        self.assertIn('FlushCameraAfterMotion("near-pitch pickup recheck")',
                      position[near_recheck:next_drive])
        self.assertIn("prefer_interior_depth = pickup_near_recheck_done_ && at_near_pitch", position)
        motion = _function_body(pickup, "void GraspPipeline::HandlePickupPositioning")
        self.assertLess(motion.index("base_align_travel_m_ += report.translation_m"),
                        motion.index("pickup_near_recheck_done_ = false"))
        self.assertLess(motion.index("base_align_travel_m_ += report.translation_m"),
                        motion.index("pickup_failed_to_see_near_ = false"))

    def test_post_drive_distance_uses_supported_foreground_depth(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        position = _function_body(pickup, "bool GraspPipeline::PositionForPickup")
        foreground_branch = position[position.index("if (chassis_has_approached)"):
                                     position.index("if (plan_first_after_stop && !have_position)")]
        self.assertIn("base_align_attempts_ > 0 && !measure_only", position)
        support_patch, initial_pickup = foreground_branch.split("} else {", maxsplit=1)
        self.assertIn("table.bounds_valid", support_patch)
        self.assertIn("height >= config_.geometry.object_min_height_m", support_patch)
        self.assertIn("SampleSupportedMaskDepth", support_patch)
        self.assertNotIn("SampleMaskedDepthNearPixel", support_patch)
        self.assertIn("SampleMaskedDepthNearPixel", initial_pickup)
        no_depth = position[position.index("if (plan_first_after_stop && !have_position)"):
                            position.index("if (!have_position)")]
        self.assertIn("pickup_forward_candidate_.reset()", no_depth)
        self.assertIn("pickup_recheck_pending_ = true", no_depth)
        retry = _function_body(pickup, "bool GraspPipeline::RetryPickupPlanning")
        self.assertIn("may_approach && pickup_forward_candidate_", retry)
        self.assertIn("SearchNextPickupView(PickupViewIssue::Depth)", retry)

    def test_pickup_search_uses_quick_frame_limit_and_nearest_view(self):
        detect = _function_body(self.pipeline, "void GraspPipeline::HandleDetecting")
        self.assertIn("std::min(config_.target_missing_frames, kPickupMissingFrames)", detect)
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        search = _function_body(pickup, "bool GraspPipeline::SearchNextPickupView")
        self.assertIn("preferred, last_pitch_ticks_", search)

    def test_clipped_section_reopens_view_search_before_same_frame_retries(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        for method in ("HandlePlanning", "HandleTopPlanning"):
            body = _function_body(self.pipeline, f"void GraspPipeline::{method}")
            self.assertLess(body.index("SelectSectionTopGrasp"), body.index("ReframeClippedSection"))
            self.assertLess(body.index("ReframeClippedSection"), body.index("RetryTransientTopPlanning"))
        body = _function_body(pickup, "bool GraspPipeline::ReframeClippedSection")
        search = body.index("SearchNextPickupView(PickupViewIssue::Clipped)")
        for guard in ("SectionPlanResult::Clipped", "config_.plan_only", "observation_strategy_selected_",
                      "object_may_be_held_", "pickup_grasp_pitch_ticks_.reset()"):
            self.assertIn(guard, body[:search])
        self.assertNotIn("StartPickupApproach", body)

    def test_only_supervised_drive_requires_terminal_confirmation(self):
        pickup = PICKUP_CPP.read_text(encoding="utf-8")
        drive = _function_body(pickup, "void GraspPipeline::HandlePickupPositioning")
        self.assertIn("PickupApproachMode::Supervised;", drive[:drive.index("if (supervised)")])
        self.assertIn("if (supervised) {\n            if (!ConfirmSupervisedPickupDrive()) return;", drive)
        self.assertLess(drive.index("executor_->PickupDriveBlocker()"),
                        drive.index("mobile_base_->Execute"))
        self.assertIn("!pickup_motion_cancelled_.load()", drive)
        self.assertIn("pickup_scan_guard_->Clear(", drive)

    def test_automatic_turn_is_bounded_by_positioning_and_requires_fresh_observation(self):
        source = PICKUP_CPP.read_text(encoding="utf-8")
        position = _function_body(source, "bool GraspPipeline::PositionForPickup")
        turn = position.index("PlanPickupTurn(")
        for guard in ("if (measure_only) return false;", "near-pitch pickup recheck",
                      "lateral_turn_needed && point[0] >= near_edge && point[2] >= bottom && point[2] <= top"):
            self.assertLess(position.index(guard), turn)
        self.assertIn("config_.mobile_pickup.auto_turn && base.enabled", position)
        motion = _function_body(source, "void GraspPipeline::HandlePickupPositioning")
        confirm = motion.index("ConfirmPickupTurn(")
        self.assertLess(motion.index("mobile_base_->Execute("), confirm)
        self.assertLess(confirm, motion.index("pickup_depth_candidate_.reset()"))
        self.assertLess(confirm, motion.index("FlushCameraAfterMotion("))
        self.assertLess(motion.index("FlushCameraAfterMotion("), motion.index("PipelineState::DETECTING"))
        self.assertIn('action_name == "pickup_turn"', self.pipeline)

    def test_max_base_alignment_attempts_fall_back_to_arm_validation(self):
        body = _function_body(self.pipeline, "void GraspPipeline::HandlePlanning")
        max_attempts_index = body.find(
            "reached the alignment attempt")
        plan_index = body.find("executor_->ValidateGraspPoses")
        self.assertGreaterEqual(max_attempts_index, 0)
        self.assertGreaterEqual(plan_index, 0)
        self.assertLess(max_attempts_index, plan_index)
        self.assertIn(
            "continuing with workspace, IK and path validation", body)

    def test_alignment_has_progress_and_travel_safety_guards(self):
        body = _function_body(self.pipeline, "void GraspPipeline::HandlePlanning")
        visual = _function_body(
            self.pipeline,
            "bool GraspPipeline::ValidateMobileBaseVisualProgress",
        )
        self.assertIn("ValidateMobileBaseVisualProgress", body)
        self.assertIn("MeasureMobileBaseAlignmentProgress", visual)
        self.assertIn("RequiredMobileBaseAlignmentProgress", visual)
        self.assertIn("required_progress", visual)
        self.assertIn("visual motion confirmed", visual)
        self.assertIn("max_visual_regression_m", visual)
        self.assertIn("visual progress regressed", visual)
        self.assertIn(
            "visual feedback did not confirm", visual
        )
        self.assertIn("SetState(PipelineState::ERROR", visual)
        self.assertIn("base_alignment_soft_stopped", body)
        self.assertIn("max_total_travel_m", body)
        self.assertIn("base_align_travel_m_", body)
        self.assertIn("visual progress", visual)
        self.assertIn("last_base_motion_odometry_confirmed_", visual)
        self.assertIn("odometry already confirmed", visual)
        self.assertIn("progress >= -maximum_regression", visual)
        self.assertIn(
            "arm safety validation remains required", body)
        self.assertIn("ValidateBaseAlignmentCommandTransition", body)

    def test_top_planning_uses_same_visual_progress_gate(self):
        body = _function_body(
            self.pipeline, "void GraspPipeline::HandleTopPlanning"
        )
        self.assertIn(
            "if (!ValidateMobileBaseVisualProgress(alignment_point)) "
            "return;",
            body,
        )

    def test_unconfirmed_odometry_falls_back_to_visual_confirmation(self):
        execute = _function_body(
            self.mobile_base,
            "GraspResult MobileBaseController::Execute")
        self.assertIn(
            "continuing with visual confirmation", execute)
        unconfirmed_index = execute.find(
            "report.odometry_available && !report.motion_confirmed")
        return_index = execute.find(
            "return GraspResult::SUCCESS", unconfirmed_index)
        self.assertGreaterEqual(unconfirmed_index, 0)
        self.assertGreater(return_index, unconfirmed_index)

    def test_planning_prefers_foreground_mask_depth(self):
        body = _function_body(self.pipeline, "void GraspPipeline::HandlePlanning")
        self.assertIn("foreground_depth_mm", body)
        self.assertIn("geometry_foreground_cluster", body)

    def test_side_grasp_aligns_closed_gripper_sweep_distance(self):
        body = _function_body(self.pipeline, "void GraspPipeline::HandlePlanning")
        self.assertIn("side_pregrasp_min_x_m", body)
        self.assertIn("kSidePreGraspAlignmentWindowM", body)
        self.assertIn("minimum_pregrasp_x", body)
        self.assertIn("maximum_pregrasp_x", body)
        self.assertIn("preferred_pregrasp_x", body)
        self.assertIn("desired_range=[", body)
        self.assertIn("required_shift", body)
        self.assertIn("std::clamp", body)
        self.assertIn("config_.planner.workspace.x_max", body)
        self.assertIn(
            "alignment_config.x_tolerance =\n"
            "                0.5f * kSidePreGraspAlignmentWindowM",
            body,
        )
        self.assertIn(
            "alignment_config.x_hysteresis =\n"
            "                kSidePreGraspUpperHysteresisM",
            body,
        )
        self.assertNotIn(
            "alignment_config.x_tolerance = std::min",
            body,
        )
        self.assertNotIn(
            "config_.mobile_base.target_x +",
            body,
        )
        self.assertIn("alignment_config.target_x = base_point[0]", body)
        self.assertIn("preserving current base distance", body)

    def test_side_alignment_stops_after_minimum_pulse_overshoot(self):
        body = _function_body(
            self.pipeline, "void GraspPipeline::HandlePlanning")
        self.assertIn("side_pregrasp_alignment_active", body)
        self.assertIn(
            "IsMobileBaseDirectionReversal(",
            body,
        )
        self.assertIn(
            "minimum chassis pulse crossed the side alignment target",
            body,
        )
        self.assertIn(
            "validating ",
            body,
        )
        self.assertIn(
            "arm reachability at the current position",
            body,
        )
        self.assertIn(
            "workspace and IK validation ",
            body,
        )
        self.assertIn(
            "remain required",
            body,
        )

    def test_top_grasp_alignment_uses_candidate_grasp_point(self):
        body = _function_body(
            self.pipeline, "void GraspPipeline::HandlePlanning")
        self.assertIn("candidate.strategy == GraspStrategy::TOP", body)
        self.assertIn(
            "alignment_point[0] = candidate.grasp_pose.x", body)
        self.assertIn(
            "alignment_point[1] = candidate.grasp_pose.y", body)
        self.assertIn(
            "alignment_config, alignment_point, base_align_attempts_", body)
        self.assertIn(
            "ValidateMobileBaseVisualProgress(alignment_point)", body)

    def test_base_alignment_moves_base_then_detects_again(self):
        body = _function_body(
            self.pipeline, "void GraspPipeline::HandleBaseAligning")
        self.assertIn("mobile_base_->Execute", body)
        self.assertIn("mobile_base_->LastMotionReport()", body)
        self.assertIn("motion_report.odometry_available", body)
        self.assertIn("motion_report.translation_m", body)
        self.assertIn("motion_report.motion_confirmed", body)
        self.assertIn("last_base_motion_odometry_confirmed_", body)
        self.assertIn('SetState(PipelineState::DETECTING', body)
        self.assertIn("stable_count_ = 0", body)
        self.assertIn('FlushCameraAfterMotion("base motion")', body)

    def test_config_and_loader_expose_mobile_base_settings(self):
        self.assertIn("mobile_base:", self.config)
        self.assertIn("target_x: 0.275", self.config)
        self.assertIn("x_tolerance: 0.035", self.config)
        self.assertIn("y_tolerance: 0.15", self.config)
        self.assertIn("min_cmd_duration_ms: 350", self.config)
        self.assertIn("cfg.mobile_base.enabled", self.main)
        self.assertIn("target_x", self.main)
        self.assertIn("x_hysteresis", self.main)
        self.assertIn("max_align_attempts", self.main)
        self.assertIn("min_progress_m", self.main)
        self.assertIn("min_progress_ratio", self.main)
        self.assertIn("min_progress_floor_m", self.main)
        self.assertIn("max_visual_regression_m", self.main)
        self.assertIn("max_total_travel_m", self.main)
        self.assertIn("odom_min_translation_m", self.main)
        self.assertIn("odom_min_rotation_rad", self.main)
        self.assertIn("odom_min_command_ratio", self.main)
        self.assertIn("max_direction_reversals", self.main)

    def test_build_includes_mobile_base_controller(self):
        self.assertIn("src/mobile_base_controller.cpp", self.cmake)
        self.assertIn("chassis", self.cmake)


if __name__ == "__main__":
    unittest.main()
