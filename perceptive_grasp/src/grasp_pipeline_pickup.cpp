// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "grasp_pipeline.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "grasp_depth.h"

namespace perceptive_grasp {

bool GraspPipeline::InMobilePickupPositioning() const {
    return config_.mobile_pickup.enabled && !config_.plan_only && !target_label_.empty() &&
        !pickup_grasp_pitch_ticks_;
}

void GraspPipeline::ResetMobilePickup() {
    pickup_motion_cancelled_.store(false);
    pickup_visited_views_.clear();
    pickup_pitch_target_.reset();
    pickup_drive_prompt_at_.reset();
    pickup_drive_limit_m_.reset();
    pickup_turn_history_ = {};
    pickup_alignment_blocked_ = false;
    pickup_drive_confirmed_ = false;
    pickup_depth_candidate_.reset();
    pickup_forward_candidate_.reset();
    pickup_recheck_pending_ = false;
    pickup_action_error_.clear();
    pickup_route_min_m_ = 0.0f;
    pickup_braking_travel_m_ = config_.mobile_pickup.initial_braking_travel_m;
    pickup_invalid_frames_ = 0;
    pickup_grasp_pitch_ticks_.reset();
    pickup_near_recheck_done_ = false;
    pickup_failed_to_see_near_ = false;
    pickup_saw_target_without_depth_ = false;
    pickup_clipped_pitch_.reset();
    stop_without_arm_recovery_ = false;
}

void GraspPipeline::FinishPickupPositioningWithError(const std::string& message) {
    stop_without_arm_recovery_ = true;
    SetState(PipelineState::ERROR, message);
}

bool GraspPipeline::ReframeClippedSection(SectionPlanResult result) {
    if (result != SectionPlanResult::Clipped || !config_.mobile_pickup.enabled ||
        config_.plan_only || target_label_.empty() || !last_pitch_ticks_ ||
        observation_strategy_selected_ || object_may_be_held_.load()) return false;
    // An in-range detection can select the near pitch before any section or path is validated.
    pickup_grasp_pitch_ticks_.reset();
    pickup_recheck_pending_ = false;
    pickup_forward_candidate_.reset();
    geometry_retry_count_ = 0;
    return SearchNextPickupView(PickupViewIssue::Clipped);
}

bool GraspPipeline::SearchNextPickupView(PickupViewIssue issue) {
    if (!InMobilePickupPositioning()) return false;
    pickup_depth_candidate_.reset();
    if (issue == PickupViewIssue::Clipped) {
        pickup_clipped_pitch_ = last_pitch_ticks_;
    } else if (issue == PickupViewIssue::Depth) {
        pickup_saw_target_without_depth_ = true;
    } else {
        if (!config_.mobile_pickup.travel_limit_from_target) pickup_drive_limit_m_.reset();
        pickup_drive_confirmed_ = false;
    }
    if (last_pitch_ticks_) {
        pickup_visited_views_.push_back(*last_pitch_ticks_);
        if (std::abs(*last_pitch_ticks_ - config_.mobile_pickup.near_ticks) <=
                kPickupPitchToleranceTicks) {
            pickup_failed_to_see_near_ = true;
        }
    }
    const auto preferred = issue != PickupViewIssue::Missing
        ? std::optional<int>(config_.mobile_pickup.near_ticks) : std::nullopt;
    pickup_pitch_target_ = NextPickupView(config_.mobile_pickup.search_ticks, pickup_visited_views_,
                                        preferred, last_pitch_ticks_);
    if (!pickup_pitch_target_) {
        if (pickup_clipped_pitch_) {
            FinishPickupPositioningWithError("No usable grasp view for " + target_label_ +
                ": target touched the RGB-D image border at " +
                std::to_string(*pickup_clipped_pitch_) +
                " ticks; reposition the target toward the center of the camera image");
            return true;
        }
        FinishPickupPositioningWithError(pickup_saw_target_without_depth_
            ? "Target detected, but no calibrated view provided reliable depth: " + target_label_
            : "Target not found in the calibrated front views: " + target_label_);
        return true;
    }
    const char* action = issue == PickupViewIssue::Clipped ? "Reframing clipped target " :
        (issue == PickupViewIssue::Depth ? "Rechecking depth for " : "Searching for ");
    SetState(PipelineState::PICKUP_POSITIONING, action +
            target_label_ + " at pitch " +
            std::to_string(*pickup_pitch_target_) + " ticks");
    return true;
}

bool GraspPipeline::PositionForPickup() {
    const bool measure_only = config_.plan_only && config_.mobile_pickup.enabled &&
        !target_label_.empty();
    if (!InMobilePickupPositioning() && !measure_only) return false;
    const int near_ticks = config_.mobile_pickup.near_ticks;
    const bool at_near_pitch = last_pitch_ticks_ &&
        std::abs(*last_pitch_ticks_ - near_ticks) <= kPickupPitchToleranceTicks;
    const auto& base = config_.mobile_base;
    const float near_edge = base.target_x - base.x_tolerance;
    const float far_edge = base.target_x + base.x_tolerance;
    GraspDepthSample sample;
    const cv::Point center(cvRound(current_target_.center.x), cvRound(current_target_.center.y));
    const bool prefer_interior_depth = pickup_near_recheck_done_ && at_near_pitch;
    const bool chassis_has_approached = base_align_attempts_ > 0 && !measure_only;
    const bool plan_first_after_stop = chassis_has_approached &&
        !config_.mobile_pickup.travel_limit_from_target && !pickup_turn_history_.last_y_m;
    bool patch_depth = false;
    bool have_position = false;
    std::array<float, 3> point{};
    const auto deproject = [&](cv::Point pixel, uint16_t depth, std::array<float, 3>& position) {
        float camera_point[3] = {};
        if (!camera_->Deproject(pixel.x, pixel.y, depth, camera_point)) return false;
        planner_->CameraToBase(camera_point, position.data());
        return true;
    };
    if (chassis_has_approached) {
        // A fitted bounding volume can include floor points and skew its center.
        // Use the measured support plane to locate a patch on the target surface.
        GraspGeometryResult located;
        geometry_planner_->Plan(current_depth_, current_target_, *camera_, *planner_, located);
        const auto& table = located.geometry.table;
        if (table.bounds_valid) {
            const auto is_foreground = [&](cv::Point pixel, uint16_t depth) {
                std::array<float, 3> position{};
                if (!deproject(pixel, depth, position)) return false;
                const float height = table.normal.dot({position[0], position[1], position[2]}) + table.d;
                return height >= config_.geometry.object_min_height_m &&
                    height <= config_.geometry.object_max_height_m;
            };
            patch_depth = SampleSupportedMaskDepth(current_depth_, current_target_.mask,
                                                    center, &sample, -1, is_foreground);
            have_position = patch_depth &&
                deproject({sample.x, sample.y}, sample.depth_mm, point);
        }
    } else {
        patch_depth = prefer_interior_depth &&
            SampleSupportedMaskDepth(current_depth_, current_target_.mask, center, &sample);
        const bool center_depth = !patch_depth &&
            SampleMaskedDepthNearPixel(current_depth_, current_target_.mask,
                                        center.x, center.y, 12, &sample) &&
            sample.sample_count >= 6;
        if (!center_depth && !prefer_interior_depth) {
            patch_depth = SampleSupportedMaskDepth(current_depth_, current_target_.mask, center, &sample);
        }
        have_position = (center_depth || patch_depth) &&
            deproject({sample.x, sample.y}, sample.depth_mm, point);
    }
    if (plan_first_after_stop && !have_position) {
        pickup_forward_candidate_.reset();
        pickup_recheck_pending_ = true;
        return false;
    }
    if (!have_position) {
        if (measure_only) return false;
        pickup_depth_candidate_.reset();
        if (++pickup_invalid_frames_ >=
            std::clamp(config_.target_missing_frames, 3, kPickupMissingFrames)) {
            return SearchNextPickupView(PickupViewIssue::Depth);
        }
        return true;
    }
    if (!std::all_of(point.begin(), point.end(), [](float value) { return std::isfinite(value); })) {
        if (measure_only) return false;
        FinishPickupPositioningWithError("Target found, but its base-frame position is invalid");
        return true;
    }
    const bool lateral_turn_needed = config_.mobile_pickup.auto_turn && base.enabled &&
        std::abs(point[1]) > base.y_tolerance;
    if ((!plan_first_after_stop || lateral_turn_needed) &&
        (!pickup_depth_candidate_ ||
        std::hypot((*pickup_depth_candidate_)[0] - point[0],
                    (*pickup_depth_candidate_)[1] - point[1],
                    (*pickup_depth_candidate_)[2] - point[2]) > 0.025f)) {
        pickup_depth_candidate_ = point;
        if (++pickup_invalid_frames_ >=
            std::clamp(config_.target_missing_frames, 3, kPickupMissingFrames)) {
            if (measure_only) return false;
            return SearchNextPickupView(PickupViewIssue::Depth);
        }
        return true;
    }
    pickup_invalid_frames_ = 0;
    std::ostringstream coordinates;
    coordinates << std::fixed << std::setprecision(1)
                << "x=" << point[0] * 100.0f << " y=" << point[1] * 100.0f
                << " z=" << point[2] * 100.0f << " cm";
    std::cout << "[Timing] stage=PICKUP_TARGET " << coordinates.str()
                << " pitch_ticks=" << last_pitch_ticks_.value_or(-1) << std::endl;
    if (chassis_has_approached) {
        std::cout << "[Timing] stage=PICKUP_DEPTH source=foreground_patch"
                    << " samples=" << sample.sample_count << " depth_mm=" << sample.depth_mm << std::endl;
    } else if (patch_depth) {
        std::cout << "[Timing] stage=PICKUP_DEPTH source=mask_patch"
                    << " samples=" << sample.sample_count << " depth_mm=" << sample.depth_mm << std::endl;
    }
    if (measure_only) return false;
    pickup_saw_target_without_depth_ = false;

    const float bottom = config_.planner.workspace.z_min - 0.05f;
    const float top = config_.planner.workspace.z_max + 0.05f;
    const bool outside_approach = point[0] < near_edge || point[2] < bottom ||
        point[2] > top || std::abs(point[1]) > base.y_tolerance;
    if (plan_first_after_stop && !lateral_turn_needed) {
        pickup_forward_candidate_.reset();
        if (!outside_approach && point[0] > far_edge) pickup_forward_candidate_ = point;
        pickup_recheck_pending_ = true;
        return false;
    }
    // The confirmed foreground measurements already come from fresh post-stop frames.
    if (chassis_has_approached && at_near_pitch) pickup_near_recheck_done_ = true;
    const bool outside_pickup = outside_approach || point[0] > far_edge;
    if (outside_pickup && !pickup_near_recheck_done_ && !pickup_failed_to_see_near_) {
        pickup_near_recheck_done_ = true;
        if (!at_near_pitch) {
            pickup_visited_views_.clear();
            pickup_pitch_target_ = near_ticks;
            SetState(PipelineState::PICKUP_POSITIONING,
                    "Target outside the pickup range; switching to the near pitch for re-localization");
        } else {
            ResetPitchTracking();
            if (!FlushCameraAfterMotion("near-pitch pickup recheck")) {
                FinishPickupPositioningWithError("Could not refresh RGB-D frames at the near pitch");
                return true;
            }
            SetState(PipelineState::DETECTING,
                    "Target outside the pickup range; rechecking on fresh RGB-D frames at the near pitch");
        }
        return true;
    }
    if (outside_approach) {
        if (lateral_turn_needed && point[0] >= near_edge && point[2] >= bottom && point[2] <= top) {
            base_alignment_command_ = PlanPickupTurn(base, point[0], point[1], base_align_attempts_,
                                                    pickup_turn_history_, config_.mobile_pickup.turn_speed);
            if (pickup_turn_history_.last_y_m) {
                const float start_y = pickup_turn_history_.two_turns_ago_y_m.value_or(*pickup_turn_history_.last_y_m);
                std::cout << "[Timing] stage=PICKUP_ALIGNMENT turns="
                            << (pickup_turn_history_.two_turns_ago_y_m ? 2 : 1)
                            << " progress_mm=" << (std::abs(start_y) - std::abs(point[1])) * 1000.0f
                            << " y_mm=" << point[1] * 1000.0f << std::endl;
            }
            if (base_alignment_command_.type != MobileBaseAlignmentCommand::Type::ROTATE) {
                pickup_alignment_blocked_ = pickup_turn_history_.last_y_m.has_value();
                FinishPickupPositioningWithError("Lateral alignment stopped: " + base_alignment_command_.reason +
                                                " (" + coordinates.str() + ")");
                return true;
            }
            pickup_turn_history_ = {point[1], pickup_turn_history_.last_y_m};
            pickup_pitch_target_.reset();
            pickup_action_error_.clear();
            SetState(PipelineState::PICKUP_POSITIONING, base_alignment_command_.reason);
            return true;
        }
        std::ostringstream message;
        message << std::fixed << std::setprecision(1)
                << (point[0] < near_edge ? "Target too close"
                    : (std::abs(point[1]) > base.y_tolerance ? "Target outside the lateral lane"
                                                            : "Target outside the approach height"))
                << ": " << coordinates.str()
                << "; minimum x=" << near_edge * 100.0f
                << ", maximum |y|=" << base.y_tolerance * 100.0f
                << ", allowed z=" << bottom * 100.0f << " to " << top * 100.0f << " cm";
        FinishPickupPositioningWithError(message.str());
        return true;
    }
    const bool stationary_recheck = ShouldRecheckPickupAtRest(
        config_.mobile_pickup, point[0], far_edge, last_pitch_ticks_, pickup_near_recheck_done_,
        pickup_failed_to_see_near_);
    if (point[0] > far_edge && !stationary_recheck) {
        StartPickupApproach(point);
        return true;
    }
    if (!at_near_pitch && !pickup_failed_to_see_near_) {
        pickup_pitch_target_ = near_ticks;
        SetState(PipelineState::PICKUP_POSITIONING, "In grasp range; switching to the near pitch");
        return true;
    }
    if (stationary_recheck) {
        std::cout << "[Timing] stage=PICKUP_STATIONARY_RECHECK "
                    << coordinates.str() << " pitch_ticks=" << *last_pitch_ticks_ << std::endl;
    }
    pickup_recheck_pending_ = stationary_recheck || chassis_has_approached;
    if (!pickup_recheck_pending_) {
        pickup_grasp_pitch_ticks_ = last_pitch_ticks_;
    }
    return false;
}

bool GraspPipeline::RetryPickupPlanning(bool may_approach) {
    if (!pickup_recheck_pending_ || !InMobilePickupPositioning()) return false;
    pickup_recheck_pending_ = false;
    geometry_retry_count_ = 0;
    if (may_approach && pickup_forward_candidate_ &&
        mobile_base_->LastMotionReport().motion_confirmed) {
        StartPickupApproach(*pickup_forward_candidate_);
        return true;
    }
    return SearchNextPickupView(PickupViewIssue::Depth);
}

bool GraspPipeline::ObserveAfterPickupRecheck(GraspStrategy strategy) {
    if (!pickup_recheck_pending_) return false;
    if (!last_pitch_ticks_) {
        FinishPickupPositioningWithError("Camera pitch unavailable after pickup planning");
        return true;
    }
    pickup_recheck_pending_ = false;
    pickup_grasp_pitch_ticks_ = last_pitch_ticks_;
    grasp_strategy_ = strategy;
    observation_strategy_selected_ = true;
    if (CanStartDirectTopGrasp(strategy)) return false;
    stable_count_ = 0;
    perception_cycle_active_ = false;
    SetState(PipelineState::OBSERVING, "Grasp path validated with the chassis stopped; moving to observation pose");
    return true;
}

bool GraspPipeline::CanStartDirectTopGrasp(GraspStrategy strategy) {
    if (!config_.mobile_pickup.direct_top_grasp || config_.plan_only || config_.step_mode ||
        !config_.geometry.fixed_jaw_sections || strategy != GraspStrategy::TOP ||
        !pickup_grasp_pitch_ticks_ || !target_stationary_confirmed_ ||
        object_may_be_held_.load() || !executor_->PrepareDirectTopGrasp()) {
        return false;
    }
    std::cout << "[Timing] stage=TOP_GRASP_ROUTE mode=direct" << std::endl;
    return true;
}

void GraspPipeline::StartPickupApproach(const std::array<float, 3>& point) {
    const auto& base = config_.mobile_base;
    const float far_edge = base.target_x + base.x_tolerance;
    const float distance_to_zone = point[0] - far_edge;
    const bool scan_required = config_.mobile_pickup.approach_mode == PickupApproachMode::Scan;
    const bool use_configured_limit = !config_.mobile_pickup.travel_limit_from_target;
    if (!use_configured_limit) {
        const float visual_limit = PickupRouteTravelLimit(
            base, point[0], base_align_travel_m_, std::min(kPickupMaximumStepM, base.max_step_m),
            pickup_braking_travel_m_, false);
        if (pickup_drive_limit_m_ && pickup_turn_history_.last_y_m) {
            // Turning changes the target's forward projection without confirming any forward progress.
            pickup_drive_limit_m_ = std::min(*pickup_drive_limit_m_, visual_limit);
        } else if (pickup_drive_limit_m_) {
            const float visual_progress = pickup_route_min_m_ - distance_to_zone;
            const auto limit = ReconcilePickupTravelLimit(*pickup_drive_limit_m_, visual_limit,
                visual_progress, base.min_progress_floor_m, mobile_base_->LastMotionReport());
            if (!limit) {
                FinishPickupPositioningWithError(
                    "Cannot continue pickup approach: odometry and fresh target depth must confirm forward progress");
                return;
            }
            pickup_drive_limit_m_ = *limit;
        } else {
            pickup_drive_limit_m_ = visual_limit;
        }
    }
    const auto plan_step = [&](std::optional<float> limit) {
        return PlanPickupApproach(
            base, point[0], point[1], base_align_attempts_, base_align_travel_m_,
            limit, pickup_braking_travel_m_, use_configured_limit);
    };
    using CommandType = MobileBaseAlignmentCommand::Type;
    base_alignment_command_ = plan_step(pickup_drive_limit_m_);
    if (use_configured_limit && !scan_required && base.enabled &&
        (!pickup_drive_limit_m_ ||
         *pickup_drive_limit_m_ - base_align_travel_m_ < distance_to_zone ||
        base_alignment_command_.type != CommandType::DRIVE)) {
        const float available = base.max_total_travel_m - base_align_travel_m_;
        if (distance_to_zone > available) {
            std::ostringstream message;
            message << std::fixed << std::setprecision(1)
                    << "Target needs at least " << distance_to_zone * 100.0f
                    << " cm of forward travel to enter the comfort zone; remaining limit "
                    << available * 100.0f << " cm";
            FinishPickupPositioningWithError(message.str());
            return;
        }
        const auto next_step = plan_step(std::nullopt);
        if (next_step.type == CommandType::DRIVE) {
            const float proposed_limit = PickupRouteTravelLimit(
                base, point[0], base_align_travel_m_, next_step.target_distance_m,
                pickup_braking_travel_m_);
            if (!pickup_drive_limit_m_ || proposed_limit > *pickup_drive_limit_m_) {
                base_alignment_command_ = plan_step(proposed_limit);
                if (base_alignment_command_.type == CommandType::DRIVE) {
                    pickup_drive_limit_m_ = proposed_limit;
                    pickup_drive_confirmed_ = false;
                }
            }
        } else {
            base_alignment_command_ = next_step;
        }
    }
    if ((scan_required && !pickup_scan_guard_) ||
        base_alignment_command_.type != CommandType::DRIVE) {
        std::ostringstream message;
        message << std::fixed << std::setprecision(1)
                << "Target beyond the pickup comfort zone: x=" << point[0] * 100.0f
                << " cm from the arm base, comfort zone "
                << (base.target_x - base.x_tolerance) * 100.0f << "–"
                << (base.target_x + base.x_tolerance) * 100.0f << " cm; "
                << (base_alignment_command_.type == CommandType::DRIVE
                    ? "forward scan guard is not initialized"
                    : base_alignment_command_.reason);
        FinishPickupPositioningWithError(message.str());
        return;
    }
    pickup_route_min_m_ = distance_to_zone;
    pickup_pitch_target_.reset();
    pickup_drive_prompt_at_.reset();
    pickup_action_error_.clear();
    if (config_.mobile_pickup.approach_mode == PickupApproachMode::Automatic) {
        std::cout << "[Timing] stage=PICKUP_APPROACH mode=automatic"
                    << " requested_m=" << base_alignment_command_.target_distance_m
                    << " remaining_limit_m="
                    << pickup_drive_limit_m_.value_or(base.max_total_travel_m) - base_align_travel_m_
                    << std::endl;
    }
    SetState(PipelineState::PICKUP_POSITIONING, "Target found; approaching in a short forward step");
}

bool GraspPipeline::ConfirmSupervisedPickupDrive() {
    if (pickup_drive_confirmed_) return true;
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    if (!pickup_drive_prompt_at_) {
        if (tcflush(STDIN_FILENO, TCIFLUSH) != 0) {
            FinishPickupPositioningWithError("Chassis confirmation terminal unavailable");
            return false;
        }
        pickup_drive_prompt_at_ = now;
        const float approved = *pickup_drive_limit_m_ - base_align_travel_m_;
        std::ostringstream message;
        message << "[Step] 进入抓取区预计需前进 " << std::fixed << std::setprecision(1)
                << pickup_route_min_m_ * 100.0f << "–" << approved * 100.0f
                << " cm。确认整段路径通畅后，在 30 秒内输入 y 并回车。";
        std::cout << message.str() << std::endl;
        return false;
    }
    if (now - *pickup_drive_prompt_at_ >= std::chrono::seconds(30)) {
        FinishPickupPositioningWithError("Chassis route confirmation timed out");
        return false;
    }
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int ready = poll(&input, 1, 0);
    if (ready == 0 || (ready < 0 && errno == EINTR)) return false;
    std::string response;
    if (ready < 0 || !(input.revents & POLLIN) || !std::getline(std::cin, response) ||
        !IsPickupStepConfirmation(response) || pickup_motion_cancelled_.load()) {
        FinishPickupPositioningWithError("Chassis route cancelled at confirmation");
        return false;
    }
    pickup_drive_confirmed_ = true;
    return true;
}

void GraspPipeline::HandlePickupPositioning() {
    const bool turn = !pickup_pitch_target_ &&
        base_alignment_command_.type == MobileBaseAlignmentCommand::Type::ROTATE;
    if (!action_.active) {
        const bool pitch = pickup_pitch_target_.has_value();
        const bool supervised = !pitch &&
            config_.mobile_pickup.approach_mode == PickupApproachMode::Supervised;
        const bool scan_required = config_.mobile_pickup.approach_mode == PickupApproachMode::Scan;
        if (supervised) {
            if (!ConfirmSupervisedPickupDrive()) return;
        } else if (!WaitForConfirm(pitch ? "即将调整云台俯仰" : (turn ? "即将原地转向目标" : "即将短步前进"))) {
            return;
        }
        StartAction(PipelineState::PICKUP_POSITIONING,
                    pitch ? "pickup_move_pitch" : (turn ? "pickup_turn" : "pickup_drive_forward"),
                    [this, pitch, scan_required]() {
            if (pitch) {
                return MoveCalibratedCameraPitch(*config_.pitch_calibration, *pickup_pitch_target_,
                                                pickup_motion_cancelled_)
                    ? GraspResult::SUCCESS : GraspResult::MOVE_FAILED;
            }
            pickup_action_error_ = executor_->PickupDriveBlocker();
            if (!pickup_action_error_.empty()) {
                return GraspResult::MOVE_FAILED;
            }
            if (!scan_required) {
                CameraPitchReader reader(*config_.pitch_calibration);
                if (!last_pitch_ticks_ || std::abs(reader.StationaryTicks() - *last_pitch_ticks_) > 1) {
                    pickup_action_error_ = "camera pitch changed after localizing the target";
                    return GraspResult::MOVE_FAILED;
                }
            }
            const auto clear = [this, scan_required]() {
                return !pickup_motion_cancelled_.load() &&
                    (!scan_required || (pickup_scan_guard_ &&
                        pickup_scan_guard_->Clear(base_alignment_command_.target_distance_m +
                                                    pickup_braking_travel_m_)));
            };
            if (!clear()) {
                pickup_action_error_ = pickup_motion_cancelled_.load() ? "chassis step cancelled"
                    : "forward scan is missing, stale or blocked";
                return GraspResult::MOVE_FAILED;
            }
            const auto result = mobile_base_->Execute(base_alignment_command_, clear);
            pickup_action_error_ = mobile_base_->LastMotionReport().detail;
            return result;
        });
        return;
    }

    auto result = PollAction(PipelineState::PICKUP_POSITIONING);
    if (!result) return;
    const bool moved_pitch = pickup_pitch_target_.has_value();
    if (*result != GraspResult::SUCCESS) {
        FinishPickupPositioningWithError(moved_pitch
            ? "Camera pitch motion failed; target search stopped"
            : "Mobile pickup approach stopped: " + (pickup_action_error_.empty()
                    ? "motion or feedback failed" : pickup_action_error_));
        return;
    }
    if (moved_pitch) {
        pickup_visited_views_.push_back(*pickup_pitch_target_);
    } else if (turn) {
        ++base_align_attempts_;
        const auto report = mobile_base_->LastMotionReport();
        std::cout << "[Timing] stage=PICKUP_TURN yaw_rad=" << report.yaw_rad
                    << " translation_m=" << report.translation_m << std::endl;
        if (!ConfirmPickupTurn(base_alignment_command_, report)) {
            FinishPickupPositioningWithError("Lateral alignment stopped: unexpected chassis turn feedback");
            return;
        }
        base_align_travel_m_ += report.translation_m;
        if ((pickup_drive_limit_m_ && base_align_travel_m_ > *pickup_drive_limit_m_) ||
            (!config_.mobile_pickup.travel_limit_from_target &&
            base_align_travel_m_ > config_.mobile_base.max_total_travel_m)) {
            FinishPickupPositioningWithError("Lateral alignment stopped: cumulative chassis travel exceeded the route limit");
            return;
        }
    } else {
        ++base_align_attempts_;
        pickup_turn_history_ = {};
        const auto report = mobile_base_->LastMotionReport();
        const float limit = pickup_drive_limit_m_.value_or(config_.mobile_base.max_total_travel_m);
        std::cout << "[Timing] stage=PICKUP_TRAVEL requested_m=" << base_alignment_command_.target_distance_m
                    << " forward_m=" << report.forward_m
                    << " lateral_m=" << report.lateral_m << " yaw_rad=" << report.yaw_rad
                    << " braking_m=" << report.braking_travel_m
                    << " total_m=" << base_align_travel_m_ + report.translation_m
                    << " limit_m=" << limit << std::endl;
        if (!report.odometry_available || !std::isfinite(report.translation_m) ||
            !std::isfinite(report.forward_m) || !std::isfinite(report.lateral_m) ||
            !std::isfinite(report.yaw_rad) || report.forward_m < -0.01f ||
            std::abs(report.lateral_m) > 0.03f || std::abs(report.yaw_rad) > 0.10f) {
            FinishPickupPositioningWithError("Mobile pickup stopped: invalid odometry or off-course motion");
            return;
        }
        if (base_align_travel_m_ + report.translation_m > limit) {
            std::ostringstream message;
            message << std::fixed << std::setprecision(1)
                    << "Mobile pickup stopped: actual cumulative travel "
                    << (base_align_travel_m_ + report.translation_m) * 100.0f
                    << " cm exceeded the route limit of " << limit * 100.0f << " cm";
            FinishPickupPositioningWithError(message.str());
            return;
        }
        base_align_travel_m_ += report.translation_m;
        pickup_braking_travel_m_ = std::max(pickup_braking_travel_m_, report.braking_travel_m);
    }
    if (!moved_pitch) {
        pickup_visited_views_.clear();
        pickup_near_recheck_done_ = false;
        pickup_failed_to_see_near_ = false;
        pickup_clipped_pitch_.reset();
        last_top_support_plane_valid_ = false;
    }
    pickup_pitch_target_.reset();
    pickup_drive_prompt_at_.reset();
    pickup_depth_candidate_.reset();
    pickup_forward_candidate_.reset();
    pickup_invalid_frames_ = 0;
    missing_count_ = 0;
    current_color_.release();
    current_depth_.release();
    ResetPitchTracking();
    if (!FlushCameraAfterMotion(moved_pitch ? "pickup pitch motion" : "pickup chassis stop")) {
        FinishPickupPositioningWithError("Could not refresh RGB-D frames after pickup motion");
        return;
    }
    SetState(PipelineState::DETECTING, "Motion stopped; confirming " + target_label_ + " on new frames");
}

}  // namespace perceptive_grasp
