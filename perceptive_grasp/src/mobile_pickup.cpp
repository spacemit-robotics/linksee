// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "mobile_pickup.h"

#include <algorithm>
#include <cmath>

namespace perceptive_grasp {

namespace {
constexpr float kMinimumStopReserveM = 0.008f;
constexpr float kInitialTurnRad = 0.349066f;  // 20 degrees
constexpr float kExtendedTurnRad = 0.523599f;  // 30 degrees
constexpr float kMaxMeasuredTurnRad = 0.698132f;  // 40 degrees including braking
}  // namespace

MobileBaseAlignmentCommand PlanPickupTurn(const MobileBaseAlignmentConfig& base, float x_m,
                                        float y_m, int attempts, const PickupTurnHistory& history,
                                        std::optional<float> turn_speed) {
    MobileBaseAlignmentCommand command;
    if (!base.enabled || !std::isfinite(x_m) || !std::isfinite(y_m) || x_m <= 0.0f ||
        !std::isfinite(base.y_tolerance) || base.y_tolerance <= 0.0f ||
        x_m < base.target_x - base.x_tolerance || std::abs(y_m) <= base.y_tolerance) {
        command.reason = "target is not eligible for lateral alignment";
        return command;
    }
    if (attempts >= base.max_align_attempts) {
        command.reason = "chassis alignment attempt limit reached";
        return command;
    }
    bool slow_progress = false;
    if (history.last_y_m) {
        const float minimum = std::max(0.001f, base.min_progress_floor_m);
        const float progress = std::abs(*history.last_y_m) - std::abs(y_m);
        if (std::signbit(y_m) != std::signbit(*history.last_y_m) || progress < -minimum) {
            command.reason = "target crossed the lane or moved farther away from it";
            return command;
        }
        // A single short turn can be smaller than RGB-D patch jitter. Require net progress
        // across two confirmed turns before issuing another one in the same direction.
        if (history.two_turns_ago_y_m &&
            std::abs(*history.two_turns_ago_y_m) - std::abs(y_m) + 1e-6f < minimum) {
            command.reason = "insufficient visual progress over two turns";
            return command;
        }
        const float previous_gap = std::abs(*history.last_y_m) - base.y_tolerance;
        slow_progress = progress < previous_gap * 0.5f;
    }
    const float requested_speed = turn_speed.value_or(base.angular_speed);
    for (float limit : {requested_speed, base.max_angular, base.max_speed,
                        base.wheel_base, base.left_wheel_gain}) {
        if (!std::isfinite(limit) || limit <= 0.0f) {
            command.reason = "invalid chassis turn limits";
            return command;
        }
    }
    const float wheel_limit = 2.0f * base.max_speed /
        (base.wheel_base * std::max(1.0f, base.left_wheel_gain));
    const float speed = std::min({requested_speed, base.max_angular, wheel_limit});
    if (speed <= 0.0f || base.max_cmd_duration_ms <= 0) {
        command.reason = "invalid chassis turn limits";
        return command;
    }
    const float bearing = std::atan2(std::abs(y_m), x_m);
    float angle = std::min(bearing, kInitialTurnRad);
    if (slow_progress) {
        // Allow more time under load, keeping half the angular margin to the opposite edge.
        const float lane_angle = std::asin(base.y_tolerance / std::hypot(x_m, y_m));
        angle = std::min(bearing + lane_angle * 0.5f, kExtendedTurnRad);
    }
    const float duration = std::min(1000.0f * angle / speed, slow_progress ? 500.0f : 350.0f);
    command.duration_ms = std::min(static_cast<int>(duration), base.max_cmd_duration_ms);
    if (command.duration_ms < 1) {
        command.reason = "target bearing is below the timed turn resolution";
        return command;
    }
    command.type = MobileBaseAlignmentCommand::Type::ROTATE;
    command.angular_z = std::copysign(speed, y_m);
    command.reason = y_m > 0.0f ? "turn left toward target" : "turn right toward target";
    return command;
}

bool ConfirmPickupTurn(const MobileBaseAlignmentCommand& command, const MobileBaseMotionReport& report) {
    return command.type == MobileBaseAlignmentCommand::Type::ROTATE &&
        report.odometry_available && report.motion_confirmed && std::isfinite(report.yaw_rad) &&
        report.yaw_rad * command.angular_z > 0.0f && std::abs(report.yaw_rad) <= kMaxMeasuredTurnRad &&
        std::isfinite(report.translation_m) && report.translation_m >= 0.0f && report.translation_m <= 0.03f;
}

bool IsPickupStepConfirmation(std::string_view answer) {
    return answer == "y" || answer == "Y";
}

bool ShouldRecheckPickupAtRest(const MobilePickupConfig& config, float x_m, float far_edge_m,
                                std::optional<int> pitch_ticks, bool near_rechecked,
                                bool near_view_exhausted) {
    if (!pitch_ticks || !(x_m > far_edge_m && x_m <= far_edge_m + config.stationary_recheck_margin_m))
        return false;
    const auto matches_pitch = [&](int view) {
        return std::abs(*pitch_ticks - view) <= kPickupPitchToleranceTicks;
    };
    if (matches_pitch(config.near_ticks)) return near_rechecked;
    return near_view_exhausted &&
        std::any_of(config.search_ticks.begin(), config.search_ticks.end(), matches_pitch);
}

std::optional<int> NextPickupView(const std::vector<int>& views, const std::vector<int>& visited,
                                std::optional<int> preferred, std::optional<int> current) {
    const auto unvisited = [&visited](int view) {
        return std::none_of(visited.begin(), visited.end(), [view](int ticks) {
            return std::abs(view - ticks) <= kPickupPitchToleranceTicks;
        });
    };
    if (preferred && std::find(views.begin(), views.end(), *preferred) != views.end() &&
        unvisited(*preferred)) {
        return preferred;
    }
    std::optional<int> chosen;
    for (int view : views) {
        if (unvisited(view) &&
            (!chosen || (current && std::abs(view - *current) < std::abs(*chosen - *current)))) {
            chosen = view;
        }
    }
    return chosen;
}

float PickupRouteTravelLimit(const MobileBaseAlignmentConfig& config,
                            float x_m, float travel_m, float step_m,
                            float braking_travel_m, bool use_configured_limit) {
    constexpr float kRouteMarginM = 0.01f;
    constexpr float kStopMarginM = 0.002f;
    const float stop_reserve = std::max(kMinimumStopReserveM, braking_travel_m);
    const float proposed_travel = std::max(x_m - config.target_x + kRouteMarginM,
                                            step_m + stop_reserve + kStopMarginM);
    const float distance_to_near_edge = x_m - (config.target_x - config.x_tolerance);
    const float route_limit = travel_m + std::min(proposed_travel, distance_to_near_edge);
    return use_configured_limit ? std::min(config.max_total_travel_m, route_limit) : route_limit;
}

std::optional<float> ReconcilePickupTravelLimit(float previous_limit_m, float visual_limit_m,
                                                float visual_progress_m, float min_progress_m,
                                                const MobileBaseMotionReport& stopped_step) {
    if (!stopped_step.odometry_available || !stopped_step.motion_confirmed ||
        !std::isfinite(stopped_step.forward_m) || stopped_step.forward_m <= 0.0f ||
        !std::isfinite(stopped_step.translation_m) || stopped_step.translation_m <= 0.0f ||
        !std::isfinite(visual_progress_m) || visual_progress_m <= 0.0f ||
        visual_progress_m < min_progress_m || !std::isfinite(visual_limit_m) ||
        !std::isfinite(previous_limit_m)) {
        return std::nullopt;
    }
    // Replan from the measured range, including room to brake on a final short step.
    // The remaining allowance cannot grow compared with the start of the last step.
    return std::min(visual_limit_m, previous_limit_m + stopped_step.translation_m);
}

MobileBaseAlignmentCommand PlanPickupApproach(const MobileBaseAlignmentConfig& config,
                                                float x_m, float y_m, int attempts,
                                                float travel_m,
                                                std::optional<float> route_limit_m,
                                                float braking_travel_m,
                                                bool use_configured_limit) {
    MobileBaseAlignmentCommand command;
    const float near_edge = config.target_x - config.x_tolerance;
    const float far_edge = config.target_x + config.x_tolerance;
    if (!config.enabled) {
        command.reason = "mobile_base.enabled is false; move the target or robot closer manually";
        return command;
    }
    if (!std::isfinite(x_m) || !std::isfinite(y_m) ||
        x_m <= far_edge || std::abs(y_m) > config.y_tolerance) {
        command.reason = "target is not eligible for a forward approach";
        return command;
    }
    if (attempts >= config.max_align_attempts) {
        command.reason = "forward approach attempt limit reached";
        return command;
    }
    constexpr float kApproachSpeedMps = 0.15f;
    float speed = std::min({config.linear_speed, config.max_speed, kApproachSpeedMps});
    if (!use_configured_limit && (!route_limit_m || !std::isfinite(*route_limit_m))) {
        command.reason = "target-based travel limit is unavailable";
        return command;
    }
    const float limit = use_configured_limit
        ? std::min(config.max_total_travel_m,
                    route_limit_m.value_or(config.max_total_travel_m))
        : *route_limit_m;
    const float remaining = limit - travel_m;
    if (remaining <= 0.0f) {
        command.reason = !use_configured_limit ||
            (route_limit_m && *route_limit_m < config.max_total_travel_m)
            ? "route travel limit reached" : "cumulative forward travel limit reached";
        return command;
    }
    const float stop_reserve = std::max(kMinimumStopReserveM, braking_travel_m);
    if (braking_travel_m > 0.0f && remaining <= braking_travel_m) {
        command.reason = "remaining forward travel is within the braking reserve";
        return command;
    }
    const float maximum_step = std::min({kPickupMaximumStepM, config.max_step_m,
                                        remaining - stop_reserve,
                                        x_m - near_edge - braking_travel_m});
    if (!std::isfinite(speed) || speed <= 0.0f || !std::isfinite(maximum_step) ||
        maximum_step <= 0.0f) {
        command.reason = "configured speed or travel limits leave no safe forward step";
        return command;
    }
    const float normal_minimum = std::min(
        0.025f, speed * config.min_cmd_duration_ms / 1000.0f);
    // The distance controller can brake on fresh odometry during a short pulse.
    // Keep the full braking reserve even at the lower speed.
    constexpr float kMinimumShortStepM = 0.015f;
    constexpr float kPreferredShortStepM = 0.020f;
    constexpr float kShortStepSpeedMps = 0.12f;
    const bool short_step = maximum_step < normal_minimum;
    if (short_step && maximum_step < kMinimumShortStepM) {
        command.reason = "safe forward step is shorter than the minimum odometry-controlled step";
        return command;
    }
    if (short_step) speed = std::min(speed, kShortStepSpeedMps);
    const float distance = short_step
        ? std::min(maximum_step, kPreferredShortStepM)
        : std::clamp(x_m - config.target_x - braking_travel_m, normal_minimum, maximum_step);
    const double timeout_ms = 500.0 + 2000.0 * distance / speed;
    const int duration = static_cast<int>(std::min(
        static_cast<double>(config.max_cmd_duration_ms), std::ceil(timeout_ms)));
    if (duration <= 0) {
        command.reason = "configured chassis timeout is invalid";
        return command;
    }
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = speed;
    command.duration_ms = duration;
    command.target_distance_m = distance;
    command.reason = short_step ? "mobile pickup short forward step" : "mobile pickup forward step";
    return command;
}

bool PickupScanClear(const std::vector<float>& ranges, float angle_min, float angle_increment,
                    float range_min, float range_max, float half_width, float distance) {
    constexpr float kPi = 3.14159265358979323846f;
    if (!(std::isfinite(angle_min) && std::isfinite(angle_increment) &&
            angle_increment > 0.0f && angle_increment <= 0.05f &&
            range_min > 0.0f && range_min <= 0.12f && std::isfinite(range_max) &&
            half_width > 0.0f && distance > 0.0f &&
            range_max >= std::hypot(half_width, distance) && ranges.size() <= 100000)) {
        return false;
    }
    // Require observation across the whole front half-circle, including the near corners.
    std::vector<float> observed;
    for (std::size_t index = 0; index < ranges.size(); ++index) {
        const float angle = std::remainder(angle_min + index * angle_increment, 2.0f * kPi);
        if (angle < -kPi / 2 || angle > kPi / 2) continue;
        const float range = ranges[index];
        // LaserScan positive infinity is a no-return ray. Invalid samples leave gaps unknown.
        if (range != INFINITY && !(range >= range_min && range <= range_max)) {
            if (range == -INFINITY || (range >= 0.0f && range < range_min)) return false;
            continue;
        }
        observed.push_back(angle);
        if (std::isfinite(range) && range * std::cos(angle) <= distance &&
            std::abs(range * std::sin(angle)) <= half_width) {
            return false;
        }
    }
    if (observed.empty()) return false;
    std::sort(observed.begin(), observed.end());
    const float max_gap = 2.5f * angle_increment;
    return observed.front() <= -kPi / 2 + max_gap && observed.back() >= kPi / 2 - max_gap &&
        std::adjacent_find(observed.begin(), observed.end(), [max_gap](float left, float right) {
            return right - left > max_gap;
        }) == observed.end();
}

}  // namespace perceptive_grasp
