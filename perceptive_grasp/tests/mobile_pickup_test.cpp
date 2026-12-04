// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "mobile_pickup.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

#ifdef ENABLE_PICKUP_ROS_SCAN
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <unistd.h>
#endif

namespace {
using perceptive_grasp::ConfirmPickupTurn;
using perceptive_grasp::IsPickupStepConfirmation;
using perceptive_grasp::MobileBaseAlignmentCommand;
using perceptive_grasp::MobileBaseAlignmentConfig;
using perceptive_grasp::MobileBaseMotionReport;
using perceptive_grasp::MobilePickupConfig;
using perceptive_grasp::NextPickupView;
using perceptive_grasp::PickupRouteTravelLimit;
using perceptive_grasp::PickupScanClear;
using perceptive_grasp::PickupTurnHistory;
using perceptive_grasp::PlanPickupApproach;
using perceptive_grasp::PlanPickupTurn;
using perceptive_grasp::ReconcilePickupTravelLimit;
using perceptive_grasp::ShouldRecheckPickupAtRest;
using perceptive_grasp::kPickupMaximumStepM;

void Require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << std::endl;
        std::exit(1);
    }
}

constexpr float kPi = 3.14159265358979323846f;
constexpr float kAngleStep = kPi / 180.0f;

void TestDecisions() {
    Require(IsPickupStepConfirmation("y") && IsPickupStepConfirmation("Y"),
        "accept a single explicit chassis confirmation");
    for (const auto* answer : {"", "n", "s", "yes", " y", "y y"}) {
        Require(!IsPickupStepConfirmation(answer),
            "no implicit confirmation or way to skip supervised chassis steps");
    }
    const std::vector<int> views{1820, 1766, 1710};
    MobilePickupConfig pickup;
    pickup.near_ticks = 1710;
    pickup.search_ticks = views;
    pickup.stationary_recheck_margin_m = 0.02f;
    const auto recheck = [&](float x_m, std::optional<int> ticks, bool near_checked, bool exhausted) {
        return ShouldRecheckPickupAtRest(pickup, x_m, 0.310f, ticks, near_checked, exhausted);
    };
    Require(!recheck(0.307f, 1718, true, false), "in-zone targets use normal grasp planning");
    Require(recheck(0.313f, 1718, true, false) && !recheck(0.313f, 1718, false, false),
        "the near view still requires a fresh recheck at the boundary");
    Require(recheck(0.313f, 1762, true, true),
        "after the near view is exhausted, plan at 31.3 cm from the calibrated alternate view");
    Require(!recheck(0.313f, 1762, true, false),
        "an alternate view by itself must not skip the near-view recheck");
    Require(!recheck(0.313f, 1740, true, true) && !recheck(0.313f, std::nullopt, true, true),
        "require measured feedback matching a configured search view");
    Require(!recheck(0.331f, 1762, true, true), "targets beyond the margin use the approach rules");
    pickup.stationary_recheck_margin_m = 0.0f;
    Require(!recheck(0.313f, 1762, true, true), "zero margin disables boundary rechecks");
    Require(NextPickupView(views, {1767}) == 1820, "skip the current view");
    Require(NextPickupView(views, {1767, 1816}) == 1710, "try the remaining near view");
    Require(!NextPickupView(views, {1767, 1816, 1714}), "stop after all views");
    Require(NextPickupView(views, {1767}, 1710) == 1710,
        "depth recovery starts with the unvisited near view");
    Require(NextPickupView(views, {1767, 1714}, 1710) == 1820,
        "depth recovery must not repeatedly return to the near view");
    Require(NextPickupView(views, {1714}, std::nullopt, 1714) == 1766,
        "search from the near view makes the smallest available pitch change");
    Require(NextPickupView(views, {1820}, 1710, 1820) == 1710,
        "an unvisited near view remains the preferred depth recovery view");

    MobileBaseAlignmentConfig base;
    base.enabled = true;
    base.x_tolerance = 0.035f;
    base.y_tolerance = 0.15f;
    base.max_align_attempts = 6;
    auto command = PlanPickupApproach(base, 0.356f, 0.02f, 0, 0.0f);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        command.linear_x == 0.15f && command.angular_z == 0.0f &&
        command.target_distance_m == kPickupMaximumStepM,
        "far target should request one limited forward step");
    command = PlanPickupApproach(base, 0.5229f, -0.0844f, 3, 0.13f);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE,
        "a stable -8.4 cm observation is within the configured 15 cm lane");
    command = PlanPickupApproach(base, 0.321f, 0.0f, 0, 0.0f);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        std::abs(command.target_distance_m - 0.046f) < 1e-5f,
        "odometry supports a step shorter than the nominal timed pulse");
    command = PlanPickupApproach(base, 0.409f, 0.0f, 1, 0.06f, 0.10f);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        command.target_distance_m < 0.04f,
        "a later step must stay within the approved travel");
    Require(PlanPickupApproach(base, 0.3326f, -0.037f, 1, 0.1264f, 0.194f, 0.0715f).type ==
        MobileBaseAlignmentCommand::Type::NONE,
        "a 12.64 cm step with 7.15 cm braking travel leaves no safe second step in 19.4 cm");
    constexpr float traveled_m = 0.114563f;
    constexpr float brake_travel_m = traveled_m - 0.0537f;
    Require(PlanPickupApproach(base, 0.383f, -0.029f, 1, traveled_m, 0.164f,
                                brake_travel_m).type == MobileBaseAlignmentCommand::Type::NONE,
        "the first route approval cannot cover the next step and braking travel");
    const float extended_limit_m = traveled_m + 0.118f;
    command = PlanPickupApproach(base, 0.383f, -0.029f, 1, traveled_m, extended_limit_m,
                                brake_travel_m);
    const float estimated_stop_x = 0.383f - command.target_distance_m - brake_travel_m;
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        traveled_m + command.target_distance_m + brake_travel_m <= extended_limit_m + 1e-5f &&
        estimated_stop_x >= 0.240f && estimated_stop_x <= 0.310f,
        "after a fresh route approval, the measured braking reserve allows a second step");

    constexpr float first_target_x = 0.347f;
    constexpr float initial_braking = 0.075f;
    constexpr float far_target_x = 0.583f;
    const float target_route_limit = PickupRouteTravelLimit(
        base, far_target_x, 0.0f, kPickupMaximumStepM, initial_braking, false);
    Require(std::abs(target_route_limit - 0.318f) < 1e-5f &&
            target_route_limit > base.max_total_travel_m,
        "58.3 cm target gets a route to the grasp zone rather than a fixed 24 cm budget");
    const auto target_route_step = PlanPickupApproach(
        base, far_target_x, -0.047f, 0, 0.0f, target_route_limit, initial_braking, false);
    Require(target_route_step.type == MobileBaseAlignmentCommand::Type::DRIVE &&
            target_route_step.target_distance_m <= kPickupMaximumStepM,
        "the target-based route starts with a bounded forward step");
    Require(PlanPickupApproach(base, 0.340f, -0.047f, 3, 0.25f,
                                target_route_limit, initial_braking, false).type ==
            MobileBaseAlignmentCommand::Type::NONE,
        "target-based routing cannot spend the remaining braking reserve");
    Require(PlanPickupApproach(base, far_target_x, -0.047f, 0, 0.0f,
                                std::nullopt, initial_braking, false).type ==
            MobileBaseAlignmentCommand::Type::NONE,
        "target-based routing requires a finite route limit before sending any step");

    Require(PlanPickupApproach(base, first_target_x, -0.029f, 0, 0.0f, 0.082f,
                                initial_braking).type == MobileBaseAlignmentCommand::Type::NONE,
        "the old approval cannot cover the first step with a braking reserve");
    command = PlanPickupApproach(base, first_target_x, -0.029f, 0, 0.0f, std::nullopt,
                                initial_braking);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        std::abs(command.target_distance_m - 0.025f) < 1e-5f,
        "a target at 34.7 cm must trigger braking at the minimum command distance");
    const float first_limit = PickupRouteTravelLimit(
        base, first_target_x, 0.0f, command.target_distance_m, initial_braking);
    command = PlanPickupApproach(base, first_target_x, -0.029f, 0, 0.0f, first_limit, initial_braking);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        command.target_distance_m + initial_braking <= first_limit &&
        first_target_x - first_limit >= 0.240f,
        "initial route approval covers braking without extending beyond the near boundary");
    constexpr float short_target_x = 0.339f;
    command = PlanPickupApproach(base, short_target_x, -0.004f, 0, 0.0f,
                                std::nullopt, initial_braking);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        std::abs(command.target_distance_m - 0.020f) < 1e-5f &&
        std::abs(command.linear_x - 0.12f) < 1e-5f,
        "a target at 33.9 cm needs a shorter, slower step with the full braking reserve");
    const float short_limit = PickupRouteTravelLimit(
        base, short_target_x, 0.0f, command.target_distance_m, initial_braking);
    command = PlanPickupApproach(base, short_target_x, -0.004f, 0, 0.0f,
                                short_limit, initial_braking);
    Require(command.type == MobileBaseAlignmentCommand::Type::DRIVE &&
        command.target_distance_m + initial_braking <= short_limit &&
        short_limit <= short_target_x - (base.target_x - base.x_tolerance),
        "short approach fits the confirmed route and keeps the near boundary");
    Require(PlanPickupApproach(base, 0.329f, 0.0f, 0, 0.0f, std::nullopt,
                                initial_braking).type == MobileBaseAlignmentCommand::Type::NONE,
        "do not start a pulse that cannot fit before the near boundary");
    for (auto point : {std::array<float, 2>{0.27f, 0.0f}, {0.20f, 0.0f}, {0.40f, 0.151f}}) {
        Require(PlanPickupApproach(base, point[0], point[1], 0, 0.0f).type ==
            MobileBaseAlignmentCommand::Type::NONE, "near or sideways target moved the chassis");
    }
    Require(PlanPickupApproach(base, 0.45f, 0.0f, 0, 0.23f).type ==
        MobileBaseAlignmentCommand::Type::NONE, "exceeded travel budget");
    Require(PlanPickupApproach(base, 0.45f, 0.0f, base.max_align_attempts, 0.0f).type ==
        MobileBaseAlignmentCommand::Type::NONE, "exceeded attempt budget");
    Require(PlanPickupApproach(base, 0.45f, 0.0f, base.max_align_attempts, 0.0f).reason ==
        "forward approach attempt limit reached", "diagnose an exhausted attempt budget");
    Require(PlanPickupApproach(base, 0.45f, 0.0f, 0, base.max_total_travel_m).reason ==
        "cumulative forward travel limit reached", "diagnose an exhausted travel budget");
    base.enabled = false;
    command = PlanPickupApproach(base, 0.356f, 0.02f, 0, 0.0f);
    Require(command.type == MobileBaseAlignmentCommand::Type::NONE &&
        command.reason.find("mobile_base.enabled is false") != std::string::npos,
        "explain why a distant target cannot be approached with the base disabled");
}

void TestContinuedApproachAfterStop() {
    MobileBaseAlignmentConfig base;
    base.enabled = true;
    base.x_tolerance = 0.035f;
    base.max_align_attempts = 6;
    constexpr float brake = 0.075f;
    float x = 0.600f;
    float traveled = 0.0f;
    float limit = PickupRouteTravelLimit(base, x, traveled, kPickupMaximumStepM, brake, false);
    MobileBaseMotionReport stopped;
    stopped.odometry_available = true;
    stopped.motion_confirmed = true;
    // First two stops reproduce the 60.0 -> 51.4 -> 42.4 cm K3 capture.
    const float positions[] = {0.514f, 0.424f, 0.340f};
    const float odometry[] = {0.1082f, 0.1060f, 0.1010f};
    for (int i = 0; i < 3; ++i) {
        traveled += odometry[i];
        stopped.forward_m = odometry[i];
        stopped.translation_m = odometry[i];
        const float visual_limit = PickupRouteTravelLimit(base, positions[i], traveled,
                                                            kPickupMaximumStepM, brake, false);
        const auto updated = ReconcilePickupTravelLimit(limit, visual_limit, x - positions[i],
                                                        base.min_progress_floor_m, stopped);
        Require(updated && *updated <= visual_limit && *updated <= limit + odometry[i], "preserve the near boundary after every stop");
        const auto next = PlanPickupApproach(base, positions[i], -0.060f, i + 1,
                                            traveled, updated, brake, false);
        Require(next.type == MobileBaseAlignmentCommand::Type::DRIVE &&
                next.target_distance_m > 0.0f && next.target_distance_m <= kPickupMaximumStepM &&
                traveled + next.target_distance_m + brake <= *updated + 1e-5f,
                "allow another braked step at the measured far positions");
        limit = *updated;
        x = positions[i];
    }
    Require(PlanPickupApproach(base, 0.290f, -0.060f, 4, traveled,
                                limit, brake, false).type == MobileBaseAlignmentCommand::Type::NONE,
            "keep the chassis stopped when the target is in the grasp zone");
    for (float progress : {0.0f, -0.01f, std::numeric_limits<float>::quiet_NaN()}) {
        Require(!ReconcilePickupTravelLimit(limit, limit + 0.1f, progress,
                                            base.min_progress_floor_m, stopped),
                "unconfirmed visual progress cannot renew the route");
    }
    stopped.motion_confirmed = false;
    Require(!ReconcilePickupTravelLimit(limit, limit + 0.1f, 0.08f, base.min_progress_floor_m, stopped),
            "unconfirmed odometry cannot renew the route");
}

void TestPickupTurn() {
    MobileBaseAlignmentConfig base;
    base.enabled = true;
    base.y_tolerance = 0.15f;
    base.max_align_attempts = 6;
    const auto plan = [&](float y, PickupTurnHistory history = {}) {
        return PlanPickupTurn(base, 0.394f, y, 0, history);
    };
    using Type = MobileBaseAlignmentCommand::Type;
    const auto left = plan(0.197f);
    const auto right = plan(-0.197f);
    Require(left.type == Type::ROTATE && right.type == Type::ROTATE && left.linear_x == 0.0f &&
            left.angular_z > 0.0f && right.angular_z == -left.angular_z &&
            left.duration_ms == right.duration_ms && left.duration_ms * left.angular_z / 1000 <= 0.35f,
            "mirrored observations should produce opposite bounded turns in place");
    for (float side : {1.0f, -1.0f}) {
        const PickupTurnHistory first{side * 0.192f, std::nullopt};
        const PickupTurnHistory second{side * 0.182f, side * 0.192f};
        const auto third = PlanPickupTurn(base, 0.398f, side * 0.181f, 2, second);
        Require(third.type == Type::ROTATE && third.angular_z * side > 0.0f &&
                third.duration_ms == 436 && std::abs(third.angular_z) == left.angular_z,
                "19.2 -> 18.2 -> 18.1 cm warrants a longer turn at the same speed");
        const auto fast = plan(side * 0.16f, first);
        Require(fast.duration_ms == left.duration_ms, "normal progress keeps the short turn");
        const auto distant = PlanPickupTurn(base, 1.2f, side * 0.19f, 1, first);
        const float yaw = distant.angular_z * distant.duration_ms / 1000.0f;
        const float after_y = side * 0.19f * std::cos(yaw) - 1.2f * std::sin(yaw);
        Require(std::abs(after_y) < base.y_tolerance, "nominal turn must stay inside the opposite lane edge");
        Require(plan(side * 0.192f, first).type == Type::ROTATE &&
                plan(side * 0.181f, {side * 0.181f, side * 0.182f}).type == Type::NONE,
                "allow one small step but stop after two without enough visual progress");
        Require(plan(side * 0.205f, first).type == Type::NONE &&
                plan(-side * 0.19f, first).type == Type::NONE &&
                plan(side * 0.14f, second).type == Type::NONE,
                "stop on regression, crossing to the opposite side, or entering the lane");
    }
    Require(plan(0.15f).type == Type::NONE &&
            PlanPickupTurn(base, 0.20f, 0.197f, 0, {}).type == Type::NONE &&
            PlanPickupTurn(base, 0.394f, 0.197f, base.max_align_attempts, {}).type == Type::NONE,
            "in-lane, too-close and exhausted routes must not turn");
    const auto automatic = PlanPickupTurn(base, 0.397f, 0.181f, 0, {}, 1.65f);
    Require(automatic.angular_z == 1.65f && automatic.duration_ms == 211 &&
            plan(0.197f).angular_z == 1.2f,
            "pickup speed override should shorten the turn without changing the base speed");
    base.angular_speed = 2.0f;
    const auto stronger = plan(0.197f);
    Require(stronger.angular_z == 2.0f && stronger.duration_ms < left.duration_ms &&
            stronger.angular_z * stronger.duration_ms <= 350.0f,
            "configured turn speed should shorten the pulse within the same angle budget");
    base.max_angular = 1.5f;
    Require(plan(-0.197f).angular_z == -1.5f, "respect chassis angular limit");
    base.left_wheel_gain = 1.5f;
    base.max_speed = 0.12f;
    Require(plan(0.197f).angular_z * base.wheel_base * base.left_wheel_gain * 0.5f <= 0.12001f,
            "limit the faster wheel after gain compensation");
    base.wheel_base = 0;
    Require(plan(0.197f).type == Type::NONE, "invalid wheel separation must block the turn");
    MobileBaseMotionReport report;
    report.odometry_available = report.motion_confirmed = true;
    report.yaw_rad = 0.09f;
    Require(ConfirmPickupTurn(left, report) && !ConfirmPickupTurn(right, report), "check actual turn direction");
    report.yaw_rad = 0.71f;
    Require(!ConfirmPickupTurn(left, report), "reject excessive measured rotation even on extended turns");
    report.yaw_rad = 0.09f;
    report.translation_m = 0.05f;
    Require(!ConfirmPickupTurn(left, report), "stop on unexpected translation during a turn");
    report.translation_m = 0.0f;
    report.motion_confirmed = false;
    Require(!ConfirmPickupTurn(left, report), "stop on unconfirmed wheel motion");
}

void TestScanGeometry() {
    std::vector<float> full_scan(360, std::numeric_limits<float>::infinity());
    const auto clear = [&]() { return PickupScanClear(
        full_scan, -kPi, kAngleStep, 0.05f, 4.0f, 0.16f, 0.26f); };
    Require(clear(), "full clear scan must pass");
    full_scan[180] = 0.23f;
    Require(!clear(), "forward obstacle must block");
    full_scan[180] = 0.4f;
    full_scan[0] = 0.1f;
    Require(clear(), "distant or rear point must not block a straight step");
    std::fill(full_scan.begin() + 177, full_scan.begin() + 184,
                std::numeric_limits<float>::quiet_NaN());
    Require(!clear(), "unknown forward sector must block");
    Require(!PickupScanClear(std::vector<float>(120, 3.0f), -1.0f, kAngleStep,
                            0.05f, 4.0f, 0.16f, 0.26f),
            "missing near-side observation must block");
}

#ifdef ENABLE_PICKUP_ROS_SCAN
void TestScanFreshness() {
    auto context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions publisher_options;
    publisher_options.auto_initialize_logging(false);
    context->init(0, nullptr, publisher_options);
    auto node = std::make_shared<rclcpp::Node>(
        "pickup_scan_test_publisher", rclcpp::NodeOptions().context(context));
    MobilePickupConfig config;
    config.scan_topic = "/linksee_pickup_test_" + std::to_string(getpid());
    config.scan_frame = "front_laser";
    config.scan_half_width_m = 0.16f;
    config.scan_front_margin_m = 0.2f;
    auto publisher = node->create_publisher<sensor_msgs::msg::LaserScan>(
        config.scan_topic, rclcpp::SensorDataQoS());
    perceptive_grasp::PickupScanGuard guard(config);
    Require(!guard.Clear(0.06f), "missing scan must block");
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = -kPi;
    scan.angle_increment = kAngleStep;
    scan.range_min = 0.05f;
    scan.range_max = 4.0f;
    scan.ranges.assign(360, std::numeric_limits<float>::infinity());
    scan.header.frame_id = config.scan_frame;
    for (int attempt = 0; attempt < 100 && !guard.Clear(0.06f); ++attempt) {
        scan.header.stamp = node->now();
        publisher->publish(scan);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    Require(guard.Clear(0.06f), "fresh, correctly framed scan must pass");
    scan.ranges[180] = 0.15f;
    for (int attempt = 0; attempt < 10; ++attempt) {
        scan.header.stamp = node->now();
        publisher->publish(scan);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    Require(!guard.Clear(0.06f), "current obstacle must block");
    scan.ranges[180] = std::numeric_limits<float>::infinity();
    scan.header.stamp = node->now();
    publisher->publish(scan);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    Require(!guard.Clear(0.06f), "expired scan must block");
    scan.header.frame_id = "wrong_frame";
    scan.header.stamp = node->now();
    publisher->publish(scan);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    Require(!guard.Clear(0.06f), "unexpected scan frame must block");
    context->shutdown("test finished");
}
#endif
}  // namespace

int main() {
    TestDecisions();
    TestContinuedApproachAfterStop();
    TestPickupTurn();
    TestScanGeometry();
#ifdef ENABLE_PICKUP_ROS_SCAN
    TestScanFreshness();
#endif
    return 0;
}
