/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mobile_base_alignment_test.cpp
 * @brief Unit tests for chassis-assisted target alignment.
 */

#include "mobile_base_controller.h"
#include "mobile_pickup.h"

#include <cassert>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <unistd.h>

#include "grasp_executor.h"

namespace {

using perceptive_grasp::MobileBaseAlignmentCommand;
using perceptive_grasp::MobileBaseAlignmentConfig;
using perceptive_grasp::MeasureMobileBaseAlignmentProgress;
using perceptive_grasp::MobileBaseMotionReport;
using perceptive_grasp::MobileBaseOdometry;
using perceptive_grasp::PlanMobileBaseAlignment;
using perceptive_grasp::RequiredMobileBaseAlignmentProgress;
using perceptive_grasp::EvaluateMobileBaseMotion;
using perceptive_grasp::IsMobileBaseDirectionReversal;

bool Near(float lhs, float rhs) {
    return std::fabs(lhs - rhs) < 1e-5f;
}

bool NearMs(int lhs, int rhs) {
    return std::abs(lhs - rhs) <= 1;
}

MobileBaseAlignmentConfig TestConfig() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    config.target_x = 0.30f;
    config.x_tolerance = 0.05f;
    config.x_hysteresis = 0.0f;
    config.y_tolerance = 0.08f;
    config.y_hysteresis = 0.0f;
    config.max_step_m = 0.12f;
    config.linear_speed = 0.20f;
    config.angular_speed = 0.25f;
    config.yaw_gain = 1.0f;
    config.min_cmd_duration_ms = 200;
    config.min_rotation_duration_ms = 200;
    config.max_cmd_duration_ms = 1500;
    config.max_align_attempts = 3;
    return config;
}

void TestDefaultComfortRangeMatchesLinkseeChassisPrecision() {
    const MobileBaseAlignmentConfig config;
    assert(Near(config.target_x, 0.275f));
    assert(Near(config.x_tolerance, 0.050f));
    assert(Near(config.x_hysteresis, 0.005f));
    assert(Near(config.yaw_gain, 8.0f));
    assert(config.min_cmd_duration_ms == 350);
    assert(Near(config.min_progress_ratio, 0.15f));
    assert(config.min_rotation_duration_ms == 1000);
    assert(Near(config.y_hysteresis, 0.025f));
    assert(Near(config.min_progress_floor_m, 0.003f));
    assert(Near(config.max_visual_regression_m, 0.010f));
    assert(Near(config.odom_min_translation_m, 0.003f));
    assert(Near(config.odom_min_rotation_rad, 0.010f));
    assert(Near(config.odom_min_command_ratio, 0.05f));
    assert(config.max_direction_reversals == 1);
    assert(config.max_align_attempts == 2);
}

void TestLongitudinalNoiseDoesNotTriggerMinimumDrivePulse() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    const float base_point[3] = {0.3045f, 0.0f, 0.05f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
}

void TestNoMotionWhenTargetIsComfortable() {
    auto config = TestConfig();
    const float base_point[3] = {0.31f, 0.02f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
    assert(!command.max_attempts_reached);
}

void TestNoMotionForReachableSmallLateralOffset() {
    auto config = TestConfig();
    const float base_point[3] = {0.258f, 0.060f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
    assert(!command.max_attempts_reached);
}

void TestDriveForwardWhenTargetIsTooFar() {
    auto config = TestConfig();
    const float base_point[3] = {0.55f, 0.01f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::DRIVE);
    assert(Near(command.linear_x, config.linear_speed));
    assert(Near(command.angular_z, 0.0f));
    assert(NearMs(command.duration_ms, 600));
}

void TestDriveBackwardWhenTargetIsTooClose() {
    auto config = TestConfig();
    const float base_point[3] = {0.18f, 0.0f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::DRIVE);
    assert(Near(command.linear_x, -config.linear_speed));
    assert(Near(command.angular_z, 0.0f));
    assert(NearMs(command.duration_ms, 350));
}

void TestShortDriveStaysAboveLinkseeMotorDeadZone() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    config.target_x = 0.294f;
    config.x_tolerance = 0.005f;
    const float base_point[3] = {0.269f, 0.0f, 0.05f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::DRIVE);
    assert(command.linear_x < 0.0f);
    assert(Near(std::fabs(command.linear_x), 0.15f));
    assert(command.duration_ms == config.min_cmd_duration_ms);
    const float commanded_distance = std::fabs(command.linear_x) *
        static_cast<float>(command.duration_ms) / 1000.0f;
    assert(commanded_distance >= 0.050f);
    assert(commanded_distance <= 0.055f);
}

void TestDriveCorrectsOnlyToComfortBoundary() {
    auto config = TestConfig();
    config.min_cmd_duration_ms = 200;
    const float base_point[3] = {0.36f, 0.0f, 0.05f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::DRIVE);
    assert(Near(command.linear_x, 0.15f));
    assert(command.duration_ms == 200);
}

void TestRotateCounterClockwiseWhenTargetIsLeft() {
    auto config = TestConfig();
    const float base_point[3] = {0.55f, 0.12f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::ROTATE);
    assert(Near(command.linear_x, 0.0f));
    assert(Near(command.angular_z, config.angular_speed));
    assert(NearMs(command.duration_ms, 288));
}

void TestRotateClockwiseWhenTargetIsRight() {
    auto config = TestConfig();
    const float base_point[3] = {0.55f, -0.12f, 0.05f};

    auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::ROTATE);
    assert(Near(command.linear_x, 0.0f));
    assert(Near(command.angular_z, -config.angular_speed));
    assert(NearMs(command.duration_ms, 288));
}

void TestRotationUsesMinimumAngleForCurrentTargetGeometry() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    config.yaw_gain = 1.0f;
    config.min_rotation_duration_ms = config.min_cmd_duration_ms;
    const float base_point[3] = {0.299f, 0.180f, 0.0f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::ROTATE);
    assert(command.duration_ms == config.min_cmd_duration_ms);
    const float yaw = command.angular_z *
        static_cast<float>(command.duration_ms) / 1000.0f;
    const float aligned_y = -base_point[0] * std::sin(yaw) +
        base_point[1] * std::cos(yaw);
    assert(std::fabs(aligned_y) <= config.y_tolerance);
}

void TestDefaultRotationCompensatesMeasuredChassisResponse() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    const float base_point[3] = {0.253535f, 0.193781f, 0.0f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::ROTATE);
    assert(Near(command.angular_z, config.angular_speed));
    assert(command.duration_ms == config.min_rotation_duration_ms);
}

void TestMeasuredRotationProgressPassesDefaultRequirement() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::ROTATE;
    const float previous[3] = {0.240984f, 0.198003f, 0.0f};

    const float required =
        RequiredMobileBaseAlignmentProgress(config, previous, command);

    assert(Near(required, 0.00345045f));
    assert(0.00894652f > required);
}

void TestSmallMeasuredProgressPassesNoiseFloor() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::ROTATE;
    const float previous[3] = {0.269916f, 0.184650f, 0.0f};

    const float required =
        RequiredMobileBaseAlignmentProgress(config, previous, command);

    assert(Near(required, 0.003f));
    assert(0.00405228f > required);
}

void TestBoundaryNoiseDoesNotTriggerLateralCorrection() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    const float base_point[3] = {0.281835f, 0.160019f, 0.0f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 1);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
    assert(command.reason == "target in comfortable range");
}

void TestMeasuredResidualIsInsideStableBoundary() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    const float base_point[3] = {0.277748f, 0.170733f, 0.0f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 1);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
}

void TestTargetOutsideStableBoundaryStillRotates() {
    MobileBaseAlignmentConfig config;
    config.enabled = true;
    const float base_point[3] = {0.281835f, 0.176774f, 0.0f};

    const auto command = PlanMobileBaseAlignment(config, base_point, 0);

    assert(command.type == MobileBaseAlignmentCommand::Type::ROTATE);
    assert(command.duration_ms == config.min_rotation_duration_ms);
}

void TestStopsAligningAfterMaxAttempts() {
    auto config = TestConfig();
    const float base_point[3] = {0.55f, 0.12f, 0.05f};

    auto command = PlanMobileBaseAlignment(
        config, base_point, config.max_align_attempts);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
    assert(command.max_attempts_reached);
}

void TestComfortableTargetWinsAtMaxAttempts() {
    auto config = TestConfig();
    const float base_point[3] = {0.32f, 0.01f, 0.05f};

    auto command = PlanMobileBaseAlignment(
        config, base_point, config.max_align_attempts);

    assert(command.type == MobileBaseAlignmentCommand::Type::NONE);
    assert(!command.max_attempts_reached);
}

void TestMeasuresForwardVisualProgress() {
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = 0.2f;
    const float previous[3] = {0.52f, 0.0f, 0.0f};
    const float current[3] = {0.44f, 0.0f, 0.0f};
    assert(Near(MeasureMobileBaseAlignmentProgress(
                    previous, current, command),
                0.08f));
}

void TestMeasuresBackwardVisualProgress() {
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = -0.2f;
    const float previous[3] = {0.18f, 0.0f, 0.0f};
    const float current[3] = {0.24f, 0.0f, 0.0f};
    assert(Near(MeasureMobileBaseAlignmentProgress(
                    previous, current, command),
                0.06f));
}

void TestShortCorrectionUsesScaledProgressRequirement() {
    auto config = TestConfig();
    config.min_progress_m = 0.02f;
    config.min_progress_ratio = 0.25f;
    config.min_progress_floor_m = 0.005f;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = -0.2f;
    command.duration_ms = 210;
    const float previous[3] = {0.258f, 0.0f, 0.0f};
    assert(Near(RequiredMobileBaseAlignmentProgress(
                    config, previous, command),
                0.0105f));
}

void TestLargeCorrectionKeepsFullProgressRequirement() {
    auto config = TestConfig();
    config.min_progress_m = 0.02f;
    config.min_progress_ratio = 0.25f;
    config.min_progress_floor_m = 0.005f;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = 0.2f;
    command.duration_ms = 600;
    const float previous[3] = {0.52f, 0.0f, 0.0f};
    assert(Near(RequiredMobileBaseAlignmentProgress(
                    config, previous, command),
                0.02f));
}

void TestOdometryConfirmsForwardDrive() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = 0.2f;
    command.duration_ms = 500;
    const MobileBaseOdometry before{1.0f, 2.0f, 0.0f};
    const MobileBaseOdometry after{1.08f, 2.0f, 0.0f};

    const MobileBaseMotionReport report = EvaluateMobileBaseMotion(
        config, command, before, after);

    assert(report.odometry_available);
    assert(report.motion_confirmed);
    assert(Near(report.forward_m, 0.08f));
    assert(Near(report.translation_m, 0.08f));
    assert(Near(report.signed_progress, 0.08f));
    assert(Near(report.required_progress, 0.005f));
}

void TestOdometryRejectsOppositeDriveDirection() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = -0.2f;
    command.duration_ms = 500;
    const MobileBaseOdometry before{0.0f, 0.0f, 0.0f};
    const MobileBaseOdometry after{0.04f, 0.0f, 0.0f};

    const MobileBaseMotionReport report = EvaluateMobileBaseMotion(
        config, command, before, after);

    assert(report.odometry_available);
    assert(!report.motion_confirmed);
    assert(Near(report.signed_progress, -0.04f));
}

void TestOdometryConfirmsWrappedRotation() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::ROTATE;
    command.angular_z = 1.2f;
    command.duration_ms = 500;
    const MobileBaseOdometry before{0.0f, 0.0f, 3.10f};
    const MobileBaseOdometry after{0.0f, 0.0f, -3.08f};

    const MobileBaseMotionReport report = EvaluateMobileBaseMotion(
        config, command, before, after);

    assert(report.odometry_available);
    assert(report.motion_confirmed);
    assert(report.yaw_rad > 0.10f);
    assert(report.yaw_rad < 0.11f);
}

void TestMissingOdometryFallsBackToVisualConfirmation() {
    const MobileBaseAlignmentConfig config;
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = 0.2f;
    command.duration_ms = 500;

    const MobileBaseMotionReport report = EvaluateMobileBaseMotion(
        config, command, std::nullopt, std::nullopt);

    assert(!report.odometry_available);
    assert(!report.motion_confirmed);
    assert(report.detail.find("visual confirmation") != std::string::npos);
}

void TestDetectsRepeatedAxisDirectionReversal() {
    MobileBaseAlignmentCommand forward;
    forward.type = MobileBaseAlignmentCommand::Type::DRIVE;
    forward.linear_x = 0.2f;
    MobileBaseAlignmentCommand backward = forward;
    backward.linear_x = -0.2f;
    MobileBaseAlignmentCommand rotate;
    rotate.type = MobileBaseAlignmentCommand::Type::ROTATE;
    rotate.angular_z = 1.2f;

    assert(IsMobileBaseDirectionReversal(forward, backward));
    assert(!IsMobileBaseDirectionReversal(forward, rotate));
    assert(!IsMobileBaseDirectionReversal(forward, forward));
}

enum class GuardedDriveCase {
    Distance, CoastAfterBrake, Stalled, ClearanceLost, YawDeviation, InvalidStop, OneStopSample,
    PickupLeft, PickupRight
};

void TestGuardedDrive(GuardedDriveCase test_case) {
    using std::chrono_literals::operator""ms;
    const int terminal = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (terminal < 0 || grantpt(terminal) || unlockpt(terminal)) {
        throw std::runtime_error("could not create fake chassis serial port");
    }
    auto config = TestConfig();
    const bool left = test_case == GuardedDriveCase::PickupLeft;
    const bool turning = left || test_case == GuardedDriveCase::PickupRight;
    if (turning) {
        config.angular_speed = 1.2f;
        config.y_tolerance = 0.15f;
    }
    config.dev_path = ptsname(terminal);
    config.settle_ms = 250;
    perceptive_grasp::MobileBaseController controller(config);
    const bool initialized = controller.Init();
    const bool distance_control = test_case == GuardedDriveCase::Distance ||
        test_case == GuardedDriveCase::CoastAfterBrake || test_case == GuardedDriveCase::Stalled ||
        test_case == GuardedDriveCase::YawDeviation;
    std::atomic<bool> finish{false};
    std::atomic<bool> drove{false};
    std::atomic<bool> braked{false};
    std::atomic<bool> drove_after_brake{false};
    std::thread uart([&]() {
        std::string incoming;
        bool moving = false;
        bool sent_single_stop_sample = false;
        std::chrono::steady_clock::time_point braked_at;
        while (!finish.load()) {
            std::string_view feedback = "imu;0.0,0,0;0.0,0,0\n";
            const bool coasting = test_case == GuardedDriveCase::CoastAfterBrake && braked.load() &&
                std::chrono::steady_clock::now() - braked_at < 240ms;
            if ((moving && test_case != GuardedDriveCase::Stalled) || coasting) {
                feedback = test_case == GuardedDriveCase::YawDeviation
                    ? "imu;0.71,1,0;0.35,1,0\n" : "imu;0.71,1,0;0.71,1,0\n";
                if (turning) feedback = left ? "imu;0.52,2,0;0.52,1,0\n" : "imu;0.52,1,0;0.52,2,0\n";
            } else if (braked.load()) {
                if (test_case == GuardedDriveCase::InvalidStop) {
                    // The status says stop but the left wheel still reports nonzero speed.
                    feedback = "imu;0.71,0,0;0.0,0,0\n";
                } else if (test_case == GuardedDriveCase::OneStopSample) {
                    if (sent_single_stop_sample) feedback = {};
                    sent_single_stop_sample = true;
                }
            }
            if (!feedback.empty() && write(terminal, feedback.data(), feedback.size()) < 0 &&
                errno != EAGAIN && errno != EINTR) return;
            char buffer[256]{};
            const auto bytes = read(terminal, buffer, sizeof(buffer));
            if (bytes > 0) incoming.append(buffer, static_cast<std::size_t>(bytes));
            for (auto newline = incoming.find('\n'); newline != std::string::npos;
                newline = incoming.find('\n')) {
                const std::string command = incoming.substr(0, newline);
                incoming.erase(0, newline + 1);
                const auto separator = command.find(';');
                if (separator == std::string::npos || separator + 1 >= command.size()) continue;
                const bool expected_motion = turning
                    ? command == (left ? "2,0.52;1,0.52" : "1,0.52;2,0.52")
                    : command.front() == '1' && command[separator + 1] == '1';
                if (expected_motion) {
                    if (braked.load()) drove_after_brake.store(true);
                    moving = true;
                    drove.store(true);
                }
                if (drove.load() && command == "0,0.00;0,0.00") {
                    if (!braked.load()) braked_at = std::chrono::steady_clock::now();
                    moving = false;
                    braked.store(true);
                }
            }
            std::this_thread::sleep_for(10ms);
        }
    });
    std::this_thread::sleep_for(220ms);
    MobileBaseAlignmentCommand command;
    command.type = MobileBaseAlignmentCommand::Type::DRIVE;
    command.linear_x = 0.15f;
    command.duration_ms = distance_control && test_case != GuardedDriveCase::Stalled ? 1500 : 400;
    command.target_distance_m = distance_control ? 0.06f : 0.0f;
    const float target_y = left ? 0.197f : -0.197f;
    if (turning) command = perceptive_grasp::PlanPickupTurn(config, 0.394f, target_y, 0, {});
    const auto result = controller.Execute(command, [&]() { return turning || distance_control || !drove.load(); });
    const auto report = controller.LastMotionReport();
    const bool expect_unconfirmed = test_case == GuardedDriveCase::InvalidStop ||
        test_case == GuardedDriveCase::OneStopSample;
    const bool retry_refused = !expect_unconfirmed ||
        controller.Execute(command, []() { return true; }) == perceptive_grasp::GraspResult::MOVE_FAILED;
    for (int wait = 0; wait < 30 && !braked.load(); ++wait) {
        std::this_thread::sleep_for(10ms);
    }
    finish.store(true);
    uart.join();
    close(terminal);
    if (!initialized || !drove.load() || !braked.load() || drove_after_brake.load()) {
        throw std::runtime_error("guarded drive must start and send no movement frames after braking");
    }
    if (turning) {
        if (result != perceptive_grasp::GraspResult::SUCCESS || !perceptive_grasp::ConfirmPickupTurn(command, report)) {
            throw std::runtime_error("pickup turn must brake and confirm the requested yaw direction");
        }
        // Observe the same stationary target in the robot frame after the measured turn.
        const float next_x = 0.394f * std::cos(report.yaw_rad) + target_y * std::sin(report.yaw_rad);
        const float next_y = target_y * std::cos(report.yaw_rad) - 0.394f * std::sin(report.yaw_rad);
        if (perceptive_grasp::PlanPickupTurn(config, next_x, next_y, 1, {target_y, std::nullopt}).type !=
                MobileBaseAlignmentCommand::Type::NONE ||
            perceptive_grasp::PlanPickupApproach(config, next_x, next_y, 1, 0.0f).type !=
                MobileBaseAlignmentCommand::Type::DRIVE) {
            throw std::runtime_error("once the observed target is aligned, the forward approach must be available");
        }
    } else if (test_case == GuardedDriveCase::Distance) {
        if (result != perceptive_grasp::GraspResult::SUCCESS || !report.motion_confirmed ||
            !Near(report.commanded_motion, 0.06f) || std::abs(report.forward_m - 0.06f) > 0.015f) {
            throw std::runtime_error("distance-controlled drive must brake at the requested odometry distance");
        }
    } else if (test_case == GuardedDriveCase::CoastAfterBrake || test_case == GuardedDriveCase::Stalled) {
        const auto cause = test_case == GuardedDriveCase::CoastAfterBrake ? "overshot" : "stopped short";
        const auto trigger = test_case == GuardedDriveCase::CoastAfterBrake
            ? "brake_trigger=distance" : "brake_trigger=deadline";
        const bool coasted = test_case == GuardedDriveCase::CoastAfterBrake;
        if (result != perceptive_grasp::GraspResult::SUCCESS || report.motion_confirmed != coasted ||
            controller.HasUnconfirmedStop() || !report.odometry_available ||
            report.detail.find(cause) == std::string::npos || report.detail.find(trigger) == std::string::npos ||
            report.detail.find("target_m=0.0600 measured_m=") == std::string::npos ||
            report.detail.find("forward_before_brake_m=") == std::string::npos ||
            (coasted && report.braking_travel_m <= 0.02f)) {
            throw std::runtime_error("a confirmed stop must allow visual reassessment and report the distance error");
        }
    } else {
        const auto cause = test_case == GuardedDriveCase::YawDeviation
            ? "deviated from the forward step" : "clearance lost";
        const auto stop_status = expect_unconfirmed ? "CHASSIS STOP UNCONFIRMED"
                                                    : "stop confirmed by wheel feedback";
        if (result != perceptive_grasp::GraspResult::MOVE_FAILED ||
            report.detail.find(cause) == std::string::npos ||
            report.detail.find(stop_status) == std::string::npos ||
            controller.HasUnconfirmedStop() != expect_unconfirmed || !retry_refused) {
            throw std::runtime_error("guarded failure must report whether the chassis actually stopped");
        }
    }
}

}  // namespace

int main() {
    TestGuardedDrive(GuardedDriveCase::PickupLeft);
    TestGuardedDrive(GuardedDriveCase::PickupRight);
    TestDefaultComfortRangeMatchesLinkseeChassisPrecision();
    TestNoMotionWhenTargetIsComfortable();
    TestLongitudinalNoiseDoesNotTriggerMinimumDrivePulse();
    TestNoMotionForReachableSmallLateralOffset();
    TestDriveForwardWhenTargetIsTooFar();
    TestDriveBackwardWhenTargetIsTooClose();
    TestShortDriveStaysAboveLinkseeMotorDeadZone();
    TestDriveCorrectsOnlyToComfortBoundary();
    TestRotateCounterClockwiseWhenTargetIsLeft();
    TestRotateClockwiseWhenTargetIsRight();
    TestRotationUsesMinimumAngleForCurrentTargetGeometry();
    TestDefaultRotationCompensatesMeasuredChassisResponse();
    TestMeasuredRotationProgressPassesDefaultRequirement();
    TestSmallMeasuredProgressPassesNoiseFloor();
    TestBoundaryNoiseDoesNotTriggerLateralCorrection();
    TestMeasuredResidualIsInsideStableBoundary();
    TestTargetOutsideStableBoundaryStillRotates();
    TestStopsAligningAfterMaxAttempts();
    TestComfortableTargetWinsAtMaxAttempts();
    TestMeasuresForwardVisualProgress();
    TestMeasuresBackwardVisualProgress();
    TestShortCorrectionUsesScaledProgressRequirement();
    TestLargeCorrectionKeepsFullProgressRequirement();
    TestOdometryConfirmsForwardDrive();
    TestOdometryRejectsOppositeDriveDirection();
    TestOdometryConfirmsWrappedRotation();
    TestMissingOdometryFallsBackToVisualConfirmation();
    TestDetectsRepeatedAxisDirectionReversal();
    TestGuardedDrive(GuardedDriveCase::ClearanceLost);
    TestGuardedDrive(GuardedDriveCase::Distance);
    TestGuardedDrive(GuardedDriveCase::CoastAfterBrake);
    TestGuardedDrive(GuardedDriveCase::Stalled);
    TestGuardedDrive(GuardedDriveCase::YawDeviation);
    TestGuardedDrive(GuardedDriveCase::InvalidStop);
    TestGuardedDrive(GuardedDriveCase::OneStopSample);
    std::cout << "mobile_base_alignment_test passed" << std::endl;
    return 0;
}
