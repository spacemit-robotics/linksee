/*
* Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
* SPDX-License-Identifier: Apache-2.0
*
* @file mobile_base_controller.cpp
* @brief Chassis-assisted target alignment implementation.
*/

#include "mobile_base_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

#include "grasp_executor.h"

#ifdef HAVE_CHASSIS
#include <chassis.h>
#endif

namespace perceptive_grasp {

namespace {

// The linksee UART chassis remains in its motor dead zone below this command.
// Keep short corrections bounded by duration while using an effective speed.
constexpr float kMinimumEffectiveLinearSpeedMps = 0.15f;
constexpr float kPi = 3.14159265358979323846f;

float NormalizeAngle(float angle) {
    while (angle > kPi) angle -= 2.0f * kPi;
    while (angle < -kPi) angle += 2.0f * kPi;
    return angle;
}

int ClampDurationMs(int duration_ms, const MobileBaseAlignmentConfig& config) {
    return std::clamp(
        duration_ms, config.min_cmd_duration_ms, config.max_cmd_duration_ms);
}

int ClampRotationDurationMs(
    int duration_ms, const MobileBaseAlignmentConfig& config) {
    return std::clamp(duration_ms,
                    std::max(config.min_cmd_duration_ms,
                            config.min_rotation_duration_ms),
                    config.max_cmd_duration_ms);
}

#ifdef HAVE_CHASSIS
void FillCommonChassisConfig(chassis_config& chassis_config,
    const MobileBaseAlignmentConfig& config) {
    chassis_config.type = CHASSIS_TYPE_DIFF_2WD;
    chassis_config.wheel_diameter = config.wheel_diameter;
    chassis_config.wheel_base = config.wheel_base;
    chassis_config.wheel_track = config.wheel_track;
    // The UART differential driver scales the left wheel by this gain, which
    // compensates the measured asymmetry of the linksee chassis.
    chassis_config.left_wheel_gain = config.left_wheel_gain;
    chassis_config.max_speed = config.max_speed;
    chassis_config.max_angular = config.max_angular;
}

bool ReadOdom(chassis_dev* chassis, chassis_velocity_t& velocity,
    chassis_pose_t& pose) {
    return chassis_get_odom(chassis, &velocity, &pose) == CHASSIS_OK;
}

void PrintOdom(const char* label, const chassis_velocity_t& velocity,
    const chassis_pose_t& pose) {
    std::cout << "[MobileBase] Odom " << label
            << ": pose=(" << pose.x << ", " << pose.y
            << ", yaw=" << pose.yaw << ")"
            << " vel=(" << velocity.vx << ", " << velocity.vy
            << ", wz=" << velocity.wz << ")" << std::endl;
}
#endif

}  // namespace

MobileBaseAlignmentCommand PlanMobileBaseAlignment(
    const MobileBaseAlignmentConfig& config, const float base_point[3],
    int align_attempts) {
    MobileBaseAlignmentCommand command;
    if (!config.enabled) {
        command.reason = "mobile base disabled";
        return command;
    }
    const float x_error = base_point[0] - config.target_x;
    const float y_error = base_point[1];
    const float x_limit =
        config.x_tolerance + std::max(0.0f, config.x_hysteresis);
    const float y_limit =
        config.y_tolerance + std::max(0.0f, config.y_hysteresis);

    if (std::fabs(x_error) <= x_limit &&
        std::fabs(y_error) <= y_limit) {
        command.reason = "target in comfortable range";
        return command;
    }
    if (align_attempts >= config.max_align_attempts) {
        command.max_attempts_reached = true;
        command.reason = "max base alignment attempts reached";
        return command;
    }

    if (std::fabs(y_error) > y_limit) {
        const float target_range = std::hypot(base_point[0], y_error);
        const float target_angle = std::atan2(
            std::fabs(y_error), base_point[0]);
        const float allowed_angle = std::asin(std::clamp(
            y_limit / target_range, 0.0f, 1.0f));
        const float yaw_error = std::max(0.0f,
            target_angle - allowed_angle);
        const float yaw_gain = std::clamp(config.yaw_gain, 0.5f, 8.0f);
        const float yaw_delta = yaw_error * yaw_gain;
        command.type = MobileBaseAlignmentCommand::Type::ROTATE;
        command.linear_x = 0.0f;
        command.angular_z = std::copysign(config.angular_speed, y_error);
        command.duration_ms = ClampRotationDurationMs(
            static_cast<int>((yaw_delta / config.angular_speed) * 1000.0f),
            config);
        command.reason = "target lateral offset";
        return command;
    }

    if (std::fabs(x_error) > x_limit) {
        // Move only far enough to enter the comfortable range. Driving the
        // full error unnecessarily crosses the target when a minimum motor
        // pulse is longer than the remaining correction.
        const float correction_m = std::max(
            0.0f, std::fabs(x_error) - x_limit);
        const float step_m = std::min(correction_m, config.max_step_m);
        command.type = MobileBaseAlignmentCommand::Type::DRIVE;
        command.angular_z = 0.0f;
        command.duration_ms = ClampDurationMs(
            static_cast<int>((step_m / config.linear_speed) * 1000.0f),
            config);
        const float duration_s =
            static_cast<float>(command.duration_ms) / 1000.0f;
        const float distance_matched_speed = step_m / duration_s;
        const float minimum_speed = std::min(
            config.linear_speed, kMinimumEffectiveLinearSpeedMps);
        const float command_speed = std::clamp(
            distance_matched_speed, minimum_speed, config.linear_speed);
        command.linear_x = std::copysign(command_speed, x_error);
        command.reason = x_error > 0.0f ? "target too far"
                                        : "target too close";
        return command;
    }

    command.reason = "target in comfortable range";
    return command;
}

float MeasureMobileBaseAlignmentProgress(
    const float previous_base_point[3], const float current_base_point[3],
    const MobileBaseAlignmentCommand& previous_command) {
    if (previous_command.type == MobileBaseAlignmentCommand::Type::DRIVE) {
        const float direction = std::copysign(1.0f, previous_command.linear_x);
        return direction *
            (previous_base_point[0] - current_base_point[0]);
    }
    if (previous_command.type == MobileBaseAlignmentCommand::Type::ROTATE) {
        return std::fabs(previous_base_point[1]) -
            std::fabs(current_base_point[1]);
    }
    return 0.0f;
}

float RequiredMobileBaseAlignmentProgress(
    const MobileBaseAlignmentConfig& config,
    const float previous_base_point[3],
    const MobileBaseAlignmentCommand& previous_command) {
    float requested_correction_m = 0.0f;
    if (previous_command.type == MobileBaseAlignmentCommand::Type::DRIVE) {
        requested_correction_m =
            std::fabs(previous_command.linear_x) *
            static_cast<float>(previous_command.duration_ms) / 1000.0f;
    } else if (previous_command.type ==
            MobileBaseAlignmentCommand::Type::ROTATE) {
        const float y_limit =
            config.y_tolerance + std::max(0.0f, config.y_hysteresis);
        requested_correction_m = std::max(
            0.0f, std::fabs(previous_base_point[1]) - y_limit);
    }

    const float scaled =
        requested_correction_m * std::max(0.0f, config.min_progress_ratio);
    return std::clamp(scaled,
                    std::max(0.0f, config.min_progress_floor_m),
                    std::max(config.min_progress_floor_m,
                            config.min_progress_m));
}

MobileBaseMotionReport EvaluateMobileBaseMotion(
    const MobileBaseAlignmentConfig& config,
    const MobileBaseAlignmentCommand& command,
    const std::optional<MobileBaseOdometry>& before,
    const std::optional<MobileBaseOdometry>& after) {
    MobileBaseMotionReport report;
    if (command.type == MobileBaseAlignmentCommand::Type::NONE) {
        report.motion_confirmed = true;
        report.detail = "no chassis motion requested";
        return report;
    }

    const float duration_s =
        static_cast<float>(command.duration_ms) / 1000.0f;
    report.commanded_motion =
        command.type == MobileBaseAlignmentCommand::Type::DRIVE
        ? (command.target_distance_m > 0.0f ? command.target_distance_m
                                            : std::fabs(command.linear_x) * duration_s)
        : std::fabs(command.angular_z) * duration_s;

    if (!before.has_value() || !after.has_value()) {
        report.detail =
            "odometry unavailable; waiting for visual confirmation";
        return report;
    }

    report.odometry_available = true;
    const float delta_x = after->x - before->x;
    const float delta_y = after->y - before->y;
    const float cos_yaw = std::cos(before->yaw);
    const float sin_yaw = std::sin(before->yaw);
    report.forward_m = cos_yaw * delta_x + sin_yaw * delta_y;
    report.lateral_m = -sin_yaw * delta_x + cos_yaw * delta_y;
    report.translation_m = std::hypot(delta_x, delta_y);
    report.yaw_rad = NormalizeAngle(after->yaw - before->yaw);

    const float command_ratio =
        std::max(0.0f, config.odom_min_command_ratio);
    if (command.type == MobileBaseAlignmentCommand::Type::DRIVE) {
        report.signed_progress =
            report.forward_m *
            std::copysign(1.0f, command.linear_x);
        report.required_progress = std::max(
            std::max(0.0f, config.odom_min_translation_m),
            report.commanded_motion * command_ratio);
    } else {
        report.signed_progress =
            report.yaw_rad *
            std::copysign(1.0f, command.angular_z);
        report.required_progress = std::max(
            std::max(0.0f, config.odom_min_rotation_rad),
            report.commanded_motion * command_ratio);
    }

    report.motion_confirmed =
        report.signed_progress >= report.required_progress;
    if (report.motion_confirmed) {
        report.detail = "odometry confirmed commanded motion";
    } else {
        report.detail = "odometry did not confirm commanded motion";
    }
    return report;
}

bool IsMobileBaseDirectionReversal(
    const MobileBaseAlignmentCommand& previous,
    const MobileBaseAlignmentCommand& current) {
    if (previous.type != current.type ||
        previous.type == MobileBaseAlignmentCommand::Type::NONE) {
        return false;
    }
    if (current.type == MobileBaseAlignmentCommand::Type::DRIVE) {
        return previous.linear_x * current.linear_x < 0.0f;
    }
    return previous.angular_z * current.angular_z < 0.0f;
}

MobileBaseController::MobileBaseController(
    const MobileBaseAlignmentConfig& config)
    : config_(config) {}

MobileBaseController::~MobileBaseController() {
    Brake();
#ifdef HAVE_CHASSIS
    if (chassis_) {
        chassis_free(static_cast<chassis_dev*>(chassis_));
        chassis_ = nullptr;
    }
#endif
}

bool MobileBaseController::Init() {
    std::cout << "[MobileBase] Init requested: enabled=" << config_.enabled
            << " driver=" << config_.driver << std::endl;
    if (!config_.enabled) {
        std::cout << "[MobileBase] Disabled" << std::endl;
        return true;
    }
    if (config_.driver == "none") {
        std::cerr << "[MobileBase] enabled but driver is none" << std::endl;
        return false;
    }
#ifndef HAVE_CHASSIS
    std::cerr << "[MobileBase] chassis SDK not linked; disable mobile_base "
            << "or build components/control/base first" << std::endl;
    return false;
#else
    if (config_.driver == "drv_uart_esp32") {
        std::cout << "[MobileBase] Creating UART chassis: dev="
                << config_.dev_path << " baud=" << config_.baud << std::endl;
        chassis_uart_config chassis_config = {};
        FillCommonChassisConfig(chassis_config.base, config_);
        chassis_config.dev_path = config_.dev_path.c_str();
        chassis_config.baud = static_cast<uint32_t>(config_.baud);

        chassis_ = chassis_alloc(config_.driver.c_str(), &chassis_config);
        if (!chassis_) {
            std::cerr << "[MobileBase] failed to create chassis driver"
                    << std::endl;
            return false;
        }
        std::cout << "[MobileBase] Initialized: driver=" << config_.driver
                << " dev=" << config_.dev_path
                << " baud=" << config_.baud << std::endl;
        return true;
    }

    if (config_.driver != "drv_rpmsg_esos") {
        std::cerr << "[MobileBase] unsupported driver: " << config_.driver
                << std::endl;
        return false;
    }

    chassis_rpmsg_config chassis_config = {};
    FillCommonChassisConfig(chassis_config.base, config_);
    chassis_config.ctrl_dev = config_.ctrl_dev.c_str();
    chassis_config.data_dev = config_.data_dev.c_str();
    chassis_config.service_name = config_.service_name.c_str();
    chassis_config.local_addr = 1003;
    chassis_config.remote_addr = 1002;
    chassis_config.reduction_ratio = config_.reduction_ratio;
    chassis_config.ff_factor = config_.ff_factor;
    chassis_config.pid_kp = config_.pid_kp;
    chassis_config.pid_ki = config_.pid_ki;
    chassis_config.pid_kd = config_.pid_kd;
    chassis_config.cfg_send_on_startup = config_.cfg_send_on_startup;
    chassis_config.feedback_enable = config_.feedback_enable;

    chassis_ = chassis_alloc(config_.driver.c_str(), &chassis_config);
    if (!chassis_) {
        std::cerr << "[MobileBase] failed to create chassis driver"
                << std::endl;
        return false;
    }
    std::cout << "[MobileBase] Initialized: driver=" << config_.driver
            << " ctrl=" << config_.ctrl_dev
            << " data=" << config_.data_dev << std::endl;
    return true;
#endif
}

GraspResult MobileBaseController::Execute(
    const MobileBaseAlignmentCommand& command, const std::function<bool()>& can_move,
    int first_feedback_timeout_ms, const std::function<bool()>& operator_holding) {
    SetLastMotionReport(MobileBaseMotionReport{});
    if (command.type == MobileBaseAlignmentCommand::Type::NONE) {
        MobileBaseMotionReport report;
        report.motion_confirmed = true;
        report.detail = "no chassis motion requested";
        SetLastMotionReport(report);
        return GraspResult::SUCCESS;
    }
    if (!config_.enabled) {
        return GraspResult::SUCCESS;
    }
    if (HasUnconfirmedStop()) {
        MobileBaseMotionReport report;
        report.detail = "CHASSIS STOP UNCONFIRMED. Use the hardware emergency stop";
        SetLastMotionReport(report);
        return GraspResult::MOVE_FAILED;
    }
    const bool distance_control = command.target_distance_m > 0.0f;
    if (operator_holding && (!can_move || distance_control)) return GraspResult::MOVE_FAILED;
    if (distance_control && (!can_move || command.type != MobileBaseAlignmentCommand::Type::DRIVE ||
        !std::isfinite(command.target_distance_m) || command.linear_x <= 0.0f ||
        command.angular_z != 0.0f)) {
        MobileBaseMotionReport report;
        report.detail = "invalid odometry-controlled forward command";
        SetLastMotionReport(report);
        return GraspResult::MOVE_FAILED;
    }
#ifndef HAVE_CHASSIS
    (void)can_move;
    std::cerr << "[MobileBase] cannot execute without chassis SDK"
            << std::endl;
    return GraspResult::MOVE_FAILED;
#else
    if (!chassis_) {
        std::cerr << "[MobileBase] chassis not initialized" << std::endl;
        return GraspResult::MOVE_FAILED;
    }

    chassis_velocity_t velocity = {};
    velocity.vx = command.linear_x;
    velocity.vy = 0.0f;
    velocity.wz = command.angular_z;

    std::cout << "[MobileBase] Execute: reason=" << command.reason
            << " vx=" << velocity.vx
            << " wz=" << velocity.wz
            << " duration_ms=" << command.duration_ms << std::endl;

    auto* chassis = static_cast<chassis_dev*>(chassis_);
    const auto stopped = [this](const chassis_velocity_t& velocity) {
        const float wheel_speed_difference = std::abs(velocity.wz) * config_.wheel_base;
        return std::abs(velocity.vx) + wheel_speed_difference * 0.5f <= 0.015f &&
            std::abs(velocity.vy) <= 0.015f && std::abs(velocity.wz) <= 0.05f;
    };
    const bool turning = command.type == MobileBaseAlignmentCommand::Type::ROTATE;
    float left_peak = 0.0f;
    float right_peak = 0.0f;
    const auto feedback = [&](
        chassis_velocity_t& velocity, chassis_pose_t& pose, uint64_t* feedback_ns = nullptr) {
        const bool ok = can_move
            ? chassis_get_fresh_odom(chassis, &velocity, &pose, 200, feedback_ns) == CHASSIS_OK
            : ReadOdom(chassis, velocity, pose);
        if (ok && turning) {
            const float half_difference = velocity.wz * config_.wheel_base * 0.5f;
            const float left = velocity.vx - half_difference;
            const float right = velocity.vx + half_difference;
            if (std::abs(left) > std::abs(left_peak)) left_peak = left;
            if (std::abs(right) > std::abs(right_peak)) right_peak = right;
        }
        return ok;
    };
    const auto brake_and_confirm = [this, &stopped, &feedback](
        chassis_velocity_t& velocity, chassis_pose_t& pose) {
        using Clock = std::chrono::steady_clock;
        const auto settle_until = Clock::now() +
            std::chrono::milliseconds(std::max(config_.settle_ms, 250));
        const auto deadline = settle_until + std::chrono::milliseconds(300);
        uint64_t last_feedback_ns = 0;
        int stationary_samples = 0;
        bool brake_sent = false;
        while (Clock::now() < deadline) {
            if (!brake_sent && Brake()) {
                timespec sent = {};
                if (clock_gettime(CLOCK_MONOTONIC, &sent) != 0) return false;
                last_feedback_ns = static_cast<uint64_t>(sent.tv_sec) * 1000000000 + sent.tv_nsec;
                brake_sent = true;
            }
            uint64_t current_feedback_ns = 0;
            if (brake_sent && feedback(velocity, pose, &current_feedback_ns)) {
                if (current_feedback_ns > last_feedback_ns) {
                    last_feedback_ns = current_feedback_ns;
                    stationary_samples = stopped(velocity) ? stationary_samples + 1 : 0;
                }
                if (stationary_samples >= 3 && Clock::now() >= settle_until) return true;
            } else {
                stationary_samples = 0;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    };
    const auto fail_guarded_motion = [this](const char* detail, bool confirmed_stopped) {
        MobileBaseMotionReport report;
        report.detail = std::string(detail) + (confirmed_stopped
            ? ". Chassis stop confirmed by wheel feedback"
            : ". CHASSIS STOP UNCONFIRMED. Use the hardware emergency stop");
        if (!confirmed_stopped) {
            stop_unconfirmed_.store(true);
            std::cerr << "[Main] " << report.detail << std::endl;
        }
        SetLastMotionReport(report);
        return GraspResult::MOVE_FAILED;
    };
    const auto stop_on_failure = [&brake_and_confirm, &fail_guarded_motion](const char* detail) {
        chassis_velocity_t velocity = {};
        chassis_pose_t pose = {};
        return fail_guarded_motion(detail, brake_and_confirm(velocity, pose));
    };
    chassis_velocity_t before_velocity = {};
    chassis_pose_t before_pose = {};
    bool have_before_odom = feedback(before_velocity, before_pose);
    // A freshly opened UART may not have delivered its first wheel sample yet.
    const auto first_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(first_feedback_timeout_ms);
    while (!have_before_odom && can_move && can_move() &&
            std::chrono::steady_clock::now() < first_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        have_before_odom = feedback(before_velocity, before_pose);
    }
    if (can_move && (!have_before_odom || !stopped(before_velocity))) {
        return stop_on_failure("Fresh stationary chassis feedback required before approach");
    }
    std::optional<MobileBaseOdometry> before_odom;
    if (have_before_odom) {
        PrintOdom("before", before_velocity, before_pose);
        before_odom = MobileBaseOdometry{
            before_pose.x, before_pose.y, before_pose.yaw};
    }

    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(command.duration_ms);
    const float cos_start = std::cos(before_pose.yaw);
    const float sin_start = std::sin(before_pose.yaw);
    const float brake_lead = std::min(command.target_distance_m * 0.20f,
                                        command.linear_x * 0.045f);
    float forward_before_brake = 0.0f;
    float speed_before_brake = 0.0f;
    bool reached_brake_distance = false;
    while (operator_holding ? operator_holding() : std::chrono::steady_clock::now() < deadline) {
        if (can_move && !can_move()) {
            return stop_on_failure("Forward clearance lost or cancelled");
        }
        chassis_velocity_t current_velocity = {};
        chassis_pose_t current_pose = {};
        if (can_move && !feedback(current_velocity, current_pose)) {
            return stop_on_failure("Chassis feedback lost");
        }
        if (distance_control) {
            const float dx = current_pose.x - before_pose.x;
            const float dy = current_pose.y - before_pose.y;
            const float forward = cos_start * dx + sin_start * dy;
            const float lateral = -sin_start * dx + cos_start * dy;
            const float yaw = NormalizeAngle(current_pose.yaw - before_pose.yaw);
            if (!std::isfinite(forward) || !std::isfinite(lateral) || !std::isfinite(yaw) ||
                forward < -0.01f || std::abs(lateral) > 0.03f || std::abs(yaw) > 0.10f) {
                return stop_on_failure("Chassis deviated from the forward step");
            }
            forward_before_brake = forward;
            speed_before_brake = current_velocity.vx;
            if (forward >= command.target_distance_m - brake_lead) {
                reached_brake_distance = true;
                break;
            }
        }
        if (chassis_set_velocity(chassis, &velocity) != CHASSIS_OK) {
            std::cerr << "[MobileBase] chassis_set_velocity failed"
                    << std::endl;
            if (can_move) return stop_on_failure("Chassis velocity command failed");
            Brake();
            return GraspResult::MOVE_FAILED;
        }

        if (operator_holding) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        const auto now = std::chrono::steady_clock::now();
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - now);
        if (remaining <= std::chrono::milliseconds::zero()) {
            break;
        }
        std::this_thread::sleep_for(
            std::min(std::chrono::milliseconds(distance_control ? 20 : 50), remaining));
    }

    chassis_velocity_t after_velocity = {};
    chassis_pose_t after_pose = {};
    std::optional<MobileBaseOdometry> after_odom;
    bool have_after_odom = false;
    if (can_move) {
        have_after_odom = brake_and_confirm(after_velocity, after_pose);
        if (!have_after_odom) return fail_guarded_motion("Forward step ended", false);
    } else {
        Brake();
        std::this_thread::sleep_for(std::chrono::milliseconds(config_.settle_ms));
        have_after_odom = feedback(after_velocity, after_pose);
    }
    if (have_after_odom) {
        PrintOdom("after", after_velocity, after_pose);
        after_odom = MobileBaseOdometry{
            after_pose.x, after_pose.y, after_pose.yaw};
        if (have_before_odom) {
            std::cout << "[MobileBase] Odom delta: dx="
                    << after_pose.x - before_pose.x
                    << " dy=" << after_pose.y - before_pose.y
                    << " dyaw=" << after_pose.yaw - before_pose.yaw
                    << std::endl;
        }
    }

    MobileBaseMotionReport report = EvaluateMobileBaseMotion(
        config_, command, before_odom, after_odom);
    if (turning && report.odometry_available) {
        const float half_difference = command.angular_z * config_.wheel_base * 0.5f;
        std::cout << "[Timing] stage=TURN_WHEELS duration_ms=" << command.duration_ms
                    << " left_target_mps=" << (command.linear_x - half_difference) * config_.left_wheel_gain
                    << " right_target_mps=" << command.linear_x + half_difference
                    << " left_peak_mps=" << left_peak << " right_peak_mps=" << right_peak
                    << " forward_m=" << report.forward_m << " yaw_rad=" << report.yaw_rad << std::endl;
    }
    if (distance_control) {
        constexpr float kDistanceToleranceM = 0.015f;
        const float error_m = report.signed_progress - command.target_distance_m;
        report.braking_travel_m = std::max(0.0f, report.forward_m - forward_before_brake);
        std::ostringstream measurement;
        measurement << std::fixed << std::setprecision(4)
                    << "target_m=" << command.target_distance_m
                    << " measured_m=" << report.signed_progress
                    << " error_m=" << error_m << " tolerance_m=" << kDistanceToleranceM
                    << " lateral_m=" << report.lateral_m << " yaw_rad=" << report.yaw_rad
                    << " forward_before_brake_m=" << forward_before_brake
                    << " speed_before_brake_mps=" << speed_before_brake
                    << " brake_trigger=" << (reached_brake_distance ? "distance" : "deadline");
        std::cout << "[Timing] stage=PICKUP_ODOMETRY " << measurement.str() << std::endl;
        if (std::abs(error_m) > kDistanceToleranceM) {
            const char* reason = error_m > 0.0f ? "Chassis overshot the forward step"
                                                : "Chassis stopped short of the forward step";
            report.detail = std::string(reason) + " after confirmed stop. " + measurement.str();
        }
    }
    SetLastMotionReport(report);
    std::cout << "[MobileBase] Motion report: odom="
            << (report.odometry_available ? "available" : "unavailable")
            << " commanded=" << report.commanded_motion
            << " measured=" << report.signed_progress
            << " required=" << report.required_progress
            << " result="
            << (report.motion_confirmed ? "CONFIRMED" : "UNCONFIRMED")
            << std::endl;
    if (report.odometry_available && !report.motion_confirmed) {
        std::cout
            << "[MobileBase] " << report.detail
            << "; continuing with visual confirmation after the chassis "
            << "has stopped"
            << std::endl;
    }

    return GraspResult::SUCCESS;
#endif
}

MobileBaseMotionReport MobileBaseController::LastMotionReport() const {
    std::lock_guard<std::mutex> lock(motion_report_mutex_);
    return last_motion_report_;
}

void MobileBaseController::SetLastMotionReport(
    const MobileBaseMotionReport& report) {
    std::lock_guard<std::mutex> lock(motion_report_mutex_);
    last_motion_report_ = report;
}

bool MobileBaseController::Brake() {
#ifdef HAVE_CHASSIS
    if (chassis_) {
        return chassis_brake(static_cast<chassis_dev*>(chassis_)) == CHASSIS_OK;
    }
#endif
    return false;
}

}  // namespace perceptive_grasp
