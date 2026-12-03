/*
    * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
    * SPDX-License-Identifier: Apache-2.0
    *
    * @file debug_execute_safe.cpp
    * @brief 安全执行调试工具：执行不抓取或释放的受限运动验证
    */

#include <cmath>
#include <cstring>
#include <filesystem>  // NOLINT(build/c++17)
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <chrono>
#include <atomic>
#include <cerrno>
#include <poll.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

#include "grasp_executor.h"

#include "executor_kinematics.h"

namespace fs = std::filesystem;
using perceptive_grasp::ExecutorConfig;
using perceptive_grasp::GraspExecutor;
using perceptive_grasp::GraspResult;
using perceptive_grasp::JointConstraint;
using perceptive_grasp::Pose3D;
using perceptive_grasp::SupportPlane;
using perceptive_grasp::PlanningPose;
using perceptive_grasp::PlanningJoints;
using perceptive_grasp::PlanningInverseOptions;
using perceptive_grasp::PlanningJointCount;
using perceptive_grasp::PlanningJointLimits;
using perceptive_grasp::PlanningInverse;
using perceptive_grasp::kKinematicsOk;
using perceptive_grasp::kKinematicsMaximumJoints;

static constexpr const char* kDefaultConfigPath = "../config/grasp_pipeline.yaml";

// 顶抓基础四元数: 绕Y轴180° => 末端Z朝下 (与 grasp_planner.cpp 一致)
static constexpr float kTopDownQw = 0.0f;
static constexpr float kTopDownQx = 0.0f;
static constexpr float kTopDownQy = 1.0f;
static constexpr float kTopDownQz = 0.0f;

/**
    * @brief 计算顶抓+偏航的四元数
    *
    * 组合: q_total = q_top_down * q_yaw
    * q_top_down = (0, 0, 1, 0)  -- 绕Y轴180°, 末端Z朝下
    * q_yaw = (cos(yaw/2), 0, 0, sin(yaw/2))  -- 绕局部Z轴(即world -Z)旋转
    *
    * 用于根据物体旋转角调整夹爪朝向。
    */
static void ComputeTopDownQuat(float yaw_deg, float& qw, float& qx, float& qy, float& qz) {
    float yaw_rad = yaw_deg * static_cast<float>(M_PI) / 180.0f;
    float half = yaw_rad * 0.5f;
    // q_yaw in local frame
    float yw = std::cos(half);
    float yz = std::sin(half);

    // Hamilton product: q_top_down * q_yaw
    // q_top_down = (w=0, x=0, y=1, z=0)
    // q_yaw      = (w=yw, x=0, y=0, z=yz)
    // result.w = 0*yw - 0*0 - 1*0 - 0*yz = 0*yw - 0*yz = -0*yz  => 0*yw + 0 + 0 - 0 = -1*0 - 0*yz
    // Let's just do full Hamilton:
    // (a1,b1,c1,d1)*(a2,b2,c2,d2):
    //   w = a1*a2 - b1*b2 - c1*c2 - d1*d2
    //   x = a1*b2 + b1*a2 + c1*d2 - d1*c2
    //   y = a1*c2 - b1*d2 + c1*a2 + d1*b2
    //   z = a1*d2 + b1*c2 - c1*b2 + d1*a2
    float a1 = kTopDownQw, b1 = kTopDownQx, c1 = kTopDownQy, d1 = kTopDownQz;
    float a2 = yw, b2 = 0.0f, c2 = 0.0f, d2 = yz;

    qw = a1*a2 - b1*b2 - c1*c2 - d1*d2;
    qx = a1*b2 + b1*a2 + c1*d2 - d1*c2;
    qy = a1*c2 - b1*d2 + c1*a2 + d1*b2;
    qz = a1*d2 + b1*c2 - c1*b2 + d1*a2;
}

// The console owns the pipe. EOF revokes an ongoing recovery even if the web process exits.
class RecoveryWatch {
public:
    explicit RecoveryWatch(GraspExecutor& executor) : executor_(executor) {}
    bool Start() {
        std::string permission;
        if (!std::getline(std::cin, permission) || permission != "run" || Closed(0)) return false;
        worker_ = std::thread([this]() {
            while (!finished_) {
                if (Closed(50)) {
                    executor_.EmergencyStop();
                    return;
                }
            }
        });
        return true;
    }
    ~RecoveryWatch() {
        finished_ = true;
        if (worker_.joinable()) worker_.join();
    }
private:
    static bool Closed(int timeout_ms) {
        pollfd fd{STDIN_FILENO, POLLIN, 0};
        int result;
        do { result = poll(&fd, 1, timeout_ms); } while (result < 0 && errno == EINTR);
        return result != 0;
    }
    GraspExecutor& executor_;
    std::atomic<bool> finished_{false};
    std::thread worker_;
};

struct DebugExecuteSafeAppConfig {
    std::string config_path;
    Pose3D pre_grasp_pose{};
    bool has_pose = false;
    float yaw_deg = 0.0f;   // 夹爪绕竖直轴旋转角度 (度)
    // 关节覆盖: 直接指定第4关节(wrist pitch)和第5关节(wrist yaw)
    float wrist_pitch = -1.0f;  // <0 表示不覆盖, 朝下范围 [1.102, 1.667]
    float wrist_yaw = -999.0f;  // -999 表示不覆盖
    bool has_joints = false;    // --joints 模式: 直接指定5个关节角
    bool place_cycle = false;   // --place-cycle 模式: place -> home
    bool recover_held_object = false;
    bool at_place = false;
    bool console_home = false;
    bool supervised = false;
    bool has_support_plane = false;
    SupportPlane support_plane;
    std::vector<float> target_joints;
    bool auto_yes = false;
    int dwell_ms = 2000;
    int wait_done_ms = 15000;
    float safe_move_speed = 0.2f;
};

static void PrintUsage(const char* prog) {
    std::cout << "Usage:\n"
                << "  " << prog << " --pose x y z [--yaw DEG] [options]\n"
                << "  " << prog << " --joints j1 j2 j3 j4 j5 [options]\n"
                << "  " << prog << " --place-cycle [options]\n"
                << "  " << prog << " --recover-held-object [options]\n"
                << "\n"
                << "Pose/joints sequence:\n"
                << "  1. Init manipulator + gripper\n"
                << "  2. Move to observe_joints\n"
                << "  3. Move to given pre_grasp pose / joints\n"
                << "  4. Stop\n"
                << "Place-cycle sequence:\n"
                << "  1. Init manipulator + gripper\n"
                << "  2. Move to configured observe_joints staging pose\n"
                << "  3. Move to configured place_joints\n"
                << "  4. Return to configured home_joints\n"
                << "\n"
                << "Modes:\n"
                << "  --pose x y z             Target position (auto top-down orientation)\n"
                << "  --joints j1 j2 j3 j4 j5 Direct joint angles (rad), skip IK\n"
                << "  --place-cycle           Move to configured place pose, then return home\n"
                << "  --recover-held-object   From current pose: place, release, close, then home\n"
                << "\n"
                << "Orientation control:\n"
                << "  --yaw DEG              Gripper yaw around vertical axis (degrees)\n"
                << "  --wrist-pitch RAD      Override joint 4 after IK (down range: 1.102~1.667)\n"
                << "  --wrist-yaw RAD        Override joint 5 after IK (gripper rotation)\n"
                << "\n"
                << "Options:\n"
                << "  --config <yaml>       Pipeline config (default: ../config/grasp_pipeline.yaml)\n"
                << "  --dwell-ms N          Hold after each pose in milliseconds (default: 2000)\n"
                << "  --wait-done-ms N      Max wait for motion completion in ms (default: 15000)\n"
                << "  --safe-move-speed S   Joint move speed for step 3 (default: 0.2)\n"
                << "  --at-place             For held-object recovery: verify current place pose before opening in place\n"
                << "  --support-plane nx ny nz d minx maxx miny maxy\n"
                << "                         Use a measured bounded support plane\n"
                << "  --yes                 Skip confirmation prompts\n"
                << "\n"
                << "Pose/joints modes do not descend or close the gripper.\n"
                << "Place-cycle closes only for observe staging; it does not grasp or release.\n";
}

static void DwellAfterPose(const char* stage_name, int dwell_ms) {
    if (dwell_ms <= 0) return;
    std::cout << "[debug_execute_safe] hold at " << stage_name
                << " for " << dwell_ms << " ms" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(dwell_ms));
}

static bool ConfirmStep(const std::string& msg, bool auto_yes) {
    if (auto_yes) {
        std::cout << msg << " [auto-yes]" << std::endl;
        return true;
    }
    std::cout << msg << " [y/N]: ";
    std::string line;
    std::getline(std::cin, line);
    return line == "y" || line == "Y" || line == "yes" || line == "YES";
}

static DebugExecuteSafeAppConfig ParseArgs(int argc, char* argv[]) {
    DebugExecuteSafeAppConfig cfg;
    cfg.config_path = kDefaultConfigPath;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            PrintUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--config" && i + 1 < argc) {
            cfg.config_path = argv[++i];
        } else if (arg == "--pose" && i + 3 < argc) {
            cfg.pre_grasp_pose.x = std::stof(argv[++i]);
            cfg.pre_grasp_pose.y = std::stof(argv[++i]);
            cfg.pre_grasp_pose.z = std::stof(argv[++i]);
            cfg.has_pose = true;
        } else if (arg == "--joints" && i + 5 < argc) {
            cfg.has_joints = true;
            cfg.target_joints.clear();
            for (int j = 0; j < 5; ++j) {
                cfg.target_joints.push_back(std::stof(argv[++i]));
            }
        } else if (arg == "--place-cycle") {
            cfg.place_cycle = true;
        } else if (arg == "--console-recovery" && i + 1 < argc) {
            const std::string mode = argv[++i];
            if (mode != "home" && mode != "at-place" && mode != "place-home") {
                throw std::runtime_error("invalid console recovery");
            }
            cfg.supervised = cfg.auto_yes = true;
            cfg.console_home = mode == "home";
            cfg.recover_held_object = mode != "home";
            cfg.at_place = mode == "at-place";
        } else if (arg == "--at-place") {
            cfg.at_place = true;
        } else if (arg == "--recover-held-object") {
            cfg.recover_held_object = true;
        } else if (arg == "--support-plane" && i + 8 < argc) {
            cfg.has_support_plane = true;
            cfg.support_plane.normal_x = std::stof(argv[++i]);
            cfg.support_plane.normal_y = std::stof(argv[++i]);
            cfg.support_plane.normal_z = std::stof(argv[++i]);
            cfg.support_plane.d = std::stof(argv[++i]);
            cfg.support_plane.min_x = std::stof(argv[++i]);
            cfg.support_plane.max_x = std::stof(argv[++i]);
            cfg.support_plane.min_y = std::stof(argv[++i]);
            cfg.support_plane.max_y = std::stof(argv[++i]);
            cfg.support_plane.valid = true;
            cfg.support_plane.bounds_valid = true;
        } else if (arg == "--yaw" && i + 1 < argc) {
            cfg.yaw_deg = std::stof(argv[++i]);
        } else if (arg == "--wrist-pitch" && i + 1 < argc) {
            cfg.wrist_pitch = std::stof(argv[++i]);
        } else if (arg == "--wrist-yaw" && i + 1 < argc) {
            cfg.wrist_yaw = std::stof(argv[++i]);
        } else if (arg == "--yes") {
            cfg.auto_yes = true;
        } else if (arg == "--dwell-ms" && i + 1 < argc) {
            cfg.dwell_ms = std::max(0, std::stoi(argv[++i]));
        } else if (arg == "--wait-done-ms" && i + 1 < argc) {
            cfg.wait_done_ms = std::max(1000, std::stoi(argv[++i]));
        } else if (arg == "--safe-move-speed" && i + 1 < argc) {
            cfg.safe_move_speed = std::stof(argv[++i]);
        }
    }

    // --pose 模式: 自动计算顶抓四元数
    if (cfg.has_pose) {
        ComputeTopDownQuat(cfg.yaw_deg,
                                cfg.pre_grasp_pose.qw,
                                cfg.pre_grasp_pose.qx,
                                cfg.pre_grasp_pose.qy,
                                cfg.pre_grasp_pose.qz);
    }

    return cfg;
}

static ExecutorConfig LoadExecutorConfig(const std::string& config_path) {
    YAML::Node root = YAML::LoadFile(config_path);
    ExecutorConfig cfg;

    if (auto g = root["grasp"]) {
        cfg.gripper_open = g["gripper_open"].as<float>(cfg.gripper_open);
        cfg.gripper_effort = g["gripper_effort"].as<float>(cfg.gripper_effort);
        cfg.gripper_hold_load_threshold =
            g["gripper_hold_load_threshold"].as<float>(
                cfg.gripper_hold_load_threshold);
        cfg.gripper_timeout_ms =
            g["gripper_timeout_ms"].as<int>(cfg.gripper_timeout_ms);
    }

    if (auto m = root["manipulator"]) {
        cfg.manip_driver = m["driver"].as<std::string>(cfg.manip_driver);
        const auto resolve = [&](const char* key) {
            const auto value = m[key].as<std::string>("");
            return value.empty() ? value :
                fs::absolute(fs::path(config_path).parent_path() / value).string();
        };
        cfg.device_plan = resolve("device_plan");
        cfg.model = resolve("model");
        cfg.kinematics_solver = m["kinematics_solver"].as<std::string>(cfg.kinematics_solver);
        cfg.gripper_command_duration_s = m["gripper_command_duration_s"].as<float>(
            cfg.gripper_command_duration_s);
        cfg.urdf_path = m["urdf_path"].as<std::string>(cfg.urdf_path);
        cfg.base_link = m["base_link"].as<std::string>(cfg.base_link);
        cfg.tip_link = m["tip_link"].as<std::string>(cfg.tip_link);
        cfg.move_speed = m["move_speed"].as<float>(cfg.move_speed);
        cfg.line_speed = m["line_speed"].as<float>(cfg.line_speed);

        if (auto hj = m["home_joints"]) {
            cfg.home_joints.clear();
            for (size_t i = 0; i < hj.size(); ++i) cfg.home_joints.push_back(hj[i].as<float>());
        }
        if (auto oj = m["observe_joints"]) {
            cfg.observe_joints.clear();
            for (size_t i = 0; i < oj.size(); ++i) cfg.observe_joints.push_back(oj[i].as<float>());
        }
        if (auto srj = m["side_ready_joints"]) {
            cfg.side_ready_joints.clear();
            for (size_t i = 0; i < srj.size(); ++i) {
                cfg.side_ready_joints.push_back(srj[i].as<float>());
            }
        }

        cfg.ik_max_trials = m["ik_max_trials"].as<int>(cfg.ik_max_trials);
        cfg.wrist_yaw_scale = m["wrist_yaw_scale"].as<float>(cfg.wrist_yaw_scale);

        if (auto jc = m["joint_constraints"]) {
            cfg.joint_constraints.clear();
            for (size_t i = 0; i < jc.size(); ++i) {
                JointConstraint c;
                c.joint_index = jc[i]["joint"].as<int>(-1);
                c.min_rad = jc[i]["min"].as<float>(0.0f);
                c.max_rad = jc[i]["max"].as<float>(0.0f);
                if (c.joint_index >= 0) {
                    cfg.joint_constraints.push_back(c);
                }
            }
        }
        if (auto ca = m["collision_avoidance"]) {
            auto& guard = cfg.collision_avoidance;
            guard.enabled = ca["enabled"].as<bool>(guard.enabled);
            if (auto zone = ca["base_danger_zone"]; zone && zone.size() >= 2) {
                guard.base_danger_min = zone[0].as<float>();
                guard.base_danger_max = zone[1].as<float>();
            }
            guard.shoulder_threshold = ca["shoulder_threshold"].as<float>(guard.shoulder_threshold);
            guard.base_safe_margin = ca["base_safe_margin"].as<float>(guard.base_safe_margin);
        }
        if (auto jl = m["joint_limits"]) {
            cfg.joint_limits.clear();
            for (size_t i = 0; i < jl.size(); ++i) {
                JointConstraint limit;
                limit.joint_index = jl[i]["joint"].as<int>(-1);
                limit.min_rad = jl[i]["min"].as<float>(0.0f);
                limit.max_rad = jl[i]["max"].as<float>(0.0f);
                if (limit.joint_index >= 0) {
                    cfg.joint_limits.push_back(limit);
                }
            }
        }
    }

    if (auto p = root["place"]) {
        cfg.verify_place_wrist_by_pose = p["verify_wrist_by_pose"].as<bool>(false);
        cfg.place_release_open = p["release_open"].as<float>(cfg.place_release_open);
        if (auto pj = p["place_joints"]) {
            cfg.place_joints.clear();
            for (size_t i = 0; i < pj.size(); ++i) {
                cfg.place_joints.push_back(pj[i].as<float>());
            }
        }
    }

    if (!cfg.urdf_path.empty() && !fs::path(cfg.urdf_path).is_absolute()) {
        fs::path config_dir = fs::path(config_path).parent_path();
        fs::path resolved = config_dir / cfg.urdf_path;
        if (fs::exists(resolved)) cfg.urdf_path = fs::canonical(resolved).string();
    }

    return cfg;
}

static bool LoadWorkspaceSupportPlane(
    const std::string& config_path,
    SupportPlane& support_plane) {
    const YAML::Node root = YAML::LoadFile(config_path);
    const YAML::Node workspace = root["grasp"]["workspace"];
    if (!workspace) return false;

    support_plane.normal_x = 0.0f;
    support_plane.normal_y = 0.0f;
    support_plane.normal_z = 1.0f;
    support_plane.min_x = workspace["x_min"].as<float>(NAN);
    support_plane.max_x = workspace["x_max"].as<float>(NAN);
    support_plane.min_y = workspace["y_min"].as<float>(NAN);
    support_plane.max_y = workspace["y_max"].as<float>(NAN);
    const float z_min = workspace["z_min"].as<float>(NAN);
    if (!std::isfinite(support_plane.min_x) ||
        !std::isfinite(support_plane.max_x) ||
        !std::isfinite(support_plane.min_y) ||
        !std::isfinite(support_plane.max_y) ||
        !std::isfinite(z_min) ||
        support_plane.min_x > support_plane.max_x ||
        support_plane.min_y > support_plane.max_y) {
        return false;
    }
    support_plane.d = -z_min;
    support_plane.valid = true;
    support_plane.bounds_valid = true;
    return true;
}

static bool IsSupportPlaneUsable(const SupportPlane& support_plane) {
    const float normal_norm = std::sqrt(
        support_plane.normal_x * support_plane.normal_x +
        support_plane.normal_y * support_plane.normal_y +
        support_plane.normal_z * support_plane.normal_z);
    return support_plane.valid && support_plane.bounds_valid &&
        std::isfinite(normal_norm) && normal_norm > 0.9f &&
        normal_norm < 1.1f && std::isfinite(support_plane.d) &&
        std::isfinite(support_plane.min_x) &&
        std::isfinite(support_plane.max_x) &&
        std::isfinite(support_plane.min_y) &&
        std::isfinite(support_plane.max_y) &&
        support_plane.min_x <= support_plane.max_x &&
        support_plane.min_y <= support_plane.max_y;
}

int main(int argc, char* argv[]) {
    try {
        DebugExecuteSafeAppConfig app = ParseArgs(argc, argv);
        if (app.config_path.empty() ||
            (!app.has_pose && !app.has_joints && !app.place_cycle &&
                !app.recover_held_object && !app.console_home)) {
            PrintUsage(argv[0]);
            return 1;
        }

        if (app.at_place && (!app.recover_held_object || app.has_pose || app.has_joints || app.place_cycle)) {
            std::cerr << "--at-place requires --recover-held-object alone" << std::endl;
            return 1;
        }
        ExecutorConfig exec_cfg = LoadExecutorConfig(app.config_path);
        if (app.supervised && (app.has_pose || app.has_joints || app.place_cycle ||
            (app.console_home && app.recover_held_object))) return 1;
        if (app.supervised && app.recover_held_object && !exec_cfg.verify_place_wrist_by_pose) {
            std::cerr << "console recovery requires place.verify_wrist_by_pose" << std::endl;
            return 1;
        }
        if (app.at_place || app.supervised) exec_cfg.enable_on_start = false;

        std::cout << "[debug_execute_safe] config: " << app.config_path << std::endl;
        std::cout << "[debug_execute_safe] device: " << exec_cfg.device_plan << std::endl;
        std::cout << "[debug_execute_safe] urdf:   " << exec_cfg.urdf_path << std::endl;
        if (app.console_home) {
            std::cout << "[debug_execute_safe] mode: empty gripper -> home" << std::endl;
        } else if (app.recover_held_object) {
            std::cout
                << "[debug_execute_safe] mode: recover held object at "
                << "configured place -> release -> home" << std::endl;
        } else if (app.place_cycle) {
            std::cout
                << "[debug_execute_safe] mode: configured place -> home cycle"
                << std::endl;
        } else if (app.has_joints) {
            std::cout << "[debug_execute_safe] mode: direct joints [";
            for (size_t i = 0; i < app.target_joints.size(); ++i) {
                if (i > 0) std::cout << ", ";
                std::cout << app.target_joints[i];
            }
            std::cout << "]" << std::endl;
        } else {
            std::cout << "[debug_execute_safe] mode: top-down (yaw=" << app.yaw_deg << " deg)" << std::endl;
            std::cout << "[debug_execute_safe] pre_grasp pose: ["
                        << app.pre_grasp_pose.x << ", "
                        << app.pre_grasp_pose.y << ", "
                        << app.pre_grasp_pose.z << "] quat=["
                        << app.pre_grasp_pose.qw << ", "
                        << app.pre_grasp_pose.qx << ", "
                        << app.pre_grasp_pose.qy << ", "
                        << app.pre_grasp_pose.qz << "]" << std::endl;
            if (app.wrist_pitch >= 0.0f) {
                std::cout << "[debug_execute_safe] wrist-pitch override: " << app.wrist_pitch << " rad" << std::endl;
            }
            if (app.wrist_yaw > -900.0f) {
                std::cout << "[debug_execute_safe] wrist-yaw override: " << app.wrist_yaw << " rad" << std::endl;
            }
        }
        std::cout << "[debug_execute_safe] dwell:  " << app.dwell_ms << " ms" << std::endl;
        std::cout << "[debug_execute_safe] wait done timeout: " << app.wait_done_ms << " ms" << std::endl;
        std::cout << "[debug_execute_safe] safe move speed: " << app.safe_move_speed << std::endl;

        const char* initial_prompt =
            (app.place_cycle || app.recover_held_object)
            ? "[step 1/4] Confirm hardware area is clear and power is on."
            : "[step 1/3] Confirm hardware area is clear and power is on.";
        if (!ConfirmStep(initial_prompt, app.auto_yes)) {
            std::cout << "[debug_execute_safe] aborted." << std::endl;
            return 2;
        }

        GraspExecutor executor(exec_cfg);
        executor.SetWaitMotionTimeoutMs(app.wait_done_ms);
        if (!executor.Init()) {
            std::cerr << "[debug_execute_safe] executor init failed" << std::endl;
            return 1;
        }

        RecoveryWatch watch(executor);
        if (app.supervised && !watch.Start()) return 2;
        if (app.console_home) {
            SupportPlane plane;
            if (!LoadWorkspaceSupportPlane(app.config_path, plane) || !IsSupportPlaneUsable(plane)) {
                std::cerr << "home blocked: invalid support plane" << std::endl;
                return 1;
            }
            executor.SetSupportPlane(plane);
            const std::string blocked = executor.PickupDriveBlocker();
            if (!blocked.empty()) {
                std::cerr << "home blocked: " << blocked << std::endl;
                return 1;
            }
            if (executor.MoveToHome() != GraspResult::SUCCESS) {
                std::cerr << "home failed: " << executor.GetDiagnostics().last_detail << std::endl;
                return 1;
            }
            return 0;
        }
        if (app.recover_held_object) {
            SupportPlane active_support_plane = app.support_plane;
            if (!app.has_support_plane && !LoadWorkspaceSupportPlane(
                    app.config_path, active_support_plane)) {
                std::cerr << "[debug_execute_safe] valid support plane is "
                    << "required for held-object recovery" << std::endl;
                return 1;
            }
            if (!IsSupportPlaneUsable(active_support_plane)) {
                std::cerr << "[debug_execute_safe] recovery support plane "
                    << "is invalid" << std::endl;
                return 1;
            }
            executor.SetSupportPlane(active_support_plane);
            if (!ConfirmStep(
                    app.at_place ? "[recovery] Verify current place pose, release here, then return home?" :
                    "[recovery] Move from current pose to configured place, release possible object, and return home?",
                    app.auto_yes)) {
                std::cout << "[debug_execute_safe] recovery aborted."
                    << std::endl;
                return 2;
            }
            const auto place_result = app.at_place ? GraspResult::SUCCESS : executor.MoveToPlace();
            if (place_result != GraspResult::SUCCESS) {
                std::cerr
                    << "[debug_execute_safe] direct recovery place path "
                    << "failed, result="
                    << static_cast<int>(place_result) << ". Gripper kept holding. "
                    << executor.GetDiagnostics().last_detail << std::endl;
                return 1;
            }
            std::string place_detail;
            if ((app.at_place || app.supervised) && !executor.ConfirmPlacePose(place_detail)) {
                std::cerr << "[debug_execute_safe] release blocked: " << place_detail << std::endl;
                return 1;
            }
            auto recovery_result = executor.ReleaseObject();
            if (recovery_result != GraspResult::SUCCESS) {
                std::cerr << "[debug_execute_safe] recovery release failed"
                    << std::endl;
                return 1;
            }
            recovery_result = executor.CloseGripper();
            if (recovery_result != GraspResult::SUCCESS) {
                std::cerr << "[debug_execute_safe] recovery close failed"
                    << std::endl;
                return 1;
            }
            if (app.at_place || app.supervised) {
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
                for (;;) {
                    const std::string reason = executor.PickupDriveBlocker();
                    if (reason.empty()) break;
                    if (executor.DeviceCommandsLatched() || std::chrono::steady_clock::now() >= deadline) {
                        std::cerr << "[debug_execute_safe] home blocked: " << reason << std::endl;
                        return 1;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
            recovery_result = executor.MoveToHome();
            if (recovery_result != GraspResult::SUCCESS) {
                std::cerr << "[debug_execute_safe] recovery home failed"
                    << std::endl;
                return 1;
            }
            std::cout << "[debug_execute_safe] held-object recovery "
                << "completed successfully." << std::endl;
            return 0;
        }

        if (app.place_cycle) {
            SupportPlane active_support_plane = app.support_plane;
            if (!app.has_support_plane && !LoadWorkspaceSupportPlane(
                    app.config_path, active_support_plane)) {
                std::cerr
                    << "[debug_execute_safe] valid grasp.workspace support "
                    << "plane is required for place-cycle" << std::endl;
                return 1;
            }
            if (!IsSupportPlaneUsable(active_support_plane)) {
                std::cerr
                    << "[debug_execute_safe] support plane is invalid"
                    << std::endl;
                return 1;
            }
            std::cout
                << "[debug_execute_safe] support plane normal=["
                << active_support_plane.normal_x << ","
                << active_support_plane.normal_y << ","
                << active_support_plane.normal_z << "] d="
                << active_support_plane.d << " bounds=["
                << active_support_plane.min_x << ","
                << active_support_plane.max_x << ","
                << active_support_plane.min_y << ","
                << active_support_plane.max_y << "]" << std::endl;
            executor.SetSupportPlane(active_support_plane);

            if (!ConfirmStep(
                    "[step 2/4] Move arm to observe staging pose?",
                    app.auto_yes)) {
                std::cout
                    << "[debug_execute_safe] aborted before observe move."
                    << std::endl;
                return 2;
            }
            const auto observe_result = executor.MoveToObserve();
            if (observe_result != GraspResult::SUCCESS) {
                std::cerr
                    << "[debug_execute_safe] MoveToObserve failed, result="
                    << static_cast<int>(observe_result)
                    << "; attempting direct home recovery" << std::endl;
                executor.MoveToHome();
                return 1;
            }
            DwellAfterPose("observe staging pose", app.dwell_ms);

            if (!ConfirmStep(
                    "[step 3/4] Move arm to configured place pose?",
                    app.auto_yes)) {
                std::cout
                    << "[debug_execute_safe] aborted before place move."
                    << std::endl;
                return 2;
            }

            const auto place_result = executor.MoveToPlace();
            if (place_result == GraspResult::SUCCESS) {
                DwellAfterPose("place pose", app.dwell_ms);
            } else {
                std::cerr
                    << "[debug_execute_safe] MoveToPlace failed, result="
                    << static_cast<int>(place_result)
                    << "; attempting direct home recovery" << std::endl;
            }

            if (!ConfirmStep(
                    "[step 4/4] Return arm to configured home pose?",
                    app.auto_yes)) {
                std::cerr
                    << "[debug_execute_safe] refusing to leave arm at place; "
                    << "home confirmation is required" << std::endl;
                return 2;
            }
            const auto home_result = executor.MoveToHome();
            if (home_result != GraspResult::SUCCESS) {
                std::cerr
                    << "[debug_execute_safe] MoveToHome failed, result="
                    << static_cast<int>(home_result) << std::endl;
                return 1;
            }
            std::cout
                << "[debug_execute_safe] returned home successfully."
                << std::endl;
            if (place_result != GraspResult::SUCCESS) {
                return 1;
            }
            std::cout
                << "[debug_execute_safe] place -> home cycle succeeded. "
                << "No grasp or release action was executed." << std::endl;
            return 0;
        }

        if (!ConfirmStep("[step 2/3] Move arm to observe pose?", app.auto_yes)) {
            std::cout << "[debug_execute_safe] aborted before observe move." << std::endl;
            return 2;
        }
        auto ret = executor.MoveToObserve();
        if (ret != GraspResult::SUCCESS) {
            std::cerr << "[debug_execute_safe] MoveToObserve failed" << std::endl;
            return 1;
        }
        DwellAfterPose("observe pose", app.dwell_ms);

        if (!ConfirmStep("[step 3/3] Move arm to pre_grasp pose only?", app.auto_yes)) {
            std::cout << "[debug_execute_safe] stopped at observe pose." << std::endl;
            return 0;
        }

        if (app.has_joints) {
            // 直接关节模式: 跳过 IK
            ret = executor.MoveToJointsSafe(app.target_joints, app.safe_move_speed);
        } else if (app.wrist_pitch < 0.0f && app.wrist_yaw <= -900.0f) {
            std::cout << "[debug_execute_safe] using executor pose path"
                        << " with FK arrival verification" << std::endl;
            ret = executor.MoveToPreGraspSafe(
                app.pre_grasp_pose, app.safe_move_speed);
        } else {
            // IK 模式: 多种子采样，筛选满足关节约束的解
            const auto& constraints = exec_cfg.joint_constraints;
            const int max_trials = exec_cfg.ik_max_trials;

            // 打印约束信息
            if (!constraints.empty()) {
                std::cout << "[debug_execute_safe] joint constraints:" << std::endl;
                for (const auto& c : constraints) {
                    std::cout << "  joint" << (c.joint_index + 1)
                                << " (index " << c.joint_index << "): ["
                                << c.min_rad << ", " << c.max_rad << "]" << std::endl;
                }
            } else {
                std::cout << "[debug_execute_safe] no joint constraints configured" << std::endl;
            }

            // 构造 IK 目标
            PlanningPose ik_target;
            ik_target.x  = app.pre_grasp_pose.x;
            ik_target.y  = app.pre_grasp_pose.y;
            ik_target.z  = app.pre_grasp_pose.z;
            ik_target.qw = app.pre_grasp_pose.qw;
            ik_target.qx = app.pre_grasp_pose.qx;
            ik_target.qy = app.pre_grasp_pose.qy;
            ik_target.qz = app.pre_grasp_pose.qz;

            PlanningInverseOptions ik_params = {};
            ik_params.epsilon = 1e-3;
            ik_params.position_weight = 1.0;
            ik_params.timeout_s = 0.1;

            // 获取关节数和限位
            int n_joints = PlanningJointCount(executor.GetKinSolver());
            std::vector<double> lower(n_joints), upper(n_joints);
            PlanningJointLimits(executor.GetKinSolver(), lower.data(), upper.data());

            std::mt19937 rng(42);
            std::vector<float> best_joints;
            bool found_valid = false;

            // 检查一组关节角是否满足所有约束
            auto check_constraints = [&](const PlanningJoints& q) -> bool {
                for (const auto& c : constraints) {
                    if (c.joint_index >= 0 && c.joint_index < q.count) {
                        float val = static_cast<float>(q.q[c.joint_index]);
                        if (val < c.min_rad || val > c.max_rad) return false;
                    }
                }
                return true;
            };

            for (int trial = 0; trial < max_trials; ++trial) {
                PlanningJoints q_seed;
                q_seed.count = static_cast<uint8_t>(n_joints);

                if (trial == 0) {
                    // 第一次用 observe_joints 作为种子
                    auto& obs = exec_cfg.observe_joints;
                    for (int j = 0; j < n_joints; ++j) {
                        q_seed.q[j] = (j < static_cast<int>(obs.size())) ? obs[j] : 0.0;
                    }
                } else {
                    // 随机种子
                    for (int j = 0; j < n_joints; ++j) {
                        std::uniform_real_distribution<double> dist(lower[j], upper[j]);
                        q_seed.q[j] = dist(rng);
                    }
                    // 对有约束的关节，强制种子在约束范围内
                    for (const auto& c : constraints) {
                        if (c.joint_index >= 0 && c.joint_index < n_joints) {
                            std::uniform_real_distribution<double> cdist(c.min_rad, c.max_rad);
                            q_seed.q[c.joint_index] = cdist(rng);
                        }
                    }
                }

                PlanningJoints q_result;
                int ik_ret = PlanningInverse(executor.GetKinSolver(), &ik_target,
                                        &q_seed, &ik_params, &q_result);
                if (ik_ret != kKinematicsOk) continue;

                // 检查所有关节约束
                if (check_constraints(q_result)) {
                    best_joints.clear();
                    for (int j = 0; j < q_result.count; ++j) {
                        best_joints.push_back(static_cast<float>(q_result.q[j]));
                    }
                    found_valid = true;
                    std::cout << "[debug_execute_safe] IK found valid solution at trial "
                                << trial;
                    for (const auto& c : constraints) {
                        if (c.joint_index >= 0 && c.joint_index < q_result.count) {
                            std::cout << ", joint" << (c.joint_index + 1) << "="
                                        << q_result.q[c.joint_index];
                        }
                    }
                    std::cout << std::endl;
                    break;
                }

                // 记录第一个解作为 fallback
                if (trial == 0 && best_joints.empty()) {
                    for (int j = 0; j < q_result.count; ++j) {
                        best_joints.push_back(static_cast<float>(q_result.q[j]));
                    }
                }
            }

            if (best_joints.empty()) {
                std::cerr << "[debug_execute_safe] IK solve failed after "
                            << max_trials << " trials" << std::endl;
                return 1;
            }

            if (!found_valid) {
                std::cerr << "[debug_execute_safe] WARNING: no solution satisfying all constraints"
                            << ", using fallback" << std::endl;
                for (const auto& c : constraints) {
                    if (c.joint_index >= 0 && c.joint_index < static_cast<int>(best_joints.size())) {
                        std::cerr << "  joint" << (c.joint_index + 1) << "="
                                    << best_joints[c.joint_index]
                                    << " (required: [" << c.min_rad << ", " << c.max_rad << "])"
                                    << std::endl;
                    }
                }
            }

            std::cout << "[debug_execute_safe] IK joints(rad): [";
            for (size_t i = 0; i < best_joints.size(); ++i) {
                if (i > 0) std::cout << ", ";
                std::cout << best_joints[i];
            }
            std::cout << "]" << std::endl;

            // 手动覆盖 wrist pitch (joint 4, index 3)
            if (app.wrist_pitch >= 0.0f && best_joints.size() >= 4) {
                std::cout << "[debug_execute_safe] override joint4 (wrist-pitch): "
                            << best_joints[3] << " -> " << app.wrist_pitch << std::endl;
                best_joints[3] = app.wrist_pitch;
            }

            // 手动覆盖 wrist yaw (joint 5, index 4)
            if (app.wrist_yaw > -900.0f && best_joints.size() >= 5) {
                std::cout << "[debug_execute_safe] override joint5 (wrist-yaw): "
                            << best_joints[4] << " -> " << app.wrist_yaw << std::endl;
                best_joints[4] = app.wrist_yaw;
            }

            std::cout << "[debug_execute_safe] final joints(rad): [";
            for (size_t i = 0; i < best_joints.size(); ++i) {
                if (i > 0) std::cout << ", ";
                std::cout << best_joints[i];
            }
            std::cout << "]" << std::endl;

            // 只取前5个关节执行
            std::vector<float> arm_joints(best_joints.begin(),
                best_joints.begin() + std::min<size_t>(best_joints.size(), 5));
            ret = executor.MoveToJointsSafe(arm_joints, app.safe_move_speed);
        }

        if (ret == GraspResult::SUCCESS) {
            DwellAfterPose("pre_grasp pose", app.dwell_ms);
            std::cout << "[debug_execute_safe] reached pre_grasp pose safely."
                        << " No descend and no gripper action were executed." << std::endl;
            return 0;
        }

        std::cerr << "[debug_execute_safe] pre_grasp move failed, result=" << static_cast<int>(ret) << std::endl;
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "[debug_execute_safe] Exception: " << e.what() << std::endl;
        return 1;
    }
}
