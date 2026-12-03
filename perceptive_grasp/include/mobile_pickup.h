// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef MOBILE_PICKUP_H
#define MOBILE_PICKUP_H

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mobile_base_controller.h"

namespace perceptive_grasp {

enum class PickupApproachMode { Scan, Supervised, Automatic };

struct MobilePickupConfig {
    bool enabled = false;
    bool direct_top_grasp = false;
    bool auto_turn = false;
    std::optional<float> turn_speed;
    bool travel_limit_from_target = false;
    PickupApproachMode approach_mode = PickupApproachMode::Scan;
    float initial_braking_travel_m = 0.0f;
    float stationary_recheck_margin_m = 0.0f;
    std::vector<int> search_ticks;
    int near_ticks = 0;
    std::string scan_topic;
    std::string scan_frame;
    float scan_half_width_m = 0.0f;
    float scan_front_margin_m = 0.0f;
};

constexpr int kPickupPitchToleranceTicks = 12;
constexpr int kPickupMissingFrames = 6;
constexpr float kPickupMaximumStepM = 0.06f;

bool IsPickupStepConfirmation(std::string_view answer);
struct PickupTurnHistory {
    std::optional<float> last_y_m;
    std::optional<float> two_turns_ago_y_m;
};

MobileBaseAlignmentCommand PlanPickupTurn(const MobileBaseAlignmentConfig& base, float x_m,
                                        float y_m, int attempts, const PickupTurnHistory& history,
                                        std::optional<float> turn_speed = std::nullopt);
bool ConfirmPickupTurn(const MobileBaseAlignmentCommand& command, const MobileBaseMotionReport& report);
bool ShouldRecheckPickupAtRest(const MobilePickupConfig& config, float x_m, float far_edge_m,
                                std::optional<int> pitch_ticks, bool near_rechecked,
                                bool near_view_exhausted);
std::optional<int> NextPickupView(const std::vector<int>& views,
                                const std::vector<int>& visited,
                                std::optional<int> preferred = std::nullopt,
                                std::optional<int> current = std::nullopt);
float PickupRouteTravelLimit(const MobileBaseAlignmentConfig& config,
                            float x_m, float travel_m, float step_m,
                            float braking_travel_m, bool use_configured_limit = true);
std::optional<float> ReconcilePickupTravelLimit(float previous_limit_m, float visual_limit_m,
                                                float visual_progress_m, float min_progress_m,
                                                const MobileBaseMotionReport& stopped_step);
MobileBaseAlignmentCommand PlanPickupApproach(const MobileBaseAlignmentConfig& config,
                                                float x_m, float y_m, int attempts,
                                                float travel_m,
                                                std::optional<float> route_limit_m = std::nullopt,
                                                float braking_travel_m = 0.0f,
                                                bool use_configured_limit = true);
bool PickupScanClear(const std::vector<float>& ranges, float angle_min, float angle_increment,
                    float range_min, float range_max, float half_width, float distance);

class PickupScanGuard {
public:
    explicit PickupScanGuard(const MobilePickupConfig& config);
    ~PickupScanGuard();
    bool Clear(float step_m) const;
    static bool Supported();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace perceptive_grasp
#endif
