/*
    * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
    * SPDX-License-Identifier: Apache-2.0
    *
    * @file depth_camera.cpp
    * @brief RealSense D435i 深度相机实现
    */

#include "depth_camera.h"

#include <chrono>
#include <cstring>
#include <iostream>

namespace perceptive_grasp {

DepthCamera::DepthCamera(const StereoCameraConfig& config) : config_(config) {}

DepthCamera::~DepthCamera() {
    if (initialized_) {
        try {
            pipeline_.stop();
        } catch (...) {
        }
    }
}

bool DepthCamera::Init() {
    try {
        constexpr int kInitialWarmupFrames = 30;
        StartStream(kInitialWarmupFrames);
        const auto& settings = config_.realsense;
        std::cout << "[DepthCamera] Initialized: " << settings.width << "x"
                    << settings.height << "@" << settings.fps << "fps"
                    << ", depth_scale=" << depth_scale_ << std::endl;
        return true;

    } catch (const rs2::error& e) {
        std::cerr << "[DepthCamera] RealSense error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "[DepthCamera] Init error: " << e.what() << std::endl;
        return false;
    }
}

void DepthCamera::StartStream(int warmup_frames) {
    const auto& settings = config_.realsense;
    rs2::config cfg;
    if (!settings.serial.empty()) cfg.enable_device(settings.serial);
    cfg.enable_stream(RS2_STREAM_COLOR, settings.width, settings.height,
                        RS2_FORMAT_BGR8, settings.fps);
    cfg.enable_stream(RS2_STREAM_DEPTH, settings.width, settings.height,
                        RS2_FORMAT_Z16, settings.fps);

    profile_ = pipeline_.start(cfg);
    initialized_ = true;
    last_depth_number_.reset();
    auto depth_sensor = profile_.get_device().first<rs2::depth_sensor>();
    depth_scale_ = depth_sensor.get_depth_scale();
    const auto color_stream = profile_.get_stream(RS2_STREAM_COLOR)
                                .as<rs2::video_stream_profile>();
    intrinsics_ = color_stream.get_intrinsics();
    for (int frame = 0; frame < warmup_frames; ++frame) {
        pipeline_.wait_for_frames(1000);
    }
}

bool DepthCamera::GetFrames(cv::Mat& color_frame, cv::Mat& depth_frame) {
    if (!initialized_) return false;

    try {
        if (!config_.realsense.require_fresh_depth) {
            return ConvertFrames(pipeline_.wait_for_frames(5000), color_frame, depth_frame);
        }
        if (WaitForFreshFrames(color_frame, depth_frame)) return true;
        if (depth_recovery_attempted_) return false;
        depth_recovery_attempted_ = true;
        std::cerr << "[DepthCamera] Fresh depth unavailable; restarting RealSense capture" << std::endl;
        pipeline_.stop();
        initialized_ = false;
        align_ = rs2::align(RS2_STREAM_COLOR);
        StartStream(5);
        ResetAfterMotion();
        return WaitForFreshFrames(color_frame, depth_frame);
    } catch (const rs2::error& e) {
        std::cerr << "[DepthCamera] Frame error: " << e.what() << std::endl;
        return false;
    }
}

bool DepthCamera::WaitForFreshFrames(cv::Mat& color, cv::Mat& depth) {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(600);
    while (Clock::now() < deadline) {
        rs2::frameset frames;
        if (pipeline_.try_wait_for_frames(&frames, 100) &&
            ConvertFrames(frames, color, depth)) {
            return true;
        }
    }
    return false;
}

bool DepthCamera::TryGetPreviewFrames(cv::Mat& color, cv::Mat& depth) {
    if (!initialized_) return false;
    try {
        rs2::frameset frames;
        return pipeline_.poll_for_frames(&frames) && ConvertFrames(frames, color, depth);
    } catch (const rs2::error&) {
        return false;
    }
}

bool DepthCamera::ConvertFrames(const rs2::frameset& frames,
                                cv::Mat& color_frame, cv::Mat& depth_frame) {
    const auto& settings = config_.realsense;
    const auto source_depth = frames.get_depth_frame();
    if (!source_depth) return false;
    const auto depth_number = source_depth.get_frame_number();
    if (settings.require_fresh_depth && last_depth_number_ && depth_number <= *last_depth_number_) {
        return false;
    }
    rs2::frameset aligned = settings.align_depth ? align_.process(frames) : frames;
    const auto color = aligned.get_color_frame();
    const auto depth = aligned.get_depth_frame();
    if (!color || !depth) return false;
    rs2::frame filtered_depth = depth;
    if (settings.spatial_filter) filtered_depth = spatial_filter_.process(filtered_depth);
    if (settings.temporal_filter) filtered_depth = temporal_filter_.process(filtered_depth);
    if (settings.hole_filling) filtered_depth = hole_filter_.process(filtered_depth);

    const auto filtered = filtered_depth.as<rs2::depth_frame>();
    if (settings.require_fresh_depth) {
        // RGB can continue updating while the synchronized depth image is held.
        const auto payload = static_cast<const unsigned char*>(filtered.get_data());
        const int bytes = filtered.get_data_size();
        if (!payload || bytes <= 0) return false;
        if (last_depth_pixels_.size() == static_cast<std::size_t>(bytes) &&
            std::memcmp(last_depth_pixels_.data(), payload, bytes) == 0) {
            return false;
        }
        last_depth_number_ = depth_number;
        last_depth_pixels_.assign(payload, payload + bytes);
        depth_recovery_attempted_ = false;
    }
    color_frame = cv::Mat(color.get_height(), color.get_width(), CV_8UC3,
                            const_cast<void*>(color.get_data()), color.get_stride_in_bytes()).clone();
    depth_frame = cv::Mat(filtered.get_height(), filtered.get_width(), CV_16UC1,
                            const_cast<void*>(filtered.get_data()), filtered.get_stride_in_bytes()).clone();
    ++last_frame_id_;
    return true;
}

int DepthCamera::DiscardQueuedFrames(int max_frames) {
    if (!initialized_ || max_frames <= 0) return 0;

    try {
        int discarded_frames = 0;
        rs2::frameset queued_frames;
        while (discarded_frames < max_frames &&
            pipeline_.poll_for_frames(&queued_frames)) {
            ++discarded_frames;
        }
        return discarded_frames;
    } catch (const rs2::error& error) {
        std::cerr << "[DepthCamera] Failed to discard queued frames: "
            << error.what() << std::endl;
        return -1;
    }
}

void DepthCamera::ResetAfterMotion() {
    if (!initialized_) return;
    spatial_filter_ = rs2::spatial_filter();
    if (config_.realsense.temporal_filter) {
        temporal_filter_ = rs2::temporal_filter();
    }
    if (config_.realsense.hole_filling) {
        hole_filter_ = rs2::hole_filling_filter();
    }
}

bool DepthCamera::GetIntrinsics(float* fx, float* fy, float* cx, float* cy) const {
    if (!initialized_) return false;
    *fx = intrinsics_.fx;
    *fy = intrinsics_.fy;
    *cx = intrinsics_.ppx;
    *cy = intrinsics_.ppy;
    return true;
}

bool DepthCamera::Deproject(int pixel_x, int pixel_y, uint16_t depth_mm,
                            float point_3d[3]) const {
    if (!initialized_ || depth_mm == 0) return false;

    float depth_m = static_cast<float>(depth_mm) * depth_scale_;

    // 使用 RealSense 内参反投影
    float pixel[2] = {static_cast<float>(pixel_x), static_cast<float>(pixel_y)};
    rs2_deproject_pixel_to_point(point_3d, &intrinsics_, pixel, depth_m);

    return true;
}

}  // namespace perceptive_grasp
