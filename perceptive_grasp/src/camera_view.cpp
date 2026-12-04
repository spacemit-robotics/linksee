// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "camera_view.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace perceptive_grasp {
namespace {

constexpr auto kLiveInterval = std::chrono::milliseconds(125);
constexpr int kDepthDisplayMaxMm = 1000;
constexpr int kPreviewMaxWidth = 640;

bool ValidFrame(const cv::Mat& color, const cv::Mat& depth) {
    return !color.empty() && color.type() == CV_8UC3 &&
        depth.type() == CV_16UC1 && color.size() == depth.size();
}

void DrawText(cv::Mat& image, const std::string& text, cv::Point position) {
    cv::putText(image, text, position, cv::FONT_HERSHEY_SIMPLEX, 0.50,
                cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(image, text, position, cv::FONT_HERSHEY_SIMPLEX, 0.50,
                cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
}

}  // namespace

CameraView::CameraView(std::filesystem::path directory)
    : directory_(std::move(directory)), encoder_(&CameraView::EncodeFrames, this) {}

CameraView::~CameraView() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    encoder_.join();
}

bool CameraView::LiveFrameDue() const {
    return std::chrono::steady_clock::now() >= next_live_frame_;
}

void CameraView::PublishLive(const cv::Mat& color, const cv::Mat& depth,
                            std::string stage, CameraViewOverlay overlay) {
    if (!LiveFrameDue() || !ValidFrame(color, depth)) return;
    next_live_frame_ = std::chrono::steady_clock::now() + kLiveInterval;
    Frame frame{color.clone(), depth.clone(), std::move(stage), std::move(overlay)};
    {
        std::lock_guard<std::mutex> lock(mutex_);
        live_ = std::move(frame);
    }
    ready_.notify_one();
}

void CameraView::PublishPlan(const cv::Mat& color, const cv::Mat& depth,
                            std::string summary, CameraViewOverlay overlay) {
    if (!ValidFrame(color, depth)) return;
    next_live_frame_ = std::chrono::steady_clock::now() + kLiveInterval;
    Frame frame{color.clone(), depth.clone(), std::move(summary), std::move(overlay)};
    {
        std::lock_guard<std::mutex> lock(mutex_);
        plan_ = std::move(frame);
        live_.reset();
    }
    ready_.notify_one();
}

void CameraView::EncodeFrames() {
    bool reported_error = false;
    while (true) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || live_ || plan_; });
        if (stopping_ && !plan_) return;
        const bool is_plan = plan_.has_value();
        auto& pending = is_plan ? plan_ : live_;
        Frame frame = std::move(*pending);
        pending.reset();
        lock.unlock();
        try {
            WriteFrame(std::move(frame), is_plan ? "plan.jpg" : "live.jpg");
        } catch (const std::exception& error) {
            if (!reported_error) {
                std::cerr << "[Main] Camera view could not publish a frame: " << error.what() << '\n';
                reported_error = true;
            }
        }
    }
}

void CameraView::WriteFrame(Frame frame, const char* name) {
    cv::Mat depth8, depth_color;
    frame.depth.convertTo(depth8, CV_8U, 255.0 / kDepthDisplayMaxMm);
    cv::applyColorMap(depth8, depth_color, cv::COLORMAP_TURBO);
    depth_color.setTo(cv::Scalar(0, 0, 0), frame.depth == 0);
    const cv::Rect image_bounds({}, frame.color.size());
    const cv::Rect box = frame.overlay.box & image_bounds;
    if (!box.empty()) {
        cv::rectangle(frame.color, box, cv::Scalar(70, 235, 135), 2);
        DrawText(frame.color, frame.overlay.label, {box.x, std::max(38, box.y - 6)});
    }
    for (auto* view : {&frame.color, &depth_color}) {
        for (const auto& section : frame.overlay.geometry) {
            cv::line(*view, section.from, section.to, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
            cv::line(*view, section.from, section.to, section.color, 2, cv::LINE_AA);
            if (!section.label.empty() && image_bounds.contains(section.from)) {
                DrawText(*view, section.label, section.from + cv::Point(2, -4));
            }
        }
        if (!frame.overlay.geometry_summary.empty()) {
            DrawText(*view, frame.overlay.geometry_summary, {12, 48});
        }
    }
    if (frame.overlay.grasp_pixel && image_bounds.contains(*frame.overlay.grasp_pixel)) {
        for (auto* image : {&frame.color, &depth_color}) {
            cv::drawMarker(*image, *frame.overlay.grasp_pixel, cv::Scalar(0, 0, 0),
                            cv::MARKER_CROSS, 23, 5, cv::LINE_AA);
            cv::drawMarker(*image, *frame.overlay.grasp_pixel, cv::Scalar(255, 245, 100),
                            cv::MARKER_CROSS, 23, 2, cv::LINE_AA);
        }
    }
    DrawText(frame.color, "RGB  /  " + frame.title, {12, 25});
    DrawText(depth_color, "DEPTH  /  0-1000 mm", {12, 25});
    cv::Mat composite;
    cv::hconcat(frame.color, depth_color, composite);
    if (frame.color.cols > kPreviewMaxWidth) {
        const double scale = static_cast<double>(kPreviewMaxWidth) / frame.color.cols;
        cv::resize(composite, composite, {}, scale, scale, cv::INTER_AREA);
    }
    std::vector<unsigned char> jpeg;
    if (!cv::imencode(".jpg", composite, jpeg, {cv::IMWRITE_JPEG_QUALITY, 80})) {
        throw std::runtime_error("JPEG encoding failed");
    }
    const auto publish = [&](const char* filename) {
        const auto destination = directory_ / filename;
        const auto temporary = directory_ / (std::string(filename) + ".tmp");
        std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
        file.write(reinterpret_cast<const char*>(jpeg.data()), static_cast<std::streamsize>(jpeg.size()));
        file.close();
        if (!file) throw std::runtime_error("JPEG output failed");
        std::filesystem::rename(temporary, destination);
    };
    publish(name);
    if (frame.overlay.grasp_pixel || !frame.overlay.geometry.empty()) publish("live.jpg");
}

}  // namespace perceptive_grasp
