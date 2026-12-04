// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef CAMERA_VIEW_H
#define CAMERA_VIEW_H

#include <chrono>
#include <condition_variable>
#include <filesystem>  // NOLINT(build/c++17)
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

namespace perceptive_grasp {

struct CameraViewOverlay {
    cv::Rect box;
    std::string label;
    std::optional<cv::Point> grasp_pixel;
    struct GeometryLine {
        cv::Point from;
        cv::Point to;
        cv::Scalar color;
        std::string label;
    };
    std::vector<GeometryLine> geometry;
    std::string geometry_summary;
};

class CameraView {
public:
    explicit CameraView(std::filesystem::path directory);
    ~CameraView();

    bool LiveFrameDue() const;
    void PublishLive(const cv::Mat& color, const cv::Mat& depth,
                    std::string stage, CameraViewOverlay overlay = {});
    void PublishPlan(const cv::Mat& color, const cv::Mat& depth,
                    std::string summary, CameraViewOverlay overlay);

private:
    struct Frame {
        cv::Mat color;
        cv::Mat depth;
        std::string title;
        CameraViewOverlay overlay;
    };

    void EncodeFrames();
    void WriteFrame(Frame frame, const char* name);

    std::filesystem::path directory_;
    std::chrono::steady_clock::time_point next_live_frame_{};
    std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<Frame> live_;
    std::optional<Frame> plan_;
    bool stopping_ = false;
    std::thread encoder_;
};

}  // namespace perceptive_grasp
#endif
