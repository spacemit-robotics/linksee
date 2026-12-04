/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file grasp_depth_test.cpp
 * @brief Unit tests for mask-constrained grasp depth sampling.
 */

#include <cassert>
#include <stdexcept>

#include <opencv2/core.hpp>

#include "grasp_depth.h"

namespace {

void TestDepthRecoveryInsideTargetMask() {
    using perceptive_grasp::GraspDepthSample;
    using perceptive_grasp::SampleSupportedMaskDepth;
    cv::Mat depth = cv::Mat::zeros(44, 68, CV_16UC1);
    cv::Mat mask = cv::Mat::zeros(depth.size(), CV_8UC1);
    mask(cv::Rect(6, 12, 56, 20)).setTo(255);
    const cv::Point target_center(32, 21);
    depth.at<uint16_t>(21, 32) = 602;
    depth(cv::Rect(27, 3, 10, 5)).setTo(600);
    depth(cv::Rect(44, 20, 2, 5)).setTo(350);
    depth(cv::Rect(46, 20, 2, 5)).setTo(590);

    GraspDepthSample sample;
    if (!perceptive_grasp::SampleMaskedDepthNearPixel(depth, mask, target_center.x, target_center.y, 12, &sample) ||
        sample.sample_count != 1 || SampleSupportedMaskDepth(depth, mask, target_center, &sample)) {
        throw std::runtime_error("sparse, mixed-depth or off-mask pixels cannot recover pickup depth");
    }

    depth(cv::Rect(49, 18, 8, 8)).setTo(540);
    if (!SampleSupportedMaskDepth(depth, mask, target_center, &sample) ||
        sample.x < 49 || sample.x > 56 || sample.y < 18 || sample.y > 25 ||
        sample.depth_mm != 540 || sample.sample_count < 12) {
        throw std::runtime_error("center depth holes should recover from a measured patch on the target");
    }
}

void TestLocalForegroundPatchRejectsFloorAndDistantDepth() {
    using perceptive_grasp::GraspDepthSample;
    using perceptive_grasp::SampleSupportedMaskDepth;
    cv::Mat depth(44, 64, CV_16UC1, cv::Scalar(460));
    cv::Mat mask(depth.size(), CV_8UC1, cv::Scalar(255));
    depth(cv::Rect(24, 14, 6, 7)).setTo(410);
    depth(cv::Rect(49, 14, 7, 7)).setTo(390);
    const auto foreground = [](cv::Point, uint16_t mm) { return mm < 440; };
    GraspDepthSample sample;
    if (!SampleSupportedMaskDepth(depth, mask, {20, 17}, &sample, 10, foreground) ||
        sample.x < 24 || sample.x > 29 || sample.depth_mm != 410) {
        throw std::runtime_error("pick a supported foreground patch beside the floor reading");
    }
    if (SampleSupportedMaskDepth(depth, mask, {20, 17}, &sample, 3, foreground)) {
        throw std::runtime_error("a patch outside the local section must not be borrowed");
    }
}

}  // namespace

int main() {
    TestDepthRecoveryInsideTargetMask();
    TestLocalForegroundPatchRejectsFloorAndDistantDepth();
    cv::Mat depth = cv::Mat::zeros(20, 20, CV_16UC1);
    cv::Mat mask = cv::Mat::zeros(20, 20, CV_8UC1);
    for (int y = 4; y <= 15; ++y) {
        for (int x = 4; x <= 15; ++x) {
            mask.at<uint8_t>(y, x) = 255;
            depth.at<uint16_t>(y, x) = x < 10 ? 700 : 1100;
        }
    }

    perceptive_grasp::GraspDepthSample right_sample;
    assert(perceptive_grasp::SampleMaskedDepthNearPixel(
        depth, mask, 14, 10, 4, &right_sample));
    assert(right_sample.x == 14);
    assert(right_sample.y == 10);
    assert(right_sample.depth_mm == 1100);

    depth.at<uint16_t>(10, 15) = 0;
    perceptive_grasp::GraspDepthSample snapped_sample;
    assert(perceptive_grasp::SampleMaskedDepthNearPixel(
        depth, mask, 16, 10, 4, &snapped_sample));
    assert(snapped_sample.x == 15);
    assert(snapped_sample.y == 9 || snapped_sample.y == 11);
    assert(snapped_sample.depth_mm == 1100);

    cv::Mat empty_depth = cv::Mat::zeros(20, 20, CV_16UC1);
    perceptive_grasp::GraspDepthSample invalid_sample;
    assert(!perceptive_grasp::SampleMaskedDepthNearPixel(
        empty_depth, mask, 10, 10, 4, &invalid_sample));

    cv::Mat stale_depth(20, 20, CV_16UC1, cv::Scalar(20434));
    assert(!perceptive_grasp::SampleMaskedDepthNearPixel(
        stale_depth, mask, 10, 10, 4, &invalid_sample));

    stale_depth.at<uint16_t>(10, 11) = 900;
    perceptive_grasp::GraspDepthSample recovered_sample;
    assert(perceptive_grasp::SampleMaskedDepthNearPixel(
        stale_depth, mask, 10, 10, 4, &recovered_sample));
    assert(recovered_sample.x == 11);
    assert(recovered_sample.y == 10);
    assert(recovered_sample.depth_mm == 900);

    return 0;
}
