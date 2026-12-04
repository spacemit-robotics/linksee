/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CAMERA_PITCH_H
#define CAMERA_PITCH_H

#include <atomic>
#include <string>

#include <opencv2/core.hpp>

namespace perceptive_grasp {

struct CameraPitchCalibration {
    std::string port;
    std::string camera_serial;
    std::string base_frame;
    int servo_id;
    int baud;
    int model_number;
    int reference_ticks;
    int min_ticks;
    int max_ticks;
    cv::Vec3d axis_base;
    cv::Vec3d pivot_base_m;
    double radians_per_tick;
    cv::Matx44d reference;

    cv::Matx44d At(int ticks) const;
};

CameraPitchCalibration LoadCameraPitchCalibration(
    const std::string& filename, const std::string& camera_backend);

// Run the same bounded actuator used by the calibration tools.
bool MoveCalibratedCameraPitch(const CameraPitchCalibration& calibration, int ticks,
                                const std::atomic<bool>& cancelled);

// Owns the serial lease for one exposure bracket. Sends only register READs.
class CameraPitchReader {
public:
    explicit CameraPitchReader(const CameraPitchCalibration& calibration);
    ~CameraPitchReader();
    CameraPitchReader(const CameraPitchReader&) = delete;
    CameraPitchReader& operator=(const CameraPitchReader&) = delete;

    int StationaryTicks() const;

private:
    void Read(int address, int count, unsigned char* output) const;
    const CameraPitchCalibration& calibration_;
    int fd_ = -1;
};

}  // namespace perceptive_grasp

#endif  // CAMERA_PITCH_H
