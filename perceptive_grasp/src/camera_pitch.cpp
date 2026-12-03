/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */

#include "camera_pitch.h"

#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <stdexcept>
#include <thread>

#include <yaml-cpp/yaml.h>

extern char** environ;

namespace perceptive_grasp {
namespace {

void Require(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

cv::Vec3d Vector(const YAML::Node& node) {
    Require(node.IsSequence() && node.size() == 3, "pitch model requires a 3-vector");
    cv::Vec3d value;
    for (int i = 0; i < 3; ++i) {
        value[i] = node[i].as<double>();
        Require(std::isfinite(value[i]), "pitch model contains a non-finite vector");
    }
    return value;
}

cv::Matx44d Transform(const YAML::Node& node) {
    Require(node.IsSequence() && node.size() == 4, "pitch reference requires a 4x4 transform");
    cv::Matx44d result;
    for (int i = 0; i < 4; ++i) {
        Require(node[i].IsSequence() && node[i].size() == 4, "invalid pitch reference row");
        for (int j = 0; j < 4; ++j) {
            result(i, j) = node[i][j].as<double>();
            Require(std::isfinite(result(i, j)), "non-finite pitch reference");
        }
    }
    const cv::Matx33d r = result.get_minor<3, 3>(0, 0);
    Require(cv::norm(r.t() * r - cv::Matx33d::eye()) < 1e-5 &&
                std::abs(cv::determinant(r) - 1) < 1e-5 &&
                result(3, 0) == 0 && result(3, 1) == 0 &&
                result(3, 2) == 0 && result(3, 3) == 1,
            "pitch reference is not a rigid transform");
    return result;
}

speed_t BaudRate(int baud) {
    switch (baud) {
        case 1000000: return B1000000;
        case 500000: return B500000;
        case 115200: return B115200;
        case 57600: return B57600;
        case 38400: return B38400;
        default: throw std::runtime_error("unsupported camera pitch baud rate");
    }
}

int Word(const unsigned char* data) {
    return static_cast<int>(data[0]) | static_cast<int>(data[1]) << 8;
}

}  // namespace

CameraPitchCalibration LoadCameraPitchCalibration(
    const std::string& filename, const std::string& camera_backend) {
    const auto node = YAML::LoadFile(filename);
    const auto backend = camera_backend == "d435i" ? "realsense" : camera_backend;
    Require(node["schema"].as<int>() == 1 &&
                (backend == "realsense" || backend == "spacemit_las2") &&
                node["camera_backend"].as<std::string>() == backend,
            "pitch model does not match the selected real camera backend");
    CameraPitchCalibration value;
    value.port = node["port"].as<std::string>();
    value.camera_serial = node["camera_serial"].as<std::string>();
    value.base_frame = node["base_frame"].as<std::string>();
    value.servo_id = node["servo_id"].as<int>();
    value.baud = node["baud"].as<int>();
    value.model_number = node["model_number"].as<int>();
    value.reference_ticks = node["reference_ticks"].as<int>();
    value.min_ticks = node["min_ticks"].as<int>();
    value.max_ticks = node["max_ticks"].as<int>();
    value.axis_base = Vector(node["axis_base"]);
    value.pivot_base_m = Vector(node["pivot_base_m"]);
    value.radians_per_tick = node["radians_per_tick"].as<double>();
    value.reference = Transform(node["T_base_camera_reference"]);
    Require(std::filesystem::path(value.port).is_absolute() && !value.camera_serial.empty() &&
                !value.base_frame.empty() && value.servo_id >= 0 && value.servo_id <= 253 &&
                value.model_number == 777,
            "invalid camera or servo identity in pitch model");
    Require(value.min_ticks >= 0 && value.min_ticks <= value.reference_ticks &&
                value.reference_ticks <= value.max_ticks && value.max_ticks < 4096 &&
                value.max_ticks - value.min_ticks >= 64 &&
                value.max_ticks - value.min_ticks < 2048 &&
                std::abs(cv::norm(value.axis_base) - 1.0) < 1e-5 &&
                value.radians_per_tick > 0 && value.radians_per_tick <= 0.01 &&
                value.radians_per_tick * (value.max_ticks - value.min_ticks) >= CV_PI / 36 &&
                value.radians_per_tick * (value.max_ticks - value.min_ticks) < CV_PI,
            "invalid or uncalibrated pitch travel or axis");
    (void)BaudRate(value.baud);
    return value;
}

cv::Matx44d CameraPitchCalibration::At(int ticks) const {
    Require(min_ticks <= ticks && ticks <= max_ticks,
            "camera pitch is outside the calibrated range");
    const auto& a = axis_base;
    const double angle = radians_per_tick * (ticks - reference_ticks);
    const cv::Matx33d cross(
        0, -a[2], a[1], a[2], 0, -a[0], -a[1], a[0], 0);
    const cv::Matx33d rotation =
        cv::Matx33d::eye() + std::sin(angle) * cross +
        (1.0 - std::cos(angle)) * (cross * cross);
    const cv::Vec3d offset = pivot_base_m - rotation * pivot_base_m;
    return cv::Matx44d(
        rotation(0, 0), rotation(0, 1), rotation(0, 2), offset[0],
        rotation(1, 0), rotation(1, 1), rotation(1, 2), offset[1],
        rotation(2, 0), rotation(2, 1), rotation(2, 2), offset[2],
        0, 0, 0, 1) * reference;
}

bool MoveCalibratedCameraPitch(const CameraPitchCalibration& calibration, int ticks,
                                const std::atomic<bool>& cancelled) {
    if (cancelled.load() || ticks < calibration.min_ticks || ticks > calibration.max_ticks) {
        return false;
    }
    const std::string executable = (std::filesystem::read_symlink("/proc/self/exe").parent_path() /
        "linksee-camera-pitch").string();
    std::array<std::string, 11> fields = {"python3", executable, calibration.port,
        std::to_string(calibration.servo_id), std::to_string(calibration.baud),
        "--calibrated-move", std::to_string(ticks), "--calibrated-travel",
        std::to_string(calibration.min_ticks), std::to_string(calibration.max_ticks),
        "--allow-motion"};
    std::array<char*, fields.size() + 1> arguments{};
    for (std::size_t i = 0; i < fields.size(); ++i) arguments[i] = fields[i].data();
    pid_t pid = 0;
    if (posix_spawnp(&pid, fields[0].c_str(), nullptr, nullptr, arguments.data(), environ) != 0) {
        throw std::runtime_error("cannot start linksee-camera-pitch");
    }
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::seconds(100);
    auto interrupted_at = Clock::time_point{};
    for (;;) {
        int status = 0;
        const auto waiting = waitpid(pid, &status, WNOHANG);
        if (waiting == pid) {
            return interrupted_at == Clock::time_point{} && !cancelled.load() &&
                WIFEXITED(status) && WEXITSTATUS(status) == 0;
        }
        if (waiting < 0 && errno != EINTR) return false;
        const auto now = Clock::now();
        if (interrupted_at == Clock::time_point{} && (cancelled.load() || now >= deadline)) {
            // The helper verifies a hold in its SIGTERM handler.
            kill(pid, SIGTERM);
            interrupted_at = now;
        } else if (interrupted_at != Clock::time_point{} &&
                    now - interrupted_at >= std::chrono::seconds(5)) {
            kill(pid, SIGKILL);
            while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
}

CameraPitchReader::CameraPitchReader(const CameraPitchCalibration& calibration)
    : calibration_(calibration) {
    const auto baud = BaudRate(calibration.baud);
    fd_ = open(calibration.port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    Require(fd_ >= 0, "cannot open camera pitch serial port");
    try {
        termios settings{};
        Require(flock(fd_, LOCK_EX | LOCK_NB) == 0, "camera pitch serial port is busy");
        Require(tcgetattr(fd_, &settings) == 0, "cannot read pitch serial settings");
        cfmakeraw(&settings);
        settings.c_cflag = (settings.c_cflag | CLOCAL | CREAD) & ~(CRTSCTS | CSTOPB);
        Require(cfsetispeed(&settings, baud) == 0 && cfsetospeed(&settings, baud) == 0 &&
                    tcsetattr(fd_, TCSANOW, &settings) == 0,
                "cannot configure camera pitch serial port");
        unsigned char model[2];
        Read(3, sizeof(model), model);
        Require(Word(model) == calibration.model_number, "camera pitch servo model mismatch");
    } catch (...) {
        close(fd_);
        throw;
    }
}

CameraPitchReader::~CameraPitchReader() { close(fd_); }

void CameraPitchReader::Read(int address, int count, unsigned char* output) const {
    const auto id = static_cast<unsigned char>(calibration_.servo_id);
    std::array<unsigned char, 8> request = {
        255, 255, id, 4, 2, static_cast<unsigned char>(address),
        static_cast<unsigned char>(count), 0};
    request.back() = static_cast<unsigned char>(~(id + 4 + 2 + address + count));
    Require(tcflush(fd_, TCIFLUSH) == 0 &&
                write(fd_, request.data(), request.size()) == static_cast<ssize_t>(request.size()),
            "cannot send camera pitch READ");
    std::array<unsigned char, 128> data{};
    size_t used = 0;
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(100);
    while (used < data.size()) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - Clock::now()).count();
        if (ms <= 0) break;
        pollfd wait{fd_, POLLIN, 0};
        if (poll(&wait, 1, static_cast<int>(ms)) <= 0) break;
        const auto bytes = read(fd_, data.data() + used, data.size() - used);
        if (bytes <= 0) break;
        used += static_cast<size_t>(bytes);
        for (size_t i = 0; i + 6 <= used; ++i) {
            const auto* frame = data.data() + i;
            if (frame[0] != 255 || frame[1] != 255 || frame[2] != id) continue;
            const size_t size = frame[3] + 4;
            if (size < 6 || size > used - i) continue;
            if (size == request.size() && std::equal(request.begin(), request.end(), frame)) {
                continue;
            }
            unsigned char sum = 0;
            for (size_t j = 2; j < size; ++j) sum += frame[j];
            if (sum != 255) continue;
            Require(frame[4] == 0 && frame[3] == count + 2, "camera pitch servo reports an error");
            std::copy_n(frame + 5, count, output);
            return;
        }
    }
    throw std::runtime_error("camera pitch servo feedback unavailable");
}

int CameraPitchReader::StationaryTicks() const {
    unsigned char data[11];
    Read(56, sizeof(data), data);
    const int ticks = Word(data);
    Require(data[9] == 0 && data[10] == 0, "camera pitch moving or faulted");
    Require(calibration_.min_ticks <= ticks && ticks <= calibration_.max_ticks,
            "camera pitch feedback outside the calibrated range");
    return ticks;
}

}  // namespace perceptive_grasp
