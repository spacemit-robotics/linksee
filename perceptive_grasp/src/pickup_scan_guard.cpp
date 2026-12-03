// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "mobile_pickup.h"

#include <stdexcept>

#ifdef ENABLE_PICKUP_ROS_SCAN
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#endif

namespace perceptive_grasp {

#ifdef ENABLE_PICKUP_ROS_SCAN
struct PickupScanGuard::Impl {
    explicit Impl(const MobilePickupConfig& settings) : config(settings) {
        context = std::make_shared<rclcpp::Context>();
        context->init(0, nullptr);
        node = std::make_shared<rclcpp::Node>(
            "linksee_pickup_clearance", rclcpp::NodeOptions().context(context));
        subscription = node->create_subscription<sensor_msgs::msg::LaserScan>(
            config.scan_topic, rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
                std::lock_guard<std::mutex> lock(mutex);
                latest.reset();
                const auto& stamp = scan->header.stamp;
                if (scan->header.frame_id != config.scan_frame || stamp.sec < 0 ||
                    stamp.nanosec >= 1000000000) return;
                const auto published = rclcpp::Time(stamp, RCL_SYSTEM_TIME);
                const auto age = rclcpp::Clock(RCL_SYSTEM_TIME).now() - published;
                if (published.nanoseconds() > 0 && age.nanoseconds() >= 0 &&
                    age.nanoseconds() <= 250000000) {
                    latest = std::move(scan);
                    received = std::chrono::steady_clock::now() -
                        std::chrono::nanoseconds(age.nanoseconds());
                }
            });
        rclcpp::ExecutorOptions options;
        options.context = context;
        executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
        executor->add_node(node);
        worker = std::thread([this]() {
            try {
                executor->spin();
            } catch (...) {
                std::lock_guard<std::mutex> lock(mutex);
                latest.reset();
            }
        });
    }

    ~Impl() {
        context->shutdown("Linksee pickup finished");
        if (worker.joinable()) worker.join();
    }

    MobilePickupConfig config;
    std::shared_ptr<rclcpp::Context> context;
    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
    std::thread worker;
    mutable std::mutex mutex;
    sensor_msgs::msg::LaserScan::ConstSharedPtr latest;
    std::chrono::steady_clock::time_point received;
};

PickupScanGuard::PickupScanGuard(const MobilePickupConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}
bool PickupScanGuard::Supported() { return true; }

bool PickupScanGuard::Clear(float step_m) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto& scan = impl_->latest;
    return scan && std::chrono::steady_clock::now() - impl_->received <=
        std::chrono::milliseconds(250) &&
        PickupScanClear(scan->ranges, scan->angle_min, scan->angle_increment,
                        scan->range_min, scan->range_max, impl_->config.scan_half_width_m,
                        impl_->config.scan_front_margin_m + step_m);
}
#else
struct PickupScanGuard::Impl {};

PickupScanGuard::PickupScanGuard(const MobilePickupConfig&) {
    throw std::runtime_error("mobile pickup approach requires ENABLE_PICKUP_ROS_SCAN");
}
bool PickupScanGuard::Supported() { return false; }
bool PickupScanGuard::Clear(float) const { return false; }
#endif

PickupScanGuard::~PickupScanGuard() = default;

}  // namespace perceptive_grasp
