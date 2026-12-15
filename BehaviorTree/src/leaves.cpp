// Copyright (c) 2026 Semy BENADY
// SPDX-License-Identifier: Apache-2.0

#include "leaves.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace roscket_bt
{

namespace
{

double wrap_angle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// Mean free distance on the left and on the right of the LiDAR, capped at one meter so
// that one long gap does not decide alone. A missing echo counts as free space in Gazebo,
// where it reads infinity, and is skipped otherwise.
double open_side(const sensor_msgs::msg::LaserScan & scan)
{
    const double cap = 1.0;
    double left = 0.0;
    double right = 0.0;
    int left_count = 0;
    int right_count = 0;

    for (size_t i = 0; i < scan.ranges.size(); ++i) {
        double r = scan.ranges[i];
        if (std::isinf(r) || r > scan.range_max) {
            r = cap;
        } else if (std::isnan(r) || r < scan.range_min) {
            continue;
        }
        r = std::min(r, cap);
        const double a = wrap_angle(scan.angle_min + i * scan.angle_increment);
        if (a > 0.0) {
            left += r;
            ++left_count;
        } else {
            right += r;
            ++right_count;
        }
    }

    const double left_mean = left_count > 0 ? left / left_count : 0.0;
    const double right_mean = right_count > 0 ? right / right_count : 0.0;
    return left_mean >= right_mean ? 1.0 : -1.0;
}

}  // namespace

roscket_interfaces::msg::FieldCommand stop_command()
{
    roscket_interfaces::msg::FieldCommand command;
    command.override = true;
    return command;
}

ScanLost::ScanLost(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx))
{
}

BT::PortsList ScanLost::providedPorts()
{
    return {BT::InputPort<double>("timeout", 0.5, "Seconds without a scan")};
}

BT::NodeStatus ScanLost::tick()
{
    const double timeout = getInput<double>("timeout").value();
    if (!ctx_->scan || (ctx_->clock->now() - ctx_->scan_time).seconds() > timeout) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
}

Stop::Stop(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{
}

BT::PortsList Stop::providedPorts()
{
    return {};
}

BT::NodeStatus Stop::tick()
{
    ctx_->command = stop_command();
    return BT::NodeStatus::SUCCESS;
}

Stuck::Stuck(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx))
{
}

BT::PortsList Stuck::providedPorts()
{
    return {
        BT::InputPort<double>("window", 2.0, "Seconds of observation"),
        BT::InputPort<double>("min_distance", 0.03, "Meters below which the robot is stuck"),
        BT::InputPort<double>("min_rotation", 0.2, "Radians below which the robot is stuck"),
    };
}

BT::NodeStatus Stuck::tick()
{
    const double window = getInput<double>("window").value();
    const double min_distance = getInput<double>("min_distance").value();
    const double min_rotation = getInput<double>("min_rotation").value();
    const rclcpp::Time now = ctx_->clock->now();

    // A robot that was just told to move has not had time to show it.
    if (ctx_->odom.empty() || (now - ctx_->moving_since).seconds() < window) {
        return BT::NodeStatus::FAILURE;
    }

    // Most recent pose that is at least window seconds old.
    const Pose2D * old = nullptr;
    for (const Pose2D & p : ctx_->odom) {
        if ((now - p.time).seconds() < window) {
            break;
        }
        old = &p;
    }
    if (old == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    const Pose2D & current = ctx_->odom.back();
    const double distance = std::hypot(current.x - old->x, current.y - old->y);
    const double rotation = std::abs(wrap_angle(current.yaw - old->yaw));
    if (distance < min_distance && rotation < min_rotation) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
}

TurnToOpenSpace::TurnToOpenSpace(
    const std::string & name, const BT::NodeConfig & config, ContextPtr ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
{
}

BT::PortsList TurnToOpenSpace::providedPorts()
{
    return {
        BT::InputPort<double>("duration", 1.5, "Seconds of rotation"),
        BT::InputPort<double>("angular_speed", 1.2, "Rotation speed in rad/s"),
    };
}

BT::NodeStatus TurnToOpenSpace::onStart()
{
    // The side is chosen once, so that the robot does not hesitate between left and right
    // when it faces a corner.
    direction_ = ctx_->scan ? open_side(*ctx_->scan) : 1.0;
    start_ = ctx_->clock->now();
    return onRunning();
}

BT::NodeStatus TurnToOpenSpace::onRunning()
{
    const double duration = getInput<double>("duration").value();
    const double speed = getInput<double>("angular_speed").value();
    if ((ctx_->clock->now() - start_).seconds() >= duration) {
        return BT::NodeStatus::SUCCESS;
    }
    ctx_->command = stop_command();
    ctx_->command.override_cmd.angular.z = direction_ * speed;
    return BT::NodeStatus::RUNNING;
}

void TurnToOpenSpace::onHalted()
{
}

Wander::Wander(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{
}

BT::PortsList Wander::providedPorts()
{
    return {
        BT::InputPort<double>("wander_gain", 0.15, "Weight of the wander schema in m/s"),
        BT::InputPort<double>("repulsion_gain", 0.01, "Weight of the repulsion schema"),
    };
}

BT::NodeStatus Wander::tick()
{
    roscket_interfaces::msg::FieldCommand command;
    command.wander_gain = getInput<double>("wander_gain").value();
    command.repulsion_gain = getInput<double>("repulsion_gain").value();
    ctx_->command = command;
    return BT::NodeStatus::SUCCESS;
}

}  // namespace roscket_bt
