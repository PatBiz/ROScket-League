// Copyright (c) 2026 Semy BENADY
// SPDX-License-Identifier: Apache-2.0

// Leaves of the behavior tree. They read the sensors through the shared context and write
// the command for the force field, which the node publishes after each tick.

#pragma once

#include <deque>
#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "roscket_interfaces/msg/field_command.hpp"

namespace roscket_bt
{

struct Pose2D
{
    rclcpp::Time time;
    double x;
    double y;
    double yaw;
};

struct Context
{
    rclcpp::Clock::SharedPtr clock;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    rclcpp::Time scan_time{0, 0, RCL_ROS_TIME};
    std::deque<Pose2D> odom;
    // Since when the tree has been asking the force field to move the robot.
    rclcpp::Time moving_since{0, 0, RCL_ROS_TIME};
    roscket_interfaces::msg::FieldCommand command;
};

using ContextPtr = std::shared_ptr<Context>;

// Command that stops the robot. The node starts every tick from it, so a tree that sets
// nothing leaves the robot still.
roscket_interfaces::msg::FieldCommand stop_command();

// Succeeds when no scan arrived for timeout seconds.
class ScanLost : public BT::ConditionNode
{
public:
    ScanLost(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ContextPtr ctx_;
};

// Asks the force field for a zero velocity.
class Stop : public BT::SyncActionNode
{
public:
    Stop(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ContextPtr ctx_;
};

// Succeeds when the robot asked to move has barely moved for window seconds, which is how
// a local minimum of the force field shows up.
class Stuck : public BT::ConditionNode
{
public:
    Stuck(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ContextPtr ctx_;
};

// Turns in place toward the side with the most free space, for duration seconds.
class TurnToOpenSpace : public BT::StatefulActionNode
{
public:
    TurnToOpenSpace(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx);
    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    ContextPtr ctx_;
    rclcpp::Time start_{0, 0, RCL_ROS_TIME};
    double direction_ = 1.0;
};

// Sets the wander and repulsion schemas. It is synchronous and rewrites the command on
// every tick, because a ReactiveFallback accepts a single asynchronous child.
class Wander : public BT::SyncActionNode
{
public:
    Wander(const std::string & name, const BT::NodeConfig & config, ContextPtr ctx);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ContextPtr ctx_;
};

}  // namespace roscket_bt
