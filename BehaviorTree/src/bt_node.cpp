// Copyright (c) 2026 Semy BENADY
// SPDX-License-Identifier: Apache-2.0

// Ticks the behavior tree at a fixed rate and publishes the command it produces for the
// force field. The tree decides what to do, the force field decides how to move.

#include <chrono>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "leaves.hpp"
#include "roscket_interfaces/msg/field_command.hpp"

namespace roscket_bt
{

class BehaviorTreeNode : public rclcpp::Node
{
public:
    BehaviorTreeNode()
    : Node("behavior_tree"),
        ctx_(std::make_shared<Context>())
    {
        const std::string default_tree =
            ament_index_cpp::get_package_share_directory("roscket_bt") + "/trees/wander.xml";
        const std::string tree_file = declare_parameter<std::string>("tree_file", default_tree);
        const double rate = declare_parameter("tick_rate", 10.0);
        const int groot_port = declare_parameter("groot_port", 1667);

        ctx_->clock = get_clock();
        ctx_->moving_since = now();

        factory_.registerNodeType<ScanLost>("ScanLost", ctx_);
        factory_.registerNodeType<Stop>("Stop", ctx_);
        factory_.registerNodeType<Stuck>("Stuck", ctx_);
        factory_.registerNodeType<TurnToOpenSpace>("TurnToOpenSpace", ctx_);
        factory_.registerNodeType<Wander>("Wander", ctx_);
        tree_ = factory_.createTreeFromFile(tree_file);
        groot_ = std::make_unique<BT::Groot2Publisher>(tree_, groot_port);

        command_pub_ = create_publisher<roscket_interfaces::msg::FieldCommand>(
            "force_field/command", 10);

        // Best effort subscriptions accept both the best effort and the reliable publishers.
        // Arrival times are kept instead of stamps, so that a clock offset between the robot
        // and the PC does not matter.
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
                ctx_->scan = msg;
                ctx_->scan_time = now();
            });
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(*msg);});

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
    }

private:
    void on_odom(const nav_msgs::msg::Odometry & msg)
    {
        const rclcpp::Time t = now();
        const auto & p = msg.pose.pose;
        ctx_->odom.push_back({t, p.position.x, p.position.y, tf2::getYaw(p.orientation)});
        // Ten seconds of history is more than any Stuck window will ask for.
        while (!ctx_->odom.empty() && (t - ctx_->odom.front().time).seconds() > 10.0) {
            ctx_->odom.pop_front();
        }
    }

    void tick()
    {
        ctx_->command = stop_command();
        tree_.tickOnce();

        if (ctx_->command.override) {
            ctx_->moving_since = now();
        }
        ctx_->command.header.stamp = now();
        command_pub_->publish(ctx_->command);
    }

    ContextPtr ctx_;
    BT::BehaviorTreeFactory factory_;
    BT::Tree tree_;
    // Declared after the tree, so that it is destroyed before the tree it watches.
    std::unique_ptr<BT::Groot2Publisher> groot_;

    rclcpp::Publisher<roscket_interfaces::msg::FieldCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roscket_bt

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<roscket_bt::BehaviorTreeNode>());
    rclcpp::shutdown();
    return 0;
}
