// Copyright (c) 2026 Semy BENADY
// SPDX-License-Identifier: Apache-2.0

// Motor schema controller after Arkin. Each schema enabled by the behavior tree gives a
// vector in the robot frame, and the robot follows the sum of these vectors.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "roscket_interfaces/msg/field_command.hpp"

namespace
{

struct Vec2
{
    double x = 0.0;
    double y = 0.0;
};

Vec2 add(Vec2 a, Vec2 b)
{
    return {a.x + b.x, a.y + b.y};
}

double norm(Vec2 v)
{
    return std::hypot(v.x, v.y);
}

}  // namespace

class ForceField : public rclcpp::Node
{
public:
    ForceField()
    : Node("force_field"),
        rng_(std::random_device{}())
    {
        robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        influence_distance_ = declare_parameter("influence_distance", 0.5);
        sector_count_ = declare_parameter("sector_count", 36);
        slow_radius_ = declare_parameter("slow_radius", 0.3);
        turn_gain_ = declare_parameter("turn_gain", 2.0);
        max_linear_ = declare_parameter("max_linear", 0.2);
        max_angular_ = declare_parameter("max_angular", 1.5);
        scan_timeout_ = declare_parameter("scan_timeout", 0.5);
        command_timeout_ = declare_parameter("command_timeout", 0.5);
        wander_min_period_ = declare_parameter("wander_min_period", 2.0);
        wander_max_period_ = declare_parameter("wander_max_period", 5.0);
        wander_max_angle_ = declare_parameter("wander_max_angle", 0.8);
        const double rate = declare_parameter("rate", 10.0);
        field_frame_ = declare_parameter<std::string>("field_frame", odom_frame_);
        field_grid_resolution_ = declare_parameter("field_grid_resolution", 0.3);
        field_half_width_ = declare_parameter("field_half_width", 1.0);
        field_half_height_ = declare_parameter("field_half_height", 0.75);
        field_arrow_scale_ = declare_parameter("field_arrow_scale", 0.8);
        field_max_length_ = declare_parameter("field_max_length", 0.2);
        field_color_max_ = declare_parameter("field_color_max", 0.3);

        // Multipliers on the schema gains received from the tree. The tree still decides
        // whether a schema runs (gain 0 disables it); these scale its weight statically
        // from the YAML file and dynamically through `ros2 param set`.
        repulsion_gain_scale_ = declare_scale("repulsion_gain_scale");
        attraction_gain_scale_ = declare_scale("attraction_gain_scale");
        parameter_callback_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> & parameters) {
                return on_set_parameters(parameters);
            }
        );

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        field_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "force_field/field/sum", 10);
        field_repulsion_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "force_field/field/repulsion", 10);
        field_wander_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "force_field/field/wander", 10);
        field_attraction_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "force_field/field/attraction", 10);

        // The arrival time is kept instead of the stamp, so that a clock offset between the
        // robot and the PC does not make every scan look stale.
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
                scan_ = msg;
                scan_time_ = now();
            });
        command_sub_ = create_subscription<roscket_interfaces::msg::FieldCommand>(
            "force_field/command", 10,
            [this](roscket_interfaces::msg::FieldCommand::ConstSharedPtr msg) {
                command_ = msg;
                command_time_ = now();
            });

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / rate), [this]() {step();});
    }

private:
    static constexpr double max_gain_scale_ = 10.0;

    double declare_scale(const std::string & name)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = "Multiplier on the schema gain sent by the behavior tree";
        descriptor.read_only = false;
        descriptor.floating_point_range.resize(1);
        descriptor.floating_point_range[0].from_value = 0.0;
        descriptor.floating_point_range[0].to_value = max_gain_scale_;
        descriptor.floating_point_range[0].step = 0.0;
        return declare_parameter(name, 1.0, descriptor);
    }

    rcl_interfaces::msg::SetParametersResult on_set_parameters(
        const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters) {
            const auto & name = parameter.get_name();
            if (name != "repulsion_gain_scale" && name != "attraction_gain_scale") {
                continue;
            }
            if (parameter.get_type() != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
                result.successful = false;
                result.reason = name + " must be a double";
                return result;
            }
            const double value = parameter.as_double();
            if (!std::isfinite(value) || value < 0.0 || value > max_gain_scale_) {
                result.successful = false;
                result.reason = name + " must be finite and between 0 and 10";
                return result;
            }
        }
        // Validation passed for every parameter: apply them together.
        for (const auto & parameter : parameters) {
            if (parameter.get_name() == "repulsion_gain_scale") {
                repulsion_gain_scale_ = parameter.as_double();
            } else if (parameter.get_name() == "attraction_gain_scale") {
                attraction_gain_scale_ = parameter.as_double();
            }
        }
        return result;
    }

    void step()
    {
        const rclcpp::Time t = now();
        geometry_msgs::msg::Twist cmd;

        // Without a recent command or a recent scan, the robot stops: a dead tree or a blind
        // LiDAR must never leave the last velocity running.
        if (!command_ || (t - command_time_).seconds() > command_timeout_ ||
            !scan_ || (t - scan_time_).seconds() > scan_timeout_)
        {
            clear_markers();
            cmd_pub_->publish(cmd);
            return;
        }

        if (command_->override) {
            // The tree turned the robot away from where the wander heading pointed.
            redraw_wander_ = true;
            clear_markers();
            cmd_pub_->publish(command_->override_cmd);
            return;
        }

        try {
            const double repulsion_gain = command_->repulsion_gain > 0.0 ?
                command_->repulsion_gain * repulsion_gain_scale_ : 0.0;
            const double wander_gain = command_->wander_gain;
            const double attraction_gain =
                command_->attraction_gain > 0.0 && !command_->header.frame_id.empty() ?
                command_->attraction_gain * attraction_gain_scale_ : 0.0;

            Vec2 repulsion_vec;
            Vec2 wander_vec;
            Vec2 attraction_vec;
            if (repulsion_gain > 0.0) {
                repulsion_vec = repulsion(*scan_, repulsion_gain);
            }
            if (wander_gain > 0.0) {
                wander_vec = wander(t, wander_gain);
            }
            if (attraction_gain > 0.0) {
                attraction_vec = attraction(*command_, attraction_gain);
            }
            const Vec2 sum = add(add(repulsion_vec, wander_vec), attraction_vec);
            try {
                publish_field(t, repulsion_gain, wander_gain, attraction_gain);
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Field visualization skipped: %s", e.what());
                clear_markers();
            }
            cmd = to_twist(sum);
        } catch (const tf2::TransformException & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Robot stopped: %s", e.what());
            clear_markers();
            cmd = geometry_msgs::msg::Twist();
        }
        cmd_pub_->publish(cmd);
    }

    // Repulsive field of the slide on motor schemas, magnitude gain / d^2. The closest point
    // of each sector is used alone, so that a wall seen as many points does not outweigh a
    // pylon seen as a few. The 1 / d0^2 term brings the force to zero at the influence
    // distance instead of letting it jump.
    Vec2 repulsion(const sensor_msgs::msg::LaserScan & scan, double gain)
    {
        const auto scan_tf = tf_buffer_->lookupTransform(
            robot_frame_, scan.header.frame_id, tf2::TimePointZero);
        const double ox = scan_tf.transform.translation.x;
        const double oy = scan_tf.transform.translation.y;
        const double oyaw = tf2::getYaw(scan_tf.transform.rotation);

        const int sectors = std::max(1, static_cast<int>(sector_count_));
        std::vector<double> closest(sectors, std::numeric_limits<double>::infinity());
        std::vector<Vec2> points(sectors);

        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            const double r = scan.ranges[i];
            // The real LDS is expected to report 0 for a missing echo, and Gazebo infinity.
            if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
                continue;
            }
            const double a = scan.angle_min + i * scan.angle_increment + oyaw;
            const Vec2 p{ox + r * std::cos(a), oy + r * std::sin(a)};
            const double d = norm(p);
            if (d >= influence_distance_) {
                continue;
            }
            const double bearing = std::atan2(p.y, p.x);
            int s = static_cast<int>((bearing + M_PI) / (2.0 * M_PI) * sectors);
            s = std::clamp(s, 0, sectors - 1);
            if (d < closest[s]) {
                closest[s] = d;
                points[s] = p;
            }
        }

        Vec2 force;
        const double d0 = influence_distance_;
        for (int s = 0; s < sectors; ++s) {
            if (!std::isfinite(closest[s])) {
                continue;
            }
            const double d = std::max(closest[s], 0.05);
            const double magnitude = gain * (1.0 / (d * d) - 1.0 / (d0 * d0));
            force.x -= magnitude * points[s].x / d;
            force.y -= magnitude * points[s].y / d;
        }
        return force;
    }

    // Noise schema with persistence: a random heading held for a few seconds. The heading is
    // kept in the odom frame, so the robot drives straight between two draws instead of
    // turning in circles.
    Vec2 wander(const rclcpp::Time & t, double gain)
    {
        const auto pose = tf_buffer_->lookupTransform(
            odom_frame_, robot_frame_, tf2::TimePointZero);
        const double yaw = tf2::getYaw(pose.transform.rotation);

        if (redraw_wander_ || t >= next_wander_draw_) {
            std::uniform_real_distribution<double> angle(-wander_max_angle_, wander_max_angle_);
            std::uniform_real_distribution<double> period(wander_min_period_, wander_max_period_);
            wander_heading_ = yaw + angle(rng_);
            next_wander_draw_ = t + rclcpp::Duration::from_seconds(period(rng_));
            redraw_wander_ = false;
        }

        const double relative = wander_heading_ - yaw;
        return {gain * std::cos(relative), gain * std::sin(relative)};
    }

    // Attractive field toward the target, constant far away and fading inside slow_radius so
    // that the robot stops on the target.
    Vec2 attraction(const roscket_interfaces::msg::FieldCommand & command, double gain)
    {
        geometry_msgs::msg::PointStamped target;
        target.header.frame_id = command.header.frame_id;
        target.point = command.target;
        const auto p = tf_buffer_->transform(target, robot_frame_);

        const double d = std::hypot(p.point.x, p.point.y);
        if (d < 0.02) {
            return {};
        }
        const double magnitude = gain * std::min(1.0, d / slow_radius_);
        return {magnitude * p.point.x / d, magnitude * p.point.y / d};
    }

    // A differential robot cannot slide sideways. It turns toward the vector and only drives
    // the part of the vector that lies along its axis, never backwards.
    geometry_msgs::msg::Twist to_twist(Vec2 v) const
    {
        geometry_msgs::msg::Twist cmd;
        const double n = norm(v);
        if (n < 1e-3) {
            return cmd;
        }
        const double angle = std::atan2(v.y, v.x);
        cmd.angular.z = std::clamp(turn_gain_ * angle, -max_angular_, max_angular_);
        cmd.linear.x = std::clamp(n * std::cos(angle), 0.0, max_linear_);
        return cmd;
    }

    // Repulsion that the robot would feel at q, using the same closest-point-per-sector
    // rule as repulsion(). The obstacle points are in field_frame_.
    Vec2 repulsion_at(Vec2 q, const std::vector<Vec2> & obstacles, double gain) const
    {
        const int sectors = std::max(1, static_cast<int>(sector_count_));
        std::vector<double> closest(sectors, std::numeric_limits<double>::infinity());
        std::vector<Vec2> relative(sectors);

        for (const Vec2 & p : obstacles) {
            const Vec2 r{p.x - q.x, p.y - q.y};
            const double d = norm(r);
            if (d < 1e-9 || d >= influence_distance_) {
                continue;
            }
            const double bearing = std::atan2(r.y, r.x);
            int s = static_cast<int>((bearing + M_PI) / (2.0 * M_PI) * sectors);
            s = std::clamp(s, 0, sectors - 1);
            if (d < closest[s]) {
                closest[s] = d;
                relative[s] = r;
            }
        }

        Vec2 force;
        const double d0 = influence_distance_;
        for (int s = 0; s < sectors; ++s) {
            if (!std::isfinite(closest[s])) {
                continue;
            }
            const double d = std::max(closest[s], 0.05);
            const double magnitude = gain * (1.0 / (d * d) - 1.0 / (d0 * d0));
            force.x -= magnitude * relative[s].x / d;
            force.y -= magnitude * relative[s].y / d;
        }
        return force;
    }

    // Attraction the robot would feel at q: towards target, constant far away and fading
    // inside slow_radius.
    Vec2 attraction_at(Vec2 q, Vec2 target, double gain) const
    {
        const double dx = target.x - q.x;
        const double dy = target.y - q.y;
        const double d = std::hypot(dx, dy);
        if (d < 0.02) {
            return {};
        }
        const double magnitude = gain * std::min(1.0, d / slow_radius_);
        return {magnitude * dx / d, magnitude * dy / d};
    }

    visualization_msgs::msg::Marker base_marker(
        const rclcpp::Time & stamp, int32_t id) const
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = field_frame_;
        marker.header.stamp = stamp;
        marker.ns = "force_field";
        marker.id = id;
        marker.lifetime.sec = 0;
        marker.lifetime.nanosec = 250000000;
        return marker;
    }

    visualization_msgs::msg::Marker deleted_marker(
        const rclcpp::Time & stamp, int32_t id) const
    {
        auto marker = base_marker(stamp, id);
        marker.action = visualization_msgs::msg::Marker::DELETE;
        return marker;
    }

    // Hue from yellow (weak) to red (strong), full saturation and value.
    void strength_color(double strength, float & r, float & g, float & b) const
    {
        const double max_strength = std::max(1e-6, field_color_max_);
        const double ratio = std::clamp(strength / max_strength, 0.0, 1.0);
        r = 1.0f;
        g = static_cast<float>(1.0 - ratio);
        b = 0.0f;
    }

    visualization_msgs::msg::Marker arrow_marker(
        const rclcpp::Time & stamp, int32_t id, Vec2 position, Vec2 v) const
    {
        auto marker = base_marker(stamp, id);
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = position.x;
        marker.pose.position.y = position.y;
        marker.pose.position.z = 0.02;
        const double yaw = std::atan2(v.y, v.x);
        marker.pose.orientation.z = std::sin(yaw / 2.0);
        marker.pose.orientation.w = std::cos(yaw / 2.0);
        const double limit = std::max(0.0, field_max_length_);
        marker.scale.x = std::clamp(norm(v) * field_arrow_scale_, 0.0, limit);
        marker.scale.y = 0.012;
        marker.scale.z = 0.012;
        strength_color(norm(v), marker.color.r, marker.color.g, marker.color.b);
        marker.color.a = 1.0f;
        return marker;
    }

    void push_arrow(visualization_msgs::msg::MarkerArray & markers,
        const rclcpp::Time & stamp, int32_t id, Vec2 position, Vec2 v) const
    {
        if (norm(v) < 1e-3) {
            markers.markers.push_back(deleted_marker(stamp, id));
        } else {
            markers.markers.push_back(arrow_marker(stamp, id, position, v));
        }
    }

    // Quiver plot of each schema on a lattice anchored around the robot, in field_frame_.
    // The branches are published separately so RViz2 can show or hide them at will.
    void publish_field(const rclcpp::Time & stamp,
        double repulsion_gain, double wander_gain, double attraction_gain)
    {
        const auto scan_tf = tf_buffer_->lookupTransform(
            field_frame_, scan_->header.frame_id, tf2::TimePointZero);
        const double ox = scan_tf.transform.translation.x;
        const double oy = scan_tf.transform.translation.y;
        const double oyaw = tf2::getYaw(scan_tf.transform.rotation);

        std::vector<Vec2> obstacles;
        obstacles.reserve(scan_->ranges.size());
        for (size_t i = 0; i < scan_->ranges.size(); ++i) {
            const double r = scan_->ranges[i];
            if (!std::isfinite(r) || r < scan_->range_min || r > scan_->range_max) {
                continue;
            }
            const double a = scan_->angle_min + i * scan_->angle_increment + oyaw;
            obstacles.push_back({ox + r * std::cos(a), oy + r * std::sin(a)});
        }

        const auto robot_tf = tf_buffer_->lookupTransform(
            field_frame_, robot_frame_, tf2::TimePointZero);
        const Vec2 robot_pos{
            robot_tf.transform.translation.x, robot_tf.transform.translation.y};

        Vec2 wander_field;
        if (wander_gain > 0.0) {
            const auto odom_tf = tf_buffer_->lookupTransform(
                field_frame_, odom_frame_, tf2::TimePointZero);
            const double offset = tf2::getYaw(odom_tf.transform.rotation);
            wander_field = {
                wander_gain * std::cos(wander_heading_ + offset),
                wander_gain * std::sin(wander_heading_ + offset)};
        }

        Vec2 target;
        const bool has_target = attraction_gain > 0.0;
        if (has_target) {
            geometry_msgs::msg::PointStamped target_msg;
            target_msg.header.frame_id = command_->header.frame_id;
            target_msg.point = command_->target;
            const auto transformed = tf_buffer_->transform(target_msg, field_frame_);
            target = {transformed.point.x, transformed.point.y};
        }

        const double res = std::max(0.05, field_grid_resolution_);
        const int half_cols = static_cast<int>(
            std::floor(std::max(0.0, field_half_width_) / res));
        const int half_rows = static_cast<int>(
            std::floor(std::max(0.0, field_half_height_) / res));
        const double cx = std::round(robot_pos.x / res) * res;
        const double cy = std::round(robot_pos.y / res) * res;

        visualization_msgs::msg::MarkerArray sum_markers;
        visualization_msgs::msg::MarkerArray repulsion_markers;
        visualization_msgs::msg::MarkerArray wander_markers;
        visualization_msgs::msg::MarkerArray attraction_markers;
        const size_t count =
            static_cast<size_t>(2 * half_cols + 1) * static_cast<size_t>(2 * half_rows + 1);
        sum_markers.markers.reserve(count);
        repulsion_markers.markers.reserve(count);
        wander_markers.markers.reserve(count);
        attraction_markers.markers.reserve(count);

        int32_t id = 0;
        for (int ix = -half_cols; ix <= half_cols; ++ix) {
            for (int iy = -half_rows; iy <= half_rows; ++iy, ++id) {
                const Vec2 q{cx + ix * res, cy + iy * res};
                const Vec2 rep = repulsion_gain > 0.0 ?
                    repulsion_at(q, obstacles, repulsion_gain) : Vec2{};
                const Vec2 attr = has_target ?
                    attraction_at(q, target, attraction_gain) : Vec2{};
                const Vec2 sum = add(add(rep, wander_field), attr);
                push_arrow(sum_markers, stamp, id, q, sum);
                push_arrow(repulsion_markers, stamp, id, q, rep);
                push_arrow(wander_markers, stamp, id, q, wander_field);
                push_arrow(attraction_markers, stamp, id, q, attr);
            }
        }
        field_pub_->publish(sum_markers);
        field_repulsion_pub_->publish(repulsion_markers);
        field_wander_pub_->publish(wander_markers);
        field_attraction_pub_->publish(attraction_markers);
        markers_shown_ = true;
    }

    void clear_markers()
    {
        if (!markers_shown_) {
            return;
        }
        visualization_msgs::msg::MarkerArray markers;
        auto marker = base_marker(now(), 0);
        marker.action = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back(marker);
        field_pub_->publish(markers);
        field_repulsion_pub_->publish(markers);
        field_wander_pub_->publish(markers);
        field_attraction_pub_->publish(markers);
        markers_shown_ = false;
    }

    std::string robot_frame_;
    std::string odom_frame_;
    std::string field_frame_;
    double influence_distance_;
    int64_t sector_count_;
    double slow_radius_;
    double turn_gain_;
    double max_linear_;
    double max_angular_;
    double scan_timeout_;
    double command_timeout_;
    double wander_min_period_;
    double wander_max_period_;
    double wander_max_angle_;
    double repulsion_gain_scale_;
    double attraction_gain_scale_;
    double field_grid_resolution_;
    double field_half_width_;
    double field_half_height_;
    double field_arrow_scale_;
    double field_max_length_;
    double field_color_max_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_repulsion_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_wander_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_attraction_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<roscket_interfaces::msg::FieldCommand>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;

    // The times use the ROS clock, which follows Gazebo when use_sim_time is set. Comparing
    // them with a time of another clock would throw.
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
    rclcpp::Time scan_time_{0, 0, RCL_ROS_TIME};
    roscket_interfaces::msg::FieldCommand::ConstSharedPtr command_;
    rclcpp::Time command_time_{0, 0, RCL_ROS_TIME};

    std::mt19937 rng_;
    double wander_heading_ = 0.0;
    rclcpp::Time next_wander_draw_{0, 0, RCL_ROS_TIME};
    bool redraw_wander_ = true;
    bool markers_shown_ = false;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ForceField>());
    rclcpp::shutdown();
    return 0;
}
