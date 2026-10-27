// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// Subscribes to the vehicle's noisy pose, a goal pose, and /clock.
// Publishes three candidate Nav paths every N /clock ticks.
// The node does not command velocity and does not move the vehicle.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

namespace angy_docking
{

class CandidateTrajectoryGenerator : public rclcpp::Node
{
public:
  explicit CandidateTrajectoryGenerator(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Pose2D { double x, y, yaw; };

  void onPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void onGoal(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  // Called on every /clock message; publishes every N ticks.
  void onClock(const rosgraph_msgs::msg::Clock::SharedPtr msg);

  // Generate a sampled path from start to goal.
  // lateral_bias > 0: left arc; < 0: right arc; 0: direct.
  // The bias magnitude is a fraction of the straight-line distance.
  nav_msgs::msg::Path generatePath(
    const Pose2D & start,
    const Pose2D & goal,
    double lateral_bias,
    const rclcpp::Time & stamp) const;

  std::optional<Pose2D> pose_;
  std::optional<Pose2D> goal_;

  rclcpp::Subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<
    geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<
    rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path1_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path2_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path3_pub_;

  uint64_t clock_tick_count_{0};
  int publish_every_n_clock_ticks_{10};
  int path_steps_{40};
};

}  // namespace angy_docking
