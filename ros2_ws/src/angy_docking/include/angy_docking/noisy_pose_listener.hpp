// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// Minimal ROS 2 node that subscribes to a PoseWithCovarianceStamped topic
// (the simulator's noisy pose feed) and logs x, y, and yaw on every message.
// Docking logic will be layered on top in a later stage.

#pragma once

#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace angy_docking
{

class NoisyPoseListener : public rclcpp::Node
{
public:
  explicit NoisyPoseListener(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_;
};

}  // namespace angy_docking
