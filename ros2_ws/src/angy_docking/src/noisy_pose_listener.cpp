// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include <cmath>
#include <string>

#include "angy_docking/noisy_pose_listener.hpp"

namespace angy_docking
{

NoisyPoseListener::NoisyPoseListener(const rclcpp::NodeOptions & options)
: rclcpp::Node("noisy_pose_listener", options)
{
  declare_parameter<std::string>("pose_topic", "/sim/ego/noisy_pose");
  const auto topic = get_parameter("pose_topic").as_string();

  RCLCPP_INFO(get_logger(), "subscribing to '%s'", topic.c_str());

  sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    topic,
    rclcpp::QoS(10),
    [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
      onPose(msg);
    });
}

void NoisyPoseListener::onPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const double x = msg->pose.pose.position.x;
  const double y = msg->pose.pose.position.y;

  // Yaw from quaternion — planar robot, only z/w components are non-zero.
  const double qz = msg->pose.pose.orientation.z;
  const double qw = msg->pose.pose.orientation.w;
  const double yaw = 2.0 * std::atan2(qz, qw);

  RCLCPP_INFO(get_logger(),
    "noisy_pose  x=%.4f  y=%.4f  yaw=%.4f rad", x, y, yaw);
}

}  // namespace angy_docking
