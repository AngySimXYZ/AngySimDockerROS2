// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include <cmath>
#include <stdexcept>
#include <string>

#include "angy_docking/candidate_trajectory_generator.hpp"

namespace angy_docking
{

// Fraction of the straight-line distance used as peak lateral offset.
static constexpr double kLateralBias = 0.4;

CandidateTrajectoryGenerator::CandidateTrajectoryGenerator(
  const rclcpp::NodeOptions & options)
: rclcpp::Node("candidate_trajectory_generator", options)
{
  declare_parameter<std::string>("pose_topic", "/sim/ego/noisy_pose");
  declare_parameter<std::string>("goal_topic", "/goal_pose");
  declare_parameter<std::string>("candidate_path_1_topic", "/docking/candidate_path_1");
  declare_parameter<std::string>("candidate_path_2_topic", "/docking/candidate_path_2");
  declare_parameter<std::string>("candidate_path_3_topic", "/docking/candidate_path_3");
  declare_parameter<int>("publish_every_n_clock_ticks", 10);
  declare_parameter<int>("path_steps", 40);

  const auto pose_topic = get_parameter("pose_topic").as_string();
  const auto goal_topic = get_parameter("goal_topic").as_string();
  const auto path1_topic = get_parameter("candidate_path_1_topic").as_string();
  const auto path2_topic = get_parameter("candidate_path_2_topic").as_string();
  const auto path3_topic = get_parameter("candidate_path_3_topic").as_string();
  publish_every_n_clock_ticks_ = get_parameter("publish_every_n_clock_ticks").as_int();
  path_steps_ = get_parameter("path_steps").as_int();

  if (publish_every_n_clock_ticks_ <= 0) {
    throw std::runtime_error("publish_every_n_clock_ticks must be > 0");
  }

  RCLCPP_INFO(get_logger(),
    "pose='%s'  goal='%s'  publish_every_n_clock_ticks=%d  steps=%d",
    pose_topic.c_str(), goal_topic.c_str(),
    publish_every_n_clock_ticks_, path_steps_);

  pose_sub_ = create_subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>(
    pose_topic, rclcpp::QoS(10),
    std::bind(&CandidateTrajectoryGenerator::onPose, this,
              std::placeholders::_1));

  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    goal_topic, rclcpp::QoS(10),
    std::bind(&CandidateTrajectoryGenerator::onGoal, this,
              std::placeholders::_1));

  clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::ClockQoS(),
    std::bind(&CandidateTrajectoryGenerator::onClock, this,
              std::placeholders::_1));

  path1_pub_ = create_publisher<nav_msgs::msg::Path>(path1_topic, 10);
  path2_pub_ = create_publisher<nav_msgs::msg::Path>(path2_topic, 10);
  path3_pub_ = create_publisher<nav_msgs::msg::Path>(path3_topic, 10);
}

void CandidateTrajectoryGenerator::onPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const double qz = msg->pose.pose.orientation.z;
  const double qw = msg->pose.pose.orientation.w;
  pose_ = Pose2D{
    msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    2.0 * std::atan2(qz, qw)};
}

void CandidateTrajectoryGenerator::onGoal(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const double qz = msg->pose.orientation.z;
  const double qw = msg->pose.orientation.w;
  goal_ = Pose2D{
    msg->pose.position.x,
    msg->pose.position.y,
    2.0 * std::atan2(qz, qw)};
  RCLCPP_INFO(get_logger(),
    "goal received: x=%.4f  y=%.4f  yaw=%.4f rad",
    goal_->x, goal_->y, goal_->yaw);
}

void CandidateTrajectoryGenerator::onClock(
  const rosgraph_msgs::msg::Clock::SharedPtr msg)
{
  ++clock_tick_count_;
  if (clock_tick_count_ % static_cast<uint64_t>(publish_every_n_clock_ticks_) != 0) {
    return;
  }
  if (!pose_ || !goal_) {
    return;
  }
  const rclcpp::Time stamp(msg->clock);
  path1_pub_->publish(generatePath(*pose_, *goal_, 0.0,           stamp));
  path2_pub_->publish(generatePath(*pose_, *goal_, +kLateralBias, stamp));
  path3_pub_->publish(generatePath(*pose_, *goal_, -kLateralBias, stamp));
}

nav_msgs::msg::Path CandidateTrajectoryGenerator::generatePath(
  const Pose2D & start,
  const Pose2D & goal,
  double lateral_bias,
  const rclcpp::Time & stamp) const
{
  nav_msgs::msg::Path path;
  path.header.stamp = stamp;
  path.header.frame_id = "map";

  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double dist = std::hypot(dx, dy);

  // Unit left-normal vector perpendicular to the direct bearing.
  double nx = 0.0;
  double ny = 0.0;
  if (dist > 1e-6) {
    nx = -dy / dist;
    ny =  dx / dist;
  }

  // Peak lateral offset in metres.
  const double max_offset = dist * lateral_bias;

  for (int i = 0; i <= path_steps_; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(path_steps_);

    // Position: linear interpolation + sinusoidal lateral offset.
    // sin(π·t) is 0 at both endpoints and peaks at the midpoint.
    const double offset = max_offset * std::sin(M_PI * t);
    const double px = start.x + t * dx + offset * nx;
    const double py = start.y + t * dy + offset * ny;

    // Yaw: tangent of the parametric curve d/dt of the above expression.
    const double tx = dx + M_PI * max_offset * std::cos(M_PI * t) * nx;
    const double ty = dy + M_PI * max_offset * std::cos(M_PI * t) * ny;
    const double yaw = std::atan2(ty, tx);

    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = px;
    ps.pose.position.y = py;
    ps.pose.position.z = 0.0;
    const double half_yaw = yaw * 0.5;
    ps.pose.orientation.x = 0.0;
    ps.pose.orientation.y = 0.0;
    ps.pose.orientation.z = std::sin(half_yaw);
    ps.pose.orientation.w = std::cos(half_yaw);
    path.poses.push_back(ps);
  }

  return path;
}

}  // namespace angy_docking
