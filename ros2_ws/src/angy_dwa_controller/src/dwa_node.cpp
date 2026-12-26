// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// rclcpp node wrapper around the pure DWA helpers in
// `dwa_controller.hpp`. Subscribes to lidar + noisy pose, publishes
// `/cmd_vel` and a reference path. All freshness checks use the ROS
// clock (`get_clock()->now()`) so the node honors `/clock` when
// `use_sim_time` is true — which the launch file forces.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "angy_dwa_controller/dwa_controller.hpp"

namespace angy_dwa_controller
{

namespace
{

geometry_msgs::msg::PoseStamped poseToStamped(
  const Pose2D & pose,
  const std_msgs::msg::Header & header)
{
  geometry_msgs::msg::PoseStamped stamped;
  stamped.header = header;
  stamped.pose.position.x = pose.x;
  stamped.pose.position.y = pose.y;
  stamped.pose.position.z = 0.0;
  const double half_yaw = pose.yaw * 0.5;
  stamped.pose.orientation.x = 0.0;
  stamped.pose.orientation.y = 0.0;
  stamped.pose.orientation.z = std::sin(half_yaw);
  stamped.pose.orientation.w = std::cos(half_yaw);
  return stamped;
}

}  // namespace

class DwaControllerNode : public rclcpp::Node
{
public:
  DwaControllerNode()
  : rclcpp::Node("angy_dwa_controller")
  {
    // ---- parameters -----------------------------------------------
    declare_parameter<std::string>("scan_topic", "/scan");
    declare_parameter<std::string>("pose_topic", "/sim/ego/noisy_pose");
    declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    declare_parameter<std::string>("reference_path_topic", "/dwa/reference_path");
    declare_parameter<std::string>("dynamic_window_topic", "/dwa/dynamic_window");
    declare_parameter<std::string>("goal_topic", "/goal_pose");
    declare_parameter<double>("goal_x", 2.0);
    declare_parameter<double>("goal_y", 2.0);
    declare_parameter<double>("control_rate_hz", 10.0);
    declare_parameter<double>("path_publish_rate_hz", 2.0);
    declare_parameter<double>("prediction_time", 2.5);
    declare_parameter<double>("dt", 0.1);
    declare_parameter<double>("robot_radius", 0.4);
    declare_parameter<double>("max_linear_velocity", 1.0);
    declare_parameter<double>("min_linear_velocity", 0.0);
    declare_parameter<double>("max_angular_velocity", 1.5);
    declare_parameter<double>("max_linear_acceleration", 0.8);
    declare_parameter<double>("max_angular_acceleration", 2.0);
    declare_parameter<int>("linear_samples", 9);
    declare_parameter<int>("angular_samples", 25);
    declare_parameter<double>("goal_weight", 5.0);
    declare_parameter<double>("clearance_weight", 0.4);
    declare_parameter<double>("speed_weight", 0.4);
    declare_parameter<double>("goal_tolerance", 0.25);
    declare_parameter<double>("obstacle_timeout_sec", 0.5);
    declare_parameter<double>("pose_timeout_sec", 0.5);
    declare_parameter<double>("lidar_x", 0.0);
    declare_parameter<double>("lidar_y", 0.0);
    declare_parameter<double>("lidar_yaw", 0.0);

    scan_topic_ = get_parameter("scan_topic").as_string();
    pose_topic_ = get_parameter("pose_topic").as_string();
    cmd_vel_topic_ = get_parameter("cmd_vel_topic").as_string();
    reference_path_topic_ = get_parameter("reference_path_topic").as_string();
    dynamic_window_topic_ = get_parameter("dynamic_window_topic").as_string();
    goal_topic_ = get_parameter("goal_topic").as_string();
    pose_timeout_ = rclcpp::Duration::from_seconds(
      get_parameter("pose_timeout_sec").as_double());
    obstacle_timeout_ = rclcpp::Duration::from_seconds(
      get_parameter("obstacle_timeout_sec").as_double());
    goal_tolerance_ = get_parameter("goal_tolerance").as_double();
    lidar_mount_ = Pose2D{
      get_parameter("lidar_x").as_double(),
      get_parameter("lidar_y").as_double(),
      get_parameter("lidar_yaw").as_double()};

    const double control_rate_hz = get_parameter("control_rate_hz").as_double();
    const double path_publish_rate_hz = get_parameter("path_publish_rate_hz").as_double();
    if (control_rate_hz <= 0.0) {
      throw std::runtime_error("control_rate_hz must be > 0");
    }
    if (path_publish_rate_hz <= 0.0) {
      throw std::runtime_error("path_publish_rate_hz must be > 0");
    }

    // ---- pub / sub -------------------------------------------------
    rclcpp::QoS sensor_qos(10);
    sensor_qos.best_effort();

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>(reference_path_topic_, 10);
    dynamic_window_pub_ =
      create_publisher<geometry_msgs::msg::PoseArray>(dynamic_window_topic_, 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, sensor_qos,
      std::bind(&DwaControllerNode::onScan, this, std::placeholders::_1));
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic_, sensor_qos,
      std::bind(&DwaControllerNode::onPose, this, std::placeholders::_1));
    // QoS(1): reliable + volatile durability. volatile is required for
    // compatibility with rosbridge/roslib publishers, which never declare
    // TRANSIENT_LOCAL. The previous transient_local() setting caused a
    // DDS endpoint mismatch — goals published from the frontend were
    // silently dropped before onGoalPose() ever fired.
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, rclcpp::QoS(1),
      std::bind(&DwaControllerNode::onGoalPose, this, std::placeholders::_1));

    // Use ROS-clock-driven timers (not wall timers) so the control
    // loop honors `/clock` when `use_sim_time:=true`. With wall timers
    // the node would keep firing while the simulator is paused; with
    // these the timers only advance when sim time advances.
    control_timer_ = rclcpp::create_timer(
      this, get_clock(),
      rclcpp::Duration::from_seconds(1.0 / control_rate_hz),
      std::bind(&DwaControllerNode::onControlTick, this));
    path_timer_ = rclcpp::create_timer(
      this, get_clock(),
      rclcpp::Duration::from_seconds(1.0 / path_publish_rate_hz),
      std::bind(&DwaControllerNode::onPathTick, this));

    RCLCPP_INFO(
      get_logger(),
      "angy_dwa_controller started: goal_topic=%s scan=%s pose=%s cmd_vel=%s "
      "reference_path=%s dynamic_window=%s",
      goal_topic_.c_str(), scan_topic_.c_str(), pose_topic_.c_str(),
      cmd_vel_topic_.c_str(), reference_path_topic_.c_str(),
      dynamic_window_topic_.c_str());
  }

  /// Idempotent zero-velocity publish for graceful shutdown.
  void stopForShutdown()
  {
    if (shutdown_zero_sent_) {
      return;
    }
    shutdown_zero_sent_ = true;
    try {
      publishZero();
    } catch (...) {
      // Defensive — never let shutdown raise.
    }
  }

private:
  // ---- helpers ----------------------------------------------------

  DwaConfig readConfig()
  {
    DwaConfig config;
    config.limits.max_linear_velocity = get_parameter("max_linear_velocity").as_double();
    config.limits.min_linear_velocity = get_parameter("min_linear_velocity").as_double();
    config.limits.max_angular_velocity = get_parameter("max_angular_velocity").as_double();
    config.limits.max_linear_acceleration =
      get_parameter("max_linear_acceleration").as_double();
    config.limits.max_angular_acceleration =
      get_parameter("max_angular_acceleration").as_double();
    config.weights.goal = get_parameter("goal_weight").as_double();
    config.weights.clearance = get_parameter("clearance_weight").as_double();
    config.weights.speed = get_parameter("speed_weight").as_double();
    config.robot_radius = get_parameter("robot_radius").as_double();
    config.prediction_time = get_parameter("prediction_time").as_double();
    config.dt = get_parameter("dt").as_double();
    config.linear_samples = static_cast<std::size_t>(
      std::max<int64_t>(1, get_parameter("linear_samples").as_int()));
    config.angular_samples = static_cast<std::size_t>(
      std::max<int64_t>(1, get_parameter("angular_samples").as_int()));
    return config;
  }

  bool isFresh(
    const std::optional<rclcpp::Time> & stamp,
    const rclcpp::Duration & timeout)
  {
    if (!stamp) {
      return false;
    }
    const auto now = get_clock()->now();
    if (now < *stamp) {
      // Clock jumped backwards (e.g. sim reset). Treat as stale.
      return false;
    }
    return (now - *stamp) <= timeout;
  }

  void publishZero()
  {
    geometry_msgs::msg::Twist zero;
    cmd_vel_pub_->publish(zero);
    current_v_ = 0.0;
    current_w_ = 0.0;
  }

  // ---- subscription callbacks ------------------------------------

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!latest_pose_) {
      // Without a pose we cannot lift sensor-frame hits into the
      // world frame. Drop until pose arrives — `isFresh` will then
      // correctly report "no fresh scan".
      return;
    }
    latest_obstacles_ = scanToWorldPoints(
      msg->ranges,
      msg->angle_min,
      msg->angle_increment,
      msg->range_min,
      msg->range_max,
      sensorPose(*latest_pose_, lidar_mount_));
    latest_obstacles_stamp_ = get_clock()->now();
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    const auto & p = msg->pose.pose.position;
    const auto & q = msg->pose.pose.orientation;
    Pose2D pose;
    pose.x = p.x;
    pose.y = p.y;
    pose.yaw = quaternionToYaw(q.x, q.y, q.z, q.w);
    latest_pose_ = pose;
    latest_pose_stamp_ = get_clock()->now();
  }

  void onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const auto & p = msg->pose.position;
    const auto & q = msg->pose.orientation;
    Pose2D goal;
    goal.x = p.x;
    goal.y = p.y;
    goal.yaw = quaternionToYaw(q.x, q.y, q.z, q.w);
    live_goal_ = goal;
    goal_reached_ = false;
    // Discard the previous DWA rollout so buildReferencePath immediately
    // shows a straight-line preview toward the new goal rather than the
    // stale trajectory from the old target. onControlTick repopulates
    // latest_best_ on its next run.
    latest_best_.reset();
    RCLCPP_INFO(
      get_logger(),
      "live goal received: x=%.3f y=%.3f yaw=%.3f",
      goal.x, goal.y, goal.yaw);
  }

  // ---- timers ----------------------------------------------------

  void onControlTick()
  {
    if (!isFresh(latest_pose_stamp_, pose_timeout_)) {
      publishZero();
      return;
    }
    if (!isFresh(latest_obstacles_stamp_, obstacle_timeout_)) {
      publishZero();
      return;
    }

    const auto pose = *latest_pose_;  // narrowed by isFresh above
    const bool using_live = live_goal_.has_value();
    const double goal_x = using_live ? live_goal_->x : get_parameter("goal_x").as_double();
    const double goal_y = using_live ? live_goal_->y : get_parameter("goal_y").as_double();

    // Log once whenever the effective goal coordinates change (live goal
    // update, first tick, or parameter change). Never spams per-tick.
    const auto current_goal_xy = std::make_pair(goal_x, goal_y);
    if (current_goal_xy != last_logged_goal_) {
      RCLCPP_INFO(
        get_logger(),
        "planning toward %s goal: x=%.3f y=%.3f  dist=%.3f",
        using_live ? "LIVE" : "FALLBACK",
        goal_x, goal_y,
        std::hypot(pose.x - goal_x, pose.y - goal_y));
      last_logged_goal_ = current_goal_xy;
    }

    if (std::hypot(pose.x - goal_x, pose.y - goal_y) <= goal_tolerance_) {
      if (!goal_reached_) {
        RCLCPP_INFO(
          get_logger(),
          "goal reached [%s goal x=%.3f y=%.3f], publishing zero velocity",
          using_live ? "live" : "fallback", goal_x, goal_y);
      }
      goal_reached_ = true;
      publishZero();
      return;
    }
    goal_reached_ = false;

    const DwaConfig config = readConfig();
    auto best = pickBestVelocity(
      pose, current_v_, current_w_, latest_obstacles_, goal_x, goal_y, config);
    if (!best) {
      RCLCPP_WARN(
        get_logger(),
        "all DWA candidates collide; publishing zero velocity");
      publishZero();
      return;
    }

    current_v_ = best->v;
    current_w_ = best->w;
    latest_best_ = std::move(best);

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = current_v_;
    cmd.angular.z = current_w_;
    cmd_vel_pub_->publish(cmd);
  }

  void onPathTick()
  {
    if (!latest_pose_) {
      return;
    }
    auto path = buildReferencePath();
    path_pub_->publish(path);

    auto dynamic_window = buildDynamicWindowPoseArray();
    dynamic_window_pub_->publish(dynamic_window);
  }

  nav_msgs::msg::Path buildReferencePath()
  {
    nav_msgs::msg::Path path;
    path.header.stamp = get_clock()->now();
    // See header comment: scenario displays expect `map`.
    path.header.frame_id = "map";

    std::vector<Pose2D> poses;
    if (latest_best_ && latest_best_->trajectory.size() >= 2) {
      // Prefer showing the current DWA rollout — captures planner
      // intent. Falls back to a straight-line goal preview if we
      // haven't run DWA yet.
      poses = latest_best_->trajectory;
    } else {
      const auto pose = *latest_pose_;
      const double goal_x = live_goal_ ? live_goal_->x : get_parameter("goal_x").as_double();
      const double goal_y = live_goal_ ? live_goal_->y : get_parameter("goal_y").as_double();
      poses.push_back(pose);
      poses.push_back(Pose2D{goal_x, goal_y, pose.yaw});
    }
    path.poses.reserve(poses.size());
    for (const auto & p : poses) {
      path.poses.push_back(poseToStamped(p, path.header));
    }
    return path;
  }

  geometry_msgs::msg::PoseArray buildDynamicWindowPoseArray()
  {
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = get_clock()->now();
    poses.header.frame_id = "map";

    if (!latest_pose_) {
      return poses;
    }

    const DwaConfig config = readConfig();
    const DwaWindow win = dynamicWindow(current_v_, current_w_, config.limits, config.dt);
    const auto vs = linspace(win.v_lo, win.v_hi, config.linear_samples);
    const auto ws = linspace(win.w_lo, win.w_hi, config.angular_samples);

    poses.poses.reserve(vs.size() * ws.size());
    for (const double v : vs) {
      for (const double w : ws) {
        const auto candidate = rollout(*latest_pose_, v, w, config.prediction_time, config.dt);
        if (candidate.empty()) {
          continue;
        }
        poses.poses.push_back(poseToStamped(candidate.back(), poses.header).pose);
      }
    }
    return poses;
  }

  // ---- runtime state --------------------------------------------

  std::string scan_topic_;
  std::string pose_topic_;
  std::string cmd_vel_topic_;
  std::string reference_path_topic_;
  std::string dynamic_window_topic_;
  std::string goal_topic_;
  rclcpp::Duration pose_timeout_{0, 0};
  rclcpp::Duration obstacle_timeout_{0, 0};
  double goal_tolerance_{0.25};
  Pose2D lidar_mount_{};

  double current_v_{0.0};
  double current_w_{0.0};
  std::optional<Pose2D> latest_pose_;
  std::optional<rclcpp::Time> latest_pose_stamp_;
  std::vector<Point2D> latest_obstacles_;
  std::optional<rclcpp::Time> latest_obstacles_stamp_;
  std::optional<DwaCandidate> latest_best_;
  std::optional<Pose2D> live_goal_;
  bool goal_reached_{false};
  bool shutdown_zero_sent_{false};
  // Last (goal_x, goal_y) pair logged by onControlTick. Used to suppress
  // repeated identical log lines while still logging every real change.
  std::optional<std::pair<double, double>> last_logged_goal_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr dynamic_window_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr path_timer_;
};

}  // namespace angy_dwa_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<angy_dwa_controller::DwaControllerNode>();
  try {
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "spin terminated: %s", e.what());
  }
  node->stopForShutdown();
  rclcpp::shutdown();
  return 0;
}
