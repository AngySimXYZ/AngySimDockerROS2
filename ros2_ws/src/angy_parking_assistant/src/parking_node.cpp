// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// rclcpp node around the pure assistant in `parking_assistant.hpp`.
// Subscribes to the lidar, the noisy pose and the goal, publishes
// `/cmd_vel` and three things to look at: the Σ-field as a PoseArray, the
// closed loop's preview as a Path, and the bay the lidar sees as a Path.
// Timers run on the ROS clock so the node honours `/clock` when
// `use_sim_time` is true, which the launch file forces.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "angy_parking_assistant/parking_assistant.hpp"

namespace angy_parking_assistant
{

namespace
{

geometry_msgs::msg::Pose toPoseMsg(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = 0.0;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

}  // namespace

class ParkingAssistantNode : public rclcpp::Node
{
public:
  ParkingAssistantNode()
  : rclcpp::Node("angy_parking_assistant")
  {
    // ---- parameters -----------------------------------------------
    declare_parameter<std::string>("scan_topic", "/scan");
    declare_parameter<std::string>("pose_topic", "/sim/waver/noisy_pose");
    declare_parameter<std::string>("goal_topic", "/goal_pose");
    declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    declare_parameter<std::string>("field_topic", "/parking/navigation_field");
    declare_parameter<std::string>("preview_topic", "/parking/predicted_path");
    declare_parameter<std::string>("bay_topic", "/parking/bay");
    declare_parameter<std::string>("frame_id", "map");
    declare_parameter<double>("control_rate_hz", 20.0);
    declare_parameter<double>("display_rate_hz", 2.0);
    declare_parameter<double>("pose_timeout_sec", 0.5);
    declare_parameter<double>("scan_timeout_sec", 0.5);
    // The bay, around the goal.
    // The goal the node starts with, until a live /goal_pose arrives: the
    // simulator publishes the scenario's goal once, on load, and a message
    // sent before discovery has finished is lost, the same reason the DWA
    // node carries goal_x and goal_y. Off with use_fallback_goal:=false.
    declare_parameter<bool>("use_fallback_goal", true);
    declare_parameter<double>("goal_x", 2.22);
    declare_parameter<double>("goal_y", 0.0);
    declare_parameter<double>("goal_yaw", 3.14159265358979323846);
    declare_parameter<double>("bay_width", 0.9);
    declare_parameter<double>("bay_depth", 0.45);
    declare_parameter<double>("waypoint_distance", 0.5);
    declare_parameter<bool>("estimate_bay_from_scan", true);
    // The vehicle as a virtual car.
    declare_parameter<double>("vehicle_length", 0.20);
    declare_parameter<double>("vehicle_width", 0.17);
    declare_parameter<double>("lidar_x", 0.04);
    declare_parameter<double>("c1", 4.5);
    declare_parameter<double>("c2", 8.0);
    declare_parameter<double>("c3", 60.0);
    // The controller and the simulated driver.
    declare_parameter<double>("alpha", 0.3);
    declare_parameter<double>("prediction_distance", 0.15);
    declare_parameter<double>("steering_delay", 0.05);
    declare_parameter<double>("park_speed", 0.15);
    declare_parameter<double>("correct_speed", 0.12);
    declare_parameter<double>("stop_distance", 0.06);
    declare_parameter<double>("swivel_margin", 0.03);
    declare_parameter<double>("swivel_lookahead", 0.4);
    declare_parameter<double>("position_tolerance", 0.04);
    declare_parameter<double>("heading_tolerance", 0.06);
    declare_parameter<double>("correction_distance", 0.4);
    // The field grid.
    declare_parameter<double>("field_x_min", -3.5);
    declare_parameter<double>("field_x_max", 3.0);
    declare_parameter<double>("field_y_min", -3.5);
    declare_parameter<double>("field_y_max", 3.5);
    declare_parameter<double>("field_resolution", 0.05);
    declare_parameter<double>("field_display_step", 0.25);
    declare_parameter<double>("preview_distance", 1.5);

    const double control_rate_hz = get_parameter("control_rate_hz").as_double();
    const double display_rate_hz = get_parameter("display_rate_hz").as_double();
    if (control_rate_hz <= 0.0 || display_rate_hz <= 0.0) {
      throw std::runtime_error("control_rate_hz and display_rate_hz must be > 0");
    }
    pose_timeout_ = rclcpp::Duration::from_seconds(get_parameter("pose_timeout_sec").as_double());
    scan_timeout_ = rclcpp::Duration::from_seconds(get_parameter("scan_timeout_sec").as_double());
    frame_id_ = get_parameter("frame_id").as_string();
    estimate_bay_ = get_parameter("estimate_bay_from_scan").as_bool();
    field_display_step_ = get_parameter("field_display_step").as_double();
    preview_distance_ = get_parameter("preview_distance").as_double();
    bay_width_ = get_parameter("bay_width").as_double();
    bay_depth_ = get_parameter("bay_depth").as_double();
    waypoint_distance_ = get_parameter("waypoint_distance").as_double();

    ControlConfig control;
    control.constraints.c1 = get_parameter("c1").as_double();
    control.constraints.c2 = get_parameter("c2").as_double();
    control.constraints.c3 = get_parameter("c3").as_double();
    control.box.length = get_parameter("vehicle_length").as_double();
    control.box.width = get_parameter("vehicle_width").as_double();
    control.box.lidar_x = get_parameter("lidar_x").as_double();
    control.alpha = get_parameter("alpha").as_double();
    control.prediction_distance = get_parameter("prediction_distance").as_double();
    control.steering_delay = get_parameter("steering_delay").as_double();
    control.park_speed = get_parameter("park_speed").as_double();
    control.correct_speed = get_parameter("correct_speed").as_double();
    control.stop_distance = get_parameter("stop_distance").as_double();
    control.swivel_margin = get_parameter("swivel_margin").as_double();
    control.swivel_lookahead = get_parameter("swivel_lookahead").as_double();
    control.position_tolerance = get_parameter("position_tolerance").as_double();
    control.heading_tolerance = get_parameter("heading_tolerance").as_double();
    control.correction_distance = get_parameter("correction_distance").as_double();
    control.control_period = 1.0 / control_rate_hz;
    box_ = control.box;

    FieldConfig field;
    field.x_min = get_parameter("field_x_min").as_double();
    field.x_max = get_parameter("field_x_max").as_double();
    field.y_min = get_parameter("field_y_min").as_double();
    field.y_max = get_parameter("field_y_max").as_double();
    field.resolution = get_parameter("field_resolution").as_double();
    field.reference_speed = control.park_speed;
    assistant_ = std::make_unique<ParkingAssistant>(control, field);

    // ---- pub / sub -------------------------------------------------
    rclcpp::QoS sensor_qos(10);
    sensor_qos.best_effort();
    const std::string cmd_vel_topic = get_parameter("cmd_vel_topic").as_string();
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    field_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      get_parameter("field_topic").as_string(), 10);
    preview_pub_ = create_publisher<nav_msgs::msg::Path>(
      get_parameter("preview_topic").as_string(), 10);
    bay_pub_ = create_publisher<nav_msgs::msg::Path>(get_parameter("bay_topic").as_string(), 10);

    const std::string scan_topic = get_parameter("scan_topic").as_string();
    const std::string pose_topic = get_parameter("pose_topic").as_string();
    const std::string goal_topic = get_parameter("goal_topic").as_string();
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, sensor_qos,
      std::bind(&ParkingAssistantNode::onScan, this, std::placeholders::_1));
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic, sensor_qos,
      std::bind(&ParkingAssistantNode::onPose, this, std::placeholders::_1));
    // QoS(1), volatile: rosbridge publishers never declare transient_local
    // and a mismatch would drop the goal silently.
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic, rclcpp::QoS(1),
      std::bind(&ParkingAssistantNode::onGoal, this, std::placeholders::_1));

    control_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / control_rate_hz),
      std::bind(&ParkingAssistantNode::onControlTick, this));
    display_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / display_rate_hz),
      std::bind(&ParkingAssistantNode::onDisplayTick, this));

    RCLCPP_INFO(
      get_logger(),
      "angy_parking_assistant started: scan=%s pose=%s goal=%s cmd_vel=%s "
      "bay %.2f x %.2f m, c1=%.2f 1/m",
      scan_topic.c_str(), pose_topic.c_str(), goal_topic.c_str(), cmd_vel_topic.c_str(),
      bay_width_, bay_depth_, control.constraints.c1);

    if (get_parameter("use_fallback_goal").as_bool()) {
      applyGoal(
        {get_parameter("goal_x").as_double(), get_parameter("goal_y").as_double(),
          get_parameter("goal_yaw").as_double()},
        "fallback goal");
    }
  }

  void stopForShutdown()
  {
    if (shutdown_zero_sent_) {
      return;
    }
    shutdown_zero_sent_ = true;
    try {
      publishCommand({0.0, 0.0});
    } catch (...) {
    }
  }

private:
  bool isFresh(const std::optional<rclcpp::Time> & stamp, const rclcpp::Duration & timeout)
  {
    return stamp && (now() - *stamp) <= timeout;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_ = scanToVehiclePoints(
      msg->ranges, msg->angle_min, msg->angle_increment, msg->range_min, msg->range_max, box_);
    scan_stamp_ = now();
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    const auto & p = msg->pose.pose;
    pose_ = Pose2D{
      p.position.x, p.position.y,
      quaternionToYaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)};
    pose_stamp_ = now();
  }

  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    applyGoal(
      {msg->pose.position.x, msg->pose.position.y,
        quaternionToYaw(
          msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z,
          msg->pose.orientation.w)},
      "goal received");
  }

  void applyGoal(const Pose2D & goal, const char * how)
  {
    Bay bay;
    bay.goal = goal;
    bay.width = bay_width_;
    bay.depth = bay_depth_;
    bay.waypoint_distance = waypoint_distance_;
    assistant_->setBay(bay);
    last_phase_ = assistant_->phase();
    RCLCPP_INFO(
      get_logger(), "%s: parked pose (%.2f, %.2f, %.2f rad); fields built", how,
      bay.goal.x, bay.goal.y, bay.goal.yaw);
    onDisplayTick();
  }

  void onControlTick()
  {
    if (!assistant_->hasBay()) {
      return;
    }
    if (!isFresh(pose_stamp_, pose_timeout_) || !isFresh(scan_stamp_, scan_timeout_)) {
      publishCommand({0.0, assistant_->k1()});
      return;
    }
    if (estimate_bay_) {
      assistant_->updateBayFromScan(toWorld(*pose_, scan_));
    }
    const Command cmd = assistant_->step(*pose_, scan_);
    publishCommand(cmd);
    if (assistant_->phase() != last_phase_) {
      last_phase_ = assistant_->phase();
      RCLCPP_INFO(
        get_logger(), "phase %s at (%.2f, %.2f, %.2f rad)", phaseName(last_phase_),
        pose_->x, pose_->y, pose_->yaw);
    }
  }

  void onDisplayTick()
  {
    if (!assistant_->hasBay()) {
      return;
    }
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id_;

    geometry_msgs::msg::PoseArray field;
    field.header = header;
    for (const auto & sample : assistant_->fieldSamples(field_display_step_)) {
      field.poses.push_back(toPoseMsg(sample.x, sample.y, sample.heading));
    }
    field_pub_->publish(field);

    nav_msgs::msg::Path bay;
    bay.header = header;
    for (const Point2D & p : assistant_->bayOutline()) {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header = header;
      stamped.pose = toPoseMsg(p.x, p.y, 0.0);
      bay.poses.push_back(stamped);
    }
    bay_pub_->publish(bay);

    nav_msgs::msg::Path preview;
    preview.header = header;
    if (pose_) {
      for (const Pose2D & p : assistant_->preview(*pose_, preview_distance_)) {
        geometry_msgs::msg::PoseStamped stamped;
        stamped.header = header;
        stamped.pose = toPoseMsg(p.x, p.y, p.yaw);
        preview.poses.push_back(stamped);
      }
    }
    preview_pub_->publish(preview);
  }

  void publishCommand(const Command & cmd)
  {
    // The virtual car: a Twist whose turn rate is what the curvature gives
    // at this speed. Standing still, the base does not turn.
    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.v;
    twist.angular.z = cmd.v * cmd.k1;
    cmd_vel_pub_->publish(twist);
  }

  std::unique_ptr<ParkingAssistant> assistant_;
  VehicleBox box_{};
  std::string frame_id_;
  bool estimate_bay_{true};
  double field_display_step_{0.25};
  double preview_distance_{1.5};
  double bay_width_{0.9};
  double bay_depth_{0.45};
  double waypoint_distance_{0.5};
  rclcpp::Duration pose_timeout_{0, 0};
  rclcpp::Duration scan_timeout_{0, 0};
  std::optional<Pose2D> pose_{};
  std::optional<rclcpp::Time> pose_stamp_{};
  std::vector<Point2D> scan_{};
  std::optional<rclcpp::Time> scan_stamp_{};
  Phase last_phase_{Phase::Idle};
  bool shutdown_zero_sent_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr field_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr preview_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr bay_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr display_timer_;
};

}  // namespace angy_parking_assistant

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<angy_parking_assistant::ParkingAssistantNode>();
  rclcpp::spin(node);
  node->stopForShutdown();
  rclcpp::shutdown();
  return 0;
}
