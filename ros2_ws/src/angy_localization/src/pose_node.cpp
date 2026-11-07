// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// AMCL's estimate, in the shape the rest of the workspace reads.
//
// AMCL publishes /amcl_pose only when it updates, after the robot has moved
// update_min_d or turned update_min_a, and a controller that takes a pose
// older than half a second as lost would stop between updates. What AMCL
// keeps current is the transform map → odom; with odom → base_footprint from
// the odometry, the robot's pose in the map is always at hand. This node
// reads it at a steady rate and publishes it as PoseWithCovarianceStamped,
// the type of the simulator's noisy pose, so a node written for that one
// takes this one by changing a topic name. The covariance is AMCL's last.
//
// For the simulator to draw: the particles, thinned, as a PoseArray, and the
// estimated path as a Path. Given the simulator's true pose
// (`ground_truth_topic`), it also logs how far the estimate is from it.

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "angy_localization/wheel_odometry.hpp"

namespace angy_localization
{

namespace
{

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  return yaw;
}

}  // namespace

class PoseNode : public rclcpp::Node
{
public:
  PoseNode()
  : rclcpp::Node("localization_pose_node")
  {
    declare_parameter<std::string>("global_frame", "map");
    declare_parameter<std::string>("base_frame", "base_footprint");
    declare_parameter<double>("rate_hz", 20.0);
    declare_parameter<std::string>("pose_topic", "/localization/pose");
    declare_parameter<std::string>("amcl_pose_topic", "/amcl_pose");
    declare_parameter<std::string>("particle_cloud_topic", "/particle_cloud");
    declare_parameter<std::string>("particles_topic", "/localization/particles");
    declare_parameter<int>("max_particles_shown", 200);
    declare_parameter<std::string>("path_topic", "/localization/path");
    declare_parameter<int>("path_max_poses", 600);
    declare_parameter<double>("path_min_distance", 0.02);
    declare_parameter<std::string>("ground_truth_topic", "");
    declare_parameter<double>("error_log_period_sec", 5.0);

    global_frame_ = get_parameter("global_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    max_particles_shown_ = std::max<int64_t>(1, get_parameter("max_particles_shown").as_int());
    path_max_poses_ = std::max<int64_t>(2, get_parameter("path_max_poses").as_int());
    path_min_distance_ = get_parameter("path_min_distance").as_double();
    const double rate_hz = get_parameter("rate_hz").as_double();
    if (rate_hz <= 0.0) {
      throw std::runtime_error("rate_hz must be > 0");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("pose_topic").as_string(), 10);
    particles_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      get_parameter("particles_topic").as_string(), 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>(get_parameter("path_topic").as_string(), 10);

    amcl_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("amcl_pose_topic").as_string(), rclcpp::QoS(1),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        covariance_ = msg->pose.covariance;
      });
    particle_sub_ = create_subscription<nav2_msgs::msg::ParticleCloud>(
      get_parameter("particle_cloud_topic").as_string(), rclcpp::SensorDataQoS(),
      std::bind(&PoseNode::onParticles, this, std::placeholders::_1));

    const std::string ground_truth_topic = get_parameter("ground_truth_topic").as_string();
    if (!ground_truth_topic.empty()) {
      ground_truth_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        ground_truth_topic, rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          truth_ = Pose2D{msg->pose.pose.position.x, msg->pose.pose.position.y,
            yawOf(msg->pose.pose.orientation)};
        });
      error_timer_ = rclcpp::create_timer(
        this, get_clock(),
        rclcpp::Duration::from_seconds(get_parameter("error_log_period_sec").as_double()),
        std::bind(&PoseNode::logError, this));
    }

    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate_hz),
      std::bind(&PoseNode::onTick, this));

    RCLCPP_INFO(
      get_logger(), "localization_pose_node: %s → %s on %s at %.1f Hz",
      global_frame_.c_str(), base_frame_.c_str(),
      get_parameter("pose_topic").as_string().c_str(), rate_hz);
  }

private:
  void onTick()
  {
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "no %s → %s yet: %s", global_frame_.c_str(),
        base_frame_.c_str(), ex.what());
      return;
    }

    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = global_frame_;
    pose.pose.pose.position.x = transform.transform.translation.x;
    pose.pose.pose.position.y = transform.transform.translation.y;
    pose.pose.pose.orientation = transform.transform.rotation;
    if (covariance_) {
      pose.pose.covariance = *covariance_;
    }
    pose_pub_->publish(pose);
    estimate_ = Pose2D{pose.pose.pose.position.x, pose.pose.pose.position.y,
      yawOf(pose.pose.pose.orientation)};
    if (!announced_) {
      announced_ = true;
      RCLCPP_INFO(
        get_logger(), "localised: (%.2f, %.2f, %.2f rad)", estimate_->x, estimate_->y,
        estimate_->yaw);
    }

    const bool moved = path_.poses.empty() ||
      std::hypot(
      path_.poses.back().pose.position.x - estimate_->x,
      path_.poses.back().pose.position.y - estimate_->y) >= path_min_distance_;
    if (moved) {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header = pose.header;
      stamped.pose = pose.pose.pose;
      path_.poses.push_back(stamped);
      if (static_cast<int64_t>(path_.poses.size()) > path_max_poses_) {
        path_.poses.erase(path_.poses.begin());
      }
      path_.header = pose.header;
      path_pub_->publish(path_);
    }
  }

  void onParticles(const nav2_msgs::msg::ParticleCloud::SharedPtr msg)
  {
    geometry_msgs::msg::PoseArray cloud;
    cloud.header = msg->header;
    const std::size_t count = msg->particles.size();
    const std::size_t step =
      std::max<std::size_t>(1, (count + max_particles_shown_ - 1) / max_particles_shown_);
    for (std::size_t i = 0; i < count; i += step) {
      cloud.poses.push_back(msg->particles[i].pose);
    }
    particles_pub_->publish(cloud);
  }

  void logError()
  {
    if (!truth_ || !estimate_) {
      return;
    }
    const double dx = estimate_->x - truth_->x;
    const double dy = estimate_->y - truth_->y;
    const double dyaw = wrapAngle(estimate_->yaw - truth_->yaw);
    RCLCPP_INFO(
      get_logger(), "estimate − truth: %.3f m (dx %.3f, dy %.3f), yaw %.3f rad",
      std::hypot(dx, dy), dx, dy, dyaw);
  }

  std::string global_frame_;
  std::string base_frame_;
  int64_t max_particles_shown_{200};
  int64_t path_max_poses_{600};
  double path_min_distance_{0.02};
  bool announced_{false};
  std::optional<std::array<double, 36>> covariance_{};
  std::optional<Pose2D> estimate_{};
  std::optional<Pose2D> truth_{};
  nav_msgs::msg::Path path_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    ground_truth_sub_;
  rclcpp::Subscription<nav2_msgs::msg::ParticleCloud>::SharedPtr particle_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr error_timer_;
};

}  // namespace angy_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<angy_localization::PoseNode>());
  rclcpp::shutdown();
  return 0;
}
