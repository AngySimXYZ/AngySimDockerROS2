// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// waver_odometry, as on the robot: the forward speed measured at the wheels
// (/wheel_vel; the robot's motor driver publishes it on /vel_from_i2c)
// integrated along the IMU's absolute yaw (/imu/data) into /odom and the
// odom → base_footprint transform, with the reset_odometry service.
//
// Two changes from the robot's node, both off the path the robot takes:
// `use_imu:=false` integrates the driver's own turn rate instead, for a
// scenario without an IMU; and a step longer than `max_dt` is dropped rather
// than integrated, since under simulation time the first message can arrive
// with the clock already tens of seconds past the node's start.

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include "angy_localization/odometry.hpp"

namespace angy_localization
{

class OdometryNode : public rclcpp::Node
{
public:
  OdometryNode()
  : rclcpp::Node("waver_odometry_node"),
    tf_broadcaster_(std::make_shared<tf2_ros::TransformBroadcaster>(this))
  {
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_footprint");
    declare_parameter<std::string>("odom_topic", "/odom");
    declare_parameter<std::string>("vel_topic", "/wheel_vel");
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<bool>("use_imu", true);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<double>("max_dt", 1.0);

    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    use_imu_ = get_parameter("use_imu").as_bool();
    publish_tf_ = get_parameter("publish_tf").as_bool();
    max_dt_ = get_parameter("max_dt").as_double();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      get_parameter("odom_topic").as_string(), 10);
    vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      get_parameter("vel_topic").as_string(), 10,
      std::bind(&OdometryNode::onVelocity, this, std::placeholders::_1));
    if (use_imu_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        get_parameter("imu_topic").as_string(), rclcpp::SensorDataQoS(),
        std::bind(&OdometryNode::onImu, this, std::placeholders::_1));
    }
    reset_service_ = create_service<std_srvs::srv::Empty>(
      "reset_odometry",
      [this](const std_srvs::srv::Empty::Request::SharedPtr,
      std_srvs::srv::Empty::Response::SharedPtr) {
        pose_ = Pose2D{};
        last_imu_yaw_.reset();
        RCLCPP_INFO(get_logger(), "Odometry has been reset to zero.");
      });

    RCLCPP_INFO(
      get_logger(), "waver_odometry_node: %s → %s, heading from %s",
      odom_frame_.c_str(), base_frame_.c_str(),
      use_imu_ ? get_parameter("imu_topic").as_string().c_str() : "the driver's turn rate");
  }

private:
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    imu_yaw_ = yaw;
  }

  void onVelocity(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const rclcpp::Time current_time = now();
    if (!last_time_) {
      last_time_ = current_time;
      return;
    }
    const double dt = (current_time - *last_time_).seconds();
    last_time_ = current_time;
    if (dt <= 0.0 || dt > max_dt_) {
      return;
    }
    if (use_imu_ && !imu_yaw_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for the IMU's yaw");
      return;
    }

    const double v = msg->linear.x;
    double w = msg->angular.z;
    double yaw = pose_.yaw + w * dt;
    if (use_imu_) {
      // The robot's node: absolute yaw from the IMU, turn rate from its change.
      yaw = *imu_yaw_;
      w = last_imu_yaw_ ? wrapAngle(yaw - *last_imu_yaw_) / dt : 0.0;
      last_imu_yaw_ = yaw;
    }
    pose_ = integrate(pose_, v, yaw, dt);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose_.yaw);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = current_time;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose_.x;
    odom.pose.pose.position.y = pose_.y;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = v;
    odom.twist.twist.angular.z = w;
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = pose_.x;
      transform.transform.translation.y = pose_.y;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  std::string odom_frame_;
  std::string base_frame_;
  bool use_imu_{true};
  bool publish_tf_{true};
  double max_dt_{1.0};
  Pose2D pose_{};
  std::optional<double> imu_yaw_{};
  std::optional<double> last_imu_yaw_{};
  std::optional<rclcpp::Time> last_time_{};

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_service_;
};

}  // namespace angy_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<angy_localization::OdometryNode>());
  rclcpp::shutdown();
  return 0;
}
