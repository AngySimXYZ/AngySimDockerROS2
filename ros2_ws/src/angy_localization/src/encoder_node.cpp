// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The Waver's wheel encoders and I2C motor driver, in simulation.
//
// The simulator publishes the robot's wheel joints (sensor_msgs/JointState,
// angles wrapped to ±π). This node counts them as encoders would, polls them
// at the driver's rate, and publishes what i2c_velocity_node publishes on the
// robot: the body twist on /vel_from_i2c and the wheel angles on
// /joint_states, with the same parameter names, so waver_odometry, or the
// copy of it in this package, reads the one as it reads the other.
//
// Each side is the mean of its joints, front and back, as the driver reports
// one speed per side. A reading is the side's mean speed over the polling
// period, times its scale error, plus Gaussian noise, rounded to what the
// driver's int16 carries.

#include <cmath>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "angy_localization/wheel_odometry.hpp"

namespace angy_localization
{

class EncoderNode : public rclcpp::Node
{
public:
  EncoderNode()
  : rclcpp::Node("waver_encoder_node")
  {
    declare_parameter<std::string>("joint_states_topic", "/sim/waver/joint_states");
    declare_parameter<std::vector<std::string>>(
      "left_joints", {"wheel_front_left_joint", "wheel_back_left_joint"});
    declare_parameter<std::vector<std::string>>(
      "right_joints", {"wheel_front_right_joint", "wheel_back_right_joint"});
    declare_parameter<double>("polling_rate_hz", 20.0);
    // The encoder.
    declare_parameter<int>("ticks_per_revolution", 0);
    declare_parameter<double>("rpm_resolution", 0.01);
    declare_parameter<double>("max_rpm", 327.67);
    declare_parameter<double>("rpm_noise_stddev", 0.0);
    declare_parameter<double>("left_scale", 1.0);
    declare_parameter<double>("right_scale", 1.0);
    declare_parameter<int>("noise_seed", 42);
    // The driver, as i2c_velocity_node names it.
    declare_parameter<double>("wheel_radius", 0.0406);
    declare_parameter<double>("wheel_base", 0.125);
    declare_parameter<double>("vx_scaling_factor", 1.0);
    declare_parameter<double>("vw_scaling_factor", 1.0);
    declare_parameter<std::string>("vel_topic", "/vel_from_i2c");
    declare_parameter<std::string>("joint_states_out_topic", "/joint_states");
    declare_parameter<std::string>("left_wheel_joint_name", "wheel_front_left_joint");
    declare_parameter<std::string>("right_wheel_joint_name", "wheel_front_right_joint");
    declare_parameter<std::string>("left_wheel_back_joint_name", "wheel_back_left_joint");
    declare_parameter<std::string>("right_wheel_back_joint_name", "wheel_back_right_joint");

    left_joints_ = get_parameter("left_joints").as_string_array();
    right_joints_ = get_parameter("right_joints").as_string_array();
    if (left_joints_.empty() || right_joints_.empty()) {
      throw std::runtime_error("left_joints and right_joints must name at least one joint each");
    }
    const double polling_rate_hz = get_parameter("polling_rate_hz").as_double();
    if (polling_rate_hz <= 0.0) {
      throw std::runtime_error("polling_rate_hz must be > 0");
    }
    ticks_per_revolution_ = static_cast<int>(get_parameter("ticks_per_revolution").as_int());
    encoder_.rpm_resolution = get_parameter("rpm_resolution").as_double();
    encoder_.max_rpm = get_parameter("max_rpm").as_double();
    encoder_.rpm_noise_stddev = get_parameter("rpm_noise_stddev").as_double();
    encoder_.left_scale = get_parameter("left_scale").as_double();
    encoder_.right_scale = get_parameter("right_scale").as_double();
    encoder_.ticks_per_revolution = ticks_per_revolution_;
    driver_.wheel_radius = get_parameter("wheel_radius").as_double();
    driver_.wheel_base = get_parameter("wheel_base").as_double();
    driver_.vx_scaling_factor = get_parameter("vx_scaling_factor").as_double();
    driver_.vw_scaling_factor = get_parameter("vw_scaling_factor").as_double();
    rng_.seed(static_cast<std::mt19937::result_type>(get_parameter("noise_seed").as_int()));
    out_names_ = {
      get_parameter("left_wheel_joint_name").as_string(),
      get_parameter("right_wheel_joint_name").as_string(),
      get_parameter("left_wheel_back_joint_name").as_string(),
      get_parameter("right_wheel_back_joint_name").as_string()};

    vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("vel_topic").as_string(), 10);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      get_parameter("joint_states_out_topic").as_string(), 10);
    const std::string joint_states_topic = get_parameter("joint_states_topic").as_string();
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::SensorDataQoS(),
      std::bind(&EncoderNode::onJointState, this, std::placeholders::_1));
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / polling_rate_hz),
      std::bind(&EncoderNode::onPoll, this));

    RCLCPP_INFO(
      get_logger(),
      "waver_encoder_node: %s at %.1f Hz, %d ticks/rev, noise %.2f rpm, "
      "wheel_radius %.4f m, wheel_base %.4f m",
      joint_states_topic.c_str(), polling_rate_hz, ticks_per_revolution_,
      encoder_.rpm_noise_stddev, driver_.wheel_radius, driver_.wheel_base);
  }

private:
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (msg->position.size() != msg->name.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "JointState without a position per name, ignored");
      return;
    }
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      auto it = wheels_.find(msg->name[i]);
      if (it == wheels_.end()) {
        it = wheels_.emplace(msg->name[i], WheelEncoder(ticks_per_revolution_)).first;
      }
      it->second.update(msg->position[i]);
    }
    const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
    sample_stamp_ = stamp.nanoseconds() > 0 ? stamp : now();
  }

  std::optional<double> sideAngle(const std::vector<std::string> & joints) const
  {
    double sum = 0.0;
    for (const auto & joint : joints) {
      const auto it = wheels_.find(joint);
      if (it == wheels_.end() || !it->second.started()) {
        return std::nullopt;
      }
      sum += it->second.angle();
    }
    return sum / static_cast<double>(joints.size());
  }

  double reading(double delta_angle, double dt, double scale)
  {
    double rpm = angleToRpm(delta_angle, dt) * scale;
    if (encoder_.rpm_noise_stddev > 0.0) {
      rpm += std::normal_distribution<double>(0.0, encoder_.rpm_noise_stddev)(rng_);
    }
    return quantiseRpm(rpm, encoder_);
  }

  void onPoll()
  {
    if (!sample_stamp_) {
      return;
    }
    const auto left = sideAngle(left_joints_);
    const auto right = sideAngle(right_joints_);
    if (!left || !right) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "the wheel joints named in left_joints/right_joints "
        "are not in the JointState yet");
      return;
    }
    if (!last_stamp_) {
      last_stamp_ = sample_stamp_;
      last_left_ = *left;
      last_right_ = *right;
      return;
    }
    const double dt = (*sample_stamp_ - *last_stamp_).seconds();
    if (dt <= 0.0) {
      return;  // No new sample since the last poll: the driver reads nothing new.
    }
    const double left_rpm = reading(*left - last_left_, dt, encoder_.left_scale);
    const double right_rpm = reading(*right - last_right_, dt, encoder_.right_scale);
    last_stamp_ = sample_stamp_;
    last_left_ = *left;
    last_right_ = *right;

    const BodyTwist body = twistFromRpm(left_rpm, right_rpm, driver_);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = body.v;
    twist.angular.z = body.w;
    vel_pub_->publish(twist);

    // The measured angles, integrated from the readings as the driver does.
    left_angle_ += left_rpm * 2.0 * M_PI / 60.0 * dt;
    right_angle_ += right_rpm * 2.0 * M_PI / 60.0 * dt;
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = *sample_stamp_;
    joints.name = out_names_;
    joints.position = {left_angle_, right_angle_, left_angle_, right_angle_};
    joint_pub_->publish(joints);
  }

  EncoderConfig encoder_{};
  DriverConfig driver_{};
  int ticks_per_revolution_{0};
  std::vector<std::string> left_joints_;
  std::vector<std::string> right_joints_;
  std::vector<std::string> out_names_;
  std::unordered_map<std::string, WheelEncoder> wheels_;
  std::optional<rclcpp::Time> sample_stamp_{};
  std::optional<rclcpp::Time> last_stamp_{};
  double last_left_{0.0};
  double last_right_{0.0};
  double left_angle_{0.0};
  double right_angle_{0.0};
  std::mt19937 rng_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace angy_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<angy_localization::EncoderNode>());
  rclcpp::shutdown();
  return 0;
}
