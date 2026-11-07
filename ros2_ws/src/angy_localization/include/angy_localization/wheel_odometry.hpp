// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The Waver's wheel encoders, its motor driver and its odometry, as pure
// functions with no ROS in them, so they are tested without rclcpp and the
// nodes only convert messages.
//
// On the robot, the I2C motor driver (i2c_motor_driver/velocity_node.cpp)
// reads each side's speed as rpm × 100 in an int16, five times a second, and
// turns it into a body twist with wheel_radius, wheel_base and two scaling
// factors; waver_odometry integrates that speed along the IMU's heading. Here
// the encoder is fed the simulator's wheel joint angles instead of the
// driver's registers, and everything after it is the same arithmetic with the
// same parameter names.

#ifndef ANGY_LOCALIZATION__WHEEL_ODOMETRY_HPP_
#define ANGY_LOCALIZATION__WHEEL_ODOMETRY_HPP_

#include <cstdint>

namespace angy_localization
{

/// The encoder and the driver's reading of it.
struct EncoderConfig
{
  /// Counts per wheel revolution, quadrature included. 0 leaves the angle
  /// unquantised, an ideal encoder.
  int ticks_per_revolution{0};
  /// The driver sends rpm × 100 as an int16: 0.01 rpm steps, ±327.67 rpm.
  double rpm_resolution{0.01};
  double max_rpm{327.67};
  /// Gaussian noise on each reading, rpm.
  double rpm_noise_stddev{0.0};
  /// Systematic error per side, as a worn or soft tyre gives: the reading is
  /// the true speed times this.
  double left_scale{1.0};
  double right_scale{1.0};
};

/// What i2c_velocity_node does with the two readings.
struct DriverConfig
{
  double wheel_radius{0.0406};
  /// Half the track: i2c_velocity_node divides the speed difference by
  /// 2 × wheel_base.
  double wheel_base{0.125};
  double vx_scaling_factor{1.0};
  double vw_scaling_factor{1.0};
};

struct BodyTwist
{
  double v{0.0};  ///< m/s
  double w{0.0};  ///< rad/s
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// `angle` wrapped to (-π, π].
double wrapAngle(double angle);

/// One wheel's encoder: the simulator reports each wheel's angle wrapped to
/// (-π, π], so the encoder unwraps it, sample to sample, into a count that
/// keeps growing as the wheel turns. Samples must be closer together than
/// half a turn, which at 50 Hz is 90 rad/s, seven times the Waver's top speed.
class WheelEncoder
{
public:
  explicit WheelEncoder(int ticks_per_revolution = 0);

  /// The wheel's angle now, wrapped as the simulator gives it.
  void update(double wrapped_angle);

  /// The angle turned since the first sample, rad, in whole ticks when the
  /// encoder has them.
  double angle() const;

  /// Whole ticks turned since the first sample; 0 without ticks.
  std::int64_t ticks() const;

  bool started() const {return started_;}

private:
  int ticks_per_revolution_;
  bool started_{false};
  double last_wrapped_{0.0};
  double unwrapped_{0.0};
};

/// The mean speed over `dt` of a wheel that turned `delta_angle`, rpm.
double angleToRpm(double delta_angle, double dt);

/// What the driver's int16 can carry: rounded to the resolution, saturated.
double quantiseRpm(double rpm, const EncoderConfig & config);

/// i2c_velocity_node's arithmetic, scaling factors included.
BodyTwist twistFromRpm(double left_rpm, double right_rpm, const DriverConfig & config);

/// waver_odometry's step: `v` for `dt` along `yaw`, the heading the IMU gives
/// at the end of the step.
Pose2D integrate(const Pose2D & pose, double v, double yaw, double dt);

}  // namespace angy_localization

#endif  // ANGY_LOCALIZATION__WHEEL_ODOMETRY_HPP_
