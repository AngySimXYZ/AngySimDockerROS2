// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// waver_odometry's arithmetic, with no ROS in it, so it is tested without
// rclcpp and the nodes only convert messages.
//
// The base's speed measured at the wheels, and the heading from the IMU's
// compass; waver_odometry integrates the one along the other. On the robot
// the motor driver measures the speed from its encoders; the simulator
// measures it from its wheels, so the same integration runs on both.

#ifndef ANGY_LOCALIZATION__ODOMETRY_HPP_
#define ANGY_LOCALIZATION__ODOMETRY_HPP_

namespace angy_localization
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// `angle` wrapped to (-π, π].
double wrapAngle(double angle);

/// waver_odometry's step: `v` for `dt` along `yaw`, the heading the IMU gives
/// at the end of the step.
Pose2D integrate(const Pose2D & pose, double v, double yaw, double dt);

}  // namespace angy_localization

#endif  // ANGY_LOCALIZATION__ODOMETRY_HPP_
