// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include "angy_localization/wheel_odometry.hpp"

#include <algorithm>
#include <cmath>

namespace angy_localization
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
}  // namespace

double wrapAngle(double angle)
{
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle <= 0.0) {
    angle += kTwoPi;
  }
  return angle - kPi;
}

WheelEncoder::WheelEncoder(int ticks_per_revolution)
: ticks_per_revolution_(std::max(0, ticks_per_revolution))
{
}

void WheelEncoder::update(double wrapped_angle)
{
  if (started_) {
    unwrapped_ += wrapAngle(wrapped_angle - last_wrapped_);
  }
  started_ = true;
  last_wrapped_ = wrapped_angle;
}

double WheelEncoder::angle() const
{
  if (ticks_per_revolution_ == 0) {
    return unwrapped_;
  }
  return static_cast<double>(ticks()) * kTwoPi / ticks_per_revolution_;
}

std::int64_t WheelEncoder::ticks() const
{
  if (ticks_per_revolution_ == 0) {
    return 0;
  }
  // Toward zero, as a counter that has not yet reached the next edge reads.
  return static_cast<std::int64_t>(std::trunc(unwrapped_ * ticks_per_revolution_ / kTwoPi));
}

double angleToRpm(double delta_angle, double dt)
{
  if (!(dt > 0.0)) {
    return 0.0;
  }
  return delta_angle / dt * 60.0 / kTwoPi;
}

double quantiseRpm(double rpm, const EncoderConfig & config)
{
  if (config.rpm_resolution > 0.0) {
    rpm = std::round(rpm / config.rpm_resolution) * config.rpm_resolution;
  }
  if (config.max_rpm > 0.0) {
    rpm = std::clamp(rpm, -config.max_rpm, config.max_rpm);
  }
  return rpm;
}

BodyTwist twistFromRpm(double left_rpm, double right_rpm, const DriverConfig & config)
{
  const double v_l = left_rpm * kTwoPi * config.wheel_radius / 60.0;
  const double v_r = right_rpm * kTwoPi * config.wheel_radius / 60.0;
  BodyTwist twist;
  twist.v = (v_r + v_l) / (2.0 * config.vx_scaling_factor);
  twist.w = (v_r - v_l) / (2.0 * config.vw_scaling_factor * config.wheel_base);
  return twist;
}

Pose2D integrate(const Pose2D & pose, double v, double yaw, double dt)
{
  Pose2D next;
  next.x = pose.x + v * std::cos(yaw) * dt;
  next.y = pose.y + v * std::sin(yaw) * dt;
  next.yaw = wrapAngle(yaw);
  return next;
}

}  // namespace angy_localization
