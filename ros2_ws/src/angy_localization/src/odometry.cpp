// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include "angy_localization/odometry.hpp"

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

Pose2D integrate(const Pose2D & pose, double v, double yaw, double dt)
{
  Pose2D next;
  next.x = pose.x + v * std::cos(yaw) * dt;
  next.y = pose.y + v * std::sin(yaw) * dt;
  next.yaw = wrapAngle(yaw);
  return next;
}

}  // namespace angy_localization
