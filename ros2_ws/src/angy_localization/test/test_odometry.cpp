// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The odometry integrates along the heading it is given, and angles wrap
// to (-π, π].

#include <gtest/gtest.h>

#include <cmath>

#include "angy_localization/odometry.hpp"

using namespace angy_localization;  // NOLINT

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST(WrapAngle, StaysInHalfOpenInterval)
{
  EXPECT_NEAR(wrapAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(wrapAngle(kPi), kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(-kPi), kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(3.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
  EXPECT_NEAR(wrapAngle(-5.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
}

TEST(Integrate, AlongTheGivenHeading)
{
  Pose2D pose;
  pose = integrate(pose, 1.0, kPi / 2.0, 0.5);
  EXPECT_NEAR(pose.x, 0.0, 1e-12);
  EXPECT_NEAR(pose.y, 0.5, 1e-12);
  EXPECT_NEAR(pose.yaw, kPi / 2.0, 1e-12);
  pose = integrate(pose, -0.2, 3.0 * kPi, 1.0);
  EXPECT_NEAR(pose.x, 0.2, 1e-12);
  EXPECT_NEAR(pose.yaw, kPi, 1e-12);
}

TEST(Integrate, ASquareClosesOnItself)
{
  // One metre a side, turning left at each corner as the IMU would report.
  Pose2D pose;
  for (int side = 0; side < 4; ++side) {
    for (int i = 0; i < 100; ++i) {
      pose = integrate(pose, 1.0, side * kPi / 2.0, 0.01);
    }
  }
  EXPECT_NEAR(pose.x, 0.0, 1e-9);
  EXPECT_NEAR(pose.y, 0.0, 1e-9);
}
