// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The encoder unwraps the simulator's wrapped wheel angles and counts whole
// ticks, the driver's arithmetic matches i2c_velocity_node, and the odometry
// integrates along the heading it is given.

#include <gtest/gtest.h>

#include <cmath>

#include "angy_localization/wheel_odometry.hpp"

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

TEST(WheelEncoder, UnwrapsAcrossPi)
{
  // A wheel turning forward 0.3 rad a sample for ten turns, reported wrapped.
  WheelEncoder encoder;
  double truth = 0.0;
  encoder.update(wrapAngle(truth));
  for (int i = 0; i < 210; ++i) {
    truth += 0.3;
    encoder.update(wrapAngle(truth));
  }
  EXPECT_NEAR(encoder.angle(), truth, 1e-9);
}

TEST(WheelEncoder, UnwrapsBackwards)
{
  WheelEncoder encoder;
  double truth = 2.9;
  encoder.update(wrapAngle(truth));
  for (int i = 0; i < 50; ++i) {
    truth -= 0.4;
    encoder.update(wrapAngle(truth));
  }
  EXPECT_NEAR(encoder.angle(), truth - 2.9, 1e-9);
}

TEST(WheelEncoder, CountsWholeTicksTowardZero)
{
  WheelEncoder encoder(100);  // 3.6 degrees a tick
  encoder.update(0.0);
  encoder.update(2.0 * kPi / 100.0 * 7.6);
  EXPECT_EQ(encoder.ticks(), 7);
  EXPECT_NEAR(encoder.angle(), 2.0 * kPi / 100.0 * 7.0, 1e-12);
  encoder.update(-2.0 * kPi / 100.0 * 2.5);
  EXPECT_EQ(encoder.ticks(), -2);
}

TEST(Rpm, FromAngleAndQuantised)
{
  EXPECT_NEAR(angleToRpm(2.0 * kPi, 1.0), 60.0, 1e-12);
  EXPECT_DOUBLE_EQ(angleToRpm(1.0, 0.0), 0.0);

  EncoderConfig config;
  EXPECT_NEAR(quantiseRpm(35.4567, config), 35.46, 1e-9);
  EXPECT_NEAR(quantiseRpm(-35.4549, config), -35.45, 1e-9);
  EXPECT_NEAR(quantiseRpm(500.0, config), 327.67, 1e-9);
  EXPECT_NEAR(quantiseRpm(-500.0, config), -327.67, 1e-9);
}

TEST(Driver, MatchesVelocityNode)
{
  // Both sides at 60 rpm: one revolution a second, 2πr forward, no turn.
  DriverConfig config;
  config.wheel_radius = 0.05;
  config.wheel_base = 0.1;
  BodyTwist straight = twistFromRpm(60.0, 60.0, config);
  EXPECT_NEAR(straight.v, 2.0 * kPi * 0.05, 1e-12);
  EXPECT_NEAR(straight.w, 0.0, 1e-12);

  // Opposite sides: a turn on the spot, left positive with the right wheel ahead.
  BodyTwist spin = twistFromRpm(-60.0, 60.0, config);
  EXPECT_NEAR(spin.v, 0.0, 1e-12);
  EXPECT_NEAR(spin.w, 2.0 * kPi * 0.05 / 0.1, 1e-12);

  // The robot's factors divide.
  config.vx_scaling_factor = 2.0;
  config.vw_scaling_factor = 2.4;
  EXPECT_NEAR(twistFromRpm(60.0, 60.0, config).v, kPi * 0.05, 1e-12);
  EXPECT_NEAR(twistFromRpm(-60.0, 60.0, config).w, 2.0 * kPi * 0.05 / 0.24, 1e-12);
}

TEST(Driver, SimulatedWaverRoundTrip)
{
  // The simulator turns a twist into wheel speeds with wheelSeparation 0.25;
  // the driver with wheel_base 0.125 must give the twist back.
  const double r = 0.0406;
  const double v = 0.15;
  const double w = 0.8;
  const double left = (v - w * 0.125) / r * 60.0 / (2.0 * kPi);
  const double right = (v + w * 0.125) / r * 60.0 / (2.0 * kPi);
  DriverConfig config;
  const BodyTwist twist = twistFromRpm(left, right, config);
  EXPECT_NEAR(twist.v, v, 1e-12);
  EXPECT_NEAR(twist.w, w, 1e-12);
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
