// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "angy_eav24/friction_metrics.hpp"

using angy_eav24::Phase;
using angy_eav24::Sample;
using angy_eav24::Vehicle;

namespace
{
// A made-up car with round numbers, so every expectation can be worked by hand.
Vehicle car()
{
  Vehicle v;
  v.wheel_radius_m = 0.3;
  v.wheelbase_m = 3.0;
  v.mass_kg = 700.0;
  v.cg_to_front_axle_m = 1.8;
  v.cg_height_m = 0.3;
  v.wheel_inertia_front_kgm2 = 0.45;
  v.wheel_inertia_rear_kgm2 = 0.9;
  v.traction_limit_axle_nm = 1200.0;
  return v;
}

// A straight run along +x: speed v0 + a t, wheels at `slip` (same for all four).
std::vector<Sample> straight(double v0, double a, double slip, int phase, double seconds = 2.0)
{
  std::vector<Sample> out;
  double x = 0.0;
  for (int k = 0; k <= static_cast<int>(seconds * 60); ++k) {
    Sample s;
    s.t = k / 60.0;
    s.speed = v0 + a * s.t;
    x += s.speed / 60.0;
    s.x = x;
    const double omega = (1.0 + slip) * s.speed / car().wheel_radius_m;
    s.omega = {{omega, omega, omega, omega}};
    s.phase = phase;
    out.push_back(s);
  }
  return out;
}
}  // namespace

TEST(Script, FindsThePhaseInForceAndItsEnd)
{
  const std::vector<Phase> phases{{"rest", 2.0, {}}, {"go", 3.0, {1.0, 0.0, 0.0}}};
  EXPECT_EQ(angy_eav24::phase_at(phases, -0.1), -1);
  EXPECT_EQ(angy_eav24::phase_at(phases, 0.0), 0);
  EXPECT_EQ(angy_eav24::phase_at(phases, 1.999), 0);
  EXPECT_EQ(angy_eav24::phase_at(phases, 2.0), 1);
  EXPECT_EQ(angy_eav24::phase_at(phases, 5.0), -1);
  EXPECT_DOUBLE_EQ(angy_eav24::script_duration(phases), 5.0);
}

TEST(Kinematics, SpeedAlongTheHeadingAndSlip)
{
  Sample a;
  Sample b;
  b.t = 0.5;
  b.x = 1.0;
  b.y = 1.0;
  b.yaw = M_PI / 4;
  EXPECT_NEAR(angy_eav24::speed_between(a, b), std::sqrt(2.0) / 0.5, 1e-12);
  b.yaw = M_PI / 4 + M_PI;  // facing back: rolling backwards
  EXPECT_NEAR(angy_eav24::speed_between(a, b), -std::sqrt(2.0) / 0.5, 1e-12);

  EXPECT_DOUBLE_EQ(angy_eav24::slip_ratio(10.0 / 0.3, 0.3, 10.0), 0.0);  // rolling
  EXPECT_DOUBLE_EQ(angy_eav24::slip_ratio(0.0, 0.3, 10.0), -1.0);        // locked
  EXPECT_NEAR(angy_eav24::slip_ratio(15.0 / 0.3, 0.3, 10.0), 0.5, 1e-12);  // spinning
  EXPECT_TRUE(std::isnan(angy_eav24::slip_ratio(1.0, 0.3, 0.2)));        // too slow to say
}

TEST(Kinematics, BicycleSteeringOfTwoAckermannWheels)
{
  EXPECT_DOUBLE_EQ(angy_eav24::bicycle_steering(0.0, 0.0), 0.0);
  EXPECT_NEAR(angy_eav24::bicycle_steering(0.2, 0.2), 0.2, 1e-12);
  // cot(d) = (cot 0.25 + cot 0.2) / 2
  const double want = std::atan(1.0 / (0.5 * (1.0 / std::tan(0.25) + 1.0 / std::tan(0.2))));
  EXPECT_NEAR(angy_eav24::bicycle_steering(0.25, 0.2), want, 1e-12);
  EXPECT_NEAR(angy_eav24::bicycle_steering(-0.25, -0.2), -want, 1e-12);
}

TEST(Friction, TractionUsedByTheRearAxle)
{
  const Vehicle v = car();
  // m_eff = 700 + 2 (0.45 + 0.9) / 0.09 = 730
  EXPECT_NEAR(angy_eav24::effective_mass(v), 730.0, 1e-9);
  // Rear load at 4 m/s^2: 700 g 1.8 / 3 + 700 4 0.3 / 3
  const double load = 700.0 * angy_eav24::kGravity * 0.6 + 280.0;
  EXPECT_NEAR(angy_eav24::rear_axle_load(v, 4.0), load, 1e-9);
  // Force: (700 + 2 0.45 / 0.09) 4 = 2840 N
  EXPECT_NEAR(angy_eav24::traction_mu_used(v, 4.0), 2840.0 / load, 1e-12);
  // Full throttle: 1200 / 0.3 / 730
  EXPECT_NEAR(angy_eav24::expected_traction_accel(v, 1.0), 4000.0 / 730.0, 1e-12);
  Vehicle bare;
  bare.wheel_radius_m = 0.3;
  EXPECT_TRUE(std::isnan(angy_eav24::traction_mu_used(bare, 4.0)));
  EXPECT_TRUE(std::isnan(angy_eav24::expected_traction_accel(bare, 1.0)));
}

TEST(Summary, ThrottlePhase)
{
  const Phase go{"go", 2.0, {0.5, 0.0, 0.0}};
  const auto samples = straight(2.0, 3.0, 0.1, 0);
  const auto s = angy_eav24::summarize_phase(samples, go, 0, car());
  EXPECT_EQ(s.samples, 121);
  EXPECT_NEAR(s.accel_m_s2, 3.0, 1e-9);
  EXPECT_NEAR(s.rear_slip_mean, 0.1, 1e-9);
  EXPECT_NEAR(s.front_slip_mean, 0.1, 1e-9);
  EXPECT_NEAR(s.mu_used_longitudinal, angy_eav24::traction_mu_used(car(), 3.0), 1e-9);
  EXPECT_NEAR(s.expected_accel_m_s2, 0.5 * 4000.0 / 730.0, 1e-12);
  EXPECT_TRUE(std::isnan(s.yaw_rate_rad_s));
}

TEST(Summary, BrakingPhaseFitsOnlyWhileMovingAndReadsMuFromTheDeceleration)
{
  const Phase stop{"stop", 2.0, {0.0, 1.0, 0.0}};
  auto samples = straight(15.0, -7.0, -1.0, 3);
  for (auto & s : samples) {
    if (s.speed < 0.0) {
      s.speed = 0.0;
    }
  }
  const auto s = angy_eav24::summarize_phase(samples, stop, 3, car());
  EXPECT_NEAR(s.accel_m_s2, -7.0, 1e-9);
  EXPECT_NEAR(s.mu_used_longitudinal, 7.0 / angy_eav24::kGravity, 1e-12);
  EXPECT_NEAR(s.rear_slip_mean, -1.0, 1e-12);
  EXPECT_TRUE(std::isnan(s.expected_accel_m_s2));
}

TEST(Summary, TurnAgainstTheBicycle)
{
  const Phase turn{"turn", 4.0, {0.4, 0.0, 0.5}};
  std::vector<Sample> samples;
  const double v = 8.0;
  const double r = 0.4;
  for (int k = 0; k <= 240; ++k) {
    Sample s;
    s.t = k / 60.0;
    s.speed = v;
    s.yaw = angy_eav24::wrap_angle(2.0 + r * s.t);  // past pi at 2.85 s: must be unwrapped
    s.delta_left = 0.17;
    s.delta_right = 0.15;
    s.phase = 0;
    samples.push_back(s);
  }
  const auto s = angy_eav24::summarize_phase(samples, turn, 0, car());
  EXPECT_NEAR(s.yaw_rate_rad_s, r, 1e-9);
  EXPECT_NEAR(
    s.kinematic_yaw_rate_rad_s, v * std::tan(angy_eav24::bicycle_steering(0.17, 0.15)) / 3.0,
    1e-12);
  EXPECT_NEAR(s.mu_used_lateral, v * r / angy_eav24::kGravity, 1e-9);
}

TEST(Summary, APhaseWithNoSamples)
{
  const Phase none{"none", 1.0, {}};
  const auto s = angy_eav24::summarize_phase({}, none, 0, car());
  EXPECT_EQ(s.samples, 0);
  EXPECT_TRUE(std::isnan(s.accel_m_s2));
}
