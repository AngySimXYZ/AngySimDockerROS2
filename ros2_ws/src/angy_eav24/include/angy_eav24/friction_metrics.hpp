// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// What the EAV24's driver asks for, and what the car did, read from what the
// simulator publishes. No ROS / rclcpp dependency, so the arithmetic is
// unit-testable on its own; `maneuver_node.cpp` only converts messages.
//
// The driver gives the car's own controls, a throttle, a brake and a
// steering command, each in [0, 1] or [-1, 1], phase after phase of a script.
// The car answers with its pose and its joints. From those, per phase:
//
//   speed      along the heading, from consecutive poses;
//   slip       per wheel, (w R - v) / |v|: 0 rolling, -1 locked, > 0 spinning;
//   mu used    the friction the tyres were actually using: on the driven
//              (rear) axle under throttle, m_eff a / Fz_rear with the load
//              moved back by the acceleration; on all four under the brake,
//              -a / g; sideways in a turn, |v r| / g.
//
// A tyre that slips a lot while the friction it uses stays below what the
// ground is supposed to give is the friction problem this is here to show.

#ifndef ANGY_EAV24__FRICTION_METRICS_HPP_
#define ANGY_EAV24__FRICTION_METRICS_HPP_

#include <array>
#include <string>
#include <vector>

namespace angy_eav24
{

constexpr double kGravity = 9.80665;

/// The car's numbers. Only the wheel radius is required: without the rest,
/// what needs them is not computed (and reported as such).
struct Vehicle
{
  double wheel_radius_m{0.0};
  double wheelbase_m{0.0};
  double mass_kg{0.0};
  double cg_to_front_axle_m{0.0};
  double cg_height_m{0.0};
  double wheel_inertia_front_kgm2{0.0};
  double wheel_inertia_rear_kgm2{0.0};
  /// The torque the powertrain gives the rear axle at full throttle (N m).
  double traction_limit_axle_nm{0.0};

  /// Mass, centre of mass, wheelbase and spin inertias all given.
  bool has_mass_properties() const;
};

/// The driver's controls, as the car's controller takes them.
struct Inputs
{
  double throttle{0.0};
  double brake{0.0};
  double steering{0.0};
};

/// One phase of the script: hold these controls this long.
struct Phase
{
  std::string name;
  double duration_s{0.0};
  Inputs inputs;
};

/// The phase in force `elapsed_s` after the script started; -1 once it is over.
int phase_at(const std::vector<Phase> & phases, double elapsed_s);

/// Total length of the script, s.
double script_duration(const std::vector<Phase> & phases);

/// Wheel order everywhere: rear left, rear right, front left, front right.
enum Wheel { kRearLeft = 0, kRearRight = 1, kFrontLeft = 2, kFrontRight = 3 };

/// One instant: the car's pose and joints, and what was being asked of it.
struct Sample
{
  double t{0.0};        ///< simulation time, s
  double x{0.0};        ///< m
  double y{0.0};        ///< m
  double yaw{0.0};      ///< rad
  double speed{0.0};    ///< m/s along the heading, from the pose before
  std::array<double, 4> omega{{0.0, 0.0, 0.0, 0.0}};  ///< wheel spin, rad/s
  double delta_left{0.0};   ///< steering joint angle, rad
  double delta_right{0.0};  ///< rad
  Inputs commanded;
  int phase{-1};
};

/// Speed along the heading from two poses `dt` apart; 0 when dt <= 0.
double speed_between(const Sample & before, const Sample & after);

/// (w R - v) / |v|; NaN under `min_speed`, where it means nothing.
double slip_ratio(double omega_rad_s, double radius_m, double speed_m_s, double min_speed = 1.0);

/// Least-squares slope of v over t; NaN with fewer than 3 points or no spread in t.
double linear_slope(const std::vector<double> & t, const std::vector<double> & v);

/// The single steering angle of the bicycle the two wheels make:
/// cot(d) = (cot(d_left) + cot(d_right)) / 2. 0 when both are straight.
double bicycle_steering(double delta_left, double delta_right);

/// The car's mass plus its wheels' spin inertia seen at the road, kg.
double effective_mass(const Vehicle & vehicle);

/// Load on the rear axle at longitudinal acceleration `ax`, N.
double rear_axle_load(const Vehicle & vehicle, double ax);

/// The rear axle's friction use under throttle: m_eff a / Fz_rear(a).
double traction_mu_used(const Vehicle & vehicle, double ax);

/// The acceleration the powertrain's traction cap gives at `throttle`,
/// rear wheels rolling: throttle T_cap / R / m_eff. NaN without the numbers.
double expected_traction_accel(const Vehicle & vehicle, double throttle);

/// Rotates a heading difference into (-pi, pi].
double wrap_angle(double a);

/// What one phase came to.
struct PhaseSummary
{
  std::string name;
  Inputs inputs;
  int samples{0};
  double t_start{0.0};
  double t_end{0.0};
  double speed_start{0.0};
  double speed_end{0.0};
  /// Slope of speed over the phase (samples above 1 m/s when braking), m/s^2.
  double accel_m_s2{0.0};
  /// Mean slip of the rear and front wheels where the car moved (> 1 m/s).
  double rear_slip_mean{0.0};
  double front_slip_mean{0.0};
  /// Friction used along the road: traction on the rear axle, or braking on all four.
  double mu_used_longitudinal{0.0};
  /// What the traction cap alone would give, rear wheels rolling.
  double expected_accel_m_s2{0.0};
  /// Over the phase's second half: yaw rate, the bicycle's at that speed and
  /// steering, and the friction used sideways.
  double yaw_rate_rad_s{0.0};
  double kinematic_yaw_rate_rad_s{0.0};
  double mu_used_lateral{0.0};
};

/// The summary of the samples of phase `index` (all of `samples` is scanned).
PhaseSummary summarize_phase(
  const std::vector<Sample> & samples, const Phase & phase, int index, const Vehicle & vehicle);

}  // namespace angy_eav24

#endif  // ANGY_EAV24__FRICTION_METRICS_HPP_
