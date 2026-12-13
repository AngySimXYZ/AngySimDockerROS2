// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include "angy_eav24/friction_metrics.hpp"

#include <cmath>
#include <limits>

namespace angy_eav24
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double mean(const std::vector<double> & v)
{
  if (v.empty()) {
    return kNaN;
  }
  double sum = 0.0;
  for (double x : v) {
    sum += x;
  }
  return sum / static_cast<double>(v.size());
}
}  // namespace

bool Vehicle::has_mass_properties() const
{
  return wheel_radius_m > 0.0 && wheelbase_m > 0.0 && mass_kg > 0.0 && cg_to_front_axle_m > 0.0 &&
         cg_to_front_axle_m < wheelbase_m && cg_height_m > 0.0 && wheel_inertia_front_kgm2 >= 0.0 &&
         wheel_inertia_rear_kgm2 >= 0.0;
}

int phase_at(const std::vector<Phase> & phases, double elapsed_s)
{
  if (elapsed_s < 0.0) {
    return -1;
  }
  double end = 0.0;
  for (std::size_t i = 0; i < phases.size(); ++i) {
    end += phases[i].duration_s;
    if (elapsed_s < end) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

double script_duration(const std::vector<Phase> & phases)
{
  double total = 0.0;
  for (const auto & phase : phases) {
    total += phase.duration_s;
  }
  return total;
}

double speed_between(const Sample & before, const Sample & after)
{
  const double dt = after.t - before.t;
  if (!(dt > 0.0)) {
    return 0.0;
  }
  const double dx = after.x - before.x;
  const double dy = after.y - before.y;
  // Along the heading, so a car rolling back reads negative.
  const double heading = after.yaw;
  return (dx * std::cos(heading) + dy * std::sin(heading)) / dt;
}

double slip_ratio(double omega_rad_s, double radius_m, double speed_m_s, double min_speed)
{
  if (!(std::fabs(speed_m_s) >= min_speed)) {
    return kNaN;
  }
  return (omega_rad_s * radius_m - speed_m_s) / std::fabs(speed_m_s);
}

double linear_slope(const std::vector<double> & t, const std::vector<double> & v)
{
  const std::size_t n = t.size();
  if (n < 3 || v.size() != n) {
    return kNaN;
  }
  const double mt = mean(t);
  const double mv = mean(v);
  double num = 0.0;
  double den = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    num += (t[i] - mt) * (v[i] - mv);
    den += (t[i] - mt) * (t[i] - mt);
  }
  return den > 0.0 ? num / den : kNaN;
}

double bicycle_steering(double delta_left, double delta_right)
{
  const double tl = std::tan(delta_left);
  const double tr = std::tan(delta_right);
  // cot(d) = (cot(dl) + cot(dr)) / 2, written without dividing by a zero angle.
  const double sum = tl + tr;
  if (std::fabs(sum) < 1e-12) {
    return 0.0;
  }
  return std::atan(2.0 * tl * tr / sum);
}

double effective_mass(const Vehicle & vehicle)
{
  const double r2 = vehicle.wheel_radius_m * vehicle.wheel_radius_m;
  return vehicle.mass_kg +
         2.0 * (vehicle.wheel_inertia_front_kgm2 + vehicle.wheel_inertia_rear_kgm2) / r2;
}

double rear_axle_load(const Vehicle & vehicle, double ax)
{
  const double m = vehicle.mass_kg;
  const double l = vehicle.wheelbase_m;
  return m * kGravity * vehicle.cg_to_front_axle_m / l + m * ax * vehicle.cg_height_m / l;
}

double traction_mu_used(const Vehicle & vehicle, double ax)
{
  if (!vehicle.has_mass_properties()) {
    return kNaN;
  }
  // What the rear tyres push: the car, and the front wheels it spins up.
  // The rear wheels' own spin is the engine's to pay, not the road's.
  const double r2 = vehicle.wheel_radius_m * vehicle.wheel_radius_m;
  const double force = (vehicle.mass_kg + 2.0 * vehicle.wheel_inertia_front_kgm2 / r2) * ax;
  return force / rear_axle_load(vehicle, ax);
}

double expected_traction_accel(const Vehicle & vehicle, double throttle)
{
  if (!vehicle.has_mass_properties() || !(vehicle.traction_limit_axle_nm > 0.0)) {
    return kNaN;
  }
  return throttle * vehicle.traction_limit_axle_nm / vehicle.wheel_radius_m /
         effective_mass(vehicle);
}

double wrap_angle(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a <= -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

PhaseSummary summarize_phase(
  const std::vector<Sample> & samples, const Phase & phase, int index, const Vehicle & vehicle)
{
  PhaseSummary out;
  out.name = phase.name;
  out.inputs = phase.inputs;
  out.t_start = out.t_end = out.speed_start = out.speed_end = kNaN;
  out.accel_m_s2 = out.rear_slip_mean = out.front_slip_mean = kNaN;
  out.mu_used_longitudinal = out.expected_accel_m_s2 = kNaN;
  out.yaw_rate_rad_s = out.kinematic_yaw_rate_rad_s = out.mu_used_lateral = kNaN;

  std::vector<const Sample *> in;
  for (const auto & s : samples) {
    if (s.phase == index) {
      in.push_back(&s);
    }
  }
  out.samples = static_cast<int>(in.size());
  if (in.empty()) {
    return out;
  }
  out.t_start = in.front()->t;
  out.t_end = in.back()->t;
  out.speed_start = in.front()->speed;
  out.speed_end = in.back()->speed;

  // Acceleration: braking, only while the car still moves; otherwise past
  // the first quarter second, the step of the controls.
  const bool braking = phase.inputs.brake > 0.0;
  std::vector<double> ts;
  std::vector<double> vs;
  for (const Sample * s : in) {
    const bool keep = braking ? s->speed > 1.0 : s->t >= out.t_start + 0.25;
    if (keep) {
      ts.push_back(s->t);
      vs.push_back(s->speed);
    }
  }
  out.accel_m_s2 = linear_slope(ts, vs);

  std::vector<double> rear;
  std::vector<double> front;
  for (const Sample * s : in) {
    const double r0 = slip_ratio(s->omega[kRearLeft], vehicle.wheel_radius_m, s->speed);
    const double r1 = slip_ratio(s->omega[kRearRight], vehicle.wheel_radius_m, s->speed);
    const double f0 = slip_ratio(s->omega[kFrontLeft], vehicle.wheel_radius_m, s->speed);
    const double f1 = slip_ratio(s->omega[kFrontRight], vehicle.wheel_radius_m, s->speed);
    if (!std::isnan(r0) && !std::isnan(r1)) {
      rear.push_back(0.5 * (r0 + r1));
      front.push_back(0.5 * (f0 + f1));
    }
  }
  out.rear_slip_mean = mean(rear);
  out.front_slip_mean = mean(front);

  if (braking) {
    out.mu_used_longitudinal = out.accel_m_s2 < 0.0 ? -out.accel_m_s2 / kGravity : kNaN;
  } else if (phase.inputs.throttle > 0.0) {
    out.mu_used_longitudinal = traction_mu_used(vehicle, out.accel_m_s2);
    out.expected_accel_m_s2 = expected_traction_accel(vehicle, phase.inputs.throttle);
  }

  // Turning: the second half of the phase, the transient left behind.
  if (phase.inputs.steering != 0.0) {
    const double middle = 0.5 * (out.t_start + out.t_end);
    std::vector<double> t_half;
    std::vector<double> yaw_unwrapped;
    std::vector<double> speeds;
    std::vector<double> steer;
    double yaw = 0.0;
    const Sample * last = nullptr;
    for (const Sample * s : in) {
      if (s->t < middle) {
        continue;
      }
      yaw = last ? yaw + wrap_angle(s->yaw - last->yaw) : s->yaw;
      last = s;
      t_half.push_back(s->t);
      yaw_unwrapped.push_back(yaw);
      speeds.push_back(s->speed);
      steer.push_back(bicycle_steering(s->delta_left, s->delta_right));
    }
    out.yaw_rate_rad_s = linear_slope(t_half, yaw_unwrapped);
    const double v = mean(speeds);
    if (vehicle.wheelbase_m > 0.0 && !std::isnan(v)) {
      out.kinematic_yaw_rate_rad_s = v * std::tan(mean(steer)) / vehicle.wheelbase_m;
    }
    if (!std::isnan(out.yaw_rate_rad_s) && !std::isnan(v)) {
      out.mu_used_lateral = std::fabs(v * out.yaw_rate_rad_s) / kGravity;
    }
  }
  return out;
}

}  // namespace angy_eav24
