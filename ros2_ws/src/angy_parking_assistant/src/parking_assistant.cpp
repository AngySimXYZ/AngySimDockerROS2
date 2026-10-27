// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The closed-loop parking assistant of section V: orientation control on
// the Σ-fields, the waypoint, the emergency rules that read the lidar, and
// the simulated driver that the paper leaves to a human.

#include "angy_parking_assistant/parking_assistant.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace angy_parking_assistant
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double median(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  const std::size_t n = values.size();
  return n % 2 == 1 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2.0;
}

/// The pose reached from the origin of the vehicle frame after a signed arc
/// length `sigma` at constant curvature `k1`.
Pose2D arcPose(double k1, double sigma)
{
  if (std::fabs(k1) < 1e-9) {
    return {sigma, 0.0, 0.0};
  }
  const double dyaw = k1 * sigma;
  return {std::sin(dyaw) / k1, (1.0 - std::cos(dyaw)) / k1, dyaw};
}

bool insideBox(const Pose2D & box_pose, const VehicleBox & box, double margin, const Point2D & p)
{
  const double c = std::cos(box_pose.yaw);
  const double s = std::sin(box_pose.yaw);
  const double dx = p.x - box_pose.x;
  const double dy = p.y - box_pose.y;
  const double qx = c * dx + s * dy;
  const double qy = -s * dx + c * dy;
  return std::fabs(qx) <= box.length / 2.0 + margin && std::fabs(qy) <= box.width / 2.0 + margin;
}

}  // namespace

double wrapAngle(double angle)
{
  double a = std::fmod(angle + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

double quaternionToYaw(double qx, double qy, double qz, double qw)
{
  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  return std::atan2(siny_cosp, cosy_cosp);
}

BayPoint toBayFrame(const Bay & bay, const Point2D & p)
{
  const double c = std::cos(bay.goal.yaw);
  const double s = std::sin(bay.goal.yaw);
  const double dx = p.x - bay.goal.x;
  const double dy = p.y - bay.goal.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Point2D fromBayFrame(const Bay & bay, const BayPoint & q)
{
  const double c = std::cos(bay.goal.yaw);
  const double s = std::sin(bay.goal.yaw);
  return {bay.goal.x + c * q.u - s * q.n, bay.goal.y + s * q.u + c * q.n};
}

Pose2D bayWaypoint(const Bay & bay)
{
  const Point2D p = fromBayFrame(bay, {bay.depth / 2.0 + bay.waypoint_distance, 0.0});
  return {p.x, p.y, bay.goal.yaw};
}

const char * phaseName(Phase phase)
{
  switch (phase) {
    case Phase::Idle: return "idle";
    case Phase::Approach: return "approach";
    case Phase::Enter: return "enter";
    case Phase::Correct: return "correct";
    case Phase::Parked: return "parked";
    case Phase::Blocked: return "blocked";
  }
  return "?";
}

std::vector<Point2D> scanToVehiclePoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const VehicleBox & box)
{
  std::vector<Point2D> points;
  points.reserve(ranges.size());
  const double saturated = range_max * 0.999;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r >= saturated) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    points.push_back({box.lidar_x + r * std::cos(a), r * std::sin(a)});
  }
  return points;
}

std::vector<Point2D> toWorld(const Pose2D & pose, const std::vector<Point2D> & points)
{
  std::vector<Point2D> out;
  out.reserve(points.size());
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (const Point2D & p : points) {
    out.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  }
  return out;
}

ParkingAssistant::ParkingAssistant(const ControlConfig & control, const FieldConfig & field)
: control_(control), field_config_(field), bay_field_(field), waypoint_field_(field)
{
}

void ParkingAssistant::setBay(const Bay & bay)
{
  bay_ = bay;
  buildFields();
  phase_ = Phase::Approach;
  k1_ = 0.0;
  k2_ = 0.0;
}

void ParkingAssistant::clearBay()
{
  bay_.reset();
  phase_ = Phase::Idle;
  k1_ = 0.0;
  k2_ = 0.0;
}

void ParkingAssistant::buildFields()
{
  bay_field_.build(bay_->goal, control_.constraints, control_.box, &*bay_);
  waypoint_field_.build(bayWaypoint(*bay_), control_.constraints, control_.box, nullptr);
  last_built_goal_ = bay_->goal;
}

bool ParkingAssistant::inBayZone(const Pose2D & pose) const
{
  if (!bay_) {
    return false;
  }
  const BayPoint q = toBayFrame(*bay_, {pose.x, pose.y});
  const double corridor = bay_->width / 2.0 + control_.box.width / 2.0;
  return q.u <= bay_->depth / 2.0 + bay_->waypoint_distance + control_.box.length / 2.0 &&
         std::fabs(q.n) <= corridor;
}

std::optional<double> ParkingAssistant::desiredHeading(const Point2D & p) const
{
  if (!bay_) {
    return std::nullopt;
  }
  const bool zone = inBayZone({p.x, p.y, 0.0});
  const auto h = zone ? bay_field_.headingAt(p.x, p.y) : waypoint_field_.headingAt(p.x, p.y);
  if (h) {
    return h;
  }
  return zone ? waypoint_field_.headingAt(p.x, p.y) : bay_field_.headingAt(p.x, p.y);
}

std::vector<NavigationField::Sample> ParkingAssistant::fieldSamples(double step) const
{
  std::vector<NavigationField::Sample> out;
  if (!bay_) {
    return out;
  }
  for (const auto & sample : waypoint_field_.samples(step)) {
    const auto h = desiredHeading({sample.x, sample.y});
    if (h) {
      out.push_back({sample.x, sample.y, *h});
    }
  }
  return out;
}

double ParkingAssistant::orientationControl(
  const Pose2D & pose, double v, double k1_now, double & k2_now) const
{
  // Section V-D. Read the field at the position the vehicle reaches after
  // B along its current circle, in the direction it is moving; the
  // heading error there, spread over B, is the curvature that would close
  // it, and k1 follows that reference with gain alpha.
  const double sign = v < 0.0 ? -1.0 : 1.0;
  const double B = control_.prediction_distance + std::fabs(v) * control_.steering_delay;
  const Pose2D ahead = arcPose(k1_now, sign * B);
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const Point2D predicted{pose.x + c * ahead.x - s * ahead.y, pose.y + s * ahead.x + c * ahead.y};
  const auto theta = desiredHeading(predicted);
  if (!theta) {
    return 0.0;
  }
  const double error = wrapAngle(*theta - pose.yaw);
  const double k1_ref = sign * error / B;
  const double T = control_.control_period;
  const Constraints & cc = control_.constraints;
  double k1_next = (1.0 - control_.alpha) * k1_now + control_.alpha * k1_ref;
  k1_next = std::clamp(k1_next, -cc.c1, cc.c1);
  // |k2| <= c2 and |k3| <= c3: the steering wheel turns no faster, and
  // changes its rate no faster, than the comfort and actuator limits.
  double k2 = (k1_next - k1_now) / T;
  k2 = std::clamp(k2, k2_now - cc.c3 * T, k2_now + cc.c3 * T);
  k2 = std::clamp(k2, -cc.c2, cc.c2);
  k2_now = k2;
  return k1_now + k2 * T;
}

bool ParkingAssistant::blocked(double v, const std::vector<Point2D> & scan) const
{
  // Anything in the vehicle's own corridor, within stop_distance of the
  // bumper it is moving toward.
  const double half_l = control_.box.length / 2.0;
  const double half_w = control_.box.width / 2.0 + control_.side_margin;
  const double sign = v < 0.0 ? -1.0 : 1.0;
  for (const Point2D & p : scan) {
    if (std::fabs(p.y) > half_w) {
      continue;
    }
    const double gap = sign * p.x - half_l;
    if (gap >= -0.02 && gap < control_.stop_distance) {
      return true;
    }
  }
  return false;
}

double ParkingAssistant::swivelLimit(
  double k1_wanted, double v, const std::vector<Point2D> & scan, bool steer_around) const
{
  // Situation a) of section V-D, the swivel limitation, done by prediction
  // rather than by the paper's closed form: the box is swept along the
  // curvature asked for and, if that runs into the scan within the
  // lookahead, along other curvatures. Inside the bay the candidates run
  // from the one asked for down to straight, the swinging corner is reined
  // in and the wall behind is left to the driver. Out on the street they
  // are a ladder between the two locks, nearest to the one asked for
  // first, which is what lets the vehicle back around something the
  // field, which knows only the bay, would have it back into. The nearest
  // candidate that stays clear over the whole lookahead wins; when none
  // does, the one that stays clear the longest.
  if (scan.empty()) {
    return k1_wanted;
  }
  const double sign = v < 0.0 ? -1.0 : 1.0;
  const int steps = 12;
  const auto free_length = [&](double k1) {
      for (int i = 1; i <= steps; ++i) {
        const double sigma = control_.swivel_lookahead * i / steps;
        const Pose2D box_pose = arcPose(k1, sign * sigma);
        for (const Point2D & p : scan) {
          if (insideBox(box_pose, control_.box, control_.swivel_margin, p)) {
            return control_.swivel_lookahead * (i - 1) / steps;
          }
        }
      }
      return control_.swivel_lookahead;
    };
  if (free_length(k1_wanted) >= control_.swivel_lookahead - 1e-9) {
    return k1_wanted;
  }
  std::vector<double> candidates;
  if (steer_around) {
    const double c1 = control_.constraints.c1;
    for (int i = -4; i <= 4; ++i) {
      candidates.push_back(c1 * i / 4.0);
    }
    std::sort(
      candidates.begin(), candidates.end(),
      [&](double a, double b) {return std::fabs(a - k1_wanted) < std::fabs(b - k1_wanted);});
  } else {
    for (double f : {0.75, 0.5, 0.25, 0.0}) {
      candidates.push_back(k1_wanted * f);
    }
  }
  double best_k1 = k1_wanted;
  double best_free = free_length(k1_wanted);
  for (double k1 : candidates) {
    const double free = free_length(k1);
    if (free >= control_.swivel_lookahead - 1e-9) {
      return k1;
    }
    if (free > best_free) {
      best_free = free;
      best_k1 = k1;
    }
  }
  return best_k1;
}

Command ParkingAssistant::stop()
{
  k2_ = 0.0;
  return {0.0, k1_};
}

Command ParkingAssistant::step(const Pose2D & pose, const std::vector<Point2D> & scan)
{
  if (!bay_) {
    phase_ = Phase::Idle;
    return stop();
  }
  const BayPoint q = toBayFrame(*bay_, {pose.x, pose.y});
  const double heading_error = wrapAngle(bay_->goal.yaw - pose.yaw);
  const bool zone = inBayZone(pose);

  if (phase_ == Phase::Parked) {
    // Parked is a fact about where the vehicle is, not a latch: a vehicle
    // that is no longer near the goal (the scene was reset, or someone
    // carried it off) has a manoeuvre ahead of it again, with the goal it
    // already has.
    const double away = std::hypot(pose.x - bay_->goal.x, pose.y - bay_->goal.y);
    if (away <= control_.position_tolerance * 5.0) {
      return stop();
    }
    phase_ = zone ? Phase::Enter : Phase::Approach;
  }
  if (phase_ == Phase::Blocked) {
    if (!blocked(-1.0, scan)) {
      phase_ = zone ? Phase::Enter : Phase::Approach;
    } else if (!blocked(1.0, scan)) {
      phase_ = Phase::Correct;
      correction_start_ = {pose.x, pose.y};
    } else {
      return stop();
    }
  }

  if (phase_ == Phase::Correct) {
    // The simulated driver pulls forward until there is room to back in
    // again, the assistant keeps aligning with the field meanwhile.
    const double travelled = std::hypot(pose.x - correction_start_.x, pose.y - correction_start_.y);
    const auto theta = desiredHeading({pose.x, pose.y});
    const double field_error = theta ? std::fabs(wrapAngle(*theta - pose.yaw)) : 0.0;
    const bool far_enough = travelled >= control_.correction_distance;
    const bool aligned = field_error < control_.max_heading_error_in_bay / 2.0 ||
      travelled >= 3.0 * control_.correction_distance;
    if (far_enough && aligned && !blocked(-1.0, scan)) {
      phase_ = zone ? Phase::Enter : Phase::Approach;
    } else if (blocked(control_.correct_speed, scan)) {
      phase_ = blocked(-1.0, scan) ? Phase::Blocked : (zone ? Phase::Enter : Phase::Approach);
      return stop();
    } else {
      const double v = control_.correct_speed;
      double k1 = orientationControl(pose, v, k1_, k2_);
      k1 = swivelLimit(k1, v, scan, !zone);
      k1_ = k1;
      return {v, k1};
    }
  }

  phase_ = zone ? Phase::Enter : Phase::Approach;

  if (phase_ == Phase::Enter) {
    const bool at_goal = std::fabs(q.u) <= control_.position_tolerance &&
      std::fabs(q.n) <= control_.position_tolerance &&
      std::fabs(heading_error) <= control_.heading_tolerance;
    // Against the back wall with the heading right is parked too: the
    // wall decides the depth, the way a curb does in the paper.
    const bool settled = q.u <= control_.position_tolerance * 2.0 &&
      std::fabs(q.n) <= control_.position_tolerance * 2.0 &&
      std::fabs(heading_error) <= control_.heading_tolerance * 3.0 && blocked(-1.0, scan);
    if (at_goal || settled) {
      phase_ = Phase::Parked;
      return stop();
    }
    if (q.u < bay_->depth / 2.0 && std::fabs(heading_error) > control_.max_heading_error_in_bay) {
      phase_ = Phase::Correct;
      correction_start_ = {pose.x, pose.y};
      return stop();
    }
  }

  if (blocked(-1.0, scan)) {
    // Situation b): something behind, closer than allowed. Pull out
    // forward and come back, or stand still if that is blocked too.
    phase_ = blocked(1.0, scan) ? Phase::Blocked : Phase::Correct;
    correction_start_ = {pose.x, pose.y};
    return stop();
  }

  // The simulated driver: a slow bias speed backing in, easing off as the
  // goal comes near so the vehicle settles rather than bumps.
  const double remaining = std::hypot(pose.x - bay_->goal.x, pose.y - bay_->goal.y);
  double v = -std::clamp(remaining * 1.5, 0.04, control_.park_speed);
  if (phase_ == Phase::Approach) {
    v = -control_.park_speed;
  }

  double k1 = orientationControl(pose, v, k1_, k2_);
  if (phase_ == Phase::Approach) {
    // Situation c): zero curvature at the waypoint. k1 may not exceed what
    // can still be unwound over the path left to it.
    const Pose2D wp = bayWaypoint(*bay_);
    const double to_waypoint = std::hypot(pose.x - wp.x, pose.y - wp.y);
    const double cap = control_.constraints.c2 * to_waypoint / std::max(1e-3, std::fabs(v));
    k1 = std::clamp(k1, -cap, cap);
  }
  k1 = swivelLimit(k1, v, scan, phase_ == Phase::Approach);
  k1_ = k1;
  return {v, k1};
}

std::optional<BayEstimate> ParkingAssistant::estimateBay(
  const std::vector<Point2D> & world_points) const
{
  if (!bay_) {
    return std::nullopt;
  }
  const double half_w = bay_->width / 2.0;
  const double half_d = bay_->depth / 2.0;
  const double band = 0.15;
  std::vector<double> left;
  std::vector<double> right;
  std::vector<double> back;
  for (const Point2D & p : world_points) {
    const BayPoint q = toBayFrame(*bay_, p);
    // Side walls: between the back band and the mouth, so the back wall's
    // corners do not pull a side's median inward.
    if (q.u >= -half_d + band / 2.0 && q.u <= half_d) {
      if (q.n >= half_w - band && q.n <= half_w + band) {
        left.push_back(q.n);
      } else if (q.n <= -half_w + band && q.n >= -half_w - band) {
        right.push_back(q.n);
      }
    }
    if (q.u >= -half_d - band && q.u <= -half_d + band && std::fabs(q.n) < half_w - band / 2.0) {
      back.push_back(q.u);
    }
  }
  const std::size_t needed = 5;
  if (left.size() < needed || right.size() < needed) {
    return std::nullopt;
  }
  BayEstimate est;
  est.left_n = median(left);
  est.right_n = median(right);
  est.back_u = back.size() >= needed ? median(back) : -half_d;
  est.points = left.size() + right.size() + back.size();
  return est;
}

bool ParkingAssistant::updateBayFromScan(const std::vector<Point2D> & world_points)
{
  if (!bay_ || phase_ != Phase::Approach) {
    return false;
  }
  const auto est = estimateBay(world_points);
  if (!est) {
    return false;
  }
  const double width_seen = est->left_n - est->right_n;
  if (width_seen < bay_->width * 0.5 || width_seen > bay_->width * 1.5) {
    return false;
  }
  const double dn = (est->left_n + est->right_n) / 2.0;
  const double du = est->back_u + bay_->depth / 2.0;
  if (std::fabs(dn) > 0.25 || std::fabs(du) > 0.25) {
    return false;
  }
  // A little at a time: the estimate is read off a noisy scan every tick.
  const double gain = 0.3;
  const Point2D moved = fromBayFrame(*bay_, {gain * du, gain * dn});
  bay_->goal.x = moved.x;
  bay_->goal.y = moved.y;
  const double drift = std::hypot(bay_->goal.x - last_built_goal_.x, bay_->goal.y - last_built_goal_.y);
  if (drift > 0.02) {
    buildFields();
  }
  return std::fabs(dn) > 1e-4 || std::fabs(du) > 1e-4;
}

std::vector<Pose2D> ParkingAssistant::preview(const Pose2D & pose, double distance) const
{
  std::vector<Pose2D> out;
  if (!bay_ || phase_ == Phase::Parked || phase_ == Phase::Idle) {
    return out;
  }
  const double v = phase_ == Phase::Correct ? control_.correct_speed : -control_.park_speed;
  const double ds = 0.02;
  Pose2D p = pose;
  double k1 = k1_;
  double k2 = k2_;
  out.push_back(p);
  ControlConfig cfg = control_;
  cfg.control_period = ds / std::fabs(v);
  ParkingAssistant scratch(cfg, field_config_);
  scratch.bay_ = bay_;
  scratch.bay_field_ = bay_field_;
  scratch.waypoint_field_ = waypoint_field_;
  for (double s = 0.0; s < distance; s += ds) {
    k1 = scratch.orientationControl(p, v, k1, k2);
    const double sign = v < 0.0 ? -1.0 : 1.0;
    const double dyaw = k1 * sign * ds;
    p.x += sign * ds * std::cos(p.yaw + dyaw / 2.0);
    p.y += sign * ds * std::sin(p.yaw + dyaw / 2.0);
    p.yaw = wrapAngle(p.yaw + dyaw);
    out.push_back(p);
  }
  return out;
}

std::vector<Point2D> ParkingAssistant::bayOutline() const
{
  std::vector<Point2D> out;
  if (!bay_) {
    return out;
  }
  const double hw = bay_->width / 2.0;
  const double hd = bay_->depth / 2.0;
  out.push_back(fromBayFrame(*bay_, {hd, hw}));
  out.push_back(fromBayFrame(*bay_, {-hd, hw}));
  out.push_back(fromBayFrame(*bay_, {-hd, -hw}));
  out.push_back(fromBayFrame(*bay_, {hd, -hw}));
  return out;
}

}  // namespace angy_parking_assistant
