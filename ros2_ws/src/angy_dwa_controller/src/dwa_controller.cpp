// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include "angy_dwa_controller/dwa_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace angy_dwa_controller
{

double quaternionToYaw(double qx, double qy, double qz, double qw)
{
  // Standard ZYX yaw extraction. Equivalent to tf2's `getYaw`, inlined
  // so we avoid pulling tf2 into the dependency graph.
  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  return std::atan2(siny_cosp, cosy_cosp);
}

Pose2D sensorPose(const Pose2D & robot, const Pose2D & mount)
{
  const double cos_yaw = std::cos(robot.yaw);
  const double sin_yaw = std::sin(robot.yaw);
  return Pose2D{
    robot.x + cos_yaw * mount.x - sin_yaw * mount.y,
    robot.y + sin_yaw * mount.x + cos_yaw * mount.y,
    robot.yaw + mount.yaw};
}

std::vector<Point2D> scanToWorldPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const Pose2D & sensor_pose)
{
  std::vector<Point2D> points;
  points.reserve(ranges.size());

  const double cos_yaw = std::cos(sensor_pose.yaw);
  const double sin_yaw = std::sin(sensor_pose.yaw);

  // angy_sim_ros2 encodes no-hit and dropout rays as finite `rangeMax`
  // (per LidarScan2D.ts) and the LaserScan adapter forwards those
  // saturated values verbatim. Treat readings at or near `range_max`
  // as no-hit so we don't insert phantom obstacles right at the edge
  // of the lidar's reach. A 0.1% tolerance below the max swallows
  // floating-point drift introduced by the noise model.
  const double max_range_threshold = range_max * 0.999;

  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r)) {
      continue;
    }
    if (r < range_min) {
      continue;
    }
    if (static_cast<double>(r) >= max_range_threshold) {
      continue;
    }
    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    // Sensor-frame point.
    const double sx = r * std::cos(angle);
    const double sy = r * std::sin(angle);
    // Rotate by yaw, translate by sensor origin.
    Point2D world;
    world.x = sensor_pose.x + cos_yaw * sx - sin_yaw * sy;
    world.y = sensor_pose.y + sin_yaw * sx + cos_yaw * sy;
    points.push_back(world);
  }
  return points;
}

DwaWindow dynamicWindow(
  double current_v,
  double current_w,
  const DwaLimits & limits,
  double dt)
{
  DwaWindow win;
  win.v_lo = std::max(
    limits.min_linear_velocity,
    current_v - limits.max_linear_acceleration * dt);
  win.v_hi = std::min(
    limits.max_linear_velocity,
    current_v + limits.max_linear_acceleration * dt);
  win.w_lo = std::max(
    -limits.max_angular_velocity,
    current_w - limits.max_angular_acceleration * dt);
  win.w_hi = std::min(
    limits.max_angular_velocity,
    current_w + limits.max_angular_acceleration * dt);
  return win;
}

std::vector<double> linspace(double lo, double hi, std::size_t n)
{
  if (n == 0) {
    return {};
  }
  if (n == 1 || hi <= lo) {
    return {lo};
  }
  std::vector<double> out;
  out.reserve(n);
  const double step = (hi - lo) / static_cast<double>(n - 1);
  for (std::size_t i = 0; i < n; ++i) {
    out.push_back(lo + step * static_cast<double>(i));
  }
  return out;
}

std::vector<Pose2D> rollout(
  const Pose2D & start,
  double v,
  double w,
  double prediction_time,
  double dt)
{
  if (dt <= 0.0) {
    return {start};
  }
  const int steps = std::max(1, static_cast<int>(std::round(prediction_time / dt)));
  std::vector<Pose2D> trajectory;
  trajectory.reserve(static_cast<std::size_t>(steps) + 1);
  trajectory.push_back(start);

  double x = start.x;
  double y = start.y;
  double yaw = start.yaw;
  for (int i = 0; i < steps; ++i) {
    yaw += w * dt;
    x += v * std::cos(yaw) * dt;
    y += v * std::sin(yaw) * dt;
    trajectory.push_back(Pose2D{x, y, yaw});
  }
  return trajectory;
}

double minClearance(
  const std::vector<Pose2D> & trajectory,
  const std::vector<Point2D> & obstacles)
{
  if (obstacles.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  double best = std::numeric_limits<double>::infinity();
  for (const auto & pose : trajectory) {
    for (const auto & obstacle : obstacles) {
      const double dx = pose.x - obstacle.x;
      const double dy = pose.y - obstacle.y;
      const double d = std::hypot(dx, dy);
      if (d < best) {
        best = d;
      }
    }
  }
  return best;
}

DwaScore scoreCandidate(
  const std::vector<Pose2D> & trajectory,
  double v,
  const std::vector<Point2D> & obstacles,
  double goal_x,
  double goal_y,
  const DwaConfig & config)
{
  DwaScore result;
  const auto ahead = trajectory.empty() ? trajectory.end() : trajectory.begin() + 1;
  const double start_clearance = minClearance({trajectory.begin(), ahead}, obstacles);
  const double ahead_clearance = ahead == trajectory.end() ?
    start_clearance : minClearance({ahead, trajectory.end()}, obstacles);
  result.clearance = std::min(start_clearance, ahead_clearance);
  // In collision when it passes closer than the robot's radius. A robot
  // already that close (pose noise, a late stop) may still take a move
  // that gets it no closer, such as turning in place or backing off;
  // otherwise every candidate fails and it never moves again.
  if (ahead_clearance < config.robot_radius && ahead_clearance < start_clearance) {
    result.score = -std::numeric_limits<double>::infinity();
    return result;
  }
  const auto & end = trajectory.back();
  const double goal_dist = std::hypot(end.x - goal_x, end.y - goal_y);
  // Higher is better: smaller distance, larger clearance, larger
  // forward speed. Negate the goal distance so it is monotone with
  // score.
  result.score =
    -config.weights.goal * goal_dist
    + config.weights.clearance * result.clearance
    + config.weights.speed * v;
  return result;
}

std::optional<DwaCandidate> pickBestVelocity(
  const Pose2D & pose,
  double current_v,
  double current_w,
  const std::vector<Point2D> & obstacles,
  double goal_x,
  double goal_y,
  const DwaConfig & config)
{
  const DwaWindow win = dynamicWindow(current_v, current_w, config.limits, config.dt);
  const auto vs = linspace(win.v_lo, win.v_hi, config.linear_samples);
  const auto ws = linspace(win.w_lo, win.w_hi, config.angular_samples);

  std::optional<DwaCandidate> best;
  for (const double v : vs) {
    for (const double w : ws) {
      auto traj = rollout(pose, v, w, config.prediction_time, config.dt);
      const auto scored = scoreCandidate(traj, v, obstacles, goal_x, goal_y, config);
      if (scored.score == -std::numeric_limits<double>::infinity()) {
        continue;
      }
      if (!best || scored.score > best->score) {
        DwaCandidate candidate;
        candidate.v = v;
        candidate.w = w;
        candidate.trajectory = std::move(traj);
        candidate.score = scored.score;
        candidate.clearance = scored.clearance;
        best = std::move(candidate);
      }
    }
  }
  return best;
}

}  // namespace angy_dwa_controller
