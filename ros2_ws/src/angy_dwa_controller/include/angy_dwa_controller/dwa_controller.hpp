// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// Pure DWA types and free functions. No ROS / rclcpp dependency so the
// math stays unit-testable in isolation and the ROS-aware node
// (`dwa_node.cpp`) only deals with message conversion and lifecycle.
//
// Frame assumption: no TF. The lidar sits at a fixed mount on the robot
// (`lidar_x`, `lidar_y`, `lidar_yaw` in the robot frame, the sensor's
// `pose` in the scenario). Range readings whose angle is
// `angle_min + i * angle_increment` are converted into 2-D points in
// the sensor frame and then lifted into the world frame from the
// lidar's pose: the latest robot pose composed with that mount.

#ifndef ANGY_DWA_CONTROLLER__DWA_CONTROLLER_HPP_
#define ANGY_DWA_CONTROLLER__DWA_CONTROLLER_HPP_

#include <cstddef>
#include <optional>
#include <vector>

namespace angy_dwa_controller
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct DwaLimits
{
  double max_linear_velocity{1.0};
  double min_linear_velocity{0.0};
  double max_angular_velocity{1.5};
  double max_linear_acceleration{0.5};
  double max_angular_acceleration{1.0};
};

struct DwaWeights
{
  double goal{1.0};
  double clearance{1.5};
  double speed{0.2};
};

struct DwaConfig
{
  DwaLimits limits{};
  DwaWeights weights{};
  double robot_radius{0.4};
  double prediction_time{2.0};
  double dt{0.1};
  std::size_t linear_samples{6};
  std::size_t angular_samples{15};
};

struct DwaWindow
{
  double v_lo{0.0};
  double v_hi{0.0};
  double w_lo{0.0};
  double w_hi{0.0};
};

struct DwaCandidate
{
  double v{0.0};
  double w{0.0};
  std::vector<Pose2D> trajectory{};
  double score{0.0};
  double clearance{0.0};
};

/// Convert a quaternion (x, y, z, w) into planar yaw in radians.
double quaternionToYaw(double qx, double qy, double qz, double qw);

/// The pose of a sensor mounted at `mount` (in the robot frame) on a
/// robot at `robot` (in the world frame).
Pose2D sensorPose(const Pose2D & robot, const Pose2D & mount);

/// Convert a LaserScan into world-frame (x, y) hit points.
///
/// Discarded reading categories:
///   * NaN / +Inf / -Inf
///   * `r < range_min`
///   * `r >= range_max * 0.999` — see below
///
/// `angy_sim_ros2` encodes no-hit and dropout rays as a *finite*
/// `rangeMax` rather than NaN/Inf, and the `sensor_msgs/msg/LaserScan`
/// adapter forwards those saturated values verbatim. Treating them as
/// real hits would create phantom obstacle points right at the edge of
/// the lidar's reach, so this function filters them out. A small
/// tolerance (0.1% of `range_max`) absorbs the rounding the Gaussian
/// noise model can add to a saturated reading.
///
/// `sensor_pose` is the pose of the lidar in the world (`sensorPose`).
std::vector<Point2D> scanToWorldPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const Pose2D & sensor_pose);

/// Compute the next-step dynamic window from the currently commanded
/// velocity, the kinematic limits, and `dt`.
DwaWindow dynamicWindow(
  double current_v,
  double current_w,
  const DwaLimits & limits,
  double dt);

/// Inclusive `[lo, hi]` with `n` samples (`n >= 1`). Returns
/// `{lo}` when `n <= 1` or `hi <= lo`. Mirrors `numpy.linspace`.
std::vector<double> linspace(double lo, double hi, std::size_t n);

/// Forward-simulate unicycle kinematics. Returns the trajectory
/// including the start pose. The number of integration steps is
/// `max(1, round(prediction_time / dt))`.
std::vector<Pose2D> rollout(
  const Pose2D & start,
  double v,
  double w,
  double prediction_time,
  double dt);

/// Minimum euclidean distance between any trajectory pose and any
/// obstacle point. Returns `+infinity` when `obstacles` is empty.
double minClearance(
  const std::vector<Pose2D> & trajectory,
  const std::vector<Point2D> & obstacles);

/// Score a rolled-out candidate. Returns the pair (score, clearance).
/// The candidate is in collision, `score = -infinity`, when the poses
/// after the start pass closer than `config.robot_radius` to an
/// obstacle and closer than the start already is: a robot already
/// inside its radius may still turn in place or back off.
struct DwaScore
{
  double score{0.0};
  double clearance{0.0};
};

DwaScore scoreCandidate(
  const std::vector<Pose2D> & trajectory,
  double v,
  const std::vector<Point2D> & obstacles,
  double goal_x,
  double goal_y,
  const DwaConfig & config);

/// Run the full DWA sample-roll-score search. Returns `std::nullopt`
/// when every candidate is in collision.
std::optional<DwaCandidate> pickBestVelocity(
  const Pose2D & pose,
  double current_v,
  double current_w,
  const std::vector<Point2D> & obstacles,
  double goal_x,
  double goal_y,
  const DwaConfig & config);

}  // namespace angy_dwa_controller

#endif  // ANGY_DWA_CONTROLLER__DWA_CONTROLLER_HPP_
