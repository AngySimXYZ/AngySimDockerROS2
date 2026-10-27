// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// Pure types and logic of the navigation-field parking assistant, after
// Oetiker, Baker and Guzzella, "A Navigation-Field-Based Semi-Autonomous
// Nonholonomic Vehicle-Parking Assistant", IEEE Trans. Veh. Technol. 58(3),
// 2009. No ROS / rclcpp dependency, so the maths is unit-testable on its
// own; `parking_node.cpp` only converts messages and runs the timers.
//
// The vehicle is the paper's car-like model Σ (section III-A): position,
// heading θ, path curvature k1 = tan(φ)/l, with the curvature, its rate and
// its acceleration bounded by c1, c2, c3. The simulator's robot is a
// skid-steer base, so the node drives it as a virtual car: it publishes a
// Twist with angular.z = v * k1, and never asks for what a car could not do.
//
// Frames: poses are in the world (map) frame; a scan is given as points in
// the vehicle frame, x ahead, y to the left, origin at the reported pose,
// which is the body centre. Bay coordinates are (u, n): u along the
// parked heading, pointing out of the bay through its mouth, n to the left
// of it, origin at the goal.

#ifndef ANGY_PARKING_ASSISTANT__PARKING_ASSISTANT_HPP_
#define ANGY_PARKING_ASSISTANT__PARKING_ASSISTANT_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace angy_parking_assistant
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

/// Wrap an angle into (-pi, pi].
double wrapAngle(double angle);

/// Convert a quaternion (x, y, z, w) into planar yaw in radians.
double quaternionToYaw(double qx, double qy, double qz, double qw);

/// Bounds of the model Σ: |k1| <= c1 is the steering lock (1/m), |k2| <= c2
/// the steering rate (1/(m s)), |k3| <= c3 the steering acceleration.
struct Constraints
{
  double c1{4.5};
  double c2{8.0};
  double c3{60.0};
};

/// The vehicle's bounding box, centred on the reported pose, and where the
/// lidar sits in the vehicle frame.
struct VehicleBox
{
  double length{0.20};
  double width{0.17};
  double lidar_x{0.04};
};

/// The parking bay, placed by the goal: `goal` is the parked pose, whose
/// heading points out of the bay. The mouth is `depth / 2` ahead of the
/// goal, the back wall `depth / 2` behind it, the side walls `width / 2`
/// to each side. The waypoint (section V-C) sits on the axis,
/// `waypoint_distance` outside the mouth, heading as the goal.
struct Bay
{
  Pose2D goal{};
  double width{0.9};
  double depth{0.45};
  double waypoint_distance{0.5};
};

/// A point in bay coordinates.
struct BayPoint
{
  double u{0.0};
  double n{0.0};
};

BayPoint toBayFrame(const Bay & bay, const Point2D & p);
Point2D fromBayFrame(const Bay & bay, const BayPoint & q);
Pose2D bayWaypoint(const Bay & bay);

/// The Σ-field of section V-B: an orientation Θ(x, y) for every point of
/// the workspace such that a Σ-feasible path from the source configuration
/// passes through the point with that heading. It is built offline by
/// simulating exits from the source at every steering the constraints
/// allow, gentlest first, and stored as a grid; a vehicle backing in along
/// the field retraces an exit path.
struct FieldConfig
{
  double x_min{-3.5};
  double x_max{3.0};
  double y_min{-3.5};
  double y_max{3.5};
  double resolution{0.05};
  /// How far each simulated exit runs (m).
  double path_length{7.0};
  /// Curvatures tried per sign, from straight to full lock.
  int curvature_samples{15};
  /// The speed the exits are simulated at, which turns c2 into a
  /// curvature rate per metre (m/s).
  double reference_speed{0.15};
};

class NavigationField
{
public:
  struct Sample
  {
    double x{0.0};
    double y{0.0};
    double heading{0.0};
  };

  NavigationField() = default;
  explicit NavigationField(const FieldConfig & config);

  /// Simulate every exit from `source` and rasterise the headings. When
  /// `walls` is given, an exit ends where the vehicle box would cross the
  /// bay's side or back wall, so the field never asks for a path through
  /// a wall.
  void build(
    const Pose2D & source,
    const Constraints & constraints,
    const VehicleBox & box,
    const Bay * walls);

  bool built() const {return built_;}
  bool contains(double x, double y) const;
  /// Θ at the nearest cell; nothing outside the grid.
  std::optional<double> headingAt(double x, double y) const;
  /// Every `step` metres, for drawing.
  std::vector<Sample> samples(double step) const;

private:
  FieldConfig config_{};
  int nx_{0};
  int ny_{0};
  std::vector<float> heading_{};
  std::vector<std::uint8_t> filled_{};
  bool built_{false};

  bool cellOf(double x, double y, int & ix, int & iy) const;
  void fillGaps();
};

/// The assistant's tuning; section V-D names alpha, B and ΔT.
struct ControlConfig
{
  Constraints constraints{};
  VehicleBox box{};
  /// Gain of the k1 update, 0 < alpha < 1.
  double alpha{0.3};
  /// Prediction distance B (m), where the field is read ahead of the vehicle.
  double prediction_distance{0.15};
  /// Steering delay ΔT (s), extends B by |v| ΔT.
  double steering_delay{0.05};
  /// The simulated driver's speed backing in (m/s).
  double park_speed{0.15};
  /// The simulated driver's speed on a forward correction (m/s).
  double correct_speed{0.12};
  /// Gap to a scan point in the direction of travel that stops the vehicle (m).
  double stop_distance{0.06};
  /// Extra width considered when looking for that gap (m).
  double side_margin{0.02};
  /// Clearance kept by the swivel limitation (m).
  double swivel_margin{0.03};
  /// How far ahead the swivel limitation sweeps the box (m).
  double swivel_lookahead{0.4};
  /// Parked when within this of the goal (m) and of its heading (rad).
  double position_tolerance{0.04};
  double heading_tolerance{0.06};
  /// How far a forward correction drives before backing in again (m).
  double correction_distance{0.4};
  /// Heading error inside the bay corridor beyond which the vehicle pulls
  /// out and tries again (rad).
  double max_heading_error_in_bay{0.6};
  /// The control period T (s).
  double control_period{0.05};
};

enum class Phase
{
  Idle,
  Approach,
  Enter,
  Correct,
  Parked,
  Blocked
};

const char * phaseName(Phase phase);

struct Command
{
  double v{0.0};
  double k1{0.0};
};

/// What the lidar says about the bay, section VI-C's estimation from scan
/// points: the medians of the side and back walls in bay coordinates.
struct BayEstimate
{
  double left_n{0.0};
  double right_n{0.0};
  double back_u{0.0};
  std::size_t points{0};
};

class ParkingAssistant
{
public:
  ParkingAssistant(const ControlConfig & control, const FieldConfig & field);

  /// A new bay: both fields are built and the manoeuvre starts over.
  void setBay(const Bay & bay);
  void clearBay();
  bool hasBay() const {return bay_.has_value();}
  const Bay & bay() const {return *bay_;}

  /// Read the bay walls off a scan (world-frame points) and nudge the goal
  /// to the bay's centre. Only while approaching, and only by a little at
  /// a time; returns whether the goal moved.
  bool updateBayFromScan(const std::vector<Point2D> & world_points);
  std::optional<BayEstimate> estimateBay(const std::vector<Point2D> & world_points) const;

  /// One control period: where the vehicle is and what it sees, in the
  /// vehicle frame; out comes the driver's speed and the assistant's k1.
  Command step(const Pose2D & pose, const std::vector<Point2D> & scan);

  Phase phase() const {return phase_;}
  double k1() const {return k1_;}

  /// Θ of the field active at `p`: the bay field in the corridor before the
  /// mouth, the waypoint field elsewhere.
  std::optional<double> desiredHeading(const Point2D & p) const;
  std::vector<NavigationField::Sample> fieldSamples(double step) const;
  /// The closed loop rolled forward from `pose` without a scan, for drawing.
  std::vector<Pose2D> preview(const Pose2D & pose, double distance) const;
  /// The bay's walls as a polyline in the world, mouth open.
  std::vector<Point2D> bayOutline() const;

  /// True in the corridor in front of the bay and inside it, where the bay
  /// field rules.
  bool inBayZone(const Pose2D & pose) const;

private:
  ControlConfig control_;
  FieldConfig field_config_;
  std::optional<Bay> bay_{};
  NavigationField bay_field_{};
  NavigationField waypoint_field_{};
  Phase phase_{Phase::Idle};
  double k1_{0.0};
  double k2_{0.0};
  Point2D correction_start_{};
  Pose2D last_built_goal_{};

  void buildFields();
  double orientationControl(const Pose2D & pose, double v, double k1_now, double & k2_now) const;
  double swivelLimit(
    double k1_wanted, double v, const std::vector<Point2D> & scan, bool steer_around) const;
  bool blocked(double v, const std::vector<Point2D> & scan) const;
  Command stop();
};

/// Convert a LaserScan into vehicle-frame points, dropping non-finite,
/// too-near and saturated readings (the simulator reports no-hit rays as a
/// finite `range_max`).
std::vector<Point2D> scanToVehiclePoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const VehicleBox & box);

/// Vehicle-frame points into the world.
std::vector<Point2D> toWorld(const Pose2D & pose, const std::vector<Point2D> & points);

}  // namespace angy_parking_assistant

#endif  // ANGY_PARKING_ASSISTANT__PARKING_ASSISTANT_HPP_
