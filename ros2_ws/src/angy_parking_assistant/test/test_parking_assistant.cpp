// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The assistant against the kinematic model and a synthetic lidar of the
// robot-waver-docking arena: the field points the right way, and the
// closed loop parks from several starts, around the pillar included.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "angy_parking_assistant/parking_assistant.hpp"

using namespace angy_parking_assistant;  // NOLINT

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct Segment
{
  double x1, y1, x2, y2;
};

// Inner faces of the scenario's walls (0.1 m thick, centred on its segments).
const std::vector<Segment> & arena()
{
  static const std::vector<Segment> segments = {
    {-2.95, 2.95, 1.95, 2.95}, {-2.95, -2.95, 1.95, -2.95}, {-2.95, -2.95, -2.95, 2.95},
    {1.95, 2.95, 1.95, 0.55}, {1.95, -2.95, 1.95, -0.55},
    {1.95, 0.45, 2.45, 0.45}, {1.95, -0.45, 2.45, -0.45}, {2.45, 0.45, 2.45, -0.45},
    {1.95, 0.55, 1.95, 0.45}, {1.95, -0.55, 1.95, -0.45},
  };
  return segments;
}

double castRay(double ox, double oy, double angle, double range_max)
{
  const double dx = std::cos(angle);
  const double dy = std::sin(angle);
  double best = range_max;
  for (const Segment & s : arena()) {
    const double ex = s.x2 - s.x1;
    const double ey = s.y2 - s.y1;
    const double den = dx * ey - dy * ex;
    if (std::fabs(den) < 1e-12) {
      continue;
    }
    const double t = ((s.x1 - ox) * ey - (s.y1 - oy) * ex) / den;
    const double u = ((s.x1 - ox) * dy - (s.y1 - oy) * dx) / den;
    if (t > 0.0 && u >= 0.0 && u <= 1.0 && t < best) {
      best = t;
    }
  }
  // The pillar at (0.25, 0.25), radius 0.175.
  const double cx = 0.25 - ox;
  const double cy = 0.25 - oy;
  const double b = cx * dx + cy * dy;
  const double c = cx * cx + cy * cy - 0.175 * 0.175;
  const double disc = b * b - c;
  if (disc >= 0.0) {
    const double t = b - std::sqrt(disc);
    if (t > 0.0 && t < best) {
      best = t;
    }
  }
  return best;
}

std::vector<Point2D> scanAt(const Pose2D & pose, const VehicleBox & box)
{
  std::vector<float> ranges(361);
  const double lx = pose.x + std::cos(pose.yaw) * box.lidar_x;
  const double ly = pose.y + std::sin(pose.yaw) * box.lidar_x;
  const double increment = 2.0 * kPi / 360.0;
  for (int i = 0; i < 361; ++i) {
    const double a = -kPi + i * increment;
    ranges[i] = static_cast<float>(castRay(lx, ly, pose.yaw + a, 8.0));
  }
  return scanToVehiclePoints(ranges, -kPi, increment, 0.05, 8.0, box);
}

Bay testBay()
{
  Bay bay;
  bay.goal = {2.22, 0.0, kPi};
  bay.width = 0.9;
  bay.depth = 0.45;
  return bay;
}

/// Runs the closed loop from `start`; returns the seconds it took to park,
/// or a negative number when it did not.
double park(const Pose2D & start, Pose2D * final_pose = nullptr)
{
  ControlConfig control;
  FieldConfig field;
  ParkingAssistant assistant(control, field);
  assistant.setBay(testBay());
  Pose2D pose = start;
  const double T = control.control_period;
  std::vector<Point2D> scan;
  double t = 0.0;
  for (int i = 0; i < 4000; ++i) {
    if (i % 2 == 0) {
      scan = scanAt(pose, control.box);
    }
    assistant.updateBayFromScan(toWorld(pose, scan));
    const Command cmd = assistant.step(pose, scan);
    if (assistant.phase() == Phase::Parked) {
      if (final_pose) {
        *final_pose = pose;
      }
      return t;
    }
    // The simulator integrates the Twist v, w = v k1 as a unicycle.
    const double w = cmd.v * cmd.k1;
    pose.x += cmd.v * std::cos(pose.yaw + w * T / 2.0) * T;
    pose.y += cmd.v * std::sin(pose.yaw + w * T / 2.0) * T;
    pose.yaw = wrapAngle(pose.yaw + w * T);
    t += T;
  }
  if (final_pose) {
    *final_pose = pose;
  }
  return -1.0;
}

}  // namespace

TEST(NavigationField, StraightExitLineKeepsTheGoalHeading)
{
  FieldConfig config;
  NavigationField field(config);
  const Bay bay = testBay();
  field.build(bay.goal, Constraints{}, VehicleBox{}, &bay);
  ASSERT_TRUE(field.built());
  for (double x = 2.2; x > 0.5; x -= 0.1) {
    const auto h = field.headingAt(x, 0.0);
    ASSERT_TRUE(h.has_value());
    EXPECT_NEAR(std::fabs(*h), kPi, 1e-3) << "at x=" << x;
  }
}

TEST(NavigationField, IsTotalOverTheGrid)
{
  FieldConfig config;
  NavigationField field(config);
  field.build({0.0, 0.0, 0.0}, Constraints{}, VehicleBox{}, nullptr);
  for (double y = -3.0; y <= 3.0; y += 0.5) {
    for (double x = -3.0; x <= 2.5; x += 0.5) {
      EXPECT_TRUE(field.headingAt(x, y).has_value()) << "at " << x << ", " << y;
    }
  }
  EXPECT_FALSE(field.headingAt(10.0, 10.0).has_value());
}

TEST(ParkingAssistant, BayFrameAndWaypoint)
{
  const Bay bay = testBay();
  const BayPoint mouth = toBayFrame(bay, {2.22 - 0.225, 0.0});
  EXPECT_NEAR(mouth.u, 0.225, 1e-9);
  EXPECT_NEAR(mouth.n, 0.0, 1e-9);
  const Pose2D wp = bayWaypoint(bay);
  EXPECT_NEAR(wp.x, 2.22 - 0.225 - 0.5, 1e-9);
  EXPECT_NEAR(wp.y, 0.0, 1e-9);
  EXPECT_NEAR(wp.yaw, kPi, 1e-9);
}

TEST(ParkingAssistant, ParksFromAcrossTheStreet)
{
  Pose2D final_pose;
  const double t = park({-1.25, -1.25, kPi}, &final_pose);
  ASSERT_GT(t, 0.0);
  EXPECT_LT(t, 60.0);
  const BayPoint q = toBayFrame(testBay(), {final_pose.x, final_pose.y});
  EXPECT_LT(std::fabs(q.u), 0.06);
  EXPECT_LT(std::fabs(q.n), 0.06);
  EXPECT_LT(std::fabs(wrapAngle(kPi - final_pose.yaw)), 0.1);
}

TEST(ParkingAssistant, ParksFromOtherStartsAndAroundThePillar)
{
  EXPECT_GT(park({-1.25, -1.25, 0.0}), 0.0);
  EXPECT_GT(park({0.0, 1.5, -kPi / 2}), 0.0);
  EXPECT_GT(park({1.0, -1.0, kPi / 2}), 0.0);
}

TEST(ParkingAssistant, ParkedIsNotALatchOnceTheVehicleIsMovedAway)
{
  ControlConfig control;
  FieldConfig field;
  ParkingAssistant assistant(control, field);
  assistant.setBay(testBay());
  // Standing at the goal, heading right, with the back wall behind: parked.
  const Pose2D at_goal{2.22, 0.0, kPi};
  assistant.step(at_goal, scanAt(at_goal, control.box));
  assistant.step(at_goal, scanAt(at_goal, control.box));
  ASSERT_EQ(assistant.phase(), Phase::Parked);
  EXPECT_EQ(assistant.step(at_goal, scanAt(at_goal, control.box)).v, 0.0);
  // The scene is reset: the same goal, the vehicle back on the street.
  const Pose2D start{-1.25, -1.25, 0.0};
  const Command cmd = assistant.step(start, scanAt(start, control.box));
  EXPECT_EQ(assistant.phase(), Phase::Approach);
  EXPECT_LT(cmd.v, 0.0);
}

TEST(ParkingAssistant, StopsWhenSomethingIsRightBehind)
{
  ControlConfig control;
  FieldConfig field;
  ParkingAssistant assistant(control, field);
  assistant.setBay(testBay());
  // A wall of points 3 cm behind the rear bumper, across the corridor.
  std::vector<Point2D> scan;
  for (double y = -0.2; y <= 0.2; y += 0.01) {
    scan.push_back({-control.box.length / 2.0 - 0.03, y});
  }
  const Command cmd = assistant.step({0.0, 0.0, kPi}, scan);
  EXPECT_EQ(cmd.v, 0.0);
  EXPECT_NE(assistant.phase(), Phase::Approach);
}

TEST(ParkingAssistant, ReadsTheBayOffTheScanAndCentresTheGoal)
{
  ControlConfig control;
  FieldConfig field;
  ParkingAssistant assistant(control, field);
  Bay bay = testBay();
  bay.goal.y = 0.08;  // the goal placed a little off the bay's centre line
  assistant.setBay(bay);
  const Pose2D pose{1.0, 0.0, kPi};
  const auto world = toWorld(pose, scanAt(pose, control.box));
  const auto estimate = assistant.estimateBay(world);
  ASSERT_TRUE(estimate.has_value());
  // n points to the left of the parked heading pi, which is world -y: the
  // wall at y = -0.45 is the left one, 0.53 from a goal at y = 0.08.
  EXPECT_NEAR(estimate->left_n, 0.45 + 0.08, 0.02);
  EXPECT_NEAR(estimate->right_n, -0.45 + 0.08, 0.02);
  EXPECT_NEAR(estimate->back_u, -0.225, 0.02);
  for (int i = 0; i < 30; ++i) {
    assistant.updateBayFromScan(world);
  }
  EXPECT_NEAR(assistant.bay().goal.y, 0.0, 0.02);
}
