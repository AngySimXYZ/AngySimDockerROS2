// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// The Σ-field: exits from a source configuration, simulated under the
// constraints of Σ and rasterised into a heading grid. Section V-B of the
// paper builds it "by means of simulations" and stores it in lookup tables;
// this is that, at the resolution a small robot needs.

#include "angy_parking_assistant/parking_assistant.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>

namespace angy_parking_assistant
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

/// One steering profile: straight for `straight`, wind to `curvature` at
/// the rate c2 allows, hold until the heading has turned by `turn`, unwind,
/// then straight to the end of the path.
struct ExitProfile
{
  double straight{0.0};
  double curvature{0.0};
  double turn{0.0};
};

/// Would the box, at this pose, overlap the bay's side or back walls?
/// Checked only inside the bay's extent along its axis: outside the mouth
/// the walls end and the box is free.
bool boxCrossesBayWalls(const Bay & bay, const VehicleBox & box, const Pose2D & pose)
{
  const double hx = box.length / 2.0;
  const double hy = box.width / 2.0;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const double corners[4][2] = {{hx, hy}, {hx, -hy}, {-hx, hy}, {-hx, -hy}};
  for (const auto & corner : corners) {
    const Point2D p{
      pose.x + c * corner[0] - s * corner[1],
      pose.y + s * corner[0] + c * corner[1]};
    const BayPoint q = toBayFrame(bay, p);
    if (q.u < -bay.depth / 2.0) {
      return true;
    }
    if (q.u < bay.depth / 2.0 && std::fabs(q.n) > bay.width / 2.0) {
      return true;
    }
  }
  return false;
}

}  // namespace

NavigationField::NavigationField(const FieldConfig & config)
: config_(config)
{
  nx_ = std::max(1, static_cast<int>(std::ceil((config_.x_max - config_.x_min) / config_.resolution)));
  ny_ = std::max(1, static_cast<int>(std::ceil((config_.y_max - config_.y_min) / config_.resolution)));
  heading_.assign(static_cast<std::size_t>(nx_) * ny_, 0.0f);
  filled_.assign(static_cast<std::size_t>(nx_) * ny_, 0);
}

bool NavigationField::cellOf(double x, double y, int & ix, int & iy) const
{
  if (nx_ == 0 || ny_ == 0) {
    return false;
  }
  ix = static_cast<int>(std::floor((x - config_.x_min) / config_.resolution));
  iy = static_cast<int>(std::floor((y - config_.y_min) / config_.resolution));
  return ix >= 0 && iy >= 0 && ix < nx_ && iy < ny_;
}

bool NavigationField::contains(double x, double y) const
{
  int ix = 0;
  int iy = 0;
  return cellOf(x, y, ix, iy);
}

void NavigationField::build(
  const Pose2D & source,
  const Constraints & constraints,
  const VehicleBox & box,
  const Bay * walls)
{
  std::fill(heading_.begin(), heading_.end(), 0.0f);
  std::fill(filled_.begin(), filled_.end(), 0);

  // Gentlest first: a cell keeps the heading of the first exit through it,
  // so where several feasible paths cross, the straighter, shorter one is
  // the field. That is the paper's choice of the path minimising the final
  // steering, made by ordering rather than by search.
  std::vector<ExitProfile> profiles;
  const double straights[] = {0.0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0};
  const double turns[] = {kPi / 6, kPi / 3, kPi / 2, 2 * kPi / 3, 5 * kPi / 6, kPi};
  const int n_curv = std::max(2, config_.curvature_samples);
  profiles.push_back({0.0, 0.0, 0.0});
  for (double straight : straights) {
    for (double turn : turns) {
      for (int i = 1; i < n_curv; ++i) {
        const double curvature = constraints.c1 * i / (n_curv - 1);
        profiles.push_back({straight, curvature, turn});
        profiles.push_back({straight, -curvature, turn});
      }
    }
  }

  const double ds = config_.resolution / 2.0;
  const double dk_per_m = constraints.c2 / std::max(1e-6, config_.reference_speed);
  for (const ExitProfile & profile : profiles) {
    double x = source.x;
    double y = source.y;
    double yaw = source.yaw;
    double k1 = 0.0;
    double turned = 0.0;
    double s = 0.0;
    int phase = 0;  // 0 straight, 1 winding/holding, 2 unwinding/straight
    while (s < config_.path_length) {
      int ix = 0;
      int iy = 0;
      if (!cellOf(x, y, ix, iy)) {
        break;
      }
      if (walls != nullptr && boxCrossesBayWalls(*walls, box, {x, y, yaw})) {
        break;
      }
      const std::size_t cell = static_cast<std::size_t>(iy) * nx_ + ix;
      if (!filled_[cell]) {
        filled_[cell] = 1;
        heading_[cell] = static_cast<float>(wrapAngle(yaw));
      }
      // Steering profile.
      double k1_target = 0.0;
      if (phase == 0 && s >= profile.straight && profile.curvature != 0.0) {
        phase = 1;
      }
      if (phase == 1) {
        k1_target = profile.curvature;
        if (turned >= profile.turn) {
          phase = 2;
          k1_target = 0.0;
        }
      }
      const double dk = std::clamp(k1_target - k1, -dk_per_m * ds, dk_per_m * ds);
      k1 += dk;
      // Integrate Σ at unit speed over ds.
      const double dyaw = k1 * ds;
      x += ds * std::cos(yaw + dyaw / 2.0);
      y += ds * std::sin(yaw + dyaw / 2.0);
      yaw += dyaw;
      turned += std::fabs(dyaw);
      s += ds;
    }
  }

  fillGaps();
  built_ = true;
}

void NavigationField::fillGaps()
{
  // Cells no exit crossed take the heading of the nearest crossed cell, a
  // breadth-first flood from every filled cell at once, so the field is
  // total and a vehicle anywhere on the grid has somewhere to head.
  std::deque<std::pair<int, int>> frontier;
  for (int iy = 0; iy < ny_; ++iy) {
    for (int ix = 0; ix < nx_; ++ix) {
      if (filled_[static_cast<std::size_t>(iy) * nx_ + ix]) {
        frontier.emplace_back(ix, iy);
      }
    }
  }
  const int dx[4] = {1, -1, 0, 0};
  const int dy[4] = {0, 0, 1, -1};
  while (!frontier.empty()) {
    const auto [ix, iy] = frontier.front();
    frontier.pop_front();
    const float h = heading_[static_cast<std::size_t>(iy) * nx_ + ix];
    for (int d = 0; d < 4; ++d) {
      const int jx = ix + dx[d];
      const int jy = iy + dy[d];
      if (jx < 0 || jy < 0 || jx >= nx_ || jy >= ny_) {
        continue;
      }
      const std::size_t cell = static_cast<std::size_t>(jy) * nx_ + jx;
      if (filled_[cell]) {
        continue;
      }
      filled_[cell] = 1;
      heading_[cell] = h;
      frontier.emplace_back(jx, jy);
    }
  }
}

std::optional<double> NavigationField::headingAt(double x, double y) const
{
  int ix = 0;
  int iy = 0;
  if (!built_ || !cellOf(x, y, ix, iy)) {
    return std::nullopt;
  }
  const std::size_t cell = static_cast<std::size_t>(iy) * nx_ + ix;
  if (!filled_[cell]) {
    return std::nullopt;
  }
  return static_cast<double>(heading_[cell]);
}

std::vector<NavigationField::Sample> NavigationField::samples(double step) const
{
  std::vector<Sample> out;
  if (!built_ || step <= 0.0) {
    return out;
  }
  for (double y = config_.y_min + step / 2.0; y < config_.y_max; y += step) {
    for (double x = config_.x_min + step / 2.0; x < config_.x_max; x += step) {
      const auto h = headingAt(x, y);
      if (h) {
        out.push_back({x, y, *h});
      }
    }
  }
  return out;
}

}  // namespace angy_parking_assistant
