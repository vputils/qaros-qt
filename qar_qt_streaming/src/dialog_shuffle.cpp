// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_qt_streaming/dialog_shuffle.hpp"

#include <algorithm>
#include <cmath>

namespace qar_qt_streaming
{

int
stack_level(std::size_t index, std::size_t count, const ShuffleParams & p)
{
  if (count == 0 || index >= count) {
    return 0;
  }
  const std::size_t behind = count - 1 - index;
  const std::size_t limit = static_cast<std::size_t>(std::max(0, p.max_levels));
  return static_cast<int>(std::min(behind, limit));
}

seam::Vector3
back_direction(const seam::Quaternion & q, double sign)
{
  // v' = q v q^-1 for v = (0, 0, 1): the third column of the rotation matrix of q, which is
  // (2(xz + wy), 2(yz - wx), 1 - 2(xx + yy)). A quaternion that is not of unit length is
  // normalised first; one of length 0 turns nothing.
  double x = q.x;
  double y = q.y;
  double z = q.z;
  double w = q.w;
  const double length = std::sqrt(x * x + y * y + z * z + w * w);
  if (length > 1e-12) {
    x /= length;
    y /= length;
    z /= length;
    w /= length;
  } else {
    x = y = z = 0.0;
    w = 1.0;
  }
  const double s = sign < 0.0 ? -1.0 : 1.0;
  seam::Vector3 out;
  out.x = static_cast<float>(s * 2.0 * (x * z + w * y));
  out.y = static_cast<float>(s * 2.0 * (y * z - w * x));
  out.z = static_cast<float>(s * (1.0 - 2.0 * (x * x + y * y)));
  return out;
}

double
effective_back_sign(const seam::Pose & owner_home, const ShuffleParams & p)
{
  double sign = p.back_sign < 0.0 ? -1.0 : 1.0;
  if (p.viewer.has_value()) {
    // The distance grows along +normal when the owner is on the +normal side of the viewer.
    const seam::Vector3 normal = back_direction(owner_home.orientation, 1.0);
    const double side =
      static_cast<double>(normal.x) * (static_cast<double>(owner_home.position.x) - p.viewer->x) +
      static_cast<double>(normal.y) * (static_cast<double>(owner_home.position.y) - p.viewer->y) +
      static_cast<double>(normal.z) * (static_cast<double>(owner_home.position.z) - p.viewer->z);
    if (std::isfinite(side) && std::fabs(side) > 1e-4) {
      sign = side > 0.0 ? 1.0 : -1.0;
    }
  }
  return p.flip ? -sign : sign;
}

std::vector<seam::Pose>
stack_targets(
  const seam::Pose & owner_home, const std::vector<StackWindow> & windows, const ShuffleParams & p)
{
  std::vector<seam::Pose> targets;
  targets.reserve(windows.size());
  const seam::Vector3 back =
    back_direction(owner_home.orientation, effective_back_sign(owner_home, p));
  for (std::size_t i = 0; i < windows.size(); ++i) {
    const double level = static_cast<double>(stack_level(i, windows.size(), p));
    const double drop = std::min(static_cast<double>(i) * p.drop_m, p.max_drop_m);
    seam::Pose pose = owner_home;
    pose.position.x = static_cast<float>(owner_home.position.x + back.x * level * p.back_m);
    const double lift = level * std::max(0.0, p.lift_m);
    pose.position.y = static_cast<float>(
      owner_home.position.y + back.y * level * p.back_m - drop + lift);
    pose.position.z = static_cast<float>(owner_home.position.z + back.z * level * p.back_m);
    targets.push_back(pose);
  }
  return targets;
}

std::vector<seam::Pose>
keep_title_bars_in_view(
  const std::vector<seam::Pose> & planned, const std::vector<seam::Pose> & placed,
  const ShuffleParams & p)
{
  if (planned.size() != placed.size() || placed.empty() || !(p.lift_m > 0.0)) {
    return placed;
  }
  std::vector<seam::Pose> result = placed;
  // From the front window back: a window behind stands at least `lift_m` per level above the top
  // edge of the window directly in front of it, so that its title bar is in view, and otherwise
  // where the host put it. The front window keeps the pose the host gave it; windows that share a
  // level need no lift between them.
  const std::size_t count = placed.size();
  for (std::size_t i = count - 1; i-- > 0;) {
    const int steps = stack_level(i, count, p) - stack_level(i + 1, count, p);
    const double wanted = static_cast<double>(result[i + 1].position.y) +
      static_cast<double>(steps) * p.lift_m;
    if (wanted > static_cast<double>(placed[i].position.y)) {
      result[i].position.y = static_cast<float>(wanted);
    }
  }
  return result;
}

}  // namespace qar_qt_streaming
