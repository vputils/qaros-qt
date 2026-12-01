// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_qt_streaming/pose_motion.hpp"

#include <algorithm>
#include <cmath>

namespace qar_qt_streaming
{

seam::Pose
lerp_pose(const seam::Pose & a, const seam::Pose & b, double f)
{
  const double t = std::isfinite(f) ? std::clamp(f, 0.0, 1.0) : 1.0;
  seam::Pose out;
  out.position.x = static_cast<float>(a.position.x + (b.position.x - a.position.x) * t);
  out.position.y = static_cast<float>(a.position.y + (b.position.y - a.position.y) * t);
  out.position.z = static_cast<float>(a.position.z + (b.position.z - a.position.z) * t);

  // The shorter arc: q and -q are one rotation, so the second is flipped when the two point
  // away from each other.
  const double dot = static_cast<double>(a.orientation.x) * b.orientation.x +
    static_cast<double>(a.orientation.y) * b.orientation.y +
    static_cast<double>(a.orientation.z) * b.orientation.z +
    static_cast<double>(a.orientation.w) * b.orientation.w;
  const double sign = dot < 0.0 ? -1.0 : 1.0;
  double x = a.orientation.x + (sign * b.orientation.x - a.orientation.x) * t;
  double y = a.orientation.y + (sign * b.orientation.y - a.orientation.y) * t;
  double z = a.orientation.z + (sign * b.orientation.z - a.orientation.z) * t;
  double w = a.orientation.w + (sign * b.orientation.w - a.orientation.w) * t;
  const double length = std::sqrt(x * x + y * y + z * z + w * w);
  if (length > 1e-12) {
    x /= length;
    y /= length;
    z /= length;
    w /= length;
  } else {
    x = a.orientation.x;
    y = a.orientation.y;
    z = a.orientation.z;
    w = a.orientation.w;
  }
  out.orientation.x = static_cast<float>(x);
  out.orientation.y = static_cast<float>(y);
  out.orientation.z = static_cast<float>(z);
  out.orientation.w = static_cast<float>(w);
  return out;
}

void
PoseMotion::start(const seam::Pose & from, const seam::Pose & to, double now_s, MotionMode mode)
{
  from_ = from;
  to_ = to;
  current_ = from;
  start_s_ = now_s;
  mode_ = mode;
  reached_ = 0;
  sent_ = 0;
  active_ = true;
}

bool
PoseMotion::due(double now_s, seam::Pose & out)
{
  if (!active_) {
    return false;
  }
  if (mode_ == MotionMode::Step) {
    current_ = to_;
    out = to_;
    reached_ = 1;
    sent_ = 1;
    active_ = false;
    return true;
  }
  // The newest step that time has reached; a call that comes late skips the ones before it.
  const double elapsed = now_s - start_s_;
  int step = 0;
  if (elapsed > 0.0) {
    // A small slack, so that a clock that adds 0.05 three times still reaches the third step.
    step = static_cast<int>(std::floor(elapsed / kStepIntervalSeconds + 1e-6));
  }
  step = std::min(step, kAnimatedSteps);
  if (step <= reached_) {
    return false;
  }
  reached_ = step;
  ++sent_;
  current_ = step >= kAnimatedSteps ? to_ : lerp_pose(from_, to_, kFractions[step - 1]);
  out = current_;
  if (step >= kAnimatedSteps) {
    active_ = false;
  }
  return true;
}

}  // namespace qar_qt_streaming
