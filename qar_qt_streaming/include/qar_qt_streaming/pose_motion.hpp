// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_QT_STREAMING__POSE_MOTION_HPP_
#define QAR_QT_STREAMING__POSE_MOTION_HPP_

/// @file pose_motion.hpp
/// @brief The steps of a panel's move from one pose to another: pure, no clock of its own and no
/// QarOS call.
///
/// A host reads its clock once per tick, asks @ref PoseMotion::due whether a new step was reached
/// and, when it was, hands the pose to whatever places the panel (QtPanelStream::set_pose, which
/// queues the placement for the thread that owns the QarOS session). Every update goes through
/// that coalescing place operation, so a runtime that is slow makes a motion coarser and never
/// late.

#include "qar_qt_streaming/seam/values.hpp"

#include <cstdint>

namespace qar_qt_streaming
{

/// @brief How a move is made: in steps over a quarter of a second, or in one update.
enum class MotionMode : std::uint8_t
{
  Animated = 0,  ///< Five updates 50 ms apart at 36, 64, 84, 96 and 100 % of the way.
  Step           ///< One update: the target.
};

/// @brief The pose a fraction @p f of the way from @p a to @p b: the position linearly, the
/// orientation by a normalised linear interpolation of the quaternion along the shorter arc.
/// @p f outside 0..1 is clamped.
seam::Pose lerp_pose(const seam::Pose & a, const seam::Pose & b, double f);

/// @brief One move of one panel.
///
/// Steps are chosen by the time of the call, not by the number of calls: a late call returns the
/// newest step that time has reached and skips the ones before it, so a motion has at most
/// @ref kAnimatedSteps updates and ends at @ref kAnimatedDurationSeconds after its start or at the
/// first call after that.
class PoseMotion
{
public:
  /// The number of updates of an Animated motion and the time between them.
  static constexpr int kAnimatedSteps = 5;
  static constexpr double kStepIntervalSeconds = 0.05;
  static constexpr double kAnimatedDurationSeconds = kAnimatedSteps * kStepIntervalSeconds;
  /// The share of the way each Animated update covers, in order.
  static constexpr double kFractions[kAnimatedSteps] = {0.36, 0.64, 0.84, 0.96, 1.0};

  /// @brief Starts a move from @p from to @p to at @p now_s (seconds on the caller's clock),
  /// replacing the one that ran. A caller that retargets a moving panel passes @ref current as
  /// @p from, so the panel turns to the new target from where it is.
  void start(const seam::Pose & from, const seam::Pose & to, double now_s, MotionMode mode);

  /// @brief True, with the pose of the newest step in @p out, when a step was reached since the
  /// last call (or since start). False when none was, and after the last step.
  bool due(double now_s, seam::Pose & out);

  /// @brief No step is left: the last one was handed out, or nothing was started.
  bool done() const { return !active_; }

  /// @brief The target of the move that runs or ran last.
  const seam::Pose & target() const { return to_; }

  /// @brief The pose the last handed out step had; the start pose before the first step.
  const seam::Pose & current() const { return current_; }

  /// @brief The number of updates handed out since the last start.
  int steps_sent() const { return sent_; }

  /// @brief The time of the last start, on the caller's clock.
  double started_at() const { return start_s_; }

  /// @brief The mode of the last start.
  MotionMode mode() const { return mode_; }

private:
  seam::Pose from_;
  seam::Pose to_;
  seam::Pose current_;
  double start_s_ = 0.0;
  MotionMode mode_ = MotionMode::Step;
  int reached_ = 0;  ///< The newest step handed out (0 = none yet).
  int sent_ = 0;     ///< How many updates were handed out.
  bool active_ = false;
};

}  // namespace qar_qt_streaming

#endif  // QAR_QT_STREAMING__POSE_MOTION_HPP_
