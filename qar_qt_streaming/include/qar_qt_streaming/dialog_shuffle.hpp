// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_QT_STREAMING__DIALOG_SHUFFLE_HPP_
#define QAR_QT_STREAMING__DIALOG_SHUFFLE_HPP_

/// @file dialog_shuffle.hpp
/// @brief Where the windows of one stack stand when a dialog opens in front of the panel that
/// opened it: pure, standard library and the seam values only.
///
/// A panel (the owner) and the dialogs opened from it, and from those, form a stack in the order
/// they opened. The newest window is the front one and stands where the owner stood; every window
/// behind it is pushed back along the owner's back normal by one step per window in front of it
/// and lifted by a step as well, and a dialog hangs a little lower than the window behind it, so
/// that the top strip and the name of that window stay in view. Every change of the list of open
/// windows (a dialog opens, closes, in any order, or two in one tick) is worked out again from
/// that list, so the result does not depend on the order of the changes.

#include "qar_qt_streaming/seam/values.hpp"

#include <optional>
#include <string>
#include <vector>

namespace qar_qt_streaming
{

/// @brief The numbers of a stack.
struct ShuffleParams
{
  /// How far each level stands behind the one in front of it, in metres.
  double back_m = 0.25;
  /// How much lower than the owner's top edge each dialog hangs, per window in the stack from the
  /// owner on, in metres, and the most it hangs in all.
  double drop_m = 0.10;
  double max_drop_m = 0.20;
  /// How far each window that is pushed back is lifted per level, in metres, along the room's Y
  /// axis: the window directly behind the front one stands this much above it, the next one twice
  /// as much, so that the title bar of each stays in view above the windows in front. 0 leaves the
  /// windows at their own height, which is the default; a host that wants the title bars of the
  /// windows behind the front one in view sets a step (0.12 m is a good one).
  double lift_m = 0.0;
  /// The number of levels that are pushed back: windows beyond it share the last plane.
  int max_levels = 3;
  /// The direction used when no viewer position is known: +1 pushes along +Z of the owner's panel
  /// space (away from a viewer who faces the panel's front), -1 along -Z.
  double back_sign = +1.0;
  /// The position of the viewer the stack is pushed away from, in room space. With a viewer the
  /// direction along the owner's normal is the one that increases the distance to it, whatever
  /// @ref back_sign says. See @ref effective_back_sign.
  std::optional<seam::Vector3> viewer;
  /// Turns the direction round, with or without a viewer.
  bool flip = false;
};

/// @brief One window of a stack.
struct StackWindow
{
  /// The key of the window's panel; only carried through.
  std::string key;
  /// The physical height of the window's panel in metres. The shuffle does not use it; a host that
  /// keeps panels off the floor needs it for the pose of a dialog.
  float height_m = 0.0f;
};

/// @brief The level of window @p index in a stack of @p count windows: 0 for the newest, one more
/// for each window opened before it, at most @c p.max_levels.
int stack_level(std::size_t index, std::size_t count, const ShuffleParams & p);

/// @brief The direction away from the viewer of a panel with the orientation @p q: +Z of its panel
/// space (the front normal is -Z) turned into room space, times @p sign. A unit vector.
seam::Vector3 back_direction(const seam::Quaternion & q, double sign);

/// @brief The sign (+1 or -1) of the direction along +Z of the panel space of @p owner_home in
/// which a stack is pushed back.
///
/// Without `p.viewer` it is the sign of `p.back_sign`. With a viewer it is the sign for which a
/// step along the owner's normal increases the distance between the owner and the viewer (a viewer
/// in the plane of the panel leaves `p.back_sign`). `p.flip` then turns the result round.
double effective_back_sign(const seam::Pose & owner_home, const ShuffleParams & p);

/// @brief The pose of every window of a stack, in the order of @p windows.
///
/// @p windows[0] is the owner, then its dialogs in the order they opened (nested dialogs included:
/// the owner chain of a dialog ends at the root owner). Window i stands at level
/// `stack_level(i, n, p)` behind @p owner_home along `back_direction(owner_home.orientation,
/// effective_back_sign(owner_home, p))`, dropped by `min(i * p.drop_m, p.max_drop_m)` and lifted by
/// `level * p.lift_m` along the room's Y axis, with no sideways offset; every window keeps the
/// orientation of the owner's home pose. The front window (level 0) is never lifted. An empty list
/// gives an empty result.
std::vector<seam::Pose> stack_targets(
  const seam::Pose & owner_home, const std::vector<StackWindow> & windows,
  const ShuffleParams & p);

/// @brief The poses of a stack once the host has moved some of its windows.
///
/// @p planned is the result of @ref stack_targets; @p placed holds the same poses where the host
/// moved a window (the ground rule raises a dialog that would hang below the floor) and is
/// otherwise equal to @p planned. A pose is the top-centre pose of its window, so its y is the top
/// edge. A host move only ever raises: a window that stands lower than planned is taken as
/// planned. The result is worked out from the front window back: the front window keeps its pose
/// from @p placed, and each window behind it stands where @p placed has it or, when that is lower,
/// at the top edge of the window directly in front of it (as it stands in the result) plus
/// `p.lift_m` for each level between the two (none for windows that share a level). So the top
/// edge of a window behind is exactly one lift above the top edge of the window in front of it
/// when the host raised that one, and a window is never lowered. With `p.lift_m` of 0 or less
/// nothing is raised and @p placed is returned as it is. The two lists must have the same length,
/// otherwise @p placed is returned.
std::vector<seam::Pose> keep_title_bars_in_view(
  const std::vector<seam::Pose> & planned, const std::vector<seam::Pose> & placed,
  const ShuffleParams & p);

}  // namespace qar_qt_streaming

#endif  // QAR_QT_STREAMING__DIALOG_SHUFFLE_HPP_
