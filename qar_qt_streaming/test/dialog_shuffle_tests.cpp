// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The window shuffle without a panel: the direction behind a panel, the poses of a stack of
// windows (levels, drop, order of opening and closing) and the steps of a move (fractions, late
// calls, a new target in the middle of a move, one step).

#include "qar_qt_streaming/dialog_shuffle.hpp"
#include "qar_qt_streaming/pose_motion.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

namespace seam = qar_qt_streaming::seam;

using qar_qt_streaming::back_direction;
using qar_qt_streaming::effective_back_sign;
using qar_qt_streaming::keep_title_bars_in_view;
using qar_qt_streaming::lerp_pose;
using qar_qt_streaming::MotionMode;
using qar_qt_streaming::PoseMotion;
using qar_qt_streaming::ShuffleParams;
using qar_qt_streaming::stack_level;
using qar_qt_streaming::stack_targets;
using qar_qt_streaming::StackWindow;

namespace
{

constexpr double kPi = 3.14159265358979323846;

seam::Quaternion
yaw(double degrees)
{
  const double half = degrees * kPi / 180.0 / 2.0;
  seam::Quaternion q;
  q.x = 0.0f;
  q.y = static_cast<float>(std::sin(half));
  q.z = 0.0f;
  q.w = static_cast<float>(std::cos(half));
  return q;
}

seam::Pose
pose_at(float x, float y, float z, const seam::Quaternion & q = seam::Quaternion{})
{
  seam::Pose pose;
  pose.orientation = q;
  pose.position = seam::Vector3{x, y, z};
  return pose;
}

std::vector<StackWindow>
windows(std::size_t count)
{
  std::vector<StackWindow> list;
  for (std::size_t i = 0; i < count; ++i) {
    list.push_back(StackWindow{"w" + std::to_string(i), 0.5f});
  }
  return list;
}

void
expect_near(const seam::Vector3 & a, const seam::Vector3 & b, double tolerance, const char * what)
{
  EXPECT_NEAR(a.x, b.x, tolerance) << what;
  EXPECT_NEAR(a.y, b.y, tolerance) << what;
  EXPECT_NEAR(a.z, b.z, tolerance) << what;
}

}  // namespace

// ----- the direction behind a panel ---------------------------------------------------------

TEST(DialogShuffle, BackIsPlusZOfAPanelThatIsNotTurned)
{
  expect_near(back_direction(seam::Quaternion{}, 1.0), seam::Vector3{0.0f, 0.0f, 1.0f}, 1e-6, "id");
}

TEST(DialogShuffle, BackTurnsWithTheYawOfThePanel)
{
  // A yaw about the vertical axis turns +Z towards +X at 90 degrees and to -Z at 180 degrees.
  expect_near(back_direction(yaw(90.0), 1.0), seam::Vector3{1.0f, 0.0f, 0.0f}, 1e-6, "yaw 90");
  expect_near(back_direction(yaw(180.0), 1.0), seam::Vector3{0.0f, 0.0f, -1.0f}, 1e-6, "yaw 180");
  expect_near(back_direction(yaw(-90.0), 1.0), seam::Vector3{-1.0f, 0.0f, 0.0f}, 1e-6, "yaw -90");
}

TEST(DialogShuffle, TheFlipTurnsTheDirectionRound)
{
  expect_near(
    back_direction(seam::Quaternion{}, -1.0), seam::Vector3{0.0f, 0.0f, -1.0f}, 1e-6, "id");
  expect_near(back_direction(yaw(90.0), -1.0), seam::Vector3{-1.0f, 0.0f, 0.0f}, 1e-6, "yaw 90");
}

TEST(DialogShuffle, AQuaternionThatIsNotOfUnitLengthIsNormalised)
{
  seam::Quaternion twice = yaw(90.0);
  twice.y *= 2.0f;
  twice.w *= 2.0f;
  expect_near(back_direction(twice, 1.0), seam::Vector3{1.0f, 0.0f, 0.0f}, 1e-6, "scaled");
  seam::Quaternion zero{0.0f, 0.0f, 0.0f, 0.0f};
  expect_near(back_direction(zero, 1.0), seam::Vector3{0.0f, 0.0f, 1.0f}, 1e-6, "zero");
}

// ----- the poses of a stack -----------------------------------------------------------------

TEST(DialogShuffle, ALoneOwnerStaysAtItsHomePose)
{
  const seam::Pose home = pose_at(1.0f, 1.5f, -2.0f);
  const std::vector<seam::Pose> targets = stack_targets(home, windows(1), ShuffleParams{});
  ASSERT_EQ(targets.size(), 1u);
  expect_near(targets[0].position, home.position, 1e-6, "owner");
  EXPECT_TRUE(stack_targets(home, {}, ShuffleParams{}).empty());
}

/// The parameters of a stack whose windows are only pushed back and dropped, as before the lift.
ShuffleParams
without_lift()
{
  ShuffleParams p;
  p.lift_m = 0.0;
  return p;
}

/// The parameters of a stack as the RViz host sets them: every window behind the front one is
/// lifted by 0.12 m per level.
ShuffleParams
lifted()
{
  ShuffleParams p;
  p.lift_m = 0.12;
  return p;
}

TEST(DialogShuffle, TheOwnerStandsBackAndUpAndTheDialogTakesItsPlaceOneTenthLower)
{
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  const std::vector<seam::Pose> targets = stack_targets(home, windows(2), lifted());
  ASSERT_EQ(targets.size(), 2u);
  expect_near(
    targets[0].position, seam::Vector3{0.0f, 1.62f, -1.75f}, 1e-6, "owner 0.25 m back, 0.12 m up");
  expect_near(targets[1].position, seam::Vector3{0.0f, 1.4f, -2.0f}, 1e-6, "dialog 0.10 m lower");
  for (const seam::Pose & pose : targets) {
    EXPECT_FLOAT_EQ(pose.orientation.w, home.orientation.w);
  }
}

TEST(DialogShuffle, TheDefaultLiftIsZeroAndKeepsTheGeometryOfAStackWithoutLift)
{
  EXPECT_DOUBLE_EQ(ShuffleParams{}.lift_m, 0.0) << "the default";
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  const std::vector<seam::Pose> targets = stack_targets(home, windows(2), ShuffleParams{});
  ASSERT_EQ(targets.size(), 2u);
  expect_near(targets[0].position, seam::Vector3{0.0f, 1.5f, -1.75f}, 1e-6, "owner 0.25 m back");
  expect_near(targets[1].position, seam::Vector3{0.0f, 1.4f, -2.0f}, 1e-6, "dialog 0.10 m lower");
}

TEST(DialogShuffle, TheLiftIsOneStepPerLevelAndTheFrontWindowIsNeverLifted)
{
  const seam::Pose home = pose_at(0.0f, 2.0f, 0.0f);
  const ShuffleParams p = lifted();
  for (std::size_t count = 1; count <= 6; ++count) {
    const std::vector<seam::Pose> lifted = stack_targets(home, windows(count), p);
    const std::vector<seam::Pose> flat = stack_targets(home, windows(count), without_lift());
    ASSERT_EQ(lifted.size(), count);
    for (std::size_t i = 0; i < count; ++i) {
      const int level = stack_level(i, count, p);
      EXPECT_NEAR(lifted[i].position.y - flat[i].position.y, 0.12 * level, 1e-6)
        << count << " / " << i;
      EXPECT_FLOAT_EQ(lifted[i].position.z, flat[i].position.z) << "the lift is vertical only";
      EXPECT_FLOAT_EQ(lifted[i].position.x, flat[i].position.x);
    }
    EXPECT_FLOAT_EQ(lifted.back().position.y, flat.back().position.y) << "front window";
  }
}

TEST(DialogShuffle, TheTitleBarOfTheOwnerStaysAboveTheDialogInFrontOfIt)
{
  // The panel's top edge is its pose; the title bar hangs below it. With the lift the owner's top
  // edge is above the dialog's top edge by at least the height of a title bar (0.066 m).
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  for (std::size_t count = 2; count <= 5; ++count) {
    const std::vector<seam::Pose> targets = stack_targets(home, windows(count), lifted());
    for (std::size_t i = 0; i + 1 < count; ++i) {
      EXPECT_GT(targets[i].position.y - targets[i + 1].position.y, 0.066)
        << count << " windows, window " << i << " behind window " << (i + 1);
    }
  }
}

TEST(DialogShuffle, ALiftThatIsNegativeLiftsNothing)
{
  ShuffleParams p;
  p.lift_m = -0.5;
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  const std::vector<seam::Pose> targets = stack_targets(home, windows(2), p);
  const std::vector<seam::Pose> flat = stack_targets(home, windows(2), without_lift());
  expect_near(targets[0].position, flat[0].position, 1e-9, "owner");
  expect_near(targets[1].position, flat[1].position, 1e-9, "dialog");
}

TEST(DialogShuffle, LevelsAreCappedAtThreeAndTheDropAtTwoTenths)
{
  const seam::Pose home = pose_at(0.0f, 2.0f, 0.0f);
  const ShuffleParams p = without_lift();
  for (std::size_t count = 1; count <= 6; ++count) {
    const std::vector<seam::Pose> targets = stack_targets(home, windows(count), p);
    ASSERT_EQ(targets.size(), count);
    for (std::size_t i = 0; i < count; ++i) {
      const int level = std::min(static_cast<int>(count - 1 - i), 3);
      EXPECT_EQ(stack_level(i, count, p), level) << count << " windows, index " << i;
      EXPECT_NEAR(targets[i].position.z, 0.25 * level, 1e-6) << count << " / " << i;
      const double drop = std::min(0.1 * static_cast<double>(i), 0.2);
      EXPECT_NEAR(targets[i].position.y, 2.0 - drop, 1e-6) << count << " / " << i;
      EXPECT_FLOAT_EQ(targets[i].position.x, 0.0f);
    }
  }
}

TEST(DialogShuffle, AStackBehindATurnedOwnerMovesAlongItsBackNormal)
{
  const seam::Pose home = pose_at(1.0f, 1.0f, 1.0f, yaw(90.0));
  const std::vector<seam::Pose> targets = stack_targets(home, windows(3), without_lift());
  ASSERT_EQ(targets.size(), 3u);
  expect_near(targets[0].position, seam::Vector3{1.5f, 1.0f, 1.0f}, 1e-5, "owner 2 levels");
  expect_near(targets[1].position, seam::Vector3{1.25f, 0.9f, 1.0f}, 1e-5, "dialog 1");
  expect_near(targets[2].position, seam::Vector3{1.0f, 0.8f, 1.0f}, 1e-5, "dialog 2");
  const std::vector<seam::Pose> up = stack_targets(home, windows(3), lifted());
  expect_near(up[0].position, seam::Vector3{1.5f, 1.24f, 1.0f}, 1e-5, "owner lifted 2 steps");
  expect_near(up[1].position, seam::Vector3{1.25f, 1.02f, 1.0f}, 1e-5, "dialog 1 lifted");
  expect_near(up[2].position, seam::Vector3{1.0f, 0.8f, 1.0f}, 1e-5, "front window");
}

// The ground rule of the host raises a dialog after the stack is worked out; the windows behind
// it must follow, or the title bar of the owner stays covered. The logged case: the owner's home
// top edge at y -0.10 (z -1.00), the dialog 0.8755 x 1.788 m, planned at -0.20 (0.10 m lower) and
// raised to 0.34 so that its lower edge (-1.448) lies 0.10 m above the ground at -1.55.
TEST(DialogShuffle, TheOwnerStandsOneLiftAboveARaisedDialogAsInTheLoggedCase)
{
  const seam::Pose home = pose_at(0.0f, -0.10f, -1.0f);
  const ShuffleParams p = lifted();
  const std::vector<seam::Pose> planned = stack_targets(home, windows(2), p);
  ASSERT_EQ(planned.size(), 2u);
  EXPECT_NEAR(planned[0].position.y, 0.02, 1e-6) << "home + the lift";
  EXPECT_NEAR(planned[1].position.y, -0.20, 1e-6) << "home - the drop";
  std::vector<seam::Pose> placed = planned;
  placed[1].position.y = 0.34f;  // the dialog after the ground rule: bottom 0.34 - 1.788 = -1.448

  // The stack alone leaves the owner below the raised dialog's top edge.
  EXPECT_LT(planned[0].position.y, placed[1].position.y);

  const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
  ASSERT_EQ(done.size(), 2u);
  EXPECT_NEAR(done[1].position.y, 0.34, 1e-6) << "the dialog stays where it is";
  EXPECT_NEAR(done[0].position.y, 0.46, 1e-6) << "the owner's top edge is the dialog's plus a lift";
  EXPECT_NEAR(done[0].position.y - done[1].position.y, p.lift_m, 1e-6);
  EXPECT_NEAR(done[0].position.y - 0.788, -0.328, 1e-6) << "the owner's bottom edge";
  EXPECT_GT(done[0].position.y - 0.788, -1.448) << "above the dialog's bottom edge";
  EXPECT_FLOAT_EQ(done[0].position.x, planned[0].position.x);
  EXPECT_FLOAT_EQ(done[0].position.z, planned[0].position.z) << "only the height changes";
}

TEST(DialogShuffle, EveryWindowBehindARaisedOneStandsOneLiftPerLevelAboveTheOneInFrontOfIt)
{
  const seam::Pose home = pose_at(0.0f, 1.0f, 0.0f);
  const ShuffleParams p = lifted();
  for (std::size_t count = 2; count <= 6; ++count) {
    const std::vector<seam::Pose> planned = stack_targets(home, windows(count), p);
    // Only the front window is raised, by 0.5 m.
    std::vector<seam::Pose> placed = planned;
    placed.back().position.y += 0.5f;
    const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
    ASSERT_EQ(done.size(), count);
    EXPECT_NEAR(done.back().position.y, placed.back().position.y, 1e-6) << count;
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const int steps = stack_level(i, count, p) - stack_level(i + 1, count, p);
      const double gap = done[i].position.y - done[i + 1].position.y;
      // Never lower than the plan; exactly the lift per level above the window in front when the
      // raise is what decides (the raise of 0.5 m is more than the planned gaps).
      EXPECT_GE(done[i].position.y, planned[i].position.y - 1e-6) << count << " / " << i;
      EXPECT_NEAR(gap, 0.12 * steps, 1e-5) << count << " windows, window " << i;
    }
  }
  // A dialog in the middle that is raised more than the front one: the owner follows that one.
  const std::vector<seam::Pose> planned = stack_targets(home, windows(3), p);
  std::vector<seam::Pose> placed = planned;
  placed[1].position.y += 0.5f;
  placed[2].position.y += 0.2f;
  const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
  EXPECT_NEAR(done[2].position.y, placed[2].position.y, 1e-6) << "front";
  EXPECT_NEAR(done[1].position.y, placed[1].position.y, 1e-6) << "middle: it is above the front";
  EXPECT_NEAR(done[0].position.y, placed[1].position.y + 0.12, 1e-5) << "owner: a lift above it";
}

TEST(DialogShuffle, WindowsOnTheSameLevelNeedNoLiftBetweenThem)
{
  const seam::Pose home = pose_at(0.0f, 1.0f, 0.0f);
  const ShuffleParams p = lifted();  // max_levels 3: windows 0 and 1 of 5 share level 3
  const std::vector<seam::Pose> planned = stack_targets(home, windows(5), p);
  ASSERT_EQ(stack_level(0, 5, p), stack_level(1, 5, p));
  std::vector<seam::Pose> placed = planned;
  placed.back().position.y += 0.9f;
  const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
  EXPECT_NEAR(done[1].position.y - done[0].position.y, 0.0, 1e-5)
    << "the two behind the last plane stand at one height (no lift between them)";
}

TEST(DialogShuffle, WithoutARaiseOrWithoutALiftTheTitleBarRuleChangesNothing)
{
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  for (std::size_t count = 1; count <= 7; ++count) {
    for (const double lift : {0.0, 0.12}) {
      ShuffleParams p;
      p.lift_m = lift;
      const std::vector<seam::Pose> planned = stack_targets(home, windows(count), p);
      const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, planned, p);
      ASSERT_EQ(done.size(), count);
      for (std::size_t i = 0; i < count; ++i) {
        expect_near(done[i].position, planned[i].position, 1e-9, "no raise");
      }
    }
  }
  // With no lift the geometry stays as it is, even when the host raised the dialog.
  const ShuffleParams p;
  const std::vector<seam::Pose> planned = stack_targets(home, windows(2), p);
  std::vector<seam::Pose> placed = planned;
  placed[1].position.y += 0.49f;
  const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
  expect_near(done[0].position, planned[0].position, 1e-9, "owner");
  expect_near(done[1].position, placed[1].position, 1e-9, "dialog");
  // Lists of different lengths and empty lists are returned as given.
  EXPECT_TRUE(keep_title_bars_in_view({}, {}, lifted()).empty());
  EXPECT_EQ(keep_title_bars_in_view(planned, {planned[0]}, lifted()).size(), 1u);
}

TEST(DialogShuffle, AWindowThatTheHostLoweredIsTakenAsPlanned)
{
  const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f);
  const ShuffleParams p = lifted();
  const std::vector<seam::Pose> planned = stack_targets(home, windows(2), p);
  std::vector<seam::Pose> placed = planned;
  placed[1].position.y -= 0.2f;
  const std::vector<seam::Pose> done = keep_title_bars_in_view(planned, placed, p);
  EXPECT_NEAR(done[0].position.y, planned[0].position.y, 1e-6) << "the owner is not lowered";
}

TEST(DialogShuffle, TheFlipPushesTheOtherWay)
{
  ShuffleParams p;
  p.back_sign = -1.0;
  const std::vector<seam::Pose> targets =
    stack_targets(pose_at(0.0f, 1.0f, 0.0f), windows(2), p);
  EXPECT_NEAR(targets[0].position.z, -0.25, 1e-6);
}

double
distance(const seam::Vector3 & a, const seam::Vector3 & b)
{
  const double dx = static_cast<double>(a.x) - b.x;
  const double dy = static_cast<double>(a.y) - b.y;
  const double dz = static_cast<double>(a.z) - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

TEST(DialogShuffle, WithAViewerTheOwnerMovesAwayFromItWhateverTheSignOfTheParameters)
{
  // The owner at (1, 1.5, -2) turned by 30 degrees; viewers on both sides of its plane and off
  // its axis; both signs of back_sign and a flip.
  const seam::Pose home = pose_at(1.0f, 1.5f, -2.0f, yaw(30.0));
  const seam::Vector3 normal = back_direction(home.orientation, 1.0);
  const seam::Vector3 viewers[4] = {
    seam::Vector3{0.0f, 1.6f, -4.0f}, seam::Vector3{2.0f, 1.2f, 1.0f},
    seam::Vector3{1.0f, 1.5f, -3.0f}, seam::Vector3{1.0f, 1.5f, 3.0f}};
  for (const seam::Vector3 & viewer : viewers) {
    for (const double sign : {1.0, -1.0}) {
      ShuffleParams p = without_lift();
      p.back_sign = sign;
      p.viewer = viewer;
      const double before = distance(home.position, viewer);
      const std::vector<seam::Pose> targets = stack_targets(home, windows(2), p);
      EXPECT_GT(distance(targets[0].position, viewer), before)
        << "viewer " << viewer.x << "," << viewer.y << "," << viewer.z << " sign " << sign;
      EXPECT_NEAR(distance(targets[0].position, home.position), 0.25, 1e-5);

      p.flip = true;
      const std::vector<seam::Pose> flipped = stack_targets(home, windows(2), p);
      EXPECT_LT(distance(flipped[0].position, viewer), before) << "the flip turns it round";
    }
  }
  EXPECT_NEAR(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z, 1.0, 1e-6);
}

TEST(DialogShuffle, ForBothNormalSignsTheOwnerInFrontOfTheViewerMovesAway)
{
  // A viewer at the origin and the owner 2 m away along -Z. With no turn the normal +Z points
  // towards the viewer, with a turn of 180 degrees it points away: the owner moves away from the
  // viewer in both cases, along -Z and along the turned normal.
  const seam::Vector3 viewer{0.0f, 1.5f, 0.0f};
  for (const double degrees : {0.0, 180.0}) {
    const seam::Pose home = pose_at(0.0f, 1.5f, -2.0f, yaw(degrees));
    ShuffleParams p = without_lift();
    p.viewer = viewer;
    const std::vector<seam::Pose> targets = stack_targets(home, windows(2), p);
    EXPECT_GT(distance(targets[0].position, viewer), 2.0 + 0.2) << degrees;
    EXPECT_NEAR(distance(targets[0].position, viewer), 2.25, 1e-5) << degrees;
  }
}

TEST(DialogShuffle, ThePlaneOfThePanelAndNoViewerFallBackToTheSignOfTheParameters)
{
  const seam::Pose home = pose_at(0.0f, 1.0f, 0.0f);
  ShuffleParams p;
  p.back_sign = -1.0;
  EXPECT_DOUBLE_EQ(effective_back_sign(home, p), -1.0);
  p.viewer = seam::Vector3{3.0f, 1.0f, 0.0f};  // in the plane of the panel (normal along Z)
  EXPECT_DOUBLE_EQ(effective_back_sign(home, p), -1.0);
  p.flip = true;
  EXPECT_DOUBLE_EQ(effective_back_sign(home, p), 1.0);
}

TEST(DialogShuffle, TheDistancesComeFromTheParameters)
{
  ShuffleParams p;
  p.back_m = 0.5;
  p.drop_m = 0.05;
  p.max_drop_m = 0.05;
  p.max_levels = 1;
  const std::vector<seam::Pose> targets =
    stack_targets(pose_at(0.0f, 1.0f, 0.0f), windows(4), p);
  EXPECT_NEAR(targets[0].position.z, 0.5, 1e-6) << "capped at one level";
  EXPECT_NEAR(targets[1].position.z, 0.5, 1e-6);
  EXPECT_NEAR(targets[2].position.z, 0.5, 1e-6);
  EXPECT_NEAR(targets[3].position.z, 0.0, 1e-6);
  EXPECT_NEAR(targets[3].position.y, 0.95, 1e-6);
}

TEST(DialogShuffle, ClosingInReverseOrAnyOrderEqualsAFreshComputation)
{
  const seam::Pose home = pose_at(0.0f, 1.5f, -1.0f);
  const ShuffleParams p;
  std::vector<StackWindow> open = windows(4);  // owner, d1, d2, d3

  // The windows left after d2 closes are the list without d2, worked out again from scratch:
  // d1 stays at level 1 and d3 in front, and the owner is one level nearer than before.
  const std::vector<seam::Pose> before = stack_targets(home, open, p);
  open.erase(open.begin() + 2);
  const std::vector<seam::Pose> after = stack_targets(home, open, p);
  ASSERT_EQ(after.size(), 3u);
  EXPECT_NEAR(before[3].position.z, home.position.z, 1e-6) << "d3 was in front";
  EXPECT_NEAR(after[2].position.z, home.position.z, 1e-6) << "and stays there";
  EXPECT_NEAR(after[0].position.z, home.position.z + 0.5, 1e-6) << "owner: two levels now";
  EXPECT_LT(after[0].position.z, before[0].position.z) << "the owner came forward";
  EXPECT_NEAR(after[1].position.z, home.position.z + 0.25, 1e-6) << "d1: one level";

  // Closing d3, then d1 gives the same list as closing d1, then d3.
  std::vector<StackWindow> a = open;
  a.erase(a.begin() + 2);
  a.erase(a.begin() + 1);
  std::vector<StackWindow> b = open;
  b.erase(b.begin() + 1);
  b.erase(b.begin() + 1);
  const std::vector<seam::Pose> ta = stack_targets(home, a, p);
  const std::vector<seam::Pose> tb = stack_targets(home, b, p);
  ASSERT_EQ(ta.size(), tb.size());
  for (std::size_t i = 0; i < ta.size(); ++i) {
    expect_near(ta[i].position, tb[i].position, 1e-9, "order");
  }
  ASSERT_EQ(ta.size(), 1u);
  EXPECT_NEAR(ta[0].position.z, home.position.z, 1e-6) << "the owner alone is at home";
}

// ----- the steps of a move ------------------------------------------------------------------

TEST(PoseMotion, TheOrientationIsNormalisedLinearAlongTheShorterArc)
{
  const seam::Pose a = pose_at(0.0f, 0.0f, 0.0f, yaw(0.0));
  const seam::Pose b = pose_at(1.0f, 2.0f, 4.0f, yaw(90.0));
  const seam::Pose half = lerp_pose(a, b, 0.5);
  EXPECT_NEAR(half.position.x, 0.5, 1e-6);
  EXPECT_NEAR(half.position.y, 1.0, 1e-6);
  EXPECT_NEAR(half.position.z, 2.0, 1e-6);
  const double length = std::sqrt(
    half.orientation.x * half.orientation.x + half.orientation.y * half.orientation.y +
    half.orientation.z * half.orientation.z + half.orientation.w * half.orientation.w);
  EXPECT_NEAR(length, 1.0, 1e-6);
  // The middle of a quarter turn about the vertical axis is 45 degrees.
  EXPECT_NEAR(half.orientation.y, std::sin(kPi / 8.0), 1e-6);
  EXPECT_NEAR(half.orientation.w, std::cos(kPi / 8.0), 1e-6);

  // q and -q are one rotation: the arc goes the short way round, never through the opposite sign.
  seam::Quaternion negated = yaw(10.0);
  negated.y = -negated.y;
  negated.w = -negated.w;
  const seam::Pose short_way =
    lerp_pose(pose_at(0.0f, 0.0f, 0.0f, yaw(0.0)), pose_at(0.0f, 0.0f, 0.0f, negated), 0.5);
  EXPECT_NEAR(std::fabs(short_way.orientation.w), std::cos(kPi / 72.0), 1e-5);

  EXPECT_FLOAT_EQ(lerp_pose(a, b, -3.0).position.x, 0.0f) << "clamped";
  EXPECT_FLOAT_EQ(lerp_pose(a, b, 7.0).position.x, 1.0f) << "clamped";
}

TEST(PoseMotion, AnimatedMakesFiveUpdatesFiftyMillisecondsApartAtTheFractions)
{
  const seam::Pose from = pose_at(0.0f, 0.0f, 0.0f);
  const seam::Pose to = pose_at(1.0f, 0.0f, 0.0f);
  PoseMotion motion;
  EXPECT_TRUE(motion.done()) << "nothing started";
  motion.start(from, to, 10.0, MotionMode::Animated);
  EXPECT_FALSE(motion.done());

  seam::Pose out;
  EXPECT_FALSE(motion.due(10.0, out)) << "no step at the start";
  EXPECT_FALSE(motion.due(10.049, out));
  const double fractions[5] = {0.36, 0.64, 0.84, 0.96, 1.0};
  for (int step = 1; step <= 5; ++step) {
    const double at = 10.0 + 0.05 * step;
    ASSERT_TRUE(motion.due(at, out)) << "step " << step;
    EXPECT_NEAR(out.position.x, fractions[step - 1], 1e-6) << "step " << step;
    EXPECT_FALSE(motion.due(at, out)) << "once per step";
    EXPECT_EQ(motion.steps_sent(), step);
  }
  EXPECT_TRUE(motion.done());
  EXPECT_FALSE(motion.due(11.0, out));
  EXPECT_FLOAT_EQ(motion.target().position.x, 1.0f);
  EXPECT_FLOAT_EQ(motion.current().position.x, 1.0f);
}

TEST(PoseMotion, ALateCallSendsTheNewestStepItReachedAndSkipsTheOthers)
{
  PoseMotion motion;
  motion.start(pose_at(0.0f, 0.0f, 0.0f), pose_at(1.0f, 0.0f, 0.0f), 0.0, MotionMode::Animated);
  seam::Pose out;
  // One call after 120 ms has reached step 2 (100 ms); step 1 is skipped.
  ASSERT_TRUE(motion.due(0.12, out));
  EXPECT_NEAR(out.position.x, 0.64, 1e-6);
  EXPECT_EQ(motion.steps_sent(), 1);
  // A call far later reaches the end: the target, and no more than 5 updates in all.
  ASSERT_TRUE(motion.due(3.0, out));
  EXPECT_FLOAT_EQ(out.position.x, 1.0f);
  EXPECT_TRUE(motion.done());
  EXPECT_EQ(motion.steps_sent(), 2);
  EXPECT_FALSE(motion.due(3.1, out));

  // A call that comes late at once goes to the target.
  PoseMotion slow;
  slow.start(pose_at(0.0f, 0.0f, 0.0f), pose_at(1.0f, 0.0f, 0.0f), 0.0, MotionMode::Animated);
  ASSERT_TRUE(slow.due(5.0, out));
  EXPECT_FLOAT_EQ(out.position.x, 1.0f);
  EXPECT_TRUE(slow.done());
  EXPECT_EQ(slow.steps_sent(), 1);
}

TEST(PoseMotion, StepIsOneUpdateWithTheTarget)
{
  PoseMotion motion;
  motion.start(pose_at(0.0f, 0.0f, 0.0f), pose_at(0.0f, 2.0f, 0.0f), 4.0, MotionMode::Step);
  EXPECT_FALSE(motion.done());
  seam::Pose out;
  ASSERT_TRUE(motion.due(4.0, out));
  EXPECT_FLOAT_EQ(out.position.y, 2.0f);
  EXPECT_TRUE(motion.done());
  EXPECT_EQ(motion.steps_sent(), 1);
  EXPECT_FALSE(motion.due(4.5, out));
  EXPECT_EQ(motion.mode(), MotionMode::Step);
}

TEST(PoseMotion, ANewTargetInTheMiddleOfAMoveStartsFromWhereThePanelIs)
{
  PoseMotion motion;
  motion.start(pose_at(0.0f, 0.0f, 0.0f), pose_at(1.0f, 0.0f, 0.0f), 0.0, MotionMode::Animated);
  seam::Pose out;
  ASSERT_TRUE(motion.due(0.06, out));  // step 1: 36 %
  ASSERT_NEAR(out.position.x, 0.36, 1e-6);

  // The caller starts again from the pose the panel has, towards another target.
  const seam::Pose here = motion.current();
  motion.start(here, pose_at(0.0f, 0.0f, 0.0f), 0.06, MotionMode::Animated);
  EXPECT_FALSE(motion.done());
  EXPECT_EQ(motion.steps_sent(), 0) << "a new move counts its own updates";
  EXPECT_FALSE(motion.due(0.10, out)) << "50 ms after the new start, not before";
  ASSERT_TRUE(motion.due(0.11, out));
  EXPECT_NEAR(out.position.x, 0.36 * (1.0 - 0.36), 1e-5) << "36 % of the way back";
  ASSERT_TRUE(motion.due(0.31, out));
  EXPECT_FLOAT_EQ(out.position.x, 0.0f);
  EXPECT_TRUE(motion.done());
}
