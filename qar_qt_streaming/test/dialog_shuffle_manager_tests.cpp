// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The window shuffle in the manager (QtPanelStreamingConfig::dialog_placement): with Beside, the
// default, a dialog panel stands one step beside its owner as before; with InFront the owner is
// pushed back along its back normal, the dialog's panel is made at the owner's place when the
// owner has arrived, and the windows come forward again when a dialog closes. The moves are
// placements on the recording sender, made from tick() on a clock that is advanced by hand.

#include <gtest/gtest.h>

#include "qar_qt_streaming/qt_panel_stream_manager.hpp"
#include "qar_qt_streaming/test_support/mock_panel_sender.hpp"

#include <QCoreApplication>
#include <QDialog>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace seam = qar_qt_streaming::seam;

using qar_qt_streaming::DialogPlacement;
using qar_qt_streaming::MotionMode;
using qar_qt_streaming::PanelCloseMode;
using qar_qt_streaming::PanelFrame;
using qar_qt_streaming::PanelOverlayAttribution;
using qar_qt_streaming::PanelStreamOptions;
using qar_qt_streaming::QtPanelStreamingConfig;
using qar_qt_streaming::QtPanelStreamManager;
using qar_qt_streaming::test_support::ManualClock;
using qar_qt_streaming::test_support::MockQarPanelSenderAdapter;
using qar_qt_streaming::test_support::MockQarPanelSenderFactory;

namespace
{

/// A 200 x 120 panel whose whole area is one button, so that a dialog can be parented to it.
class OwnerPanel
{
public:
  OwnerPanel()
  {
    widget_ = new QWidget();
    auto * layout = new QVBoxLayout(widget_);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(new QPushButton("Go", widget_));
    widget_->resize(200, 120);
    widget_->show();
    widget_->ensurePolished();
    widget_->layout()->activate();
    QCoreApplication::processEvents();
  }

  ~OwnerPanel() {delete widget_;}

  OwnerPanel(const OwnerPanel &) = delete;
  OwnerPanel & operator=(const OwnerPanel &) = delete;

  QWidget * widget() const {return widget_;}

private:
  QWidget * widget_ = nullptr;
};

struct DialogGuard
{
  DialogGuard() {PanelOverlayAttribution::instance().reset();}
  ~DialogGuard() {PanelOverlayAttribution::instance().reset();}
};

class RecordingDiagnostics : public seam::PanelDiagnosticsSink
{
public:
  void on_message(
    seam::DiagnosticSeverity severity, const std::string &, const std::string & message,
    const std::string &) override
  {
    if (severity == seam::DiagnosticSeverity::Warning) {
      warnings.push_back(message);
    }
  }

  std::vector<std::string> warnings;
};

PanelStreamOptions
owner_options()
{
  PanelStreamOptions options;
  options.max_fps = 0;
  options.keepalive_seconds = 0.0;
  options.placement.pose.orientation = seam::Quaternion{0.0f, 0.0f, 0.0f, 1.0f};
  options.placement.pose.position = seam::Vector3{0.0f, 1.5f, -2.0f};
  return options;
}

/// A manager over the recording factory, ticked by hand: 50 ms is the idle tick of the plugin.
struct Rig
{
  explicit Rig(
    DialogPlacement placement, MotionMode motion = MotionMode::Animated,
    PanelCloseMode close = PanelCloseMode::Destroy, std::uint32_t cap = 16, double lift_m = 0.0)
  {
    factory = std::make_shared<MockQarPanelSenderFactory>();
    clock = std::make_shared<ManualClock>();
    QtPanelStreamingConfig config;
    config.panel_sender_factory = factory;
    config.clock = clock;
    config.diagnostics = &diagnostics;
    config.dialog_panels = true;
    config.pump_input_in_tick = false;
    config.close_mode = close;
    config.max_tombstoned_panels = cap;
    config.ar_frame = PanelFrame{0.0, 0.0, 0.0, 0.0, 0.0};  // no frame
    config.dialog_placement = placement;
    config.motion = motion;
    // The stacks of these tests are pushed back and dropped only; the lift has its own test.
    config.shuffle.lift_m = lift_m;
    manager = std::make_unique<QtPanelStreamManager>(config);
    manager->set_shuffle_reporter(
      [this](const QtPanelStreamManager::ShuffleEvent & event) {shuffle_events.push_back(event);});
    manager->set_motion_reporter(
      [this](const QtPanelStreamManager::MotionEvent & event) {motion_events.push_back(event);});
  }

  std::uint32_t tick(double dt = 0.05)
  {
    QCoreApplication::processEvents();
    clock->advance(dt);
    return manager->tick();
  }

  void ticks(int count, double dt = 0.05)
  {
    for (int i = 0; i < count; ++i) {
      tick(dt);
    }
  }

  seam::Vector3 position(const std::string & key) const
  {
    seam::Pose pose;
    EXPECT_TRUE(manager->panel_pose(key, pose)) << key;
    return pose.position;
  }

  std::shared_ptr<MockQarPanelSenderAdapter> adapter(const std::string & key) const
  {
    std::shared_ptr<MockQarPanelSenderAdapter> found;
    for (const auto & candidate : factory->created()) {
      if (candidate->desc().key == key) {
        found = candidate;
      }
    }
    return found;
  }

  std::shared_ptr<MockQarPanelSenderFactory> factory;
  std::shared_ptr<ManualClock> clock;
  RecordingDiagnostics diagnostics;
  std::unique_ptr<QtPanelStreamManager> manager;
  std::vector<QtPanelStreamManager::ShuffleEvent> shuffle_events;
  std::vector<QtPanelStreamManager::MotionEvent> motion_events;
};

QDialog *
open_dialog(QWidget * parent, const char * title)
{
  auto * dialog = new QDialog(parent);
  dialog->setWindowTitle(title);
  dialog->resize(240, 100);
  dialog->show();
  dialog->ensurePolished();
  QCoreApplication::processEvents();
  return dialog;
}

void
close_dialog(QDialog * dialog)
{
  dialog->hide();
  QCoreApplication::processEvents();
}

void
expect_position(const seam::Vector3 & actual, float x, float y, float z, const char * what)
{
  EXPECT_NEAR(actual.x, x, 1e-4) << what;
  EXPECT_NEAR(actual.y, y, 1e-4) << what;
  EXPECT_NEAR(actual.z, z, 1e-4) << what;
}

}  // namespace

TEST(DialogShuffleManager, BesideIsTheDefaultAndPlacesTheDialogOneStepToTheSide)
{
  DialogGuard guard;
  EXPECT_EQ(QtPanelStreamingConfig{}.dialog_placement, DialogPlacement::Beside);
  EXPECT_EQ(QtPanelStreamingConfig{}.motion, MotionMode::Animated);

  Rig rig(DialogPlacement::Beside);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.tick();

  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u) << "made at once, as before";
  expect_position(rig.position("dialog:First"), 0.5f, 1.5f, -2.0f, "beside the owner");
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner stays");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 0u);
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  EXPECT_TRUE(rig.shuffle_events.empty());

  close_dialog(dialog);
  rig.ticks(6);
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "no move at all");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 0u);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, InFrontPushesTheOwnerAndMakesTheDialogAfterTheMotionAtTheOwnersPlace)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");

  rig.tick();  // the dialog is taken in, the owner's move starts
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty()) << "no panel before the owner arrived";
  EXPECT_TRUE(rig.manager->shuffle_in_progress());
  EXPECT_EQ(rig.factory->created().size(), 1u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "no step yet");

  rig.tick();  // 50 ms: 36 %
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f + 0.36f * 0.25f, "step 1");
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());
  rig.ticks(3);  // 64, 84, 96 %
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f + 0.96f * 0.25f, "step 4");
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());

  rig.tick();  // 100 %: the owner has arrived and the dialog's panel is made
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the owner is 0.25 m back");
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "the dialog 0.10 m lower");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 5u) << "five updates, nothing more";
  EXPECT_FALSE(rig.manager->shuffle_in_progress());

  // The created panel was built at its place: it needed no placement call of its own.
  EXPECT_EQ(rig.adapter("dialog:First")->placement_calls(), 0u);
  EXPECT_NEAR(rig.adapter("dialog:First")->desc().placement.pose.position.y, 1.4, 1e-4);

  // The reporter was told about both windows, and the move ended with its numbers.
  ASSERT_EQ(rig.shuffle_events.size(), 2u);
  EXPECT_EQ(rig.shuffle_events[0].window_key, "p");
  EXPECT_EQ(rig.shuffle_events[0].owner_key, "p");
  EXPECT_EQ(rig.shuffle_events[0].level, 1);
  EXPECT_NEAR(rig.shuffle_events[0].to.position.z, -1.75, 1e-4);
  EXPECT_EQ(rig.shuffle_events[1].window_key, "dialog:First");
  EXPECT_EQ(rig.shuffle_events[1].level, 0);
  ASSERT_EQ(rig.motion_events.size(), 1u);
  EXPECT_EQ(rig.motion_events[0].key, "p");
  EXPECT_EQ(rig.motion_events[0].steps, 5);
  EXPECT_NEAR(rig.motion_events[0].ms, 250.0, 1.0);
  EXPECT_EQ(rig.motion_events[0].mode, MotionMode::Animated);

  close_dialog(dialog);
  rig.ticks(6);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, TheOwnerStepsBackAndUpByTheLiftAndComesDownWhenTheDialogCloses)
{
  DialogGuard guard;
  Rig rig(
    DialogPlacement::InFront, MotionMode::Step, PanelCloseMode::Destroy, 16, 0.12);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(3);

  expect_position(rig.position("p"), 0.0f, 1.62f, -1.75f, "owner 0.25 m back and 0.12 m up");
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "the dialog is not lifted");

  close_dialog(dialog);
  rig.ticks(3);
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner is back at its home");
  delete dialog;
}

TEST(DialogShuffleManager, StepModeSendsEachMoveOfTheOwnerAsOneUpdate)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  const auto owner_adapter = rig.adapter("p");
  ASSERT_NE(owner_adapter, nullptr);
  const std::uint32_t before = owner_adapter->placement_calls();

  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.tick();  // the dialog is taken in; the owner's whole move is one update
  EXPECT_EQ(owner_adapter->placement_calls(), before + 1u) << "exactly one update on open";
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the owner is at its target at once");
  ASSERT_EQ(rig.motion_events.size(), 1u);
  EXPECT_EQ(rig.motion_events[0].key, "p");
  EXPECT_EQ(rig.motion_events[0].steps, 1);
  EXPECT_EQ(rig.motion_events[0].mode, MotionMode::Step);

  rig.tick();  // the owner has arrived: the dialog's panel is made on this tick
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "the dialog stands in front");
  EXPECT_EQ(owner_adapter->placement_calls(), before + 1u) << "no further update of the owner";
  EXPECT_FALSE(rig.manager->shuffle_in_progress());

  close_dialog(dialog);
  rig.ticks(3);
  EXPECT_EQ(owner_adapter->placement_calls(), before + 2u) << "exactly one update on close";
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner is back at its home");
  ASSERT_EQ(rig.motion_events.size(), 2u);
  EXPECT_EQ(rig.motion_events[1].key, "p");
  EXPECT_EQ(rig.motion_events[1].steps, 1);
  EXPECT_EQ(rig.motion_events[1].mode, MotionMode::Step);
  delete dialog;
  QCoreApplication::processEvents();
}

/// An owner whose top edge hangs low (the case of a panel near the floor) and a ground rule that
/// raises a dialog whose top edge would lie below @p floor_top_y.
struct LowOwner
{
  static PanelStreamOptions options()
  {
    PanelStreamOptions o = owner_options();
    o.placement.pose.position = seam::Vector3{0.0f, -0.10f, -2.0f};
    return o;
  }

  static QtPanelStreamManager::DialogPoseAdjuster ground(float floor_top_y, int * calls = nullptr)
  {
    return [floor_top_y, calls](const seam::Pose & top_centre, float) {
             if (calls != nullptr) {
               ++*calls;
             }
             seam::Pose raised = top_centre;
             raised.position.y = std::max(top_centre.position.y, floor_top_y);
             return raised;
           };
  }
};

TEST(DialogShuffleManager, TheOwnersTitleBarStaysAboveADialogThatTheGroundRuleRaised)
{
  DialogGuard guard;
  // The logged case: the owner's top edge at y -0.10, the dialog placed 0.10 m lower (-0.20) and
  // raised by 0.49 m to 0.29 by the ground rule.
  Rig rig(DialogPlacement::InFront, MotionMode::Step, PanelCloseMode::Destroy, 16, 0.12);
  int calls = 0;
  rig.manager->set_dialog_pose_adjuster(LowOwner::ground(0.29f, &calls));
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(5);

  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  EXPECT_GT(calls, 0);
  const seam::Vector3 dialog_at = rig.position("dialog:First");
  const seam::Vector3 owner_at = rig.position("p");
  EXPECT_NEAR(dialog_at.y, 0.29, 1e-4) << "the ground rule raised the dialog by 0.49 m";
  EXPECT_GE(owner_at.y, dialog_at.y + 0.066) << "the owner's title bar is above the dialog";
  EXPECT_NEAR(owner_at.y, 0.29 + 0.12, 1e-4) << "the owner stands a lift above the raised dialog";
  EXPECT_NEAR(owner_at.z, -1.75, 1e-4) << "0.25 m back as before";
  EXPECT_NEAR(dialog_at.z, -2.0, 1e-4);
  EXPECT_FALSE(rig.manager->shuffle_in_progress());

  close_dialog(dialog);
  rig.ticks(4);
  expect_position(rig.position("p"), 0.0f, -0.10f, -2.0f, "the owner is back at its home");
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, TheOwnerFollowsTheRaisedDialogInAnimatedMotionToo)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Animated, PanelCloseMode::Destroy, 16, 0.12);
  rig.manager->set_dialog_pose_adjuster(LowOwner::ground(0.29f));
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(40);  // the owner's move, the dialog's panel, the second move of the owner

  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  EXPECT_GE(rig.position("p").y, rig.position("dialog:First").y + 0.066);
  EXPECT_NEAR(rig.position("p").y, 0.29 + 0.12, 1e-4) << "a lift above the raised dialog";
  close_dialog(dialog);
  rig.ticks(40);
  expect_position(rig.position("p"), 0.0f, -0.10f, -2.0f, "home again");
  delete dialog;
  QCoreApplication::processEvents();
}

/// A ground rule that uses the physical height it is given: the dialog's lower edge (top minus
/// height) stays 0.10 m above @p ground_y. It records every height it was told.
struct HeightRule
{
  float ground_y = 0.0f;
  std::vector<float> heights;

  QtPanelStreamManager::DialogPoseAdjuster adjuster()
  {
    return [this](const seam::Pose & top_centre, float height_m) {
             heights.push_back(height_m);
             seam::Pose raised = top_centre;
             raised.position.y = std::max(top_centre.position.y, ground_y + 0.10f + height_m);
             return raised;
           };
  }
};

TEST(DialogShuffleManager, TheOwnerMakesOneMoveToItsFinalPoseBeforeTheDialogAppears)
{
  DialogGuard guard;
  // The logged case in the manager: a ground rule that needs the dialog's real height raises it
  // far above its planned place (the floor is high here, so the raise is large). The owner's
  // single move already ends a lift above the raised dialog, and the owner does not move again
  // when the dialog's panel is made.
  Rig rig(DialogPlacement::InFront, MotionMode::Animated, PanelCloseMode::Destroy, 16, 0.12);
  HeightRule rule;
  rule.ground_y = 0.5f;
  rig.manager->set_dialog_pose_adjuster(rule.adjuster());
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");

  float owner_y = -0.10f;
  float first_step_y = owner_y;
  int ticks_with_motion = 0;
  bool dialog_seen = false;
  std::size_t calls_when_dialog_appeared = 0;
  for (int i = 0; i < 40 && !dialog_seen; ++i) {
    rig.tick();
    const float y = rig.position("p").y;
    if (y != owner_y) {
      EXPECT_GT(y, owner_y) << "the owner only rises, step " << i;
      if (ticks_with_motion == 0) {
        first_step_y = y;
      }
      ++ticks_with_motion;
      owner_y = y;
    }
    dialog_seen = !rig.manager->dialog_panel_keys().empty();
  }
  ASSERT_TRUE(dialog_seen);
  ASSERT_FALSE(rule.heights.empty());
  EXPECT_GT(rule.heights.front(), 0.0f) << "the height was known before the dialog had a panel";
  for (const float h : rule.heights) {
    EXPECT_FLOAT_EQ(h, rule.heights.front()) << "the same height every time";
  }
  const float height = rule.heights.front();
  const float dialog_top = 0.5f + 0.10f + height;
  expect_position(rig.position("dialog:First"), 0.0f, dialog_top, -2.0f, "the dialog is raised");
  EXPECT_NEAR(owner_y, dialog_top + 0.12, 1e-4) << "the owner is final when the dialog appears";
  EXPECT_NEAR(rig.position("p").z, -1.75, 1e-4);
  calls_when_dialog_appeared = rig.adapter("p")->placement_calls();

  rig.ticks(20);
  EXPECT_EQ(rig.adapter("p")->placement_calls(), calls_when_dialog_appeared)
    << "no second move after the dialog's panel was made";
  ASSERT_EQ(rig.motion_events.size(), 1u) << "exactly one motion of the owner";
  EXPECT_EQ(rig.motion_events[0].key, "p");
  EXPECT_GT(ticks_with_motion, 1);
  EXPECT_FALSE(rig.manager->shuffle_in_progress());

  // The first step of the move already goes towards the final pose, not towards the plan: 36 % of
  // the way from the home (-0.10) to the final top edge.
  EXPECT_NEAR(first_step_y, -0.10 + 0.36 * (dialog_top + 0.12 + 0.10), 1e-3);
  expect_position(rig.position("p"), 0.0f, dialog_top + 0.12f, -1.75f, "still there");

  // The reporter says what moved, how tall it is and what stands in front of it.
  ASSERT_EQ(rig.shuffle_events.size(), 2u);
  const QtPanelStreamManager::ShuffleEvent & owner_event = rig.shuffle_events[0];
  EXPECT_EQ(owner_event.window_key, "p");
  EXPECT_GT(owner_event.height_m, 0.0);
  EXPECT_NEAR(owner_event.to.position.y, dialog_top + 0.12, 1e-4);
  EXPECT_NEAR(owner_event.front_top_y, dialog_top, 1e-4) << "the dialog's top, as predicted";
  EXPECT_NEAR(owner_event.front_height_m, height, 1e-5);
  const QtPanelStreamManager::ShuffleEvent & dialog_event = rig.shuffle_events[1];
  EXPECT_EQ(dialog_event.window_key, "dialog:First");
  EXPECT_NEAR(dialog_event.height_m, height, 1e-5);
  EXPECT_TRUE(std::isnan(dialog_event.front_top_y)) << "nothing in front of the front window";
  EXPECT_TRUE(std::isnan(dialog_event.front_height_m));

  close_dialog(dialog);
  rig.ticks(40);
  expect_position(rig.position("p"), 0.0f, -0.10f, -2.0f, "the owner is back at its home");
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ThePredictedPoseOfAWaitingDialogIsTheOneItsPanelGets)
{
  DialogGuard guard;
  // In Step mode the owner's move is one update; the dialog's panel is made right after it.
  Rig rig(DialogPlacement::InFront, MotionMode::Step, PanelCloseMode::Destroy, 16, 0.12);
  HeightRule rule;
  rule.ground_y = 0.5f;
  rig.manager->set_dialog_pose_adjuster(rule.adjuster());
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(5);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  ASSERT_FALSE(rule.heights.empty());
  const float dialog_top = 0.5f + 0.10f + rule.heights.front();
  EXPECT_NEAR(rig.position("dialog:First").y, dialog_top, 1e-4);
  EXPECT_NEAR(rig.position("p").y, dialog_top + 0.12, 1e-4);
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 1u) << "one update of the owner";
  EXPECT_EQ(rig.motion_events.size(), 1u);
  close_dialog(dialog);
  rig.ticks(4);
  expect_position(rig.position("p"), 0.0f, -0.10f, -2.0f, "home again");
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, WithoutARaiseTheOwnerKeepsThePlannedHeightAndMovesOnce)
{
  DialogGuard guard;
  // The adjuster leaves the pose as it is: the owner's height is the planned one and its panel
  // gets the one move of the stack (Step: one placement update).
  Rig rig(DialogPlacement::InFront, MotionMode::Step, PanelCloseMode::Destroy, 16, 0.12);
  rig.manager->set_dialog_pose_adjuster(LowOwner::ground(-100.0f));
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(5);

  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("p"), 0.0f, 0.02f, -1.75f, "0.25 m back, 0.12 m up");
  expect_position(rig.position("dialog:First"), 0.0f, -0.20f, -2.0f, "0.10 m lower");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 1u);
  close_dialog(dialog);
  rig.ticks(4);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ARaisedDialogLeavesTheStackOfALiftOfZeroAsItWas)
{
  DialogGuard guard;
  // The default: no lift, the geometry of a stack stays as it was whatever the ground rule does.
  EXPECT_DOUBLE_EQ(QtPanelStreamingConfig{}.shuffle.lift_m, 0.0) << "the default";
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  rig.manager->set_dialog_pose_adjuster(LowOwner::ground(0.29f));
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), LowOwner::options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(5);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("p"), 0.0f, -0.10f, -1.75f, "the owner is only pushed back");
  EXPECT_NEAR(rig.position("dialog:First").y, 0.29, 1e-4);
  close_dialog(dialog);
  rig.ticks(4);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, TheOwnerStepsBackAwayFromTheViewerOnEitherSide)
{
  DialogGuard guard;
  // The owner stands at (0, 1.5, -2) with the identity orientation. A viewer on its -Z side (in
  // front of it) is pushed away from along +Z; one on its +Z side along -Z.
  const float viewer_z[2] = {-3.0f, 0.0f};
  const float expected_z[2] = {-1.75f, -2.25f};
  for (int side = 0; side < 2; ++side) {
    Rig rig(DialogPlacement::InFront);
    int asked = 0;
    rig.manager->set_viewer_provider(
      [&](const seam::Vector3 & around, seam::Vector3 & viewer) {
        ++asked;
        EXPECT_NEAR(around.z, -2.0f, 1e-4);
        viewer = seam::Vector3{0.0f, 1.5f, viewer_z[side]};
        return true;
      });
    OwnerPanel owner;
    ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
    rig.tick();
    QDialog * dialog = open_dialog(owner.widget(), "First");
    rig.ticks(7);
    expect_position(rig.position("p"), 0.0f, 1.5f, expected_z[side], "the owner is away");
    ASSERT_EQ(rig.shuffle_events.size(), 2u) << side;
    const double before = std::fabs(viewer_z[side] - (-2.0));
    const double after = std::fabs(viewer_z[side] - rig.shuffle_events[0].to.position.z);
    EXPECT_GT(after, before) << "the distance to the viewer grows";
    EXPECT_EQ(asked, 1) << "decided once, when the stack was made";

    close_dialog(dialog);
    rig.ticks(7);
    expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "back at home");
    delete dialog;
    QCoreApplication::processEvents();
  }
}

TEST(DialogShuffleManager, WithoutAViewerTheDirectionIsTheSignOfTheParameters)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  rig.manager->set_viewer_provider(
    [](const seam::Vector3 &, seam::Vector3 &) {return false;});
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(7);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the default sign: +Z");
  close_dialog(dialog);
  rig.ticks(7);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, AStepMotionMakesOneUpdateAndTheDialogAtOnce)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.tick();

  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the owner moved in one update");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 1u);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "the dialog at its place");

  close_dialog(dialog);
  rig.tick();
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner is back in one update");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 2u);
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ClosingTheDialogRetiresItsPanelAndBringsTheOwnerBack)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(7);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "pushed back");

  close_dialog(dialog);
  rig.tick();  // the dialog's panel is retired at once, the owner starts to come forward
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());
  EXPECT_FALSE(rig.manager->has_panel("dialog:First"));
  EXPECT_TRUE(rig.manager->shuffle_in_progress());
  rig.tick();  // 36 % of the way back
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f - 0.36f * 0.25f, "coming forward");
  rig.ticks(4);
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "home again");
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 10u) << "five steps out, five back";
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ADialogOpenedFromADialogGivesThreeLevels)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * first = open_dialog(owner.widget(), "First");
  rig.tick();
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  QDialog * second = open_dialog(first, "Second");
  rig.ticks(2);  // taken in, the windows behind move, the panel is made

  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 2u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.5f, "owner: level 2");
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -1.75f, "first dialog: level 1");
  expect_position(rig.position("dialog:Second"), 0.0f, 1.3f, -2.0f, "second dialog: level 0");

  // Closing the front one brings the others one level forward.
  close_dialog(second);
  rig.tick();
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "owner: level 1");
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "first dialog: level 0");

  close_dialog(first);
  rig.tick();
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "owner: home");
  delete second;
  delete first;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, TwoDialogsOfOneOwnerClosedOutOfOrderEqualAFreshComputation)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * first = open_dialog(owner.widget(), "First");
  rig.tick();
  QDialog * second = open_dialog(owner.widget(), "Second");
  rig.ticks(2);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 2u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.5f, "owner: level 2");
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -1.75f, "first: level 1");
  expect_position(rig.position("dialog:Second"), 0.0f, 1.3f, -2.0f, "second: level 0");

  // The older dialog closes first: the owner comes one level forward, the front one stays in
  // front and hangs 0.10 m lower than the owner, as a stack of two does.
  close_dialog(first);
  rig.tick();
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "owner: level 1");
  expect_position(rig.position("dialog:Second"), 0.0f, 1.4f, -2.0f, "second: level 0");

  // Two dialogs that close in one tick give the same result as one after the other.
  QDialog * third = open_dialog(owner.widget(), "Third");
  rig.ticks(2);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 2u);
  close_dialog(second);
  close_dialog(third);
  rig.tick();
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "owner: home");
  delete first;
  delete second;
  delete third;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ALevelBeyondThreeSharesTheLastPlane)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  std::vector<QDialog *> dialogs;
  const char * titles[] = {"A", "B", "C", "D", "E"};
  for (const char * title : titles) {
    dialogs.push_back(open_dialog(owner.widget(), title));
    rig.ticks(2);
  }
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 5u);
  // Six windows: the owner and A, B behind level 3 share the 0.75 m plane; C, D and E are the
  // levels 2, 1 and 0. The drop is capped at 0.20 m.
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f + 0.75f, "owner: the last plane");
  expect_position(rig.position("dialog:A"), 0.0f, 1.4f, -2.0f + 0.75f, "A: the last plane");
  expect_position(rig.position("dialog:B"), 0.0f, 1.3f, -2.0f + 0.75f, "B: the last plane");
  expect_position(rig.position("dialog:C"), 0.0f, 1.3f, -2.0f + 0.50f, "C: level 2, drop capped");
  expect_position(rig.position("dialog:D"), 0.0f, 1.3f, -2.0f + 0.25f, "D: level 1, drop capped");
  expect_position(rig.position("dialog:E"), 0.0f, 1.3f, -2.0f, "E: level 0, drop capped");
  for (QDialog * dialog : dialogs) {
    close_dialog(dialog);
  }
  rig.tick();
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "owner: home");
  for (QDialog * dialog : dialogs) {
    delete dialog;
  }
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ADialogDismissedWhileItWaitsGetsNoPanelAndTheOwnerComesBack)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(3);  // the owner is on its way back, 64 % of it
  ASSERT_TRUE(rig.manager->dialog_panel_keys().empty());
  seam::Pose mid;
  ASSERT_TRUE(rig.manager->panel_pose("p", mid));
  EXPECT_GT(mid.position.z, -2.0f);
  EXPECT_LT(mid.position.z, -1.75f);

  close_dialog(dialog);
  rig.ticks(8);
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty()) << "the dialog never got a panel";
  EXPECT_EQ(rig.factory->created().size(), 1u);
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner came forward again");
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ANewTargetInTheMiddleOfAMoveStartsFromWhereTheOwnerIs)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * first = open_dialog(owner.widget(), "First");
  rig.ticks(3);  // 64 % of the way to 0.25 m back
  seam::Pose mid;
  ASSERT_TRUE(rig.manager->panel_pose("p", mid));
  EXPECT_NEAR(mid.position.z, -2.0f + 0.64f * 0.25f, 1e-4);

  // A second dialog arrives: the owner turns to 0.50 m back from where it is, one move, no queue.
  QDialog * second = open_dialog(owner.widget(), "Second");
  rig.tick();
  seam::Pose after;
  ASSERT_TRUE(rig.manager->panel_pose("p", after));
  EXPECT_NEAR(after.position.z, mid.position.z, 1e-4) << "no step in the tick that retargets";
  rig.tick();  // 36 % of the way from where it was
  ASSERT_TRUE(rig.manager->panel_pose("p", after));
  EXPECT_NEAR(after.position.z, mid.position.z + 0.36f * (-1.5f - mid.position.z), 1e-4);
  rig.ticks(6);
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.5f, "owner: level 2");
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 2u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -1.75f, "first: level 1");
  expect_position(rig.position("dialog:Second"), 0.0f, 1.3f, -2.0f, "second: level 0");

  close_dialog(second);
  close_dialog(first);
  rig.ticks(8);
  delete second;
  delete first;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ADialogThatIsRefusedPushesNothing)
{
  DialogGuard guard;
  // Park mode with room for one parked panel: the owner of a second panel is parked first, so the
  // cap is used up and the dialog's panel is refused before anything moves.
  Rig rig(DialogPlacement::InFront, MotionMode::Animated, PanelCloseMode::Park, /*cap=*/1);
  OwnerPanel owner;
  OwnerPanel other;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  ASSERT_TRUE(rig.manager->add_panel("other", other.widget(), owner_options()).ok());
  rig.tick();
  ASSERT_TRUE(rig.manager->close_panel("other", "test", "closed").ok());
  rig.tick();
  ASSERT_TRUE(rig.manager->is_parked("other"));

  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(3);
  EXPECT_TRUE(rig.manager->dialog_panel_keys().empty());
  EXPECT_FALSE(rig.manager->shuffle_in_progress());
  expect_position(rig.position("p"), 0.0f, 1.5f, -2.0f, "the owner did not move");
  EXPECT_EQ(rig.adapter("p")->placement_calls(), 0u);
  EXPECT_TRUE(rig.shuffle_events.empty());
  EXPECT_FALSE(rig.diagnostics.warnings.empty()) << "the refusal is said";
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, ARebuiltOwnerStandsAtTheEndOfItsMoveAtOnce)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront);
  OwnerPanel owner;
  PanelStreamOptions options = owner_options();
  options.resize_settle_seconds = 0.0;
  options.resize_settle_ticks = 1;
  options.resize_min_swap_interval_seconds = 0.0;
  options.resize_wait_for_mouse_release = false;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), options).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.ticks(3);  // the owner is part of the way
  ASSERT_TRUE(rig.manager->shuffle_in_progress());
  const std::size_t made_before = rig.factory->created().size();

  // A new size settles at once: the sender is built again, in the middle of the move.
  owner.widget()->resize(320, 120);
  QCoreApplication::processEvents();
  rig.tick();
  ASSERT_GT(rig.factory->created().size(), made_before) << "the owner's sender was rebuilt";
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the end of the move, in one step");
  EXPECT_EQ(rig.motion_events.size(), 0u) << "the move was cut short, not finished";

  // Nothing is left to step, and the dialog's panel is made on the next tick at its place.
  rig.ticks(2);
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);
  expect_position(rig.position("dialog:First"), 0.0f, 1.4f, -2.0f, "the dialog at its place");
  expect_position(rig.position("p"), 0.0f, 1.5f, -1.75f, "the owner stays");

  close_dialog(dialog);
  rig.ticks(8);
  delete dialog;
  QCoreApplication::processEvents();
}

TEST(DialogShuffleManager, TheHostsOwnPoseOfTheOwnerBecomesItsHomeAndTheLevelIsKept)
{
  DialogGuard guard;
  Rig rig(DialogPlacement::InFront, MotionMode::Step);
  OwnerPanel owner;
  ASSERT_TRUE(rig.manager->add_panel("p", owner.widget(), owner_options()).ok());
  rig.tick();
  QDialog * dialog = open_dialog(owner.widget(), "First");
  rig.tick();
  ASSERT_EQ(rig.manager->dialog_panel_keys().size(), 1u);

  seam::Pose moved;
  moved.position = seam::Vector3{1.0f, 1.2f, -3.0f};
  ASSERT_TRUE(rig.manager->set_panel_pose("p", moved).ok());
  expect_position(rig.position("p"), 1.0f, 1.2f, -2.75f, "the owner keeps its level, new home");
  expect_position(rig.position("dialog:First"), 1.0f, 1.1f, -3.0f, "the dialog follows it");

  close_dialog(dialog);
  rig.tick();
  expect_position(rig.position("p"), 1.0f, 1.2f, -3.0f, "home is the pose the host gave");
  delete dialog;
  QCoreApplication::processEvents();
}
