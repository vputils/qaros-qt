// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_QT_STREAMING__SEAM__PANEL_OP_RESULT_HPP_
#define QAR_QT_STREAMING__SEAM__PANEL_OP_RESULT_HPP_

/// @file panel_op_result.hpp
/// @brief The outcome of one queued call on a panel. Qt-free, plain values.

#include "qar_qt_streaming/seam/values.hpp"

#include <string>

namespace qar_qt_streaming::seam
{

/// @brief The outcome of one queued call on a panel, handed back by drain_results() of
/// IPanelSender.
struct PanelOpResult
{
  enum class Op { Create, Placement, State, Navigate, VisibleTo, Close, Detach, PoseRead };
  Op op = Op::Create;
  bool ok = true;
  /// Op::State: the state that was asked for.
  PanelState state = PanelState::Visible;
  /// Op::Create: the panel of an earlier session was found again.
  bool reattached = false;
  /// Op::PoseRead: the pose the runtime holds for the panel, in the panel space of
  /// set_placement. Meaningful when ok; !ok says why the panel could not be read.
  Pose pose{{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
  /// The runtime's words when !ok.
  std::string error;
};

}  // namespace qar_qt_streaming::seam

#endif  // QAR_QT_STREAMING__SEAM__PANEL_OP_RESULT_HPP_
