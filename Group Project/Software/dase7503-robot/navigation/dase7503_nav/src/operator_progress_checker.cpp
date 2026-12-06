// Copyright 2026 DASE7503 Group. SPDX-License-Identifier: Apache-2.0
#include "nav2_core/progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace dase7503_nav
{
// Deliberately no elapsed-time/no-progress abort in an attended operator test.
// This does not change footprint collision checks, goals, or motor watchdogs.
class OperatorProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &,
    const std::string &) override {}
  bool check(geometry_msgs::msg::PoseStamped &) override {return true;}
  void reset() override {}
};
}  // namespace dase7503_nav

PLUGINLIB_EXPORT_CLASS(dase7503_nav::OperatorProgressChecker, nav2_core::ProgressChecker)
