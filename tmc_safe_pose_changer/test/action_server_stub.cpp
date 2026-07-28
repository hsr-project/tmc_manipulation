/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/
/// @brief    Stub for testing the action server
/// @author   Atsushi Tsutsumi
#include <memory>
#include <string>
#include <vector>

#include "action_server_stub.hpp"

namespace tmc_safe_pose_changer {

// Constructor
ActionServerStub::ActionServerStub(const rclcpp::Node::SharedPtr& node,
                                   const std::string& controller,
                                   const std::vector<std::string>& joints)
    : is_success_(true), is_called_(false) {
  node_ = node;
  action_server_ = rclcpp_action::create_server<control_msgs::action::FollowJointTrajectory>(
      node, controller, std::bind(&ActionServerStub::GoalCallback, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ActionServerStub::CancelCallback, this, std::placeholders::_1),
      std::bind(&ActionServerStub::AcceptedCallback, this, std::placeholders::_1));
}

rclcpp_action::GoalResponse ActionServerStub::GoalCallback(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Goal> goal) {
  (void)uuid;
  last_trajectory_ = goal->trajectory;
  is_cancel_ = false;

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ActionServerStub::CancelCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
  RCLCPP_INFO(node_->get_logger(), "Received request to cancel goal");
  (void)goal_handle;
  is_called_ = true;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ActionServerStub::AcceptedCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
  // this needs to return quickly to avoid blocking the executor, so spin up a new thread
  std::thread{ std::bind(&ActionServerStub::Execute, this, std::placeholders::_1), goal_handle }.detach();
}

void ActionServerStub::Execute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
  auto result = std::make_shared<control_msgs::action::FollowJointTrajectory::Result>();

  if (!is_success_) {
    goal_handle->abort(result);
    return;
  }

  if (is_cancel_) {
    goal_handle->canceled(result);
    is_success_ = false;
    is_cancel_ = true;
    return;
  }

  // Make the action successful.
  goal_handle->succeed(result);
  return;
}

}  // end namespace tmc_safe_pose_changer
