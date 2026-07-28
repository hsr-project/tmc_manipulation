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
/// @brief    Stub header for testing the action server
/// @author   Atsushi Tsutsumi
#ifndef TMC_SAFE_POSE_CHANGER_ACTION_SERVER_STUB_HPP_
#define TMC_SAFE_POSE_CHANGER_ACTION_SERVER_STUB_HPP_
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <tmc_planning_msgs/srv/plan_with_joint_goals.hpp>
#include <tmc_utils/parameters.hpp>

namespace tmc_safe_pose_changer {

// Stub for the trajectory following action server
class ActionServerStub {
 public:
  using Ptr = std::shared_ptr<ActionServerStub>;

  // Constructor
  ActionServerStub(const rclcpp::Node::SharedPtr& node,
                   const std::string& controller,
                   const std::vector<std::string>& joints);
  // Destructor
  ~ActionServerStub() {}

  // Accessor for the last thrown trajectory
  trajectory_msgs::msg::JointTrajectory last_trajectory() const { return last_trajectory_; }

  // Set success flag
  void set_is_success(bool is_success) { is_success_ = is_success; }

  // Accessor for the call flag
  bool is_called() { return is_called_; }

  // Accessor for the call flag
  bool is_cancel() { return is_cancel_; }

  rclcpp_action::GoalResponse GoalCallback(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Goal> goal);

  rclcpp_action::CancelResponse CancelCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle);

  void AcceptedCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle);

  void Execute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle);

 private:
  // Action server
  rclcpp_action::Server<control_msgs::action::FollowJointTrajectory>::SharedPtr action_server_;
  rclcpp::Node::SharedPtr node_;

  // Last thrown trajectory
  trajectory_msgs::msg::JointTrajectory last_trajectory_;
  // Success flag
  bool is_success_;
  // Call flag
  bool is_called_;
  // Cancel flag
  bool is_cancel_;
};
}  // namespace tmc_safe_pose_changer

#endif  // TMC_SAFE_POSE_CHANGER_ACTION_SERVER_STUB_HPP_
