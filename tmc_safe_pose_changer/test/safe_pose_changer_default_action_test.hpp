/*
Copyright (c) 2025 TOYOTA MOTOR CORPORATION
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
/// @brief    GoogleTest (Posture Change Node_Default Action) Header
/// @author   Atsushi Tsutsumi
#ifndef TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_DEFAULT_ACTION_TEST_HPP_
#define TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_DEFAULT_ACTION_TEST_HPP_
#include <memory>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <tmc_planning_msgs/srv/plan_with_joint_goals.hpp>

#include "action_server_stub.hpp"
#include "service_server_stub.hpp"

namespace tmc_safe_pose_changer {
class GoogleTestSafePoseChangerDefault : public ::testing::Test {
 public:
  GoogleTestSafePoseChangerDefault();
  virtual ~GoogleTestSafePoseChangerDefault();

 protected:
  void SetUp() override;
  void TearDown() override;

  rclcpp::Node::SharedPtr test_node_;
  rclcpp::Node::SharedPtr controller_node_;

  ActionServerStub::Ptr command_server_;
  std::shared_ptr<ServiceServerStub> service_server_;

  bool do_interrupt_;
  bool is_trajectory_sub_called_;
  bool is_service_success_;

  std::thread test_node_spinner_;
  std::thread controller_node_spinner_;

  /// Joint Posture
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;

  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_sub_;
  // Last Thrown Trajectory (For Publishing)
  trajectory_msgs::msg::JointTrajectory last_trajectory_;

  /// Publish Joint Posture for Testing
  void PublishJointState(const rclcpp::Time& stamp) const;

  /// Execute Callback Processing for Safe Joint Change
  void CallbackResponse(rclcpp::Client<tmc_manipulation_msgs::srv::SafeJointChange>::SharedFuture future);

  /// Inspect via Topic
  void ChangeJointState(const sensor_msgs::msg::JointState& joint_reference);

  /// Inspect via Service
  bool ChangeJointStateService(const sensor_msgs::msg::JointState& joint_reference);

  /// Set Joint
  void SetJointState(sensor_msgs::msg::JointState& joint_state_out);

  /// Execute Response to Thread Interrupt Flag
  bool Interrupt() const { return do_interrupt_; }

  /// Trajectory Flag
  bool CheckTrajectorySubCalled() { return is_trajectory_sub_called_; }

  /// Execute Callback Processing for Joint Trajectory
  void CallbackJointTrajectory(const trajectory_msgs::msg::JointTrajectory& msg);

 private:
  GoogleTestSafePoseChangerDefault(const GoogleTestSafePoseChangerDefault&);
  GoogleTestSafePoseChangerDefault& operator=(const GoogleTestSafePoseChangerDefault&);
};
}  // namespace tmc_safe_pose_changer


#endif  // TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_DEFAULT_ACTION_TEST_HPP_
