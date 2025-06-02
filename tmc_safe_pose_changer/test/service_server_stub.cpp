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
///
/// service_server_stub.cpp
///
///
#include <memory>
#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>
#include <tmc_manipulation_msgs/srv/filter_joint_trajectory.hpp>
#include <tmc_planning_msgs/srv/plan_with_hand_goals.hpp>

#include "service_server_stub.hpp"

namespace tmc_safe_pose_changer {

ServiceServerStub::ServiceServerStub(const rclcpp::Node::SharedPtr& node) {
  node_ = node;
  planner_server_ = std::make_shared<PlannerServiceStub>(node_);
  filter_server_ = std::make_shared<FilterServiceStub>(node_);
  change_joint_client_ = node_->create_client<tmc_manipulation_msgs::srv::SafeJointChange>("/change_joint");
}

trajectory_msgs::msg::JointTrajectory ServiceServerStub::MakeBeetleTrajectory(
    std::vector<tmc_planning_msgs::msg::JointPosition>& in_positions) {
  trajectory_msgs::msg::JointTrajectory joint_trajectory;
  joint_trajectory.joint_names.push_back("head");
  joint_trajectory.joint_names.push_back("arm");
  joint_trajectory.joint_names.push_back("wrist");

  for (int i = 0; i < 3; ++i) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = std::vector<double>(8, in_positions[0].position[0]);
    point.velocities = std::vector<double>(8, 0.0);
    point.accelerations = std::vector<double>(8, 0.0);
    point.time_from_start = rclcpp::Duration(std::chrono::seconds(1));
    joint_trajectory.points.push_back(point);
  }
  return joint_trajectory;
}
}  // namespace tmc_safe_pose_changer

