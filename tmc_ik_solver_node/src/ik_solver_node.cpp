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

#include "ik_solver_node.hpp"

#include <algorithm>
#include <memory>
#include <string>

#include <tf2_eigen/tf2_eigen.hpp>

#include <tmc_manipulation_types_bridge/manipulation_msg_convertor.hpp>
#include <tmc_utils/parameters.hpp>

namespace tmc_ik_solver_node {

IkSolverNode::IkSolverNode(const rclcpp::NodeOptions& options)
    : Node("ik_solver_node", options),
      ik_solver_loader_("tmc_ik_solver_node", "tmc_ik_solver_node::IIkSolverPlugin") {
  const auto robot_description = tmc_utils::GetParameter<std::string>(this, "robot_description", "");
  if (robot_description.empty()) {
    RCLCPP_FATAL(this->get_logger(), "Parameter robot_description isn't set.");
    exit(EXIT_FAILURE);
  }
  const auto robot_collision_pair = tmc_utils::GetParameter<std::string>(this, "robot_collision_pair", "");
  if (robot_collision_pair.empty()) {
    RCLCPP_FATAL(this->get_logger(), "Parameter robot_collision_pair isn't set.");
    exit(EXIT_FAILURE);
  }
  collision_detector_ = std::make_shared<tmc_robot_collision_detector::RobotCollisionDetector>(
      robot_description, robot_collision_pair, "ODE");

  service_server_ = this->create_service<tmc_manipulation_msgs::srv::SolveIkWithCollision>(
      "~/solve_ik_with_collision",
      std::bind(&IkSolverNode::ServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void IkSolverNode::ServiceCallback(const std::shared_ptr<tmc_manipulation_msgs::srv::SolveIkWithCollision::Request> req,
                                   std::shared_ptr<tmc_manipulation_msgs::srv::SolveIkWithCollision::Response> res) {
  // shared_from_this cannot be used in the constructor, so initialization cannot be done in the constructor, what should be done?
  // Is it correct to make it a LifeCycleNode?
  if (!ik_solver_impl_) {
    const auto node = this->shared_from_this();
    const auto ik_plugin_type = tmc_utils::GetParameter<std::string>(node, "ik_plugin_type", "");
    if (ik_plugin_type.empty()) {
      RCLCPP_FATAL(this->get_logger(), "Parameter ik_plugin_type isn't set.");
      exit(EXIT_FAILURE);
    }

    ik_solver_impl_ = ik_solver_loader_.createSharedInstance(ik_plugin_type);
    if (!ik_solver_impl_->Init(node)) {
      RCLCPP_FATAL(this->get_logger(), "Fail to initialize %s.", ik_plugin_type.c_str());
      exit(EXIT_FAILURE);
    }
  }

  Eigen::Affine3d origin_to_hand_goal;
  tf2::fromMsg(req->origin_to_hand_goal, origin_to_hand_goal);

  tmc_manipulation_types::OccupancyGrid obstacle_map;
  tmc_manipulation_types_bridge::OccupancyGridMsgToOccupancyGrid(req->obstacle_map, obstacle_map);

  collision_detector_->DestroyAllOuterObject();
  for (const auto& collision_object : req->environment.collision_objects) {
    // No coordinate transformation is performed; it is assumed that coordinate transformation has already been done
    tmc_manipulation_types::OuterObjectParameters params;
    tmc_manipulation_types_bridge::CollisionObjectToOuterObjectParameters(collision_object, params);
    collision_detector_->CreateOuterObject(params);
  }

  tmc_manipulation_types::JointState initial_joint_state;
  tmc_manipulation_types_bridge::JointStateMsgToJointState(req->initial_joint_state, initial_joint_state);

  Eigen::Affine3d initial_origin_to_base;
  tf2::fromMsg(req->initial_origin_to_base, initial_origin_to_base);

  ik_solver_impl_->SolveIk(origin_to_hand_goal, obstacle_map, collision_detector_,
                           initial_joint_state, initial_origin_to_base, res->ik_results);
}

}  // namespace tmc_ik_solver_node

#include <rclcpp_components/register_node_macro.hpp>  // NOLINT

RCLCPP_COMPONENTS_REGISTER_NODE(tmc_ik_solver_node::IkSolverNode)
