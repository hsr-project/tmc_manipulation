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
#ifndef TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_IK_SOLVER_NODE_HPP_
#define TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_IK_SOLVER_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <tmc_manipulation_msgs/msg/ik_result.hpp>
#include <tmc_manipulation_types/manipulation_types.hpp>
#include <tmc_robot_collision_detector/robot_collision_detector.hpp>

#include <tmc_ik_solver_node/map_convolution.hpp>

namespace tmc_ik_solver_node {

class IIkSolverPlugin {
 public:
  IIkSolverPlugin() = default;
  virtual ~IIkSolverPlugin() = default;

  virtual bool Init(const rclcpp::Node::SharedPtr& node) = 0;

  virtual void SolveIk(const Eigen::Affine3d& origin_to_hand_goal,
                       const tmc_manipulation_types::OccupancyGrid& obstacle_map,
                       const tmc_robot_collision_detector::RobotCollisionDetector::Ptr& collision_detector,
                       const tmc_manipulation_types::JointState& initial_joint_state,
                       const Eigen::Affine3d& initial_origin_to_base,
                       std::vector<tmc_manipulation_msgs::msg::IkResult>& results_out) = 0;
};

class IkSolverPluginRobustToBasePositionError : public IIkSolverPlugin {
 public:
  IkSolverPluginRobustToBasePositionError()
      : loader_("tmc_ik_solver_node", "tmc_ik_solver_node::IMapConvolution"),
        logger_(rclcpp::get_logger("")) {}
  virtual ~IkSolverPluginRobustToBasePositionError() = default;

  bool Init(const rclcpp::Node::SharedPtr& node) override;

  void SolveIk(const Eigen::Affine3d& origin_to_hand_goal,
               const tmc_manipulation_types::OccupancyGrid& obstacle_map,
               const tmc_robot_collision_detector::RobotCollisionDetector::Ptr& collision_detector,
               const tmc_manipulation_types::JointState& initial_joint_state,
               const Eigen::Affine3d& initial_origin_to_base,
               std::vector<tmc_manipulation_msgs::msg::IkResult>& results_out) override;

 protected:
  // Calculate the range of possible cart positions based on the target end-effector position/orientation
  virtual bool CalculateBaseCandidateMapSize(const Eigen::Affine3d& origin_to_hand_goal,
                                             std::array<double, 2>& center_out,
                                             std::array<double, 2>& radius_range_out) const = 0;

  // Solve the IK based on the target end-effector position/orientation and cart position
  virtual void SolveIkImpl(const Eigen::Affine3d& origin_to_hand_goal,
                           const tmc_manipulation_types::JointState& initial_joint_state,
                           const Eigen::Affine3d& initial_origin_to_base,
                           double base_pos_x,
                           double base_pos_y,
                           std::vector<IkResult>& results_out) = 0;

  // Return the joint names
  virtual std::vector<std::string> GetJointNames() const = 0;

 private:
  pluginlib::ClassLoader<IMapConvolution> loader_;
  std::shared_ptr<IMapConvolution> map_conv_;

  double grid_map_resolution_;
  rclcpp::Logger logger_;
};

}  // namespace tmc_ik_solver_node
#endif  // TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_IK_SOLVER_NODE_HPP_
