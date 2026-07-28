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
#ifndef TMC_IK_SOLVER_NODE_SRC_IK_SOLVER_NODE_HPP_
#define TMC_IK_SOLVER_NODE_SRC_IK_SOLVER_NODE_HPP_

#include <memory>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <tmc_manipulation_msgs/srv/solve_ik_with_collision.hpp>
#include <tmc_robot_collision_detector/robot_collision_detector.hpp>

#include <tmc_ik_solver_node/ik_solver_plugin.hpp>


namespace tmc_ik_solver_node {

class IkSolverNode : public rclcpp::Node {
 public:
  IkSolverNode() : IkSolverNode(rclcpp::NodeOptions()) {}
  explicit IkSolverNode(const rclcpp::NodeOptions& options);

  virtual ~IkSolverNode() = default;

 private:
  rclcpp::Service<tmc_manipulation_msgs::srv::SolveIkWithCollision>::SharedPtr service_server_;
  void ServiceCallback(const std::shared_ptr<tmc_manipulation_msgs::srv::SolveIkWithCollision::Request> req,
                       std::shared_ptr<tmc_manipulation_msgs::srv::SolveIkWithCollision::Response> res);

  pluginlib::ClassLoader<IIkSolverPlugin> ik_solver_loader_;
  std::shared_ptr<IIkSolverPlugin> ik_solver_impl_;

  tmc_robot_collision_detector::RobotCollisionDetector::Ptr collision_detector_;
};

}  // namespace tmc_ik_solver_node
#endif  // TMC_IK_SOLVER_NODE_SRC_IK_SOLVER_NODE_HPP_
