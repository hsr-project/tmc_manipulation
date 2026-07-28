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

#include <tmc_ik_solver_node/ik_solver_plugin.hpp>

#include "utils.hpp"

namespace tmc_ik_solver_node {

// For automatic testing with the Stanford manipulator, same as test_ik_solver_plugin.cpp
class IkSolverPluginMock : public IkSolverPluginRobustToBasePositionError {
 protected:
  // Calculate the range of possible cart positions based on the target end-effector position/orientation
  bool CalculateBaseCandidateMapSize(__attribute__((unused)) const Eigen::Affine3d& origin_to_hand_goal,
                                     std::array<double, 2>& center_out,
                                     std::array<double, 2>& radius_range_out) const override {
    center_out = kCenter;
    radius_range_out = {kRadius, kRadius};
    return true;
  }

  // Solve the IK based on the target end-effector position/orientation and cart position
  void SolveIkImpl(__attribute__((unused)) const Eigen::Affine3d& origin_to_hand_goal,
                   __attribute__((unused)) const tmc_manipulation_types::JointState& initial_joint_state,
                   __attribute__((unused)) const Eigen::Affine3d& initial_origin_to_base,
                   double base_pos_x,
                   double base_pos_y,
                   std::vector<IkResult>& results_out) override {
    IkResult res(base_pos_x, base_pos_y);
    res.joint_positions.resize(6);
    res.joint_positions.fill(1.57);
    results_out = {res, res};
  }

  // Return the joint names
  std::vector<std::string> GetJointNames() const override {
    return kJointNames;
  }
};

}  // namespace tmc_ik_solver_node

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(tmc_ik_solver_node::IkSolverPluginMock,
                       tmc_ik_solver_node::IIkSolverPlugin)
