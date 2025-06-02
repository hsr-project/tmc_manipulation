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

#include <tmc_ik_solver_node/ik_solver_plugin.hpp>

#include <tmc_utils/parameters.hpp>

namespace {
bool IsInObstacle(double x, double y, const tmc_manipulation_types::OccupancyGrid& obstacle_map) {
  const Eigen::Affine3d origin_to_base = Eigen::Translation3d(x, y, 0.0) * Eigen::AngleAxisd::Identity();
  const Eigen::Affine3d map_to_base = obstacle_map.info.origin.inverse() * origin_to_base;
  const int32_t map_index_x = std::round(map_to_base.translation().x() / obstacle_map.info.resolution);
  const int32_t map_index_y = std::round(map_to_base.translation().y() / obstacle_map.info.resolution);
  if (0 <= map_index_x && map_index_x < static_cast<int32_t>(obstacle_map.info.width) &&
      0 <= map_index_y && map_index_y < static_cast<int32_t>(obstacle_map.info.height) &&
      obstacle_map.data[map_index_x + obstacle_map.info.width * map_index_y] > 0) {
    return true;
  } else {
    return false;
  }
}

void ExtractIkReulsts(const std::vector<tmc_ik_solver_node::IkResultWithScore>& input_results,
                      const std::vector<std::string>& joint_names,
                      double threshold,
                      std::vector<tmc_manipulation_msgs::msg::IkResult>& results_out) {
  for (const auto& input_result : input_results) {
    if (input_result.score < threshold) {
      continue;
    }
    tmc_manipulation_msgs::msg::IkResult msg;
    msg.joint_names = joint_names;
    msg.joint_positions.resize(input_result.joint_positions.size());
    Eigen::Map<Eigen::VectorXd> map_pos(&msg.joint_positions[0], msg.joint_positions.size());
    map_pos = input_result.joint_positions;
    msg.origin_to_base.position.x = input_result.base_pos_x;
    msg.origin_to_base.position.y = input_result.base_pos_y;
    msg.origin_to_base.orientation.z = std::sin(input_result.base_yaw / 2.0);
    msg.origin_to_base.orientation.w = std::cos(input_result.base_yaw / 2.0);
    results_out.emplace_back(msg);
  }
}

}  // namespace

namespace tmc_ik_solver_node {

bool IkSolverPluginRobustToBasePositionError::Init(const rclcpp::Node::SharedPtr& node) {
  const auto map_convolution_type = tmc_utils::GetParameter<std::string>(node, "map_convolution_type", "");
  if (map_convolution_type.empty()) {
    RCLCPP_FATAL(node->get_logger(), "Parameter map_convolution_type isn't set.");
    exit(EXIT_FAILURE);
  }
  map_conv_ = loader_.createSharedInstance(map_convolution_type);
  map_conv_->Init(node);

  grid_map_resolution_ = tmc_utils::GetParameter(node, "convolution.ik_base_resolution", 0.05);
  logger_ = node->get_logger();

  return true;
}

void IkSolverPluginRobustToBasePositionError::SolveIk(
    const Eigen::Affine3d& origin_to_hand_goal,
    const tmc_manipulation_types::OccupancyGrid& obstacle_map,
    const tmc_robot_collision_detector::RobotCollisionDetector::Ptr& collision_detector,
    const tmc_manipulation_types::JointState& initial_joint_state,
    const Eigen::Affine3d& initial_origin_to_base,
    std::vector<tmc_manipulation_msgs::msg::IkResult>& results_out) {
  std::array<double, 2> grid_map_center;
  std::array<double, 2> grid_map_radius_range;
  if (!CalculateBaseCandidateMapSize(origin_to_hand_goal, grid_map_center, grid_map_radius_range)) {
    RCLCPP_ERROR(logger_, "The area of the base position candidates cound not be calculated");
    return;
  }

  collision_detector->SetRobotNamedAngle(initial_joint_state);
  collision_detector->SetRobotTransform(initial_origin_to_base);

  const double min_distance = std::pow(std::max(grid_map_radius_range[0] - grid_map_resolution_, 0.0), 2.0);
  const double max_distance = std::pow(grid_map_radius_range[1] + grid_map_resolution_, 2.0);

  std::vector<std::vector<std::vector<IkResult>>> ik_results_map;
  for (double x = grid_map_center[0] - grid_map_radius_range[1];
           x <= grid_map_center[0] + grid_map_radius_range[1]; x += grid_map_resolution_) {
    std::vector<std::vector<IkResult>> ik_results_line;
    for (double y = grid_map_center[1] - grid_map_radius_range[1];
             y <= grid_map_center[1] + grid_map_radius_range[1]; y += grid_map_resolution_) {
      // There is no need to calculate regions that are unreachable by fully extending or retracting the arm
      const double distance = std::pow(x - grid_map_center[0], 2.0) + std::pow(y - grid_map_center[1], 2.0);
      if (distance < min_distance || distance > max_distance) {
        ik_results_line.emplace_back(std::vector<IkResult>());
        continue;
      }
      // There is no need to calculate if the obstacle map is impassable
      if (IsInObstacle(x, y, obstacle_map)) {
        ik_results_line.emplace_back(std::vector<IkResult>());
        continue;
      }
      // Solve IK
      std::vector<IkResult> ik_results;
      SolveIkImpl(origin_to_hand_goal, initial_joint_state, initial_origin_to_base, x, y, ik_results);
      // Remove IK solutions that result in collision
      std::vector<IkResult> collision_free_ik_results;
      for (const auto& ik_result : ik_results) {
        tmc_manipulation_types::JointState joint_state;
        joint_state.name = GetJointNames();
        joint_state.position = ik_result.joint_positions;
        collision_detector->SetRobotNamedAngle(joint_state);
        collision_detector->SetRobotTransform(
            Eigen::Translation3d(ik_result.base_pos_x, ik_result.base_pos_y, 0.0) *
            Eigen::AngleAxisd(ik_result.base_yaw, Eigen::Vector3d::UnitZ()));
        if (!collision_detector->CheckCollision()) {
          collision_free_ik_results.emplace_back(ik_result);
        }
      }
      ik_results_line.emplace_back(collision_free_ik_results);
    }
    ik_results_map.emplace_back(ik_results_line);
  }
  // Robustness calculation
  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_robustness = map_conv_->Run(ik_results_map, ik_results_with_score);

  // Extract the results
  ExtractIkReulsts(ik_results_with_score, GetJointNames(), max_robustness, results_out);
}

}  // namespace tmc_ik_solver_node
