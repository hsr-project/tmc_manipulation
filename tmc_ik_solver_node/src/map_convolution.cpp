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

#include <tmc_ik_solver_node/map_convolution.hpp>

#include <cmath>

#include <tmc_utils/parameters.hpp>

namespace tmc_ik_solver_node {

// Initialization
void MapConvolutionBase::Init(const rclcpp::Node::SharedPtr& node) {
  joint_threshold_ = tmc_utils::GetParameter(node, "convolution.ik_result_joint_distance_threshold", 1.0);
  joint_threshold_ = joint_threshold_ * joint_threshold_;
}

// Setting weights
void MapConvolutionBase::SetNeighbors(const std::vector<Neighbors>& neighnors) {
  neighbors_ = neighnors;

  map_reducing_ = 0;
  for (const auto& neighbor : neighbors_) {
    map_reducing_ = std::max(map_reducing_, static_cast<uint32_t>(std::abs(neighbor.x)));
    map_reducing_ = std::max(map_reducing_, static_cast<uint32_t>(std::abs(neighbor.y)));
  }
}

// Evaluate the IK solution group for each cart position, the return value is the maximum evaluation value
double MapConvolutionBase::Run(
    const std::vector<std::vector<std::vector<IkResult>>>& ik_results_map,
    std::vector<IkResultWithScore>& ik_results_with_score_out) const {
  double max_score = -0.0;
  for (auto x_i = map_reducing_; x_i < ik_results_map.size() - map_reducing_; ++x_i) {
    for (auto y_i = map_reducing_; y_i < ik_results_map[x_i].size() - map_reducing_; ++y_i) {
      for (const auto& ik_result : ik_results_map[x_i][y_i]) {
        auto ik_result_with_score = IkResultWithScore(ik_result);
        for (const auto& neighbor : neighbors_) {
          for (const auto& neighbor_result : ik_results_map[x_i + neighbor.x][y_i + neighbor.y]) {
            double sum = (ik_result_with_score.joint_positions - neighbor_result.joint_positions).array().pow(2.0).sum();  // NOLINT
            sum += std::pow(ik_result_with_score.base_yaw - neighbor_result.base_yaw, 2);
            if (sum < joint_threshold_) {
              ik_result_with_score.score += neighbor.weight;
              break;
            }
          }
        }
        max_score = std::max(max_score, ik_result_with_score.score);
        ik_results_with_score_out.emplace_back(ik_result_with_score);
      }
    }
  }
  return max_score;
}

// Initialization
void ManhattanDistanceMapConvolution::Init(const rclcpp::Node::SharedPtr& node) {
  MapConvolutionBase::Init(node);

  const auto distance_threshold = tmc_utils::GetParameter(node, "convolution.grid_distance_threhsold", 1);
  if (distance_threshold < 1) {
    RCLCPP_FATAL(node->get_logger(),
                 "grid_distance_threhsold for ManhattanDistanceMapConvolution must be greater than 1.");
    exit(EXIT_FAILURE);
  }

  std::vector<Neighbors> neighnors;
  for (int32_t distance = 1; distance <= distance_threshold; ++distance) {
    neighnors.emplace_back(Neighbors(-distance, 0, 1.0 / static_cast<double>(distance)));
    neighnors.emplace_back(Neighbors(distance, 0, 1.0 / static_cast<double>(distance)));
    for (int32_t x = -distance + 1; x < distance; ++x) {
      int32_t y_abs = distance - std::abs(x);
      neighnors.emplace_back(Neighbors(x, y_abs, 1.0 / static_cast<double>(distance)));
      neighnors.emplace_back(Neighbors(x, -y_abs, 1.0 / static_cast<double>(distance)));
    }
  }
  SetNeighbors(neighnors);
}

// Initialization
void EuclideanDistanceMapConvolution::Init(const rclcpp::Node::SharedPtr& node) {
  MapConvolutionBase::Init(node);

  const auto distance_threshold = tmc_utils::GetParameter(node, "convolution.grid_distance_threhsold", 1.0);
  if (distance_threshold < 1.0) {
    RCLCPP_FATAL(node->get_logger(),
                 "grid_distance_threhsold for EuclideanDistanceMapConvolution must be greater than 1.");
    exit(EXIT_FAILURE);
  }
  const auto distance_int_max = static_cast<int32_t>(std::ceil(distance_threshold));

  std::vector<Neighbors> neighnors;
  for (auto x = -distance_int_max; x <= distance_int_max; ++x) {
    for (auto y = -distance_int_max; y <= distance_int_max; ++y) {
      if (x == 0 && y == 0) {
        continue;
      }
      const auto distance = std::sqrt(x * x + y * y);
      if (distance <= distance_threshold) {
        neighnors.emplace_back(Neighbors(x, y, 1.0 / distance));
      }
    }
  }
  SetNeighbors(neighnors);
}

}  // namespace tmc_ik_solver_node

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(tmc_ik_solver_node::ManhattanDistanceMapConvolution,
                       tmc_ik_solver_node::IMapConvolution)
PLUGINLIB_EXPORT_CLASS(tmc_ik_solver_node::EuclideanDistanceMapConvolution,
                       tmc_ik_solver_node::IMapConvolution)
