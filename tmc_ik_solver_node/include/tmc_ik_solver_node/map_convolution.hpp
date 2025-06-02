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
#ifndef TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_MAP_CONVOLUTION_HPP_
#define TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_MAP_CONVOLUTION_HPP_

#include <stdint.h>
#include <vector>
#include <Eigen/Core>

#include <rclcpp/rclcpp.hpp>

namespace tmc_ik_solver_node {

// IK solution for each cart position
struct IkResult {
  double base_pos_x;
  double base_pos_y;

  double base_yaw;
  Eigen::VectorXd joint_positions;

  IkResult() : base_pos_x(0.0), base_pos_y(0.0), base_yaw(0.0) {}
  IkResult(double _x, double _y) : base_pos_x(_x), base_pos_y(_y), base_yaw(0.0) {}
};

// IK solution for each cart position, with evaluation value
struct IkResultWithScore : public IkResult {
  double score;

  IkResultWithScore() : IkResult(), score(0.0) {}
  explicit IkResultWithScore(const IkResult& other) : IkResult(other), score(0.0) {}
};


// Interface class for calculating evaluation values of IK solutions using discrete IK solution groups for each cart position
class IMapConvolution {
 public:
  IMapConvolution() = default;
  virtual ~IMapConvolution() = default;

  // Initialization
  virtual void Init(const rclcpp::Node::SharedPtr& node) = 0;

  // Evaluates IK solution groups for each cart position, returns the maximum evaluation value
  virtual double Run(const std::vector<std::vector<std::vector<IkResult>>>& ik_results_map,
                     std::vector<IkResultWithScore>& ik_results_with_score_out) const = 0;
};

// Base class for calculating evaluation values of IK solutions using discrete IK solution groups for each cart position
class MapConvolutionBase : public IMapConvolution {
 public:
  MapConvolutionBase() = default;
  virtual ~MapConvolutionBase() = default;

  // Initialization
  void Init(const rclcpp::Node::SharedPtr& node) override;

  // Evaluates IK solution groups for each cart position, returns the maximum evaluation value
  double Run(const std::vector<std::vector<std::vector<IkResult>>>& ik_results_map,
             std::vector<IkResultWithScore>& convoluted_maps_out) const override;

 protected:
  // Weight according to positional relationship of discrete cart positions
  struct Neighbors {
    int32_t x;
    int32_t y;
    double weight;

    Neighbors(int32_t _x, int32_t _y, double _weight) : x(_x), y(_y), weight(_weight) {}
  };
  // Setting weight
  void SetNeighbors(const std::vector<Neighbors>& neighnors);

 private:
  std::vector<Neighbors> neighbors_;
  uint32_t map_reducing_;
  double joint_threshold_;
};

// Calculate evaluation value according to Manhattan distance of cart positions
class ManhattanDistanceMapConvolution : public MapConvolutionBase {
 public:
  ManhattanDistanceMapConvolution() = default;
  virtual ~ManhattanDistanceMapConvolution() = default;

  void Init(const rclcpp::Node::SharedPtr& node) override;
};

// Calculate evaluation value according to Euclidean distance of cart positions
class EuclideanDistanceMapConvolution : public MapConvolutionBase {
 public:
  EuclideanDistanceMapConvolution() = default;
  virtual ~EuclideanDistanceMapConvolution() = default;

  void Init(const rclcpp::Node::SharedPtr& node) override;
};

}  // namespace tmc_ik_solver_node
#endif  // TMC_IK_SOLVER_NODE_INCLUDE_TMC_IK_SOLVER_NODE_IK_SOLVER_NODE_HPP_
