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
#include <gtest/gtest.h>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <tmc_ik_solver_node/map_convolution.hpp>

namespace {
constexpr double kEpsilon = 1.0e-3;
}  // namespace

namespace tmc_ik_solver_node {

IkResult GenrateResult(double base_yaw, double joint_position) {
  IkResult result;
  result.base_yaw = base_yaw;
  result.joint_positions.resize(1);
  result.joint_positions << joint_position;
  return result;
}

// Create a group of IK solutions by inserting appropriate numbers so that [2][2][0] will be tested.
std::vector<std::vector<std::vector<IkResult>>> GenerateMap() {
  std::vector<std::vector<IkResult>> line(5,
                                          std::vector<IkResult>({GenrateResult(0.0, 0.0), GenrateResult(0.0, 0.0)}));
  std::vector<std::vector<std::vector<IkResult>>> map(5, line);

  map[2][2][0] = GenrateResult(2.0, 2.0);
  map[2][1][1] = GenrateResult(2.0, 2.0);
  map[2][3][0] = GenrateResult(2.0, 2.0);
  map[2][3][1] = GenrateResult(2.0, 2.0);
  map[2][4][0] = GenrateResult(2.0, 2.0);
  map[3][3][0] = GenrateResult(2.0, 2.0);
  map[1][1][0] = GenrateResult(1.0, 1.0);
  map[1][2][0] = GenrateResult(1.5, 2.0);
  map[1][3][0] = GenrateResult(2.0, 1.5);
  return map;
}

class MapConvolutionTestBase : public ::testing::Test {
 protected:
  MapConvolutionTestBase() : loader_("tmc_ik_solver_node", "tmc_ik_solver_node::IMapConvolution") {}
  void TearDown() override;

  std::shared_ptr<IMapConvolution> map_conv_;
  pluginlib::ClassLoader<IMapConvolution> loader_;
};

void MapConvolutionTestBase::TearDown() {
  map_conv_.reset();
}

class ManhattanDistanceMapConvolutionTest : public MapConvolutionTestBase {
 protected:
  ManhattanDistanceMapConvolutionTest() : MapConvolutionTestBase() {}
  void SetUp() override;
};

void ManhattanDistanceMapConvolutionTest::SetUp() {
  map_conv_ = loader_.createSharedInstance("tmc_ik_solver_node::ManhattanDistanceMapConvolution");
}

TEST_F(ManhattanDistanceMapConvolutionTest, GridDistance1) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.0);
  node->declare_parameter("convolution.grid_distance_threhsold", 1);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 3 * 3 * 2);
  EXPECT_NEAR(max_score, 1.0 * 4, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[8].score, 1.0 * 3, kEpsilon);
}

TEST_F(ManhattanDistanceMapConvolutionTest, GridDistance2) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.0);
  node->declare_parameter("convolution.grid_distance_threhsold", 2);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 1 * 1 * 2);
  EXPECT_NEAR(max_score, 1.0 * 3 + 0.5 * 8, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[0].score, 1.0 * 3 + 0.5 * 3, kEpsilon);
}

TEST_F(ManhattanDistanceMapConvolutionTest, JointDistance) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.5);
  node->declare_parameter("convolution.grid_distance_threhsold", 2);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 1 * 1 * 2);
  EXPECT_NEAR(max_score, 1.0 * 3 + 0.5 * 8, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[0].score, 1.0 * 3 + 0.5 * 4, kEpsilon);
}


class EuclideanDistanceMapConvolutionTest : public MapConvolutionTestBase {
 protected:
  EuclideanDistanceMapConvolutionTest() : MapConvolutionTestBase() {}
  void SetUp() override;
};

void EuclideanDistanceMapConvolutionTest::SetUp() {
  map_conv_ = loader_.createSharedInstance("tmc_ik_solver_node::EuclideanDistanceMapConvolution");
}

TEST_F(EuclideanDistanceMapConvolutionTest, GridDistance10) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.0);
  node->declare_parameter("convolution.grid_distance_threhsold", 1.0);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 3 * 3 * 2);
  EXPECT_NEAR(max_score, 1.0 * 4, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[8].score, 1.0 * 3, kEpsilon);
}

TEST_F(EuclideanDistanceMapConvolutionTest, GridDistance15) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.0);
  node->declare_parameter("convolution.grid_distance_threhsold", 1.5);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 3 * 3 * 2);
  EXPECT_NEAR(max_score, 1.0 * 4 + 1.0 / std::sqrt(2) * 4, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[8].score, 1.0 * 3 + 1.0 / std::sqrt(2) * 2, kEpsilon);
}

TEST_F(EuclideanDistanceMapConvolutionTest, GridDistance20) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.0);
  node->declare_parameter("convolution.grid_distance_threhsold", 2.0);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 1 * 1 * 2);
  EXPECT_NEAR(max_score, 1.0 * 3 + 1.0 / std::sqrt(2) * 4 + 0.5 * 4, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[0].score, 1.0 * 3 + 1.0 / std::sqrt(2) * 2 + 0.5 * 1, kEpsilon);
}

TEST_F(EuclideanDistanceMapConvolutionTest, JointDistance) {
  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("convolution.ik_result_joint_distance_threshold", 1.5);
  node->declare_parameter("convolution.grid_distance_threhsold", 1.5);
  map_conv_->Init(node);

  std::vector<IkResultWithScore> ik_results_with_score;
  const auto max_score = map_conv_->Run(GenerateMap(), ik_results_with_score);

  ASSERT_EQ(ik_results_with_score.size(), 3 * 3 * 2);
  EXPECT_NEAR(max_score, 1.0 * 4 + 1.0 / std::sqrt(2) * 4, kEpsilon);
  EXPECT_NEAR(ik_results_with_score[8].score, 1.0 * 3 + 1.0 / std::sqrt(2) * 3, kEpsilon);
}

}  // namespace tmc_ik_solver_node

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
