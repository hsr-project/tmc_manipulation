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
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <tmc_manipulation_tests/configs.hpp>

#include <tmc_ik_solver_node/ik_solver_plugin.hpp>

#include "utils.hpp"

namespace tmc_ik_solver_node {

class IkSolverPluginRobustToBasePositionErrorMock : public IkSolverPluginRobustToBasePositionError {
 public:
  MOCK_CONST_METHOD3(CalculateBaseCandidateMapSize,
                     bool(const Eigen::Affine3d&, std::array<double, 2>&, std::array<double, 2>&));
  MOCK_CONST_METHOD0(GetJointNames, std::vector<std::string>());

  void ValidateBasePositionCandidates(uint32_t expected_num,
                                      const std::array<double, 2>& center,
                                      const std::array<double, 2>& radius_range);

 protected:
  // I don't use gmock because I want to set such detailed behavior.
  void SolveIkImpl(const Eigen::Affine3d& origin_to_hand_goal,
                   const tmc_manipulation_types::JointState& initial_joint_state,
                   const Eigen::Affine3d& initial_origin_to_base,
                   double base_pos_x,
                   double base_pos_y,
                   std::vector<IkResult>& results_out) override;

 private:
  Eigen::Affine3d origin_to_hand_goal_;
  std::vector<std::array<double, 2>> base_pos_seq_;
};

void IkSolverPluginRobustToBasePositionErrorMock::SolveIkImpl(
    const Eigen::Affine3d& origin_to_hand_goal,
    __attribute__((unused)) const tmc_manipulation_types::JointState& initial_joint_state,
    __attribute__((unused)) const Eigen::Affine3d& initial_origin_to_base,
    double base_pos_x,
    double base_pos_y,
    std::vector<IkResult>& results_out) {
  if (base_pos_seq_.empty()) {
    origin_to_hand_goal_ = origin_to_hand_goal;
  } else {
    EXPECT_DOUBLE_EQ(origin_to_hand_goal_.translation().x(), origin_to_hand_goal.translation().x());
  }
  base_pos_seq_.emplace_back(std::array<double, 2>({base_pos_x, base_pos_y}));

  IkResult res(base_pos_x, base_pos_y);
  res.joint_positions.resize(6);
  res.joint_positions.fill(1.57);
  results_out = {res, res};
}

void IkSolverPluginRobustToBasePositionErrorMock::ValidateBasePositionCandidates(
    uint32_t expected_num,
    const std::array<double, 2>& center,
    const std::array<double, 2>& radius_range) {
  EXPECT_EQ(base_pos_seq_.size(), expected_num);
  for (const auto& pos : base_pos_seq_) {
    const auto distance = std::sqrt(std::pow(center[0] - pos[0], 2) + std::pow(center[1] - pos[1], 2));
    EXPECT_GE(distance, radius_range[0]);
    EXPECT_LE(distance, radius_range[1]);
  }
}


class IkSolverPluginRobustToBasePositionErrorTest : public ::testing::Test {
 protected:
  void SetUp() override;

  IkSolverPluginRobustToBasePositionErrorMock plugin_;
  tmc_robot_collision_detector::RobotCollisionDetector::Ptr collision_detector_;
};

void IkSolverPluginRobustToBasePositionErrorTest::SetUp() {
  const auto robot_description = tmc_manipulation_tests::stanford_manipulator::GetUrdf();
  const auto robot_collision_pair = tmc_manipulation_tests::stanford_manipulator::GetCollisionConfig();
  collision_detector_ = std::make_shared<tmc_robot_collision_detector::RobotCollisionDetector>(
      robot_description, robot_collision_pair, "ODE");

  auto node = rclcpp::Node::make_shared("test");
  node->declare_parameter("map_convolution_type", "tmc_ik_solver_node::ManhattanDistanceMapConvolution");
  EXPECT_TRUE(plugin_.Init(node));
}

TEST_F(IkSolverPluginRobustToBasePositionErrorTest, NoObstacle) {
  // With this kCenter and kRadius, a 5*5 map is created, and the center is excluded from the calculation.
  Eigen::Affine3d origin_to_hand_goal;
  EXPECT_CALL(plugin_, CalculateBaseCandidateMapSize(::testing::_, ::testing::_, ::testing::_))
      .Times(1)
      .WillOnce(::testing::DoAll(::testing::SaveArg<0>(&origin_to_hand_goal),
                                 ::testing::SetArgReferee<1>(kCenter),
                                 ::testing::SetArgReferee<2>(std::array<double, 2>({kRadius, kRadius})),
                                 ::testing::Return(true)));
  EXPECT_CALL(plugin_, GetJointNames())
      .Times(::testing::AnyNumber())
      .WillRepeatedly(::testing::Return(kJointNames));

  std::vector<tmc_manipulation_msgs::msg::IkResult> results;
  plugin_.SolveIk(Eigen::Translation3d(1.0, 0.0, 0.0) * Eigen::AngleAxisd::Identity(),
                  tmc_manipulation_types::OccupancyGrid(),
                  collision_detector_,
                  tmc_manipulation_types::JointState(),
                  Eigen::Affine3d::Identity(),
                  results);

  EXPECT_DOUBLE_EQ(origin_to_hand_goal.translation().x(), 1.0);
  plugin_.ValidateBasePositionCandidates(24, kCenter, {kRadius - 0.05, kRadius + 0.05});
  // The cart position should be 4 locations of +-0.05 × 2 solutions.
  EXPECT_EQ(results.size(), 4 * 2);
  for (const auto& result : results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(results, 0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, 0.05, -0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, -0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverPluginRobustToBasePositionErrorTest, Obstacle2DAligned) {
  Eigen::Affine3d origin_to_hand_goal;
  EXPECT_CALL(plugin_, CalculateBaseCandidateMapSize(::testing::_, ::testing::_, ::testing::_))
      .Times(1)
      .WillOnce(::testing::DoAll(::testing::SaveArg<0>(&origin_to_hand_goal),
                                 ::testing::SetArgReferee<1>(kCenter),
                                 ::testing::SetArgReferee<2>(std::array<double, 2>({kRadius, kRadius})),
                                 ::testing::Return(true)));
  EXPECT_CALL(plugin_, GetJointNames())
      .Times(::testing::AnyNumber())
      .WillRepeatedly(::testing::Return(kJointNames));

  // Both positive parts of x and y are excluded from the calculation.
  auto obstacle_map = tmc_manipulation_types::OccupancyGrid();
  obstacle_map.info.resolution = 0.05;
  obstacle_map.info.origin = Eigen::Translation3d(0.03, 0.03, 0.0) * Eigen::AngleAxisd::Identity();
  obstacle_map.info.width = 4;
  obstacle_map.info.height = 4;
  for (auto i = 0u; i < obstacle_map.info.width * obstacle_map.info.height; ++i) {
    obstacle_map.data.push_back(100);
  }

  std::vector<tmc_manipulation_msgs::msg::IkResult> results;
  plugin_.SolveIk(Eigen::Translation3d(1.0, 0.0, 0.0) * Eigen::AngleAxisd::Identity(),
                  obstacle_map,
                  collision_detector_,
                  tmc_manipulation_types::JointState(),
                  Eigen::Affine3d::Identity(),
                  results);

  EXPECT_DOUBLE_EQ(origin_to_hand_goal.translation().x(), 1.0);
  plugin_.ValidateBasePositionCandidates(20, kCenter, {kRadius - 0.05, kRadius + 0.05});

  EXPECT_EQ(results.size(), 3 * 2);
  for (const auto& result : results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(results, 0.05, -0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, -0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverPluginRobustToBasePositionErrorTest, Obstacle2DRotatedAligned) {
  Eigen::Affine3d origin_to_hand_goal;
  EXPECT_CALL(plugin_, CalculateBaseCandidateMapSize(::testing::_, ::testing::_, ::testing::_))
      .Times(1)
      .WillOnce(::testing::DoAll(::testing::SaveArg<0>(&origin_to_hand_goal),
                                 ::testing::SetArgReferee<1>(kCenter),
                                 ::testing::SetArgReferee<2>(std::array<double, 2>({kRadius, kRadius})),
                                 ::testing::Return(true)));
  EXPECT_CALL(plugin_, GetJointNames())
      .Times(::testing::AnyNumber())
      .WillRepeatedly(::testing::Return(kJointNames));

  // Both positive parts of x and y are excluded from the calculation.
  auto obstacle_map = tmc_manipulation_types::OccupancyGrid();
  obstacle_map.info.resolution = 0.05;
  obstacle_map.info.origin =
      Eigen::Translation3d::Identity() * Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ());
  obstacle_map.info.width = 4;
  obstacle_map.info.height = 4;
  for (auto i = 0u; i < obstacle_map.info.width * obstacle_map.info.height; ++i) {
    obstacle_map.data.push_back(100);
  }

  std::vector<tmc_manipulation_msgs::msg::IkResult> results;
  plugin_.SolveIk(Eigen::Translation3d(1.0, 0.0, 0.0) * Eigen::AngleAxisd::Identity(),
                  obstacle_map,
                  collision_detector_,
                  tmc_manipulation_types::JointState(),
                  Eigen::Affine3d::Identity(),
                  results);

  EXPECT_DOUBLE_EQ(origin_to_hand_goal.translation().x(), 1.0);
  plugin_.ValidateBasePositionCandidates(16, kCenter, {kRadius - 0.05, kRadius + 0.05});

  EXPECT_EQ(results.size(), 2 * 2);
  for (const auto& result : results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(results, 0.05, -0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverPluginRobustToBasePositionErrorTest, Obstacle3D) {
  Eigen::Affine3d origin_to_hand_goal;
  EXPECT_CALL(plugin_, CalculateBaseCandidateMapSize(::testing::_, ::testing::_, ::testing::_))
      .Times(1)
      .WillOnce(::testing::DoAll(::testing::SaveArg<0>(&origin_to_hand_goal),
                                 ::testing::SetArgReferee<1>(kCenter),
                                 ::testing::SetArgReferee<2>(std::array<double, 2>({kRadius, kRadius})),
                                 ::testing::Return(true)));
  EXPECT_CALL(plugin_, GetJointNames())
      .Times(::testing::AnyNumber())
      .WillRepeatedly(::testing::Return(kJointNames));

  // Obstacles are arranged so that only -0.05, -0.05 remains.
  tmc_manipulation_types::OuterObjectParameters box;
  box.name.assign("box");
  box.origin_to_base.setIdentity();
  box.origin_to_base.translation() = Eigen::Vector3d(0.05, 0.05, 0.5);
  box.shape.resize(1);
  box.shape.at(0).type = tmc_manipulation_types::kBox;
  box.shape.at(0).dimensions = {0.1, 0.1, 0.1};
  box.base_to_child.push_back(Eigen::Affine3d::Identity());
  collision_detector_->CreateOuterObject(box);

  std::vector<tmc_manipulation_msgs::msg::IkResult> results;
  plugin_.SolveIk(Eigen::Translation3d(1.0, 0.0, 0.0) * Eigen::AngleAxisd::Identity(),
                  tmc_manipulation_types::OccupancyGrid(),
                  collision_detector_,
                  tmc_manipulation_types::JointState(),
                 Eigen::Affine3d::Identity(),
                  results);

  EXPECT_DOUBLE_EQ(origin_to_hand_goal.translation().x(), 1.0);
  plugin_.ValidateBasePositionCandidates(24, kCenter, {kRadius - 0.05, kRadius + 0.05});

  EXPECT_EQ(results.size(), 1 * 2);
  for (const auto& result : results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverPluginRobustToBasePositionErrorTest, CalculateBaseCandidateMapSizeFailure) {
  EXPECT_CALL(plugin_, CalculateBaseCandidateMapSize(::testing::_, ::testing::_, ::testing::_))
      .Times(1)
      .WillOnce(::testing::Return(false));
  EXPECT_CALL(plugin_, GetJointNames())
      .Times(0);

  std::vector<tmc_manipulation_msgs::msg::IkResult> results;
  plugin_.SolveIk(Eigen::Translation3d(1.0, 2.0, 3.0) * Eigen::AngleAxisd::Identity(),
                  tmc_manipulation_types::OccupancyGrid(),
                  collision_detector_,
                  tmc_manipulation_types::JointState(),
                  Eigen::Affine3d::Identity(),
                  results);
  EXPECT_TRUE(results.empty());
}

}  // namespace tmc_ik_solver_node

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
