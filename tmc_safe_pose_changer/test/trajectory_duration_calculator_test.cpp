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

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "../src/trajectory_duration_calculator.hpp"

namespace {

tmc_safe_pose_changer::JointLimits::Ptr GenerateJointLimits(const rclcpp::Node::SharedPtr& node) {
  node->declare_parameter("joint1.velocity", 1.0);
  node->declare_parameter("joint1.acceleration", 1.0);
  node->declare_parameter("joint2.velocity", 2.0);
  node->declare_parameter("joint2.acceleration", 2.0);
  return std::make_shared<tmc_safe_pose_changer::JointLimits>(node.get());
}

void ValidateTrajectory(const trajectory_msgs::msg::JointTrajectory& trajectory,
                        size_t expected_num_points,
                        double expected_duration) {
  EXPECT_EQ(trajectory.points.size(), expected_num_points);
  // Rough calculation, so it's loose
  EXPECT_NEAR(rclcpp::Duration(trajectory.points.back().time_from_start).seconds(), expected_duration, 0.1);
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    double prev_time = rclcpp::Duration(trajectory.points[i - 1].time_from_start).seconds();
    double curr_time = rclcpp::Duration(trajectory.points[i].time_from_start).seconds();
    EXPECT_GT(curr_time, prev_time);
  }
}

}  // namespace

namespace tmc_safe_pose_changer {

TEST(TrajectoryDurationCalculatorTest, SingleJoint) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  trajectory_msgs::msg::JointTrajectory trajectory_in;
  trajectory_in.joint_names = {"joint1"};
  trajectory_in.points.resize(4);
  trajectory_in.points[0].positions = {0.0};
  trajectory_in.points[1].positions = {0.1};
  trajectory_in.points[2].positions = {0.2};
  trajectory_in.points[3].positions = {0.3};

  trajectory_msgs::msg::JointTrajectory trajectory_out;
  EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
  ValidateTrajectory(trajectory_out, 3, 1.11);
}

TEST(TrajectoryDurationCalculatorTest, MultiJoint) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  {
    // joint_1 constraint
    trajectory_msgs::msg::JointTrajectory trajectory_in;
    trajectory_in.joint_names = {"joint1", "joint2"};
    trajectory_in.points.resize(4);
    trajectory_in.points[0].positions = {0.0, 0.0};
    trajectory_in.points[1].positions = {0.1, 0.1};
    trajectory_in.points[2].positions = {0.2, 0.2};
    trajectory_in.points[3].positions = {0.3, 0.3};

    trajectory_msgs::msg::JointTrajectory trajectory_out;
    EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
    ValidateTrajectory(trajectory_out, 3, 1.11);
  }
  {
    // joint_2 constraint
    trajectory_msgs::msg::JointTrajectory trajectory_in;
    trajectory_in.joint_names = {"joint1", "joint2"};
    trajectory_in.points.resize(4);
    trajectory_in.points[0].positions = {0.0, 0.0};
    trajectory_in.points[1].positions = {0.01, 0.1};
    trajectory_in.points[2].positions = {0.02, 0.2};
    trajectory_in.points[3].positions = {0.03, 0.3};

    joint_limits->SetRatio(0.5, 0.5);

    trajectory_msgs::msg::JointTrajectory trajectory_out;
    EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
    ValidateTrajectory(trajectory_out, 3, 1.11);
  }
}

TEST(TrajectoryDurationCalculatorTest, TwoPointTrajectory) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  trajectory_msgs::msg::JointTrajectory trajectory_in;
  trajectory_in.joint_names = {"joint1"};
  trajectory_in.points.resize(2);
  trajectory_in.points[0].positions = {0.0};
  trajectory_in.points[1].positions = {0.1};

  trajectory_msgs::msg::JointTrajectory trajectory_out;
  EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
  ValidateTrajectory(trajectory_out, 1, 0.63);
}

TEST(TrajectoryDurationCalculatorTest, TrapezoidalProfile) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  trajectory_msgs::msg::JointTrajectory trajectory_in;
  trajectory_in.joint_names = {"joint1"};
  trajectory_in.points.resize(3);
  trajectory_in.points[0].positions = {0.0};
  trajectory_in.points[1].positions = {2.0};
  trajectory_in.points[2].positions = {4.0};

  trajectory_msgs::msg::JointTrajectory trajectory_out;
  EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
  ValidateTrajectory(trajectory_out, 2, 5.00);
}

TEST(TrajectoryDurationCalculatorTest, TurnedProfile) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  trajectory_msgs::msg::JointTrajectory trajectory_in;
  trajectory_in.joint_names = {"joint1"};
  trajectory_in.points.resize(5);
  trajectory_in.points[0].positions = {0.0};
  trajectory_in.points[1].positions = {1.0};
  trajectory_in.points[2].positions = {2.0};
  trajectory_in.points[3].positions = {1.0};
  trajectory_in.points[4].positions = {0.0};

  trajectory_msgs::msg::JointTrajectory trajectory_out;
  EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
  ValidateTrajectory(trajectory_out, 4, 6.00);
}

TEST(TrajectoryDurationCalculatorTest, DecreasingProfile) {
  const auto node = rclcpp::Node::make_shared("test_node");
  auto joint_limits = GenerateJointLimits(node);

  trajectory_msgs::msg::JointTrajectory trajectory_in;
  trajectory_in.joint_names = {"joint1"};
  trajectory_in.points.resize(3);
  trajectory_in.points[0].positions = {4.0};
  trajectory_in.points[1].positions = {2.0};
  trajectory_in.points[2].positions = {0.0};

  trajectory_msgs::msg::JointTrajectory trajectory_out;
  EXPECT_TRUE(CalculateDuration(trajectory_in, joint_limits, trajectory_out));
  ValidateTrajectory(trajectory_out, 2, 5.00);
}

}  // namespace tmc_safe_pose_changer

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  return RUN_ALL_TESTS();
}
