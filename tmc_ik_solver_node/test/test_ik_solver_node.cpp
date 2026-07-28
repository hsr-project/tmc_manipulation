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

#include <tmc_manipulation_tests/configs.hpp>

#include "../src/ik_solver_node.hpp"
#include "utils.hpp"

namespace tmc_ik_solver_node {

class IkSolverNodeTest : public ::testing::Test {
 protected:
  void SetUp() override;

  void SpinSome() {
    rclcpp::spin_some(client_node_);
    rclcpp::spin_some(server_node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  template <typename Response>
  bool WaitForFutureComplete(const Response& future) {
    const auto end_time = std::chrono::system_clock::now() + std::chrono::duration<double>(1.0);
    while (future.wait_for(std::chrono::microseconds(1)) == std::future_status::timeout) {
      SpinSome();
      if (std::chrono::system_clock::now() > end_time) {
        return false;
      }
    }
    return true;
  }

  std::shared_ptr<IkSolverNode> server_node_;

  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Client<tmc_manipulation_msgs::srv::SolveIkWithCollision>::SharedPtr service_client_;
};

void IkSolverNodeTest::SetUp() {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {
      rclcpp::Parameter("robot_description", tmc_manipulation_tests::stanford_manipulator::GetUrdf()),
      rclcpp::Parameter("robot_collision_pair", tmc_manipulation_tests::stanford_manipulator::GetCollisionConfig()),
      rclcpp::Parameter("ik_plugin_type", "tmc_ik_solver_node::IkSolverPluginMock"),
      rclcpp::Parameter("map_convolution_type", "tmc_ik_solver_node::ManhattanDistanceMapConvolution")};
  server_node_ = std::make_shared<IkSolverNode>(options);

  client_node_ = rclcpp::Node::make_shared("client");
  service_client_ = client_node_->create_client<tmc_manipulation_msgs::srv::SolveIkWithCollision>(
      "ik_solver_node/solve_ik_with_collision");

  while (!service_client_->wait_for_service(std::chrono::milliseconds(10))) {
    SpinSome();
  }
}

TEST_F(IkSolverNodeTest, NoObstacle) {
  auto request = std::make_shared<tmc_manipulation_msgs::srv::SolveIkWithCollision::Request>();

  auto future_response = service_client_->async_send_request(request);
  WaitForFutureComplete(future_response.future);
  const auto response = future_response.get();

  // Same result as test_ik_solver_plugin.cpp
  EXPECT_EQ(response->ik_results.size(), 4 * 2);
  for (const auto& result : response->ik_results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(response->ik_results, 0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(response->ik_results, 0.05, -0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(response->ik_results, -0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(response->ik_results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverNodeTest, Obstacle2D) {
  auto request = std::make_shared<tmc_manipulation_msgs::srv::SolveIkWithCollision::Request>();
  request->obstacle_map.info.resolution = 0.05;
  request->obstacle_map.info.origin.position.x = 0.03;
  request->obstacle_map.info.origin.position.y = 0.03;
  request->obstacle_map.info.width = 4;
  request->obstacle_map.info.height = 4;
  for (auto i = 0u; i < request->obstacle_map.info.width * request->obstacle_map.info.height; ++i) {
    request->obstacle_map.data.push_back(100);
  }

  auto future_response = service_client_->async_send_request(request);
  WaitForFutureComplete(future_response.future);
  const auto response = future_response.get();

  // Same result as test_ik_solver_plugin.cpp
  EXPECT_EQ(response->ik_results.size(), 3 * 2);
  for (const auto& result : response->ik_results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(response->ik_results, 0.05, -0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(response->ik_results, -0.05, 0.05).size(), 2u);
  EXPECT_EQ(ExtractReulsts(response->ik_results, -0.05, -0.05).size(), 2u);
}

TEST_F(IkSolverNodeTest, Obstacle3D) {
  auto request = std::make_shared<tmc_manipulation_msgs::srv::SolveIkWithCollision::Request>();
  request->environment.collision_objects.resize(1);
  request->environment.collision_objects[0].id = "box";
  request->environment.collision_objects[0].primitives.resize(1);
  request->environment.collision_objects[0].primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  request->environment.collision_objects[0].primitives[0].dimensions = {0.1, 0.1, 0.1};
  request->environment.collision_objects[0].primitive_poses.resize(1);
  request->environment.collision_objects[0].primitive_poses[0].position.x = 0.05;
  request->environment.collision_objects[0].primitive_poses[0].position.y = 0.05;
  request->environment.collision_objects[0].primitive_poses[0].position.z = 0.5;

  auto future_response = service_client_->async_send_request(request);
  WaitForFutureComplete(future_response.future);
  const auto response = future_response.get();

  // Same result as test_ik_solver_plugin.cpp
  EXPECT_EQ(response->ik_results.size(), 1 * 2);
  for (const auto& result : response->ik_results) {
    EXPECT_EQ(result.joint_names, kJointNames);
    ASSERT_EQ(result.joint_positions.size(), kJointNames.size());
    for (auto i = 0u; i < kJointNames.size(); ++i) {
      EXPECT_DOUBLE_EQ(result.joint_positions[i], 1.57);
    }
  }
  EXPECT_EQ(ExtractReulsts(response->ik_results, -0.05, -0.05).size(), 2u);
}

}  // namespace tmc_ik_solver_node

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
