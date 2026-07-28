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
/// @brief    GoogleTest(Posture Change Node_Default Action)
/// @author   Atsushi Tsutsumi
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>
#include <tmc_manipulation_msgs/srv/safe_joint_change.hpp>

#include "safe_pose_changer_default_action_test.hpp"


namespace {
/// Minimum positive double value
double const kEpcilon = std::numeric_limits<double>::epsilon();
/// Timeout for waiting for connection [sec]
double const kWaitForConnectionTimeout = 10.0;
/// Timeout for waiting to receive [sec]
double const kWaitForReceiveTimeout = 5.0;

/// Wait until a connection occurs
bool WaitForConnection(rclcpp::Node::SharedPtr node, std::function<uint32_t()> get_num_connections) {
  rclcpp::Time start = node->get_clock()->now();
  while (get_num_connections() == 0) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    if ((node->get_clock()->now().seconds() - start.seconds()) > kWaitForConnectionTimeout) {
      return false;
    }
  }
  return true;
}

/// Check if the service exists
bool CheckServiceAvailable(const std::shared_ptr<rclcpp::Node>& node,
                           const std::string& service_name,
                           double timeout) {
  rclcpp::Time start = node->get_clock()->now();
  while ((node->get_clock()->now().seconds() - start.seconds()) < timeout) {
    // Get the name and type of the service
    auto services_and_types = node->get_service_names_and_types();
    // Check all services to see if a service with the specified name exists
    for (const auto& service : services_and_types) {
      if (service.first == service_name) {
        return true;  // Service found
      }
    }
  }
  return false;  // Service not found
}

/// Perform parallel processing of spin
void SpinSomeThread(const rclcpp::Node::SharedPtr node, std::function<bool()> interrupt) {
  while (!interrupt()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

}  // end namespace

namespace tmc_safe_pose_changer {
GoogleTestSafePoseChangerDefault::GoogleTestSafePoseChangerDefault() : do_interrupt_(false) {
  test_node_ = rclcpp::Node::make_shared("test_client");

  controller_node_ = rclcpp::Node::make_shared("head_trajectory_controller");
  std::vector<std::string> command_joints(1, "head");

  controller_node_->declare_parameter("joints", command_joints);

  joint_state_pub_ = test_node_->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SystemDefaultsQoS());

  joint_trajectory_sub_ = controller_node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    "/head_trajectory_controller/joint_trajectory", rclcpp::QoS(1),
    std::bind(&GoogleTestSafePoseChangerDefault::CallbackJointTrajectory, this, std::placeholders::_1));

  std::function<bool()> interrupt = std::bind(&GoogleTestSafePoseChangerDefault::Interrupt, this);
  test_node_spinner_ = std::thread(std::bind(SpinSomeThread, test_node_, interrupt));
  controller_node_spinner_ = std::thread(std::bind(SpinSomeThread, controller_node_, interrupt));
}

GoogleTestSafePoseChangerDefault::~GoogleTestSafePoseChangerDefault() {
  do_interrupt_ = true;
  test_node_spinner_.join();
  controller_node_spinner_.join();
}

void GoogleTestSafePoseChangerDefault::SetUp() {
  std::vector<std::string> command_joints(1, "head");
  service_server_ = std::make_shared<ServiceServerStub>(test_node_);
  command_server_.reset(new ActionServerStub(controller_node_,
                        "/head_trajectory_controller/follow_joint_trajectory", command_joints));
  ASSERT_TRUE(CheckServiceAvailable(test_node_, "/plan_with_joint_goals", 1.0));
  ASSERT_TRUE(CheckServiceAvailable(test_node_, "/timeopt_filter_node/filter_trajectory", 1.0));

  // Wait until safe_pose_changer starts
  ASSERT_TRUE(WaitForConnection(
    test_node_, std::bind(&rclcpp::PublisherBase::get_subscription_count, joint_state_pub_)));
  ASSERT_TRUE(WaitForConnection(
    test_node_, std::bind(&rclcpp::SubscriptionBase::get_publisher_count, joint_trajectory_sub_)));
  ASSERT_TRUE(service_server_->change_joint_client_->wait_for_service(std::chrono::seconds(1)));
}

void GoogleTestSafePoseChangerDefault::TearDown() {}

/// Set dummy position and posture for testing
/// @param[out] joint_state : sensor_msgs::JointState
void GoogleTestSafePoseChangerDefault::SetJointState(sensor_msgs::msg::JointState& joint_state_out) {
  joint_state_out.header.stamp = test_node_->get_clock()->now();
  joint_state_out.header.frame_id = "";

  joint_state_out.name.clear();
  joint_state_out.position.clear();
  joint_state_out.velocity.clear();
  joint_state_out.effort.clear();

  joint_state_out.name.push_back("head");
  joint_state_out.position.push_back(1.0);
  joint_state_out.velocity.push_back(11.0);
  joint_state_out.effort.push_back(21.0);
}

/// Publish test joint posture
/// @param[in] stamp: Timestamp of the joint posture
void GoogleTestSafePoseChangerDefault::PublishJointState(const rclcpp::Time& stamp) const {
  sensor_msgs::msg::JointState joint_state;
  joint_state.header.stamp = stamp;
  joint_state.header.frame_id = "";

  joint_state.name.push_back("head");
  joint_state.position.push_back(-0.1);
  joint_state.velocity.push_back(0.1);
  joint_state.effort.push_back(0.0);

  joint_state_pub_->publish(joint_state);
  std::this_thread::sleep_for(std::chrono::seconds(1));
}

void GoogleTestSafePoseChangerDefault::CallbackJointTrajectory(const trajectory_msgs::msg::JointTrajectory& msg) {
  if (msg.joint_names.size() == 0) {
    return;
  }
  last_trajectory_ = msg;
  is_trajectory_sub_called_ = true;
}

// Callback function: Process response from the service
void GoogleTestSafePoseChangerDefault::CallbackResponse(
    rclcpp::Client<tmc_manipulation_msgs::srv::SafeJointChange>::SharedFuture future) {
  try {
    auto response = future.get();  // Get the response
    if (response->success) {
      is_service_success_ = true;
    } else {
      is_service_success_ = false;
    }
  } catch (const std::exception& e) {
    is_service_success_ = false;
  }
}

/// Execute the target posture via the service
bool GoogleTestSafePoseChangerDefault::ChangeJointStateService(const sensor_msgs::msg::JointState& joint_reference) {
  auto request = std::make_shared<tmc_manipulation_msgs::srv::SafeJointChange::Request>();
  request->ref_joint_state = joint_reference;

  EXPECT_TRUE(service_server_->change_joint_client_->wait_for_service(std::chrono::seconds(1)));

  auto result = service_server_->change_joint_client_->async_send_request(
    request, std::bind(&GoogleTestSafePoseChangerDefault::CallbackResponse, this, std::placeholders::_1));

  // Wait to receive
  is_service_success_ = false;
  double start_time = test_node_->get_clock()->now().seconds();
  while ((test_node_->get_clock()->now().seconds() - start_time) < kWaitForReceiveTimeout) {
    if (is_service_success_) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  return false;
}

/// Confirm service-based posture transition failure when the current posture is not output
TEST_F(GoogleTestSafePoseChangerDefault, TestChangeStateServiceJointStateTimeout) {
  sensor_msgs::msg::JointState joint_reference = sensor_msgs::msg::JointState();
  SetJointState(joint_reference);
  double expected_value = 0.2;
  joint_reference.position[0] = expected_value;
  EXPECT_FALSE(ChangeJointStateService(joint_reference));
}

/// Confirm service-based posture transition
TEST_F(GoogleTestSafePoseChangerDefault, TestChangeStateService) {
  sensor_msgs::msg::JointState joint_reference = sensor_msgs::msg::JointState();
  SetJointState(joint_reference);
  double expected_value = 0.2;
  joint_reference.position[0] = expected_value;
  PublishJointState(test_node_->get_clock()->now() + rclcpp::Duration(std::chrono::seconds(10)));
  std::this_thread::sleep_for(std::chrono::seconds(1));
  EXPECT_TRUE(ChangeJointStateService(joint_reference));
  EXPECT_NEAR(expected_value, command_server_->last_trajectory().points.back().positions[0], kEpcilon);
}

/// Confirm service-based posture transition failure
TEST_F(GoogleTestSafePoseChangerDefault, TestChangeStateServicePlanFailed) {
  sensor_msgs::msg::JointState joint_reference = sensor_msgs::msg::JointState();
  SetJointState(joint_reference);
  service_server_->planner_server_->set_is_success(false);
  double expected_value = -0.5;
  joint_reference.position[0] = expected_value;
  PublishJointState(test_node_->get_clock()->now() + rclcpp::Duration(std::chrono::seconds(10)));
  EXPECT_FALSE(ChangeJointStateService(joint_reference));
}

/// Confirm service-based posture transition failure
TEST_F(GoogleTestSafePoseChangerDefault, TestChangeStateServiceActionFailed) {
  sensor_msgs::msg::JointState joint_reference = sensor_msgs::msg::JointState();
  SetJointState(joint_reference);
  command_server_->set_is_success(false);
  double expected_value = -0.5;
  joint_reference.position[0] = expected_value;
  PublishJointState(test_node_->get_clock()->now() + rclcpp::Duration(std::chrono::seconds(10)));
  EXPECT_FALSE(ChangeJointStateService(joint_reference));
}
}  // end namespace tmc_safe_pose_changer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
