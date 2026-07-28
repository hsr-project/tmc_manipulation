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
///
/// service_server_stub.cpp
///
///
#ifndef TMC_SAFE_POSE_CHANGER_SERVICE_SERVER_STUB_HPP_
#define TMC_SAFE_POSE_CHANGER_SERVICE_SERVER_STUB_HPP_
#include <memory>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <tmc_manipulation_msgs/srv/filter_joint_trajectory.hpp>
#include <tmc_manipulation_msgs/srv/safe_joint_change.hpp>
#include <tmc_planning_msgs/srv/plan_with_joint_goals.hpp>

namespace tmc_safe_pose_changer {

class PlannerServiceStub {
 public:
  explicit PlannerServiceStub(const rclcpp::Node::SharedPtr& node) : is_success_(true) {
    server_ = node->create_service<tmc_planning_msgs::srv::PlanWithJointGoals>(
        "plan_with_joint_goals",
        std::bind(&PlannerServiceStub::Callback, this, std::placeholders::_1, std::placeholders::_2));
  }

  sensor_msgs::msg::JointState input_initial_state() const { return input_initial_state_; }
  moveit_msgs::msg::PlanningSceneWorld input_environment() const { return input_environment_; }
  void set_is_success(bool is_success) { is_success_ = is_success; }

 private:
  rclcpp::Service<tmc_planning_msgs::srv::PlanWithJointGoals>::SharedPtr server_;

  bool is_success_;
  sensor_msgs::msg::JointState input_initial_state_;
  moveit_msgs::msg::PlanningSceneWorld input_environment_;

  void Callback(const tmc_planning_msgs::srv::PlanWithJointGoals::Request::SharedPtr req,
                tmc_planning_msgs::srv::PlanWithJointGoals::Response::SharedPtr res) {
    input_initial_state_ = req->initial_joint_state;
    input_environment_ = req->environment_before_planning;
    if (is_success_ && !req->goal_joint_states.empty() &&
        (req->goal_joint_states[0].position.size() == req->use_joints.size())) {
      res->solution.joint_names = req->use_joints;
      res->solution.points.resize(2);
      // Ideally, it should be extracted from initial_joint_state, but since it is set to 0, just match the size and insert 0
      res->solution.points[0].positions.resize(req->use_joints.size(), 0.0);
      res->solution.points[0].velocities.resize(req->use_joints.size(), 0.0);
      res->solution.points[0].accelerations.resize(req->use_joints.size(), 0.0);
      res->solution.points[1].positions = req->goal_joint_states[0].position;
      res->solution.points[1].velocities.resize(req->use_joints.size(), 0.0);
      res->solution.points[1].accelerations.resize(req->use_joints.size(), 0.0);
      res->error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
    }
  }
};

class FilterServiceStub {
 public:
  explicit FilterServiceStub(const rclcpp::Node::SharedPtr& node) : is_success_(true), clock_(node->get_clock()) {
    node->declare_parameter<double>("velocity_ratio", 0.8);
    node->declare_parameter<double>("acceleration_ratio", 0.9);

    handle_ = node->add_on_set_parameters_callback(
        std::bind(&FilterServiceStub::SetParameterCallback, this, std::placeholders::_1));

    server_ = node->create_service<tmc_manipulation_msgs::srv::FilterJointTrajectory>(
        "timeopt_filter_node/filter_trajectory",
        std::bind(&FilterServiceStub::Callback, this, std::placeholders::_1, std::placeholders::_2));
  }

  sensor_msgs::msg::JointState input_initial_state() const { return input_initial_state_; }
  void set_is_success(bool is_success) { is_success_ = is_success; }

  void ValidateVelocityAndAccelerationUpdate(double velocity_ratio, double acceleration_ratio) {
    ASSERT_EQ(velocity_update_stamp_and_values_.size(), 2);
    EXPECT_LT(std::get<0>(velocity_update_stamp_and_values_[0]), service_call_stamp_);
    EXPECT_LT(service_call_stamp_, std::get<0>(velocity_update_stamp_and_values_[1]));
    EXPECT_DOUBLE_EQ(std::get<1>(velocity_update_stamp_and_values_[0]), velocity_ratio);
    EXPECT_DOUBLE_EQ(std::get<1>(velocity_update_stamp_and_values_[1]), 0.8);

    ASSERT_EQ(acceleration_update_stamp_and_values_.size(), 2);
    EXPECT_LT(std::get<0>(acceleration_update_stamp_and_values_[0]), service_call_stamp_);
    EXPECT_LT(service_call_stamp_, std::get<0>(acceleration_update_stamp_and_values_[1]));
    EXPECT_DOUBLE_EQ(std::get<1>(acceleration_update_stamp_and_values_[0]), acceleration_ratio);
    EXPECT_DOUBLE_EQ(std::get<1>(acceleration_update_stamp_and_values_[1]), 0.9);
  }

 private:
  rclcpp::Service<tmc_manipulation_msgs::srv::FilterJointTrajectory>::SharedPtr server_;

  bool is_success_;
  sensor_msgs::msg::JointState input_initial_state_;

  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr handle_;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Time service_call_stamp_;
  std::vector<std::tuple<rclcpp::Time, double>> velocity_update_stamp_and_values_;
  std::vector<std::tuple<rclcpp::Time, double>> acceleration_update_stamp_and_values_;

  void Callback(const tmc_manipulation_msgs::srv::FilterJointTrajectory::Request::SharedPtr req,
                tmc_manipulation_msgs::srv::FilterJointTrajectory::Response::SharedPtr res) {
    service_call_stamp_ = clock_->now();
    input_initial_state_ = req->start_state.joint_state;
    if (is_success_ && req->trajectory.points.size() == 2) {
      res->trajectory = req->trajectory;
      res->trajectory.points[1].time_from_start.sec = 1;
      res->is_success = true;
    } else {
      res->is_success = false;
    }
  }

  rcl_interfaces::msg::SetParametersResult SetParameterCallback(const std::vector<rclcpp::Parameter>& params) {
    for (const auto& param : params) {
      if (param.get_name() == "velocity_ratio") {
        velocity_update_stamp_and_values_.emplace_back(clock_->now(), param.get_value<double>());
      }
      if (param.get_name() == "acceleration_ratio") {
        acceleration_update_stamp_and_values_.emplace_back(clock_->now(), param.get_value<double>());
      }
    }
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;
    return result;
  }
};

class ServiceServerStub {
 public:
  // Constructor
  explicit ServiceServerStub(const rclcpp::Node::SharedPtr& node);
  // Destructor
  ~ServiceServerStub() {}
  // Run
  void Run();

  rclcpp::Client<tmc_manipulation_msgs::srv::SafeJointChange>::SharedPtr change_joint_client_;
  std::shared_ptr<FilterServiceStub> filter_server_;
  std::shared_ptr<PlannerServiceStub> planner_server_;

 private:
  rclcpp::Node::SharedPtr node_;

  trajectory_msgs::msg::JointTrajectory MakeBeetleTrajectory(
    std::vector<tmc_planning_msgs::msg::JointPosition>& positions);
};

}  // namespace tmc_safe_pose_changer

#endif  // TMC_SAFE_POSE_CHANGER_SERVICE_SERVER_STUB_HPP_
