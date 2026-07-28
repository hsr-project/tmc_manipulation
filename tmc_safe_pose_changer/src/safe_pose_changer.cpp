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

/// Posture Change Node
/// @author Ryuya Yamada
/// @note

#include "safe_pose_changer.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <tmc_utils/parameters.hpp>
#include <tmc_utils/qos.hpp>

namespace tmc_safe_pose_changer {

namespace {

/// Initialize JointTrajectoryPoint with current joint angles
/// @param [in] joint_names List of joint names to initialize
/// @param [in] joint_state Current joint angles
/// @param [in] filtered_trajectory Filtered joint angles
/// @param [out] output_trajectory Output JointTrajectoryPoint
void InitTrajectoryPoints(const std::vector<std::string>& joint_names,
                          const sensor_msgs::msg::JointState& joint_state,
                          const trajectory_msgs::msg::JointTrajectory& filtered_trajectory,
                          trajectory_msgs::msg::JointTrajectory& output_trajectory) {
  for (uint32_t i = 0; i < output_trajectory.points.size(); ++i) {
    output_trajectory.points[i].positions.resize(joint_names.size());
    output_trajectory.points[i].velocities.resize(joint_names.size());
    output_trajectory.points[i].accelerations.resize(joint_names.size());
    for (uint32_t j = 0; j < joint_names.size(); ++j) {
      for (uint32_t k = 0; k < joint_state.name.size(); ++k) {
        if (joint_state.name[k] == joint_names[j]) {
          output_trajectory.points[i].positions[j] = joint_state.position[k];
        }
      }
    }
    output_trajectory.points[i].time_from_start = filtered_trajectory.points[i].time_from_start;
  }
}

/// Update JointTrajectory data based on another JointTrajectory
/// @param [in] trajectory Reference JointTrajectory
/// @param [out] trajectory_out Updated JointTrajectory
/// @return true: Updated false: Not updated
bool UpdateJointTrajectory(const trajectory_msgs::msg::JointTrajectory& trajectory,
                           trajectory_msgs::msg::JointTrajectory& trajectory_out) {
  bool is_updated = false;
  for (uint32_t i = 0; i < trajectory.joint_names.size(); ++i) {
    for (uint32_t j = 0; j < trajectory_out.joint_names.size(); ++j) {
      if (trajectory.joint_names[i] == trajectory_out.joint_names[j]) {
        is_updated = true;
        for (uint32_t k = 0; k < trajectory.points.size(); ++k) {
          trajectory_out.points[k].positions[j] = trajectory.points[k].positions[i];
          trajectory_out.points[k].velocities[j] = trajectory.points[k].velocities[i];
          trajectory_out.points[k].accelerations[j] = trajectory.points[k].accelerations[i];
        }
      }
    }
  }
  return is_updated;
}

}  // unnamed namespace

const std::vector<std::string> kTrajectoryControllers =
  {"/arm_trajectory_controller", "/head_trajectory_controller"};

const char* const kActionName = "follow_joint_trajectory";
const int kWaitActionTimeout = 15;

SafePoseChangerNode::SafePoseChangerNode(const rclcpp::NodeOptions& options)
    : Node("safe_pose_changer", options), output_result_(true), active_action_count_(0) {
  safe_pose_changer_action_node_ = rclcpp::Node::make_shared("safe_pose_changer_action_node");

  controllers_ = tmc_utils::GetParameter(this, "controllers", kTrajectoryControllers);
  for (const auto& controller_name : controllers_) {
    try {
      publishers_.push_back(std::make_shared<tmc_manipulation_util::JointTrajectoryPublisher>(this, controller_name));
      const auto joint_names = publishers_.back()->joint_names();
      map_joint_names_[controller_name] = joint_names;
      joint_names_.insert(joint_names_.end(), joint_names.begin(), joint_names.end());
    } catch(const std::domain_error& error) {
      RCLCPP_ERROR(this->get_logger(), error.what());
      return;
    }
  }

  for (const auto& controller_name : controllers_) {
    std::string trajectory_action_name = controller_name + "/" + kActionName;
    trajectory_actions_.push_back(rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
        safe_pose_changer_action_node_, trajectory_action_name));
  }

  for (const auto& trajectory_action : trajectory_actions_) {
    if (!trajectory_action->wait_for_action_server(std::chrono::seconds(kWaitActionTimeout))) {
      RCLCPP_ERROR(get_logger(), "Failed to initialize action");
      return;
    }
  }

  joint_limits_ = std::make_shared<JointLimits>(this);

  // A slightly smaller default value is used to avoid collisions with the wheels when set to 0.0
  auto floor_collision_height = tmc_utils::GetParameter(this, "floor_collision_height", -0.001);
  floor_environment_.collision_objects.resize(1);
  floor_environment_.collision_objects[0].id = "floor";
  floor_environment_.collision_objects[0].pose.position.z = floor_collision_height;
  floor_environment_.collision_objects[0].primitives.resize(1);
  floor_environment_.collision_objects[0].primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  floor_environment_.collision_objects[0].primitives[0].dimensions = {10.0, 10.0, 0.1};
  floor_environment_.collision_objects[0].primitive_poses.resize(1);
  floor_environment_.collision_objects[0].primitive_poses[0].position.z =
      -floor_environment_.collision_objects[0].primitives[0].dimensions[2] / 2.0;

  request_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
                            "~/joint_reference", tmc_utils::ReliableVolatileQoS(),
                            std::bind(&SafePoseChangerNode::RefJointStateCallBack, this, std::placeholders::_1));

  joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
                                "joint_states", tmc_utils::BestEffortQoS(),
                                std::bind(&SafePoseChangerNode::CurrentJointStateCallback,
                                this, std::placeholders::_1));

  planner_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  planner_client_ = create_client<tmc_planning_msgs::srv::PlanWithJointGoals>(
                      "plan_with_joint_goals", rclcpp::ServicesQoS(),
                       planner_cb_group_);
  if (!planner_client_->wait_for_service(std::chrono::seconds(10))) {
    RCLCPP_ERROR(get_logger(), "planner service error");
    return;
  }

  filter_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  filter_client_ = create_client<tmc_manipulation_msgs::srv::FilterJointTrajectory>(
                      "timeopt_filter_node/filter_trajectory", rclcpp::ServicesQoS(),
                       filter_cb_group_);
  if (!filter_client_->wait_for_service(std::chrono::seconds(10))) {
    RCLCPP_ERROR(get_logger(), "filter service error");
    return;
  }

  velocity_ratio_ = tmc_utils::GetParameter(this, "velocity_ratio", 1.0);
  acceleration_ratio_ = tmc_utils::GetParameter(this, "acceleration_ratio", 1.0);

  set_param_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto filter_node_name = tmc_utils::GetParameter(this, "filter_node_name", "timeopt_filter_node");
  param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, filter_node_name, rmw_qos_profile_parameters, set_param_cb_group_);
  if (!param_client_->wait_for_service(std::chrono::seconds(10))) {
    RCLCPP_ERROR(get_logger(), "filter node set parameter service error");
    return;
  }

  change_joint_service_ = create_service<tmc_manipulation_msgs::srv::SafeJointChange>(
      "change_joint",
      std::bind(&SafePoseChangerNode::ChangeJointService, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(), "safe_pose_changer Ready");
}

SafePoseChangerNode::~SafePoseChangerNode() {
  for (auto& thread : threads_) {
    thread.join();
  }
}

/**
 * @brief Get current joint angles
 * @note
 * @param  msg:
 * @retval None
 */
void SafePoseChangerNode::CurrentJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  current_joint_ = *msg;
}

void SafePoseChangerNode::ChangePoseImpl(const sensor_msgs::msg::JointState& request_joint) {
  if (request_joint.name.empty()) {
    RCLCPP_ERROR(get_logger(), "Empty reference");
    return;
  }
  if (request_joint.name.size() != request_joint.position.size()) {
    RCLCPP_ERROR(get_logger(), "Size mismatch between joint names and positions");
    return;
  }
  for (const auto& name : request_joint.name) {
    if (std::find(joint_names_.begin(), joint_names_.end(), name) == joint_names_.end()) {
      RCLCPP_ERROR_STREAM(get_logger(), "Invalid joint name: " << name);
      return;
    }
  }
  trajectory_msgs::msg::JointTrajectory output_trajectory;

  if (!PlanTrajectory(current_joint_, request_joint, output_trajectory)) {
    return;
  }

  trajectory_msgs::msg::JointTrajectory filter_trajectory;
  if (!FilterTrajectory(output_trajectory, filter_trajectory)) {
    joint_limits_->SetRatio(velocity_ratio_, acceleration_ratio_);
    if (!CalculateDuration(output_trajectory, joint_limits_, filter_trajectory)) {
      RCLCPP_ERROR_STREAM(get_logger(), "FilterTrajectory faild ");
      return;
    }
  }

  for (const auto& publisher : publishers_) {
    publisher->Publish(filter_trajectory, current_joint_);
  }
}

bool SafePoseChangerNode::PlayTrajectory(const trajectory_msgs::msg::JointTrajectory& filtered_trajectory,
                                         const sensor_msgs::msg::JointState& current_joint_state, bool wait) {
  active_action_count_ = 0;
  output_result_ = true;

  auto action_goal = control_msgs::action::FollowJointTrajectory::Goal();

  active_action_is_error_ = false;
  goal_handle_list_.clear();
  for (int i = 0; i < controllers_.size(); i++) {
    trajectory_msgs::msg::JointTrajectory output_trajectory;
    output_trajectory.joint_names = map_joint_names_[controllers_[i]];
    output_trajectory.points.resize(filtered_trajectory.points.size());

    InitTrajectoryPoints(map_joint_names_[controllers_[i]],
                         current_joint_state, filtered_trajectory, output_trajectory);
    // Update only necessary controllers
    if (UpdateJointTrajectory(filtered_trajectory, output_trajectory)) {
      ++active_action_count_;
      action_goal.trajectory = output_trajectory;
      auto send_goal_options = rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SendGoalOptions();

      send_goal_options.goal_response_callback =
          std::bind(&SafePoseChangerNode::goalResponseCallback, this, std::placeholders::_1);
      send_goal_options.result_callback =
          std::bind(&SafePoseChangerNode::resultCallback, this, std::placeholders::_1);

      auto goal_handle_future = trajectory_actions_[i]->async_send_goal(action_goal, send_goal_options);
      goal_handle_list_.push_back(goal_handle_future);
    }
  }
  rclcpp::Time start = get_clock()->now();
  double timeout = rclcpp::Duration(filtered_trajectory.points.back().time_from_start).seconds() * 2.0;
  rclcpp::WallRate rate(10.0);
  if (wait) {
    while (active_action_count_ > 0) {
      rclcpp::Time now = get_clock()->now();
      if ((now.seconds() - start.seconds()) > timeout) {
        CancelAllActions();
        break;
      }
      rclcpp::spin_some(safe_pose_changer_action_node_);
    }
  }
  return output_result_;
}
void SafePoseChangerNode::ChangeJointService(
    const std::shared_ptr<tmc_manipulation_msgs::srv::SafeJointChange::Request> req,
    const std::shared_ptr<tmc_manipulation_msgs::srv::SafeJointChange::Response> res) {
  if (req->ref_joint_state.name.empty()) {
    RCLCPP_ERROR(get_logger(), "Empty reference");
    res->success = false;
    return;
  }
  if (req->ref_joint_state.name.size() != req->ref_joint_state.position.size()) {
    RCLCPP_ERROR(get_logger(), "Size mismatch between joint names and positions");
    res->success = false;
    return;
  }
  for (const auto& name : req->ref_joint_state.name) {
    if (std::find(joint_names_.begin(), joint_names_.end(), name) == joint_names_.end()) {
      RCLCPP_ERROR_STREAM(get_logger(), "Invalid joint name: " << name);
      res->success = false;
      return;
    }
  }

  trajectory_msgs::msg::JointTrajectory output_trajectory;
  if (!PlanTrajectory(current_joint_, req->ref_joint_state, output_trajectory)) {
    res->success = false;
    return;
  }

  trajectory_msgs::msg::JointTrajectory filter_trajectory;
  if (!FilterTrajectory(output_trajectory, filter_trajectory)) {
    joint_limits_->SetRatio(velocity_ratio_, acceleration_ratio_);
    if (!CalculateDuration(output_trajectory, joint_limits_, filter_trajectory)) {
      res->success = false;
      return;
    }
  }
  // Trajectory playback
  if (!PlayTrajectory(filter_trajectory, current_joint_, true)) {
    res->success = false;
    return;
  }
  res->success = true;
  return;
}

void SafePoseChangerNode::goalResponseCallback(const FollowJointTrajectoryAbsolute::SharedPtr& goal_handle) {
  if (!goal_handle) {
    active_action_count_--;
  }
}

void SafePoseChangerNode::resultCallback(const FollowJointTrajectoryAbsolute::WrappedResult& result) {
  if ((result.code != rclcpp_action::ResultCode::SUCCEEDED) && (output_result_)) {
    output_result_ = false;
    // Cancel other actions
    CancelAllActions();
  }
  active_action_count_--;
}
void SafePoseChangerNode::CancelAllActions() {
  if (active_action_count_ == 0) {
    return;
  }
  for (int i = 0; i < trajectory_actions_.size(); i++) {
    auto cancel_result_future = trajectory_actions_[i]->async_cancel_goal(goal_handle_list_[i].get());
    if (rclcpp::spin_until_future_complete(safe_pose_changer_action_node_, cancel_result_future,
                                           std::chrono::milliseconds(1000)) != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Failed to cancel goal");
    }
  }
}

/**
 * @brief Target angle subscriber
 * @note
 * @param  request_joint:
 * @retval None
 */
void SafePoseChangerNode::RefJointStateCallBack(const sensor_msgs::msg::JointState::SharedPtr request_joint) {
  threads_.emplace_back(std::thread(std::bind(&SafePoseChangerNode::ChangePoseImpl, this, *request_joint)));
}

/**
 * @brief Call the planner service to obtain trajectory planning to the goal
 * @note
 * @param  current_joint_state: Current joint information
 * @param  goal_state: Target joint information
 * @param  trajectory_out: Trajectory after planning
 * @retval Success or failure of trajectory planning service call
 */
bool SafePoseChangerNode::PlanTrajectory(
    const sensor_msgs::msg::JointState& current_joint_state,
    const sensor_msgs::msg::JointState& goal_state,
    trajectory_msgs::msg::JointTrajectory& trajectory_out) {
  tmc_planning_msgs::msg::JointPosition goal_joint_position;
  goal_joint_position.position = goal_state.position;

  if (current_joint_state.name.size() == 0) {
    return false;
  }
  sensor_msgs::msg::JointState initial_joint_state = sensor_msgs::msg::JointState();
  initial_joint_state.header = current_joint_state.header;
  initial_joint_state.position = current_joint_state.position;
  initial_joint_state.velocity = current_joint_state.velocity;
  initial_joint_state.effort = current_joint_state.effort;
  initial_joint_state.name = current_joint_state.name;

  auto plan_srv = std::make_shared<tmc_planning_msgs::srv::PlanWithJointGoals::Request>();
  auto pose = geometry_msgs::msg::Pose();
  pose.orientation.w = 1.0;

  plan_srv->origin_to_basejoint = pose;
  plan_srv->initial_joint_state = initial_joint_state;
  plan_srv->goal_joint_states.push_back(goal_joint_position);
  plan_srv->use_joints = goal_state.name;
  plan_srv->timeout.sec = 10;
  plan_srv->max_iteration = 1000;
  plan_srv->environment_before_planning = floor_environment_;
  auto future = planner_client_->async_send_request(plan_srv);
  if (future.wait_for(std::chrono::milliseconds(5000)) == std::future_status::ready) {
    const auto response = future.get();
    if (response->error_code.val > 0) {
      trajectory_out = response->solution;
      return true;
    } else {
      RCLCPP_ERROR(get_logger(), "Planner service error code : %d", response->error_code.val);
    }
  }
  return false;
}

/**
 * @brief Perform time optimization on trajectory planning
 * @note
 * @param  trajectory: Trajectory planning
 * @param  filtered_trajectory: Returns trajectory after time optimization
 * @retval Success or failure of time optimization service call
 */
bool SafePoseChangerNode::FilterTrajectory(
    const trajectory_msgs::msg::JointTrajectory& trajectory,
    trajectory_msgs::msg::JointTrajectory& filtered_trajectory) {
  auto get_param_future = param_client_->get_parameters({"velocity_ratio", "acceleration_ratio"});
  if (get_param_future.wait_for(std::chrono::milliseconds(3000)) != std::future_status::ready) {
    RCLCPP_ERROR(get_logger(), "Failed to get velocity/acceleration ratio parameter");
    return false;
  }
  const auto ratio_params = get_param_future.get();

  UpdateFilterParameters(velocity_ratio_, acceleration_ratio_);

  auto filter_req = std::make_shared<tmc_manipulation_msgs::srv::FilterJointTrajectory::Request>();
  filter_req->trajectory = trajectory;
  filter_req->start_state.joint_state.name = trajectory.joint_names;
  filter_req->start_state.joint_state.name.push_back("base_roll_joint");
  filter_req->start_state.joint_state.position = trajectory.points[0].positions;
  filter_req->start_state.joint_state.position.push_back(0);

  auto filter_future = filter_client_->async_send_request(filter_req);
  auto is_success = false;
  if (filter_future.wait_for(std::chrono::milliseconds(3000)) == std::future_status::ready) {
    const auto response = filter_future.get();
    is_success = response->is_success;

    if (is_success) {
      filtered_trajectory = response->trajectory;
    }
  }

  UpdateFilterParameters(ratio_params[0].as_double(), ratio_params[1].as_double());
  return is_success;
}

void SafePoseChangerNode::UpdateFilterParameters(double velocity_ratio, double acceleration_ratio) {
  auto future = param_client_->set_parameters({
      rclcpp::Parameter("velocity_ratio", velocity_ratio),
      rclcpp::Parameter("acceleration_ratio", acceleration_ratio)});
  if (future.wait_for(std::chrono::milliseconds(3000)) == std::future_status::ready) {
    for (auto& result : future.get()) {
      if (!result.successful) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set parameter: %s", result.reason.c_str());
      }
    }
  }
}
}  // namespace tmc_safe_pose_changer
