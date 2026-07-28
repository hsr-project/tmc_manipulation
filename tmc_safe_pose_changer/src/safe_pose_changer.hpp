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

#ifndef TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_HPP_
#define TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_HPP_
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <tmc_manipulation_msgs/srv/filter_joint_trajectory.hpp>
#include <tmc_manipulation_msgs/srv/safe_joint_change.hpp>
#include <tmc_manipulation_util/joint_trajectory_publisher.hpp>
#include <tmc_planning_msgs/msg/joint_position.hpp>
#include <tmc_planning_msgs/srv/plan_with_joint_goals.hpp>

#include "trajectory_duration_calculator.hpp"

namespace tmc_safe_pose_changer {

class SafePoseChangerNode : public rclcpp::Node {
 public:
  using FollowJointTrajectoryAbsolute = rclcpp_action::ClientGoalHandle<control_msgs::action::FollowJointTrajectory>;

  SafePoseChangerNode() : SafePoseChangerNode(rclcpp::NodeOptions()) {}
  explicit SafePoseChangerNode(const rclcpp::NodeOptions& options);

  /// Posture Control Service
  rclcpp::Service<tmc_manipulation_msgs::srv::SafeJointChange>::SharedPtr change_joint_service_;

  virtual ~SafePoseChangerNode();

 private:
  /// Number of Actions in Execution
  uint32_t active_action_count_;
  /// Playback Result
  bool output_result_;

  // Subscriber for Current Joint Angles
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  // Shared Pointer for Current Joint Angle msg
  sensor_msgs::msg::JointState current_joint_;
  // Subscriber for Receiving Target Angles
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr request_subscription_;
  // Client for Joint Operations
  std::vector<tmc_manipulation_util::JointTrajectoryPublisher::Ptr> publishers_;
  // Callback Group for Services
  rclcpp::CallbackGroup::SharedPtr planner_cb_group_;
  // Client for Trajectory Planning Service
  rclcpp::Client<tmc_planning_msgs::srv::PlanWithJointGoals>::SharedPtr planner_client_;
  // Callback Group for Services
  rclcpp::CallbackGroup::SharedPtr filter_cb_group_;
  // Client for Time Optimization Service
  rclcpp::Client<tmc_manipulation_msgs::srv::FilterJointTrajectory>::SharedPtr filter_client_;
  // Action Client for Posture Control
  std::vector<rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr> trajectory_actions_;
  /// List of Joint Names Required for Each Controller
  std::map<std::string, std::vector<std::string> > map_joint_names_;
  /// Presence of Action Errors
  bool active_action_is_error_;
  rclcpp::Node::SharedPtr safe_pose_changer_action_node_;
  std::vector<std::shared_future<FollowJointTrajectoryAbsolute::SharedPtr> > goal_handle_list_;

  // Implementation of Posture Transition
  void ChangePoseImpl(const sensor_msgs::msg::JointState& request_joint);

  std::vector<std::thread> threads_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> controllers_;
  moveit_msgs::msg::PlanningSceneWorld floor_environment_;

  JointLimits::Ptr joint_limits_;

  double velocity_ratio_;
  double acceleration_ratio_;
  rclcpp::CallbackGroup::SharedPtr set_param_cb_group_;
  rclcpp::AsyncParametersClient::SharedPtr param_client_;
  void UpdateFilterParameters(double velocity_ratio, double acceleration_ratio);
  /**
   * @brief Retrieve Current Joint Angles
   * @note
   * @param  msg:
   * @retval None
   */
  void CurrentJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Subscriber for Retrieving Target Angles
   * @note
   * @param  request_joint:
   * @retval None
   */
  void RefJointStateCallBack(const sensor_msgs::msg::JointState::SharedPtr request_joint);

  /**
   * @brief Call Planner Service to Obtain Trajectory Planning to Goal
   * @note
   * @param current_joint_state: Current Joint Information
   * @param goal_state: Target Joint Information
   * @param trajectory_out: Trajectory After Planning
   * @retval Success of Trajectory Planning Service Call
   */
  bool PlanTrajectory(const sensor_msgs::msg::JointState& current_joint_state,
                      const sensor_msgs::msg::JointState& goal_state,
                      trajectory_msgs::msg::JointTrajectory& trajectory_out);

  /**
   * @brief Execute Time Optimization on Trajectory Planning
   * @note
   * @param trajectory: Trajectory Planning
   * @param filtered_trajectory: Returns Trajectory After Time Optimization
   * @retval Success of Time Optimization Service Call
   */
  bool FilterTrajectory(const trajectory_msgs::msg::JointTrajectory& trajectory,
                        trajectory_msgs::msg::JointTrajectory& filtered_trajectory);

  bool PlayTrajectory(const trajectory_msgs::msg::JointTrajectory& filtered_trajectory,
                      const sensor_msgs::msg::JointState& current_joint_state, bool wait);


  void goalResponseCallback(const FollowJointTrajectoryAbsolute::SharedPtr& goal_handle);

  void resultCallback(const FollowJointTrajectoryAbsolute::WrappedResult& result);

  void CancelAllActions();

  void ChangeJointService(const std::shared_ptr<tmc_manipulation_msgs::srv::SafeJointChange::Request> req,
                          const std::shared_ptr<tmc_manipulation_msgs::srv::SafeJointChange::Response> res);
};

}  // namespace tmc_safe_pose_changer
#endif  // TMC_SAFE_POSE_CHANGER_SAFE_POSE_CHANGER_HPP_
