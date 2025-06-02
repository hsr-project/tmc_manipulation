/*
Copyright (c) 2024 TOYOTA MOTOR CORPORATION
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
/// Pose change node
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

namespace tmc_safe_pose_changer {

class SafePoseChangerNode : public rclcpp::Node {
 public:
  using FollowJointTrajectoryAbsolute = rclcpp_action::ClientGoalHandle<control_msgs::action::FollowJointTrajectory>;

  SafePoseChangerNode() : SafePoseChangerNode(rclcpp::NodeOptions()) {}
  explicit SafePoseChangerNode(const rclcpp::NodeOptions& options);

  /// Pose control service
  rclcpp::Service<tmc_manipulation_msgs::srv::SafeJointChange>::SharedPtr change_joint_service_;

  virtual ~SafePoseChangerNode();

 private:
  /// Number of running actions
  uint32_t active_action_count_;
  /// Startup play result
  bool output_result_;

  // Subscriber for current joint angles
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  // Shared pointer of current joint angle msg
  sensor_msgs::msg::JointState current_joint_;
  // Subscriber to receive target angles
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr request_subscription_;
  // Client for joint operation
  std::vector<tmc_manipulation_util::JointTrajectoryPublisher::Ptr> publishers_;
  // Callback group for service
  rclcpp::CallbackGroup::SharedPtr planner_cb_group_;
  // Client for trajectory planning service
  rclcpp::Client<tmc_planning_msgs::srv::PlanWithJointGoals>::SharedPtr planner_client_;
  // Callback group for service
  rclcpp::CallbackGroup::SharedPtr filter_cb_group_;
  // Client for time optimization service
  rclcpp::Client<tmc_manipulation_msgs::srv::FilterJointTrajectory>::SharedPtr filter_client_;
  // Action client for pose control
  std::vector<rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr> trajectory_actions_;
  /// List of joint names required for each controller
  std::map<std::string, std::vector<std::string> > map_joint_names_;
  /// Whether action error occurred
  bool active_action_is_error_;
  rclcpp::Node::SharedPtr safe_pose_changer_action_node_;
  std::vector<std::shared_future<FollowJointTrajectoryAbsolute::SharedPtr> > goal_handle_list_;

  // Implementation of pose transition
  void ChangePoseImpl(const sensor_msgs::msg::JointState& request_joint);

  std::vector<std::thread> threads_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> controllers_;
  moveit_msgs::msg::PlanningSceneWorld floor_environment_;

  double velocity_ratio_;
  double acceleration_ratio_;
  rclcpp::CallbackGroup::SharedPtr set_param_cb_group_;
  rclcpp::AsyncParametersClient::SharedPtr param_client_;
  void UpdateFilterParameters(double velocity_ratio, double acceleration_ratio);
  /**
   * @brief Obtain current joint angles
   * @note
   * @param  msg:
   * @retval None
   */
  void CurrentJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Subscriber to obtain target angles
   * @note
   * @param  request_joint:
   * @retval None
   */
  void RefJointStateCallBack(const sensor_msgs::msg::JointState::SharedPtr request_joint);

  /**
   * @brief Call planner service and obtain trajectory planning to goal
   * @note
   * @param current_joint_state: Current joint information
   * @param goal_state: Target joint information
   * @param trajectory_out: Trajectory after planning
   * @retval Success or failure of trajectory planning service call
   */
  bool PlanTrajectory(const sensor_msgs::msg::JointState& current_joint_state,
                      const sensor_msgs::msg::JointState& goal_state,
                      trajectory_msgs::msg::JointTrajectory& trajectory_out);

  /**
   * @brief Execute time optimization on trajectory planning
   * @note
   * @param trajectory: Trajectory planning trajectory
   * @param filtered_trajectory: Returns trajectory after time optimization
   * @retval Success or failure of time optimization service call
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
