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
#ifndef TMC_SAFE_POSE_CHANGER_TRAJECTORY_DURATION_CALCULATOR_HPP_
#define TMC_SAFE_POSE_CHANGER_TRAJECTORY_DURATION_CALCULATOR_HPP_

#include <map>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace tmc_safe_pose_changer {

class JointLimits {
 public:
  using Ptr = std::shared_ptr<JointLimits>;

  explicit JointLimits(rclcpp::Node* node) : node_(node), velocity_ratio_(1.0), acceleration_ratio_(1.0) {}
  ~JointLimits() = default;

  std::optional<double> GetVelocityLimit(const std::string& joint_name);
  std::optional<double> GetAccelerationLimit(const std::string& joint_name);

  void SetRatio(double velocity_ratio, double acceleration_ratio);

 private:
  struct Limits {
    double velocity;
    double acceleration;
  };
  rclcpp::Node* node_;
  std::map<std::string, Limits> joint_limits_map_;

  double velocity_ratio_;
  double acceleration_ratio_;

  bool UpdateJointLimitsMap(const std::string& joint_name);
};

bool CalculateDuration(
    const trajectory_msgs::msg::JointTrajectory& trajectory_in,
    const JointLimits::Ptr& joint_limits,
    trajectory_msgs::msg::JointTrajectory& trajectory_out);

}  // namespace tmc_safe_pose_changer
#endif  // TMC_SAFE_POSE_CHANGER_TRAJECTORY_DURATION_CALCULATOR_HPP_
