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

#include "trajectory_duration_calculator.hpp"

#include <cmath>

#include <algorithm>
#include <vector>

#include <tmc_utils/parameters.hpp>

namespace tmc_safe_pose_changer {

std::optional<double> JointLimits::GetVelocityLimit(const std::string& joint_name) {
  if (joint_limits_map_.find(joint_name) != joint_limits_map_.end()) {
    return joint_limits_map_.at(joint_name).velocity * velocity_ratio_;
  }
  if (UpdateJointLimitsMap(joint_name)) {
    return joint_limits_map_.at(joint_name).velocity * velocity_ratio_;
  }
  return std::nullopt;
}

std::optional<double> JointLimits::GetAccelerationLimit(const std::string& joint_name) {
  if (joint_limits_map_.find(joint_name) != joint_limits_map_.end()) {
    return joint_limits_map_.at(joint_name).acceleration * acceleration_ratio_;
  }
  if (UpdateJointLimitsMap(joint_name)) {
    return joint_limits_map_.at(joint_name).acceleration * acceleration_ratio_;
  }
  return std::nullopt;
}

bool JointLimits::UpdateJointLimitsMap(const std::string& joint_name) {
  Limits limits;
  limits.velocity = tmc_utils::GetParameter<double>(node_, joint_name + ".velocity", -1.0);
  limits.acceleration = tmc_utils::GetParameter<double>(node_, joint_name + ".acceleration", -1.0);
  if (limits.velocity < 0 || limits.acceleration < 0) {
    return false;
  }
  joint_limits_map_[joint_name] = limits;
  return true;
}

void JointLimits::SetRatio(double velocity_ratio, double acceleration_ratio) {
  velocity_ratio_ = velocity_ratio;
  acceleration_ratio_ = acceleration_ratio;
}


double ComputeSegmentTime(double pos_start,
                          double pos_end,
                          double vel_start,
                          double vel_end,
                          double vel_max,
                          double acc_max) {
  constexpr double kEpsilon = 1e-9;
  const double length = std::abs(pos_end - pos_start);
  if (length < kEpsilon) {
    return 0.0;
  }

  const double vel_start_clamped = std::clamp(vel_start, -vel_max, vel_max);
  const double vel_end_clamped = std::clamp(vel_end, -vel_max, vel_max);

  // Constant velocity case
  if (std::abs(vel_start_clamped - vel_end_clamped) < kEpsilon && std::abs(vel_start_clamped) > kEpsilon) {
    const double travel = vel_start_clamped * length / std::abs(vel_start_clamped);
    if (travel > 0.0) {
      return length / std::abs(vel_start_clamped);
    }
  }

  // Monotonic acceleration or monotonic deceleration
  {
    const double acc = (vel_end_clamped > vel_start_clamped) ? acc_max : -acc_max;
    const double t = (vel_end_clamped - vel_start_clamped) / acc;
    if (t > 0.0) {
      const double dist = 0.5 * (vel_start_clamped + vel_end_clamped) * t;
      if (std::abs(dist - length) < kEpsilon) {
        return t;
      }
    }
  }

  // Theoretical peak velocity achievable from distance
  const double vel_peak_sq =
      acc_max * length + 0.5 * (vel_start_clamped * vel_start_clamped + vel_end_clamped * vel_end_clamped);
  double vel_peak = std::sqrt(std::max(0.0, vel_peak_sq));
  vel_peak = std::max(vel_peak, std::max(vel_start_clamped, vel_end_clamped));

  // Triangular profile
  if (vel_peak <= vel_max + kEpsilon) {
    return (vel_peak - vel_start_clamped) / acc_max + (vel_peak - vel_end_clamped) / acc_max;
  }

  // Trapezoidal profile
  const double time_acc = (vel_max - vel_start_clamped) / acc_max;
  const double time_dec = (vel_max - vel_end_clamped)   / acc_max;

  const double dist_acc = (vel_max * vel_max - vel_start_clamped * vel_start_clamped) / (2.0 * acc_max);
  const double dist_dec = (vel_max * vel_max - vel_end_clamped * vel_end_clamped)   / (2.0 * acc_max);

  const double dist_const = length - dist_acc - dist_dec;
  if (dist_const < 0.0) {
    return (vel_peak - vel_start_clamped) / acc_max + (vel_peak - vel_end_clamped) / acc_max;
  }

  const double time_const = dist_const / vel_max;
  return time_acc + time_const + time_dec;
}

inline bool IsTurningPoint(double prev, double curr, double next) {
  const double d1 = curr - prev;
  const double d2 = next - curr;
  return (d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0);
}

void ComputeVelocityLimits(const std::vector<double>& positions,
                           double vel_max,
                           double acc_max,
                           std::vector<double>& vel_limits) {
  const size_t N = positions.size();
  vel_limits.assign(N, vel_max);
  vel_limits.front() = 0.0;
  vel_limits.back()  = 0.0;

  // Stop at the turnaround point
  for (auto i = 1; i + 1 < N; ++i) {
    if (IsTurningPoint(positions[i - 1], positions[i], positions[i + 1])) {
      vel_limits[i] = 0.0;
    }
  }

  // Forward pass (acceleration constraint)
  for (auto i = 0; i + 1 < N; ++i) {
    const double length = std::abs(positions[i + 1] - positions[i]);
    const double vel_reachable = std::sqrt(vel_limits[i] * vel_limits[i] + 2.0 * acc_max * length);
    vel_limits[i + 1] = std::min(vel_limits[i + 1], vel_reachable);
  }

  // Backward pass (deceleration constraint)
  for (auto i = N - 1; i > 0; --i) {
    const double length = std::abs(positions[i] - positions[i - 1]);
    const double vel_reachable = std::sqrt(vel_limits[i] * vel_limits[i] + 2.0 * acc_max * length);
    vel_limits[i - 1] = std::min(vel_limits[i - 1], vel_reachable);
  }
}

// Simplified calculation when time optimization fails, so it's not accurate
bool CalculateDuration(const trajectory_msgs::msg::JointTrajectory& trajectory_in,
                       const JointLimits::Ptr& joint_limits,
                       trajectory_msgs::msg::JointTrajectory& trajectory_out) {
  // The 0th point of trajectory_in is the current state
  // The current state is not needed in trajectory_out

  // TODO(Takeshita) 異常な入力のチェック, ひとまずはRRTプランナの出力が前提なので省略

  const size_t num_points = trajectory_in.points.size();
  const size_t num_joints = trajectory_in.joint_names.size();
  std::vector<std::vector<double>> vel_limits(num_joints, std::vector<double>(num_points, 0.0));

  // Calculate velocity limits for each joint in forward/backward
  for (auto name_i = 0; name_i < num_joints; ++name_i) {
    const auto& joint_name = trajectory_in.joint_names[name_i];
    auto vel_max = joint_limits->GetVelocityLimit(joint_name);
    auto acc_max = joint_limits->GetAccelerationLimit(joint_name);
    if (!vel_max || !acc_max) {
      return false;
    }

    std::vector<double> positions(num_points);
    for (auto point_i = 0; point_i < num_points; ++point_i) {
      positions[point_i] = trajectory_in.points[point_i].positions[name_i];
    }
    ComputeVelocityLimits(positions, vel_max.value(), acc_max.value(), vel_limits[name_i]);
  }

  // Time calculation
  std::vector<std::vector<double>> durations(num_points - 1, std::vector<double>(num_joints, 0.0));
  for (auto name_i = 0; name_i < num_joints; ++name_i) {
    const auto& joint_name = trajectory_in.joint_names[name_i];
    const double vel_max = joint_limits->GetVelocityLimit(joint_name).value();
    const double acc_max = joint_limits->GetAccelerationLimit(joint_name).value();

    for (auto point_i = 0; point_i + 1 < num_points; ++point_i) {
      durations[point_i][name_i] = ComputeSegmentTime(
          trajectory_in.points[point_i].positions[name_i],
          trajectory_in.points[point_i + 1].positions[name_i],
          vel_limits[name_i][point_i],
          vel_limits[name_i][point_i + 1],
          vel_max,
          acc_max);
    }
  }

  trajectory_out.points.clear();
  double total_time = 0.0;
  for (auto point_i = 0; point_i + 1 < num_points; ++point_i) {
    const double segment_time = *std::max_element(durations[point_i].begin(), durations[point_i].end());
    total_time += segment_time;

    auto new_point = trajectory_in.points[point_i + 1];
    new_point.time_from_start = rclcpp::Duration::from_seconds(total_time);
    trajectory_out.points.push_back(new_point);
  }

  trajectory_out.header = trajectory_in.header;
  trajectory_out.joint_names = trajectory_in.joint_names;
  return true;
}

}  // namespace tmc_safe_pose_changer
