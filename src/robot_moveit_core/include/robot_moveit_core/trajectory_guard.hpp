#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>
#include <string>
#include <vector>

#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace robot_moveit_core
{
struct MotionLimits
{
  double max_step = 0.20;       // rad between consecutive samples
  double max_excursion = 1.0;  // rad from actual start, per joint
  double max_travel = 1.2;     // rad accumulated along path, per joint
};

struct MotionCheck
{
  bool ok = false;
  std::string reason;
  double step = 0.0;
  double excursion = 0.0;
  double travel = 0.0;
};

// All arm joints in this robot are bounded revolute joints. Do NOT wrap differences
// modulo 2*pi: the controller would execute the raw commanded difference as well.
inline MotionCheck checkTrajectory(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::vector<std::string> & expected_names,
  const std::vector<double> & start,
  const MotionLimits & limits)
{
  MotionCheck result;
  if (!std::isfinite(limits.max_step) || limits.max_step <= 0.0 ||
    !std::isfinite(limits.max_excursion) || limits.max_excursion <= 0.0 ||
    !std::isfinite(limits.max_travel) || limits.max_travel <= 0.0)
  {
    result.reason = "invalid motion limits";
    return result;
  }
  const auto & names = trajectory.joint_names;
  if (names.size() != expected_names.size() || start.size() != names.size() ||
    names.empty() || trajectory.points.size() < 2)
  {
    result.reason = "empty or malformed trajectory";
    return result;
  }
  const std::set<std::string> unique(names.begin(), names.end());
  if (unique.size() != names.size()) {
    result.reason = "duplicate trajectory joints";
    return result;
  }
  std::vector<double> initial;
  for (const auto & name : names) {
    const auto found = std::find(expected_names.begin(), expected_names.end(), name);
    if (found == expected_names.end()) {
      result.reason = "unexpected trajectory joint";
      return result;
    }
    const double value = start.at(std::distance(expected_names.begin(), found));
    if (!std::isfinite(value)) {
      result.reason = "non-finite start state";
      return result;
    }
    initial.push_back(value);
  }
  auto previous = initial;
  std::vector<double> travel(names.size(), 0.0);
  double previous_time = -1.0;
  for (const auto & point : trajectory.points) {
    const double time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9;
    if (point.positions.size() != names.size() || !std::isfinite(time) ||
      time < 0.0 || time <= previous_time)
    {
      result.reason = "invalid positions or non-increasing timestamps";
      return result;
    }
    previous_time = time;
    for (std::size_t i = 0; i < names.size(); ++i) {
      if (!std::isfinite(point.positions[i])) {
        result.reason = "non-finite trajectory position";
        return result;
      }
      const double step = std::abs(point.positions[i] - previous[i]);
      travel[i] += step;
      result.step = std::max(result.step, step);
      result.excursion = std::max(result.excursion, std::abs(point.positions[i] - initial[i]));
      result.travel = std::max(result.travel, travel[i]);
      previous[i] = point.positions[i];
    }
  }
  if (result.step > limits.max_step) {
    result.reason = "IK branch jump / large joint step";
  } else if (result.excursion > limits.max_excursion) {
    result.reason = "excessive joint excursion";
  } else if (result.travel > limits.max_travel) {
    result.reason = "excessive accumulated joint travel";
  } else {
    result.ok = true;
    result.reason = "continuous bounded trajectory";
  }
  return result;
}
}  // namespace robot_moveit_core
