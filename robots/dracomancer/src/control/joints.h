#pragma once

#include <sensor_msgs/JointState.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

namespace dracomancer
{
inline bool validJointValues(const sensor_msgs::JointState& message, const std::vector<double>& values)
{
  return values.size() == message.name.size() &&
         std::set<std::string>(message.name.begin(), message.name.end()).size() == values.size() &&
         std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}
}
