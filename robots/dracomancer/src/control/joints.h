#pragma once

#include <sensor_msgs/JointState.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <vector>

namespace dracomancer
{
// Servo measurement shared by the preview and the direct driver.
// URDF zero defaults to the Spinal calibration reference unless hardware.yaml sets zero_tick.
constexpr int kServoReferenceTick = 2047;
constexpr std::int64_t kServoCountsPerTurn = 4096;
const double kServoAnglePerCount = 2. * std::acos(-1.) / kServoCountsPerTurn;

// Measured sign convention: the right arm is negative only for ID 5, the left arm positive only for ID 15.
inline int defaultServoDirection(bool right, int id)
{
  const int direction = id == (right ? 5 : 15) ? 1 : -1;
  return right ? -direction : direction;
}

// The servo reports a single turn after boot, so pick the zero turn nearest the first sample.
inline double nearestTurnZero(std::int64_t tick, double zero)
{
  return zero + kServoCountsPerTurn *
      std::floor((tick - zero + kServoCountsPerTurn / 2.) / static_cast<double>(kServoCountsPerTurn));
}

// Unwrap Spinal's signed 16-bit servo counter, which rolls over at +/-32768.
inline std::int64_t unwrapServoTick(std::int64_t tick, int previous, int angle)
{
  return tick + (angle - previous + 32768 + 65536) % 65536 - 32768;
}

inline bool validJointValues(const sensor_msgs::JointState& message, const std::vector<double>& values)
{
  return values.size() == message.name.size() &&
         std::set<std::string>(message.name.begin(), message.name.end()).size() == values.size() &&
         std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}
}
