#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dracomancer
{
// Rotation conversions live in the Python package (scripts/retarget/pose.py).
using JointVector = Eigen::Matrix<double, 6, 1>;

inline JointVector limitStep(const JointVector& current, const JointVector& target, const JointVector& velocity,
                             double dt, double max_step)
{
  if (!current.allFinite() || !target.allFinite() || !velocity.allFinite() ||
      !std::isfinite(dt) || dt < 0. || !std::isfinite(max_step) || max_step <= 0. ||
      (velocity.array() <= 0.).any())
    throw std::invalid_argument("invalid rate limit");
  const JointVector bound = (velocity.array() * dt).min(max_step);
  return current + (target - current).cwiseMax(-bound).cwiseMin(bound);
}
}
