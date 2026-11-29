#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dracomancer
{
inline Eigen::Matrix3d axisRotation(const Eigen::Vector3d& axis, double angle)
{
  const double norm = axis.norm();
  if (!axis.allFinite() || !std::isfinite(angle) || norm < 1e-12)
    throw std::invalid_argument("invalid axis or angle");
  return Eigen::AngleAxisd(angle, axis / norm).toRotationMatrix();
}

inline Eigen::Quaterniond eulerQuaternion(const Eigen::Vector3d& rpy)
{
  if (!rpy.allFinite())
    throw std::invalid_argument("expected three finite angles");
  // Intrinsic Rz(yaw) * Ry(pitch) * Rx(roll), matching the ROS convention.
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
}

inline Eigen::Matrix3d quaternionMatrix(const Eigen::Vector4d& xyzw)
{
  Eigen::Quaterniond orientation(xyzw.w(), xyzw.x(), xyzw.y(), xyzw.z());
  if (!xyzw.allFinite() || orientation.norm() < 1e-9)
    throw std::invalid_argument("invalid orientation");
  return orientation.normalized().toRotationMatrix();
}

inline Eigen::Vector3d matrixRpy(const Eigen::Matrix3d& rotation)
{
  const double horizontal = std::hypot(rotation(0, 0), rotation(1, 0));
  const double pitch = std::atan2(-rotation(2, 0), horizontal);
  if (horizontal < 1e-9)
    return {0., pitch, std::atan2(-rotation(0, 1), rotation(1, 1))};
  return {std::atan2(rotation(2, 1), rotation(2, 2)), pitch, std::atan2(rotation(1, 0), rotation(0, 0))};
}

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
