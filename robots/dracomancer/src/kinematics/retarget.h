// Heavy numerical parts of the Python retarget package (scripts/retarget/).
// Python parses URDF/YAML and validates configuration; these classes run the
// per-cycle FK, centerline sampling, shape solve, and finite-difference
// Jacobians that dominate the shape controller and haptic feedback budgets.
#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <string>
#include <vector>

namespace dracomancer::retarget
{
using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using VectorX = Eigen::VectorXd;
using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Shape = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Points = std::vector<Vector3>;

constexpr int kDragonJoints = 6;
constexpr int kPackedWidth = 16;  // Row-major rotation, translation, unit axis, joint index (-1: fixed).

struct Joint
{
  Eigen::Isometry3d origin;
  Vector3 axis;
  int index;
};
using Chain = std::vector<Joint>;

// Packed serial chain from Python (see retarget.shape.pack_chain).
Chain readChain(const RowMatrix& packed, int joint_count);

// FK of a packed chain; `points` collects the distinct joint positions along it.
Eigen::Isometry3d forward(const Chain& chain, const double* q, Points* points = nullptr);

// Equal arc-length samples of a polyline, (p - reference) / length rotated by `rotation`.
Shape sampleCenterline(const Points& points, const Matrix3& rotation, const Vector3& reference, int samples);

// Central finite differences of a vector function, with the same checks as
// retarget.shape.finite_jacobian (the base value is evaluated and validated).
template <typename Function>
Eigen::MatrixXd finiteJacobian(Function function, const VectorX& position, double step)
{
  if (!position.allFinite())
    throw std::invalid_argument("position must be a finite vector");
  if (!std::isfinite(step) || step <= 0.)
    throw std::invalid_argument("step must be positive and finite");
  const VectorX base = function(position);
  if (!base.allFinite())
    throw std::invalid_argument("mapping must return a finite vector");
  Eigen::MatrixXd result(base.size(), position.size());
  for (Eigen::Index column = 0; column < position.size(); ++column)
  {
    VectorX plus = position, minus = position;
    plus[column] += step;
    minus[column] -= step;
    const VectorX high = function(plus), low = function(minus);
    if (high.size() != base.size() || low.size() != base.size())
      throw std::invalid_argument("mapping output size changed");
    result.col(column) = (high - low) / (2. * step);
  }
  if (!result.allFinite())
    throw std::invalid_argument("mapping derivative is not finite");
  return result;
}

// Operator arm(s): torso + shoulder/elbow/wrist/hand (single) or
// first hand -> shoulders -> second hand (bimanual; Python passes right, left).
class HumanShape
{
public:
  struct Node
  {
    Chain chain;
    Vector3 offset;
  };

  // `arms` holds one node list (single) or two (first arm is traversed hand -> shoulder).
  HumanShape(std::vector<std::vector<Node>> arms, const Vector3& torso, const VectorX& lower,
             const VectorX& upper, const Matrix3& alignment, int samples);
  Points points(const VectorX& q) const;
  Shape shape(const VectorX& q) const;
  int size() const { return static_cast<int>(lower_.size()); }
  bool bimanual() const { return arms_.size() == 2; }

private:
  Points arm(const std::vector<Node>& nodes, const VectorX& q) const;
  std::vector<std::vector<Node>> arms_;
  Vector3 torso_;
  VectorX lower_, upper_;
  Matrix3 alignment_;
  int samples_;
};

// DRAGON physical polyline rooted at the link4 tail, optionally centered in
// FC axes about joint2_pitch (bimanual).
class DragonShape
{
public:
  // `frames` holds the link1->fc and link1->inter_joint2 chains needed for centered shapes.
  DragonShape(Chain chain, std::optional<std::pair<Chain, Chain>> frames, const Vector3& tail, const Vector6& lower,
              const Vector6& upper);
  Shape shape(const Vector6& q, int samples, const Matrix3& alignment, bool centered) const;
  const Vector6& lower() const { return lower_; }
  const Vector6& upper() const { return upper_; }

private:
  Chain chain_;
  std::optional<std::pair<Chain, Chain>> frames_;
  Vector3 tail_;
  Vector6 lower_, upper_;
};

struct SolverConfig
{
  int samples;
  Matrix3 dragon_alignment;
  VectorX sqrt_weights;  // 3 * samples
  Vector6 rest;
  double continuity, rest_weight, damping, difference_step, tolerance, budget;
  int iterations;
};

struct SolveResult
{
  Vector6 q;
  double rmse, seconds;
  int iterations;
  bool ok;
};

// eq:shape-retargeting: bounded damped Gauss-Newton fit of the DRAGON
// centerline to the operator centerline, with continuity and rest terms.
class ShapeMapping
{
public:
  ShapeMapping(HumanShape human, DragonShape dragon, SolverConfig config);
  Shape humanShape(const VectorX& q) const { return human_.shape(q); }
  Shape dragonShape(const Vector6& q) const;
  SolveResult solve(const Shape& target, const Vector6& previous, const std::optional<Vector6>& initial) const;
  // d(q_robot)/d(q_human) with frozen history and a common warm start.
  Eigen::MatrixXd mappingJacobian(const VectorX& human, const Vector6& previous,
                                  std::optional<Vector6> nominal) const;
  const HumanShape& human() const { return human_; }

private:
  HumanShape human_;
  DragonShape dragon_;
  SolverConfig config_;
};

// Whole-robot tree for contact geometry (joints in topological order).
class ContactTree
{
public:
  enum Kind
  {
    kFixed = 0,
    kRevolute = 1,
    kPrismatic = 2
  };
  struct TreeJoint
  {
    int parent, child, kind, index;  // index into the movable position vector, -1 if fixed
    Eigen::Isometry3d offset;
    Vector3 axis;
  };
  struct Mass
  {
    int link;
    double mass;
    Vector3 center;
  };

  ContactTree(int links, int fc, std::vector<TreeJoint> joints, std::vector<Mass> masses, int movable);
  std::vector<Eigen::Isometry3d> transforms(const VectorX& positions) const;
  Eigen::Isometry3d pointPose(const VectorX& positions, int link, const Vector3& point) const;
  // Rows: FC-axis linear displacement relative to the CoG (minus the anchor
  // point when anchored), then the infinitesimal rotation.
  Eigen::MatrixXd jacobian(const VectorX& positions, const std::vector<int>& columns, int link, const Vector3& point,
                           std::optional<std::pair<int, Vector3>> anchor) const;

private:
  int links_, fc_, movable_;
  std::vector<TreeJoint> joints_;
  std::vector<Mass> masses_;
  double total_mass_;
};
}  // namespace dracomancer::retarget
