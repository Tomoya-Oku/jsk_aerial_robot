// Ports of the per-cycle computations in scripts/retarget/{shape,contacts}.py.
// Each function keeps the Python semantics (checks, tolerances, iteration
// order) so the shape controller and haptic feedback behave the same.
#include "retarget.h"

#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <chrono>

namespace dracomancer::retarget
{
namespace
{
constexpr double kMinSegment = 1e-10;
constexpr double kLimitTolerance = 1e-8;
constexpr double kBoundTolerance = 1e-10;
constexpr std::array<double, 8> kLineSearch{1., .5, .25, .125, .0625, .03125, .015625, .0078125};
}  // namespace

Chain readChain(const RowMatrix& packed, int joint_count)
{
  if (packed.size() && packed.cols() != kPackedWidth)
    throw std::invalid_argument("invalid packed URDF chain");
  Chain chain;
  chain.reserve(packed.rows());
  for (Eigen::Index i = 0; i < packed.rows(); ++i)
  {
    const auto row = packed.row(i);
    const double index = row[15];
    if (!row.allFinite() || index < -1 || index >= joint_count || std::floor(index) != index)
      throw std::invalid_argument("invalid packed URDF joint");
    Joint joint{Eigen::Isometry3d::Identity(), Vector3(row[12], row[13], row[14]), static_cast<int>(index)};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        joint.origin.linear()(r, c) = row[r * 3 + c];
    joint.origin.translation() = Vector3(row[9], row[10], row[11]);
    if (joint.index >= 0 && std::abs(joint.axis.squaredNorm() - 1.) > 1e-8)
      throw std::invalid_argument("invalid packed URDF axis");
    chain.push_back(joint);
  }
  return chain;
}

Eigen::Isometry3d forward(const Chain& chain, const double* q, Points* points)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  for (const Joint& joint : chain)
  {
    pose = pose * joint.origin;
    if (points && (pose.translation() - points->back()).norm() > kMinSegment)
      points->push_back(pose.translation());
    if (joint.index >= 0)
      pose.rotate(Eigen::AngleAxisd(q[joint.index], joint.axis));
  }
  return pose;
}

Shape sampleCenterline(const Points& points, const Matrix3& rotation, const Vector3& reference, int samples)
{
  if (points.size() < 2 || samples < 2)
    throw std::invalid_argument("invalid centerline points");
  std::vector<double> arc(points.size(), 0.);
  for (std::size_t i = 1; i < points.size(); ++i)
  {
    const double length = (points[i] - points[i - 1]).norm();
    if (!(length > kMinSegment) || !std::isfinite(length))
      throw std::invalid_argument("zero-length segment or invalid sample count");
    arc[i] = arc[i - 1] + length;
  }
  const double total = arc.back();
  Shape result(samples, 3);
  std::size_t segment = 1;
  for (int i = 0; i < samples; ++i)
  {
    const double distance = i == samples - 1 ? total : total * static_cast<double>(i) / (samples - 1);
    while (segment + 1 < points.size() && distance > arc[segment])
      ++segment;
    const double weight = (distance - arc[segment - 1]) / (arc[segment] - arc[segment - 1]);
    const Vector3 point = points[segment - 1] + weight * (points[segment] - points[segment - 1]);
    result.row(i) = (rotation * (point - reference) / total).transpose();
  }
  return result;
}

HumanShape::HumanShape(std::vector<std::vector<Node>> arms, const Vector3& torso, const VectorX& lower,
                       const VectorX& upper, const Matrix3& alignment, int samples)
  : arms_(std::move(arms)), torso_(torso), lower_(lower), upper_(upper), alignment_(alignment), samples_(samples)
{
  if ((arms_.size() != 1 && arms_.size() != 2) || lower_.size() != upper_.size() || samples_ < 2 ||
      !torso_.allFinite() || !alignment_.allFinite())
    throw std::invalid_argument("invalid human shape configuration");
  for (const auto& nodes : arms_)
    if (nodes.size() != 4)
      throw std::invalid_argument("shoulder/elbow/wrist/hand points required");
}

Points HumanShape::arm(const std::vector<Node>& nodes, const VectorX& q) const
{
  Points points;
  points.reserve(nodes.size());
  for (const auto& node : nodes)
  {
    const auto pose = forward(node.chain, q.data());
    points.push_back(pose.linear() * node.offset + pose.translation());
  }
  return points;
}

Points HumanShape::points(const VectorX& q) const
{
  if (q.size() != lower_.size())
    throw std::invalid_argument("unexpected human joint count");
  for (Eigen::Index i = 0; i < q.size(); ++i)
  {
    if (!std::isfinite(q[i]))
      throw std::invalid_argument("non-finite joint angle");
    // Unbounded (continuous) joints carry infinite limits.
    if (!(lower_[i] - kLimitTolerance <= q[i] && q[i] <= upper_[i] + kLimitTolerance))
      throw std::invalid_argument("input joint outside URDF limits");
  }
  if (!bimanual())
  {
    Points points{torso_};
    const auto arm_points = arm(arms_[0], q);
    points.insert(points.end(), arm_points.begin(), arm_points.end());
    return points;
  }
  // Bimanual centerline: first hand -> first shoulder, then second shoulder -> second hand
  // (Python passes the right arm first: right hand -> shoulders -> left hand).
  auto points = arm(arms_[0], q);
  std::reverse(points.begin(), points.end());
  const auto second = arm(arms_[1], q);
  points.insert(points.end(), second.begin(), second.end());
  return points;
}

Shape HumanShape::shape(const VectorX& q) const
{
  const auto points = this->points(q);
  // Bimanual shapes are centered between the shoulders; single arms at the torso.
  const Vector3 reference = bimanual() ? Vector3(.5 * (points[3] + points[4])) : points[0];
  return sampleCenterline(points, alignment_, reference, samples_);
}

DragonShape::DragonShape(Chain chain, std::optional<std::pair<Chain, Chain>> frames, const Vector3& tail,
                         const Vector6& lower, const Vector6& upper)
  : chain_(std::move(chain)), frames_(std::move(frames)), tail_(tail), lower_(lower), upper_(upper)
{
  if (!tail_.allFinite() || !lower_.allFinite() || !upper_.allFinite() || (lower_.array() >= upper_.array()).any())
    throw std::invalid_argument("invalid DRAGON shape configuration");
}

Shape DragonShape::shape(const Vector6& q, int samples, const Matrix3& alignment, bool centered) const
{
  if (!q.allFinite())
    throw std::invalid_argument("invalid joint angle batch");
  if (centered && ((q.array() < lower_.array() - kLimitTolerance).any() ||
                   (q.array() > upper_.array() + kLimitTolerance).any()))
    throw std::invalid_argument("input joint outside URDF limits");
  if (centered && !frames_)
    throw std::invalid_argument("centered DRAGON shape requires fc and inter_joint2 frames");
  Points points{Vector3::Zero()};
  const auto end = forward(chain_, q.data(), &points);
  const Vector3 tip = end * tail_;
  points.push_back(tip);
  std::reverse(points.begin(), points.end());
  // Work in link1 coordinates. Composing through the common root cancels it
  // when expressing the points in FC axes about the middle joint.
  Matrix3 frame = end.linear();
  Vector3 reference = tip;
  if (centered)
  {
    frame = forward(frames_->first, q.data()).linear();
    reference = forward(frames_->second, q.data()).translation();
  }
  return sampleCenterline(points, alignment * frame.transpose(), reference, samples);
}

ShapeMapping::ShapeMapping(HumanShape human, DragonShape dragon, SolverConfig config)
  : human_(std::move(human)), dragon_(std::move(dragon)), config_(std::move(config))
{
  if (config_.sqrt_weights.size() != 3 * config_.samples || config_.iterations < 1 || config_.samples < 2)
    throw std::invalid_argument("invalid solver configuration");
}

Shape ShapeMapping::dragonShape(const Vector6& q) const
{
  return dragon_.shape(q, config_.samples, config_.dragon_alignment, human_.bimanual());
}

SolveResult ShapeMapping::solve(const Shape& target, const Vector6& previous,
                                const std::optional<Vector6>& initial) const
{
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - start).count(); };
  const Vector6 &lower = dragon_.lower(), &upper = dragon_.upper();
  if (!previous.allFinite() || (initial && !initial->allFinite()))
    throw std::invalid_argument("expected 6 finite values");
  Vector6 q = initial ? *initial : previous;
  if (target.rows() != config_.samples || !target.allFinite())
    throw std::invalid_argument("invalid target shape");
  if ((q.array() < lower.array() - kLimitTolerance).any() || (q.array() > upper.array() + kLimitTolerance).any())
    throw std::invalid_argument("previous command outside DRAGON limits");
  q = q.cwiseMax(lower).cwiseMin(upper);

  const auto residual = [&](const Vector6& value) -> VectorX
  {
    const Shape difference = dragonShape(value) - target;  // Row-major: same order as numpy ravel().
    return Eigen::Map<const VectorX>(difference.data(), difference.size()).cwiseProduct(config_.sqrt_weights);
  };
  const auto cost = [&](const Vector6& value, const VectorX& r)
  {
    return r.squaredNorm() + config_.continuity * (value - previous).squaredNorm() +
           config_.rest_weight * (value - config_.rest).squaredNorm();
  };

  VectorX r = residual(q);
  int n = 0;
  for (int iteration = 1; iteration <= config_.iterations; ++iteration)
  {
    n = iteration;
    if (elapsed() > config_.budget)
      break;
    // Forward differences that stay inside the upper joint bound.
    Vector6 steps;
    for (int i = 0; i < kDragonJoints; ++i)
      steps[i] = q[i] + config_.difference_step <= upper[i] ? config_.difference_step : -config_.difference_step;
    Eigen::MatrixXd jacobian(r.size(), kDragonJoints);
    for (int i = 0; i < kDragonJoints; ++i)
    {
      Vector6 perturbed = q;
      perturbed[i] += steps[i];
      jacobian.col(i) = (residual(perturbed) - r) / steps[i];
    }
    const Eigen::Matrix<double, 6, 6> lhs =
        jacobian.transpose() * jacobian +
        (config_.continuity + config_.rest_weight + config_.damping) * Eigen::Matrix<double, 6, 6>::Identity();
    const Vector6 rhs = -jacobian.transpose() * r - config_.continuity * (q - previous) -
                        config_.rest_weight * (q - config_.rest);
    // An unconstrained GN step followed by clipping can stall at a bound:
    // outward yaw motion can dominate the other useful directions. Solve
    // again on the free axes when an active bound blocks that direction.
    std::array<bool, kDragonJoints> free;
    free.fill(true);
    Vector6 step = Vector6::Zero();
    for (int pass = 0; pass < 7; ++pass)
    {
      step.setZero();
      std::vector<int> axes;
      for (int i = 0; i < kDragonJoints; ++i)
        if (free[i])
          axes.push_back(i);
      if (axes.empty())
        break;
      const int count = static_cast<int>(axes.size());
      Eigen::MatrixXd sub(count, count);
      VectorX sub_rhs(count);
      for (int a = 0; a < count; ++a)
      {
        sub_rhs[a] = rhs[axes[a]];
        for (int b = 0; b < count; ++b)
          sub(a, b) = lhs(axes[a], axes[b]);
      }
      const VectorX solution = sub.partialPivLu().solve(sub_rhs);
      for (int a = 0; a < count; ++a)
        step[axes[a]] = solution[a];
      bool blocked = false;
      for (int i = 0; i < kDragonJoints; ++i)
        if (free[i] && ((q[i] >= upper[i] - kBoundTolerance && step[i] > 0) ||
                        (q[i] <= lower[i] + kBoundTolerance && step[i] < 0)))
        {
          free[i] = false;
          blocked = true;
        }
      if (!blocked)
        break;
    }
    if (!step.allFinite())
      throw std::invalid_argument("non-finite solver step");
    if (step.norm() < config_.tolerance)
      break;
    const double old_cost = cost(q, r);
    bool improved = false;
    for (double fraction : kLineSearch)
    {
      const Vector6 candidate = (q + fraction * step).cwiseMax(lower).cwiseMin(upper);
      VectorX candidate_residual = residual(candidate);
      if (cost(candidate, candidate_residual) < old_cost)
      {
        q = candidate;
        r = std::move(candidate_residual);
        improved = true;
        break;
      }
    }
    if (!improved)
      break;
  }
  const double seconds = elapsed();
  const bool ok = seconds <= config_.budget;
  // An over-budget iterate is never forwarded, even if its cost improved.
  if (!ok)
  {
    q = previous;
    r = residual(q);
  }
  return SolveResult{q, r.norm(), seconds, n, ok};
}

Eigen::MatrixXd ShapeMapping::mappingJacobian(const VectorX& human, const Vector6& previous,
                                              std::optional<Vector6> nominal) const
{
  if (!nominal)
  {
    const auto result = solve(humanShape(human), previous, std::nullopt);
    if (!result.ok)
      throw std::invalid_argument("nominal shape mapping unavailable");
    nominal = result.q;
  }
  const auto reference = [&](const VectorX& value) -> VectorX
  {
    const auto result = solve(humanShape(value), previous, nominal);
    if (!result.ok)
      throw std::invalid_argument("perturbed shape mapping unavailable");
    return result.q;
  };
  return finiteJacobian(reference, human, config_.difference_step);
}

ContactTree::ContactTree(int links, int fc, std::vector<TreeJoint> joints, std::vector<Mass> masses, int movable)
  : links_(links), fc_(fc), movable_(movable), joints_(std::move(joints)), masses_(std::move(masses)), total_mass_(0.)
{
  for (const auto& mass : masses_)
    total_mass_ += mass.mass;
  if (fc_ < 0 || fc_ >= links_ || !(total_mass_ > 0.))
    throw std::invalid_argument("invalid URDF roots, mass, FC or tip");
  for (const auto& joint : joints_)
    if (joint.parent < 0 || joint.parent >= links_ || joint.child < 0 || joint.child >= links_ ||
        joint.index >= movable_ || (joint.kind != kFixed && joint.index < 0))
      throw std::invalid_argument("invalid contact tree joint");
}

std::vector<Eigen::Isometry3d> ContactTree::transforms(const VectorX& positions) const
{
  if (positions.size() != movable_)
    throw std::invalid_argument("unexpected robot position count");
  if (!positions.allFinite())
    throw std::invalid_argument("non-finite robot position");
  // Joints arrive in topological order, so each parent frame is already set.
  std::vector<Eigen::Isometry3d> frames(links_, Eigen::Isometry3d::Identity());
  for (const auto& joint : joints_)
  {
    Eigen::Isometry3d motion = Eigen::Isometry3d::Identity();
    if (joint.kind == kRevolute)
      motion.linear() = Eigen::AngleAxisd(positions[joint.index], joint.axis.normalized()).toRotationMatrix();
    else if (joint.kind == kPrismatic)
      motion.translation() = joint.axis * positions[joint.index];
    frames[joint.child] = frames[joint.parent] * joint.offset * motion;
  }
  return frames;
}

Eigen::Isometry3d ContactTree::pointPose(const VectorX& positions, int link, const Vector3& point) const
{
  if (link < 0 || link >= links_ || !point.allFinite())
    throw std::invalid_argument("point must contain three finite coordinates");
  const auto frames = transforms(positions);
  const Eigen::Isometry3d fc_inverse = frames[fc_].inverse();
  Vector3 cog = Vector3::Zero();
  for (const auto& mass : masses_)
    cog += mass.mass * (frames[mass.link] * mass.center);
  cog /= total_mass_;
  // Point pose relative to the CoG, expressed in the fixed FC orientation.
  Eigen::Isometry3d pose = fc_inverse * frames[link];
  pose.translation() += pose.linear() * point;
  pose.translation() -= fc_inverse * cog;
  return pose;
}

Eigen::MatrixXd ContactTree::jacobian(const VectorX& positions, const std::vector<int>& columns, int link,
                                      const Vector3& point, std::optional<std::pair<int, Vector3>> anchor) const
{
  // Thesis eq:anchored-jacobian: fixed base orientation makes base
  // compensation a pure translation, so subtract the anchor's linear
  // Jacobian. The angular contact rows are unchanged.
  const Matrix3 base_rotation = pointPose(positions, link, point).linear();
  VectorX position(columns.size());
  for (std::size_t k = 0; k < columns.size(); ++k)
  {
    if (columns[k] < 0 || columns[k] >= movable_)
      throw std::invalid_argument("invalid Jacobian joint");
    position[k] = positions[columns[k]];
  }
  const auto displacement = [&](const VectorX& value) -> VectorX
  {
    VectorX values = positions;
    for (std::size_t k = 0; k < columns.size(); ++k)
      values[columns[k]] = value[k];
    Eigen::Isometry3d pose = pointPose(values, link, point);
    if (anchor)
      pose.translation() -= pointPose(values, anchor->first, anchor->second).translation();
    const Matrix3 delta = pose.linear() * base_rotation.transpose();
    // Infinitesimal spatial rotation expressed in the FC orientation.
    VectorX result(6);
    result << pose.translation(), .5 * (delta(2, 1) - delta(1, 2)), .5 * (delta(0, 2) - delta(2, 0)),
        .5 * (delta(1, 0) - delta(0, 1));
    return result;
  };
  return finiteJacobian(displacement, position, 1e-6);
}
}  // namespace dracomancer::retarget
