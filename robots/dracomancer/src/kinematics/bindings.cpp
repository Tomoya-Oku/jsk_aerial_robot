// pybind11 module retarget._kernel: Python wrappers live in scripts/retarget/.
#include "../control/math.h"
#include "retarget.h"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace dracomancer::retarget;

namespace
{
RowMatrix toMatrix(const Points& points)
{
  RowMatrix result(points.size(), 3);
  for (std::size_t i = 0; i < points.size(); ++i)
    result.row(i) = points[i].transpose();
  return result;
}

std::optional<std::pair<Chain, Chain>> readFrames(const std::optional<std::pair<RowMatrix, RowMatrix>>& frames)
{
  if (!frames)
    return std::nullopt;
  return std::make_pair(readChain(frames->first, kDragonJoints), readChain(frames->second, kDragonJoints));
}
}  // namespace

PYBIND11_MODULE(_kernel, m)
{
  m.doc() = "Dracomancer retargeting kernels: centerlines, shape solve, and contact Jacobians.";

  m.def("limit_step", &dracomancer::limitStep, py::arg("current"), py::arg("target"), py::arg("velocity"),
        py::arg("dt"), py::arg("max_step"), "Limit each joint using elapsed time.");

  py::class_<DragonShape>(m, "DragonShape")
      .def(py::init([](const RowMatrix& chain, const std::optional<std::pair<RowMatrix, RowMatrix>>& frames,
                       const Vector3& tail, const Vector6& lower, const Vector6& upper)
                    { return DragonShape(readChain(chain, kDragonJoints), readFrames(frames), tail, lower, upper); }),
           py::arg("chain"), py::arg("frames"), py::arg("tail"), py::arg("lower"), py::arg("upper"))
      .def(
          "centerlines",
          [](const DragonShape& dragon, const RowMatrix& angles, int samples, const Matrix3& alignment, bool centered)
          {
            if (angles.size() && angles.cols() != kDragonJoints)
              throw std::invalid_argument("invalid joint angle batch");
            py::array_t<double> result({static_cast<py::ssize_t>(angles.rows()), static_cast<py::ssize_t>(samples),
                                        static_cast<py::ssize_t>(3)});
            auto out = result.mutable_unchecked<3>();
            for (Eigen::Index n = 0; n < angles.rows(); ++n)
            {
              const Shape shape = dragon.shape(angles.row(n).transpose(), samples, alignment, centered);
              for (int i = 0; i < samples; ++i)
                for (int k = 0; k < 3; ++k)
                  out(n, i, k) = shape(i, k);
            }
            return result;
          },
          py::arg("angles"), py::arg("samples"), py::arg("alignment"), py::arg("centered"));

  py::class_<HumanShape>(m, "HumanShape")
      .def(py::init(
               [](const std::vector<std::vector<std::pair<RowMatrix, Vector3>>>& arms, const Vector3& torso,
                  const VectorX& lower, const VectorX& upper, const Matrix3& alignment, int samples)
               {
                 std::vector<std::vector<HumanShape::Node>> nodes;
                 for (const auto& arm : arms)
                 {
                   nodes.emplace_back();
                   for (const auto& [chain, offset] : arm)
                     nodes.back().push_back({readChain(chain, static_cast<int>(lower.size())), offset});
                 }
                 return HumanShape(std::move(nodes), torso, lower, upper, alignment, samples);
               }),
           py::arg("arms"), py::arg("torso"), py::arg("lower"), py::arg("upper"), py::arg("alignment"),
           py::arg("samples"))
      .def("points", [](const HumanShape& human, const VectorX& q) { return toMatrix(human.points(q)); })
      .def("shape", &HumanShape::shape);

  py::class_<ShapeMapping>(m, "ShapeMapping")
      .def(py::init(
               [](const HumanShape& human, const DragonShape& dragon, int samples, const Matrix3& dragon_alignment,
                  const VectorX& sqrt_weights, const Vector6& rest, double continuity, double rest_weight,
                  double damping, double difference_step, double tolerance, double budget, int iterations)
               {
                 return ShapeMapping(human, dragon,
                                     SolverConfig{samples, dragon_alignment, sqrt_weights, rest, continuity,
                                                  rest_weight, damping, difference_step, tolerance, budget,
                                                  iterations});
               }),
           py::arg("human"), py::arg("dragon"), py::arg("samples"), py::arg("dragon_alignment"),
           py::arg("sqrt_weights"), py::arg("rest"), py::arg("continuity"), py::arg("rest_weight"),
           py::arg("damping"), py::arg("difference_step"), py::arg("tolerance"), py::arg("budget"),
           py::arg("iterations"))
      .def("human_shape", &ShapeMapping::humanShape)
      .def("human_points", [](const ShapeMapping& mapping, const VectorX& q)
           { return toMatrix(mapping.human().points(q)); })
      .def("dragon_shape", &ShapeMapping::dragonShape)
      .def(
          "solve",
          [](const ShapeMapping& mapping, const Shape& target, const Vector6& previous,
             const std::optional<Vector6>& initial)
          {
            const auto result = mapping.solve(target, previous, initial);
            py::dict out;
            out["q"] = Eigen::VectorXd(result.q);
            out["rmse"] = result.rmse;
            out["seconds"] = result.seconds;
            out["iterations"] = result.iterations;
            out["ok"] = result.ok;
            out["status"] = result.ok ? "success" : "timeout";
            return out;
          },
          py::arg("target"), py::arg("previous"), py::arg("initial") = py::none())
      .def("mapping_jacobian", &ShapeMapping::mappingJacobian, py::arg("human"), py::arg("previous"),
           py::arg("nominal") = py::none());

  py::class_<ContactTree>(m, "ContactTree")
      .def(py::init(
               [](int links, int fc,
                  const std::vector<std::tuple<int, int, int, int, Eigen::Matrix4d, Vector3>>& joints,
                  const std::vector<std::tuple<int, double, Vector3>>& masses, int movable)
               {
                 std::vector<ContactTree::TreeJoint> tree;
                 for (const auto& [parent, child, kind, index, offset, axis] : joints)
                 {
                   ContactTree::TreeJoint joint{parent, child, kind, index, Eigen::Isometry3d::Identity(), axis};
                   joint.offset.matrix() = offset;
                   tree.push_back(joint);
                 }
                 std::vector<ContactTree::Mass> mass_list;
                 for (const auto& [link, mass, center] : masses)
                   mass_list.push_back({link, mass, center});
                 return ContactTree(links, fc, std::move(tree), std::move(mass_list), movable);
               }),
           py::arg("links"), py::arg("fc"), py::arg("joints"), py::arg("masses"), py::arg("movable"))
      .def("transforms",
           [](const ContactTree& tree, const VectorX& positions)
           {
             std::vector<Eigen::Matrix4d> frames;
             for (const auto& frame : tree.transforms(positions))
               frames.push_back(frame.matrix());
             return frames;
           })
      .def(
          "point_pose", [](const ContactTree& tree, const VectorX& positions, int link, const Vector3& point)
          { return Eigen::Matrix4d(tree.pointPose(positions, link, point).matrix()); },
          py::arg("positions"), py::arg("link"), py::arg("point"))
      .def(
          "jacobian",
          [](const ContactTree& tree, const VectorX& positions, const std::vector<int>& columns, int link,
             const Vector3& point, const std::optional<std::pair<int, Vector3>>& anchor)
          { return tree.jacobian(positions, columns, link, point, anchor); },
          py::arg("positions"), py::arg("columns"), py::arg("link"), py::arg("point"),
          py::arg("anchor") = py::none());
}
