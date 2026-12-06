// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <memory>
#include <optional>
#include <tuple>
#include <variant>
#include <vector>

#include <fcl/geometry/bvh/BVH_model.h>
#include <fcl/geometry/shape/cylinder.h>
#include <fcl/narrowphase/collision.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using Mesh = fcl::BVHModel<fcl::OBBRSSd>;
using Cylinder = std::pair<double, double>;
using Shape = std::variant<Cylinder, py::array_t<double>>;
using Pair = std::array<size_t, 2>;

// Geometry is expressed in each URDF collision frame.
class CollisionMeshes {
 public:
  CollisionMeshes(const std::vector<Shape>& geometry,
                  const std::vector<Pair>& pairs) : pairs_(pairs) {
    for (const auto& shape : geometry) {
      if (const auto* cylinder = std::get_if<Cylinder>(&shape)) {
        auto solid = std::make_shared<fcl::Cylinderd>(cylinder->first, cylinder->second);
        objects_.emplace_back(std::make_unique<fcl::CollisionObjectd>(solid));
        continue;
      }
      auto p = std::get<py::array_t<double>>(shape).unchecked<3>();
      auto mesh = std::make_shared<Mesh>();
      mesh->beginModel();
      for (py::ssize_t i = 0; i < p.shape(0); ++i) {
        auto vertex = [&](int j) { return fcl::Vector3d(p(i, j, 0), p(i, j, 1), p(i, j, 2)); };
        mesh->addTriangle(vertex(0), vertex(1), vertex(2));
      }
      mesh->endModel();
      objects_.emplace_back(std::make_unique<fcl::CollisionObjectd>(mesh));
    }
  }

  std::optional<std::tuple<py::ssize_t, size_t, size_t>> first_contact(const py::array_t<double>& transforms) {
    const auto p = transforms.unchecked<4>();
    py::gil_scoped_release release;  // Cancel callbacks run during validation.
    for (py::ssize_t k = 0; k < p.shape(0); ++k) {
      for (size_t i = 0; i < objects_.size(); ++i) {
        fcl::Transform3d tf = fcl::Transform3d::Identity();
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 4; ++c) tf(r, c) = p(k, i, r, c);
        objects_[i]->setTransform(tf);
        objects_[i]->computeAABB();
      }
      for (auto [i, j] : pairs_) {
        auto& a = objects_[i];
        auto& b = objects_[j];
        if (!a->getAABB().overlap(b->getAABB())) continue;
        fcl::CollisionResultd result;
        if (fcl::collide(a.get(), b.get(), fcl::CollisionRequestd(), result))
          return std::make_tuple(k, i, j);
      }
    }
    return std::nullopt;
  }

 private:
  std::vector<std::unique_ptr<fcl::CollisionObjectd>> objects_;
  std::vector<Pair> pairs_;
};

PYBIND11_MODULE(_openarm_collision, m) {
  py::class_<CollisionMeshes>(m, "CollisionMeshes")
    .def(py::init<const std::vector<Shape>&, const std::vector<Pair>&>())
    .def("first_contact", &CollisionMeshes::first_contact);
}
