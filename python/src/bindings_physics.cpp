// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "data-structures/SpatialHash.hpp"
#include "math/Types.hpp"
#include "physics/AttachmentConstraint.hpp"
#include "physics/BendingConstraint.hpp"
#include "physics/CapsuleCollider.hpp"
#include "physics/Collider.hpp"
#include "physics/Constraint.hpp"
#include "physics/DistanceConstraint.hpp"
#include "physics/MeshCollider.hpp"
#include "physics/Particle.hpp"
#include "physics/PlaneCollider.hpp"
#include "physics/SphereCollider.hpp"
#include "physics/VolumeConstraint.hpp"

namespace Tissu::Python {

namespace py = pybind11;

void bind_physics(py::module_& m) {
    py::class_<Particle>(m, "Particle")
        .def(py::init<const Eigen::Vector3d&>(), py::arg("initial_pos"))
        .def("get_position", &Particle::getPosition)
        .def("set_position", &Particle::setPosition, py::arg("position"))
        .def("get_old_position", &Particle::getOldPosition)
        .def("set_old_position", &Particle::setOldPosition,
             py::arg("old_position"))
        .def("get_inverse_mass", &Particle::getInverseMass)
        .def("set_inverse_mass", &Particle::setInverseMass,
             py::arg("inverse_mass"))
        .def("get_velocity", &Particle::getVelocity)
        .def("add_force", &Particle::addForce, py::arg("force"))
        .def("integrate", &Particle::integrate, py::arg("dt"));

    py::class_<Constraint, std::unique_ptr<Constraint>>(m, "Constraint")
        .def("reset_lambda", &Constraint::resetLambda);

    py::class_<DistanceConstraint, Constraint,
               std::unique_ptr<DistanceConstraint>>(m, "DistanceConstraint")
        .def(py::init<int, int, double, double>(), py::arg("idA"),
             py::arg("idB"), py::arg("restLength"), py::arg("compliance"));

    py::class_<BendingConstraint, Constraint,
               std::unique_ptr<BendingConstraint>>(m, "BendingConstraint")
        .def(py::init<int, int, int, int, double, double>(), py::arg("idA"),
             py::arg("idB"), py::arg("idC"), py::arg("idD"),
             py::arg("restAngle"), py::arg("compliance"));

    py::class_<VolumeConstraint, Constraint, std::unique_ptr<VolumeConstraint>>(
        m, "VolumeConstraint")
        .def(py::init<const std::vector<Triangle>&,
                      const std::vector<Particle>&, double>(),
             py::arg("triangles"), py::arg("particles"), py::arg("compliance"))
        .def("get_rest_volume", &VolumeConstraint::getRestVolume);

    py::class_<AttachmentConstraint, Constraint,
               std::unique_ptr<AttachmentConstraint>>(m, "AttachmentConstraint")
        .def(py::init<int, std::shared_ptr<Collider>, int, double, double>(),
             py::arg("particle_id"), py::arg("collider"),
             py::arg("target_vertex_id"), py::arg("compliance") = 0.0,
             py::arg("rest_length") = 0.0)
        .def(py::init<int, std::shared_ptr<Collider>, const Eigen::Vector3d&,
                      double, double>(),
             py::arg("particle_id"), py::arg("collider"),
             py::arg("local_anchor"), py::arg("compliance") = 0.0,
             py::arg("rest_length") = 0.0)
        .def("get_particle_id", &AttachmentConstraint::getParticleId);

    py::class_<Collider, std::shared_ptr<Collider>>(m, "Collider")
        .def("get_friction", &Collider::getFriction)
        .def("set_friction", &Collider::setFriction, py::arg("friction"))
        .def("get_name", &Collider::getName)
        .def("set_name", &Collider::setName, py::arg("name"))
        .def("get_position", &Collider::getPosition)
        .def("get_rotation", &Collider::getRotation);

    py::class_<PlaneCollider, Collider, std::shared_ptr<PlaneCollider>>(
        m, "PlaneCollider")
        .def(py::init<const Eigen::Vector3d&, const Eigen::Vector3d&, double>(),
             py::arg("origin"), py::arg("normal"), py::arg("friction"));

    py::class_<SphereCollider, Collider, std::shared_ptr<SphereCollider>>(
        m, "SphereCollider")
        .def(py::init<const Eigen::Vector3d&, double, double>(),
             py::arg("center"), py::arg("radius"), py::arg("friction"));

    py::class_<CapsuleCollider, Collider, std::shared_ptr<CapsuleCollider>>(
        m, "CapsuleCollider")
        .def(py::init<double, const Eigen::Vector3d&, const Eigen::Vector3d&,
                      double>(),
             py::arg("radius"), py::arg("start"), py::arg("end"),
             py::arg("friction"));

    py::class_<MeshCollider, Collider, std::shared_ptr<MeshCollider>>(
        m, "MeshCollider")
        .def(py::init<const std::string&, double>(), py::arg("mesh_path"),
             py::arg("friction"))
        .def(py::init<const std::vector<Eigen::Vector3d>&,
                      const std::vector<std::array<int, 3>>&, double>(),
             py::arg("vertices"), py::arg("triangles"), py::arg("friction"))
        .def("get_mesh_path", &MeshCollider::getMeshPath)
        .def("get_world_vertices", &MeshCollider::getWorldVertices);

    py::class_<SpatialHash>(m, "SpatialHash")
        .def(py::init<int, double>(), py::arg("table_size"),
             py::arg("cell_size"))
        .def("build", &SpatialHash::build, py::arg("particles"))
        .def("query", &SpatialHash::query, py::arg("particles"), py::arg("pos"),
             py::arg("radius"), py::arg("out_neighbors"));
}

} // namespace Tissu::Python
