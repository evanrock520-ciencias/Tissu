// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

#include <Eigen/Geometry>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "engine/Cloth.hpp"
#include "engine/ClothMesh.hpp"
#include "engine/World.hpp"
#include "math/Types.hpp"
#include "physics/AerodynamicForce.hpp"
#include "physics/Collider.hpp"
#include "physics/Force.hpp"
#include "physics/Particle.hpp"
#include "physics/Solver.hpp"

namespace Tissu::Python {

namespace py = pybind11;

void bind_engine(py::module_& m) {
    py::class_<World, std::shared_ptr<World>>(m, "World")
        .def(py::init<>())
        .def("add_cloth", &World::addCloth, py::arg("cloth"))
        .def("add_collider", &World::addCollider, py::arg("collider"))
        .def("add_force", &World::addForce, py::arg("force"))
        .def("clear", &World::clear)
        .def("add_plane_collider", &World::addPlaneCollider,
             py::arg("position"), py::arg("normal"), py::arg("friction"),
             py::arg("name"))
        .def("add_sphere_collider", &World::addSphereCollider,
             py::arg("center"), py::arg("radius"), py::arg("friction"),
             py::arg("name"))
        .def("add_capsule_collider", &World::addCapsuleCollider,
             py::arg("start"), py::arg("end"), py::arg("radius"),
             py::arg("friction"), py::arg("name"))
        .def("add_mesh_collider", &World::addMeshCollider, py::arg("path"),
             py::arg("friction"), py::arg("name"))
        .def("set_gravity", &World::setGravity, py::arg("gravity"))
        .def("set_wind", &World::setWind, py::arg("wind"))
        .def("set_air_density", &World::setAirDensity, py::arg("density"))
        .def("set_thickness", &World::setThickness, py::arg("thickness"))
        .def("get_cloths", &World::getCloths)
        .def("get_colliders", &World::getColliders,
             py::return_value_policy::reference_internal)
        .def("get_thickness", &World::getThickness)
        .def("get_gravity", &World::getGravity)
        .def("get_wind", &World::getWind)
        .def("get_air_density", &World::getAirDensity)
        .def(
            "move_collider",
            [](World& self, size_t index, Eigen::Vector3d newPosition,
               Eigen::Vector4d newRotation) // <-- Vector4d, no Quaterniond
            {
                const Eigen::Quaterniond quat(newRotation[3], newRotation[0],
                                              newRotation[1], newRotation[2]);
                self.moveCollider(index, newPosition, quat);
            },
            py::arg("index"), py::arg("new_position"), py::arg("new_rotation"));

    py::class_<Solver, std::shared_ptr<Tissu::Solver>>(m, "Solver")
        .def(py::init<>())
        .def("update", &Solver::update, py::arg("world"), py::arg("delta_time"))
        .def("clear", &Solver::clear)
        .def("add_particle", &Solver::addParticle, py::arg("particle"))
        .def("get_particles",
             static_cast<const std::vector<Particle>& (Solver::*)() const>(
                 &Solver::getParticles),
             py::return_value_policy::reference_internal)
        .def("set_substeps", &Solver::setSubsteps, py::arg("substeps"))
        .def("set_iterations", &Solver::setIterations, py::arg("iterations"))
        .def("get_iterations", &Solver::getIterations)
        .def("get_substeps", &Solver::getSubsteps)
        .def("get_time", &Solver::getCurrentTime)
        .def("get_frame", &Solver::getCurrentFrame)
        .def("add_distance_constraint", &Solver::addDistanceConstraint,
             py::arg("p1"), py::arg("p2"), py::arg("compliance"))
        .def("add_bending_constraint", &Solver::addBendingConstraint,
             py::arg("p1"), py::arg("p2"), py::arg("p3"), py::arg("p4"),
             py::arg("rest_angle"), py::arg("compliance"))
        .def("add_volume_constraint", &Solver::addVolumeConstraint,
             py::arg("triangles"), py::arg("particles"), py::arg("compliance"))
        .def("add_pin", &Solver::addPin, py::arg("particle_id"),
             py::arg("target_position"), py::arg("compliance") = 0.0)
        .def("update_pin", &Solver::updatePin, py::arg("particle_id"),
             py::arg("target_position"))
        .def("unpin", &Solver::removePin, py::arg("particle_id"))
        .def("add_stitch", &Solver::addStitch, py::arg("p1"), py::arg("p2"),
             py::arg("compliance"))
        .def("add_attach", &Solver::addAttach, py::arg("particle_id"),
             py::arg("collider"), py::arg("local_anchor"),
             py::arg("compliance"), py::arg("rest_length"))
        .def("remove_attach", &Solver::removeAttach, py::arg("particle_id"))
        .def("add_attachment", &Solver::addAttachment, py::arg("particle_id"),
             py::arg("collider"), py::arg("target_vertex_id"),
             py::arg("compliance") = 0.0, py::arg("rest_length") = 0.0)
        .def("add_attachment_local", &Solver::addAttachmentLocal,
             py::arg("particle_id"), py::arg("collider"),
             py::arg("local_anchor"), py::arg("compliance") = 0.0,
             py::arg("rest_length") = 0.0)
        .def("remove_attachment", &Solver::removeAttachment,
             py::arg("particle_id"))
        .def("soft_reset", &Solver::softReset)
        .def("set_collision_compliance", &Solver::setCollisionCompliance,
             py::arg("compliance"))
        .def("get_collision_compliance", &Solver::getCollisionCompliance)
        .def("set_static_friction", &Solver::setStaticFriction,
             py::arg("friction"))
        .def("get_static_friction", &Solver::getStaticFriction)
        .def("set_dynamic_friction", &Solver::setDynamicFriction,
             py::arg("friction"))
        .def("get_dynamic_friction", &Solver::getDynamicFriction);

    py::class_<ClothMesh, std::shared_ptr<Tissu::ClothMesh>>(m, "ClothMesh")
        .def(py::init<>())
        .def(
            "init_grid",
            [](ClothMesh& self, int rows, int cols, double spacing,
               Cloth& outCloth, Solver& solver,
               const Eigen::Vector3d& translation, Eigen::Vector4d rotation) {
                const Eigen::Quaterniond quat(rotation[3], rotation[0],
                                              rotation[1], rotation[2]);
                self.initGrid(rows, cols, spacing, outCloth, solver,
                              translation, quat);
            },
            py::arg("rows"), py::arg("cols"), py::arg("spacing"),
            py::arg("out_cloth"), py::arg("solver"),
            py::arg("translation") = Eigen::Vector3d::Zero(),
            py::arg("rotation") = Eigen::Vector4d(0.0, 0.0, 0.0, 1.0))
        .def(
            "build_from_mesh",
            [](ClothMesh& self, const std::vector<Eigen::Vector3d>& positions,
               const std::vector<int>& indices, Cloth& outCloth, Solver& solver,
               const std::string& meshPath, const Eigen::Vector3d& translation,
               Eigen::Vector4d rotation) {
                const Eigen::Quaterniond quat(rotation[3], rotation[0],
                                              rotation[1], rotation[2]);
                self.buildFromMesh(positions, indices, outCloth, solver,
                                   meshPath, translation, quat);
            },
            py::arg("positions"), py::arg("indices"), py::arg("out_cloth"),
            py::arg("solver"), py::arg("mesh_path"),
            py::arg("translation") = Eigen::Vector3d::Zero(),
            py::arg("rotation") = Eigen::Vector4d(0.0, 0.0, 0.0, 1.0));

    py::class_<Tissu::Cloth, std::shared_ptr<Tissu::Cloth>>(m, "Cloth")
        .def(py::init<const std::string&, std::shared_ptr<ClothMaterial>>(),
             py::arg("name"), py::arg("material"))
        .def("get_name", &Cloth::getName)
        .def("get_particle_id", &Cloth::getParticleID, py::arg("row"),
             py::arg("col"))
        .def("get_material", &Cloth::getMaterial)
        .def("is_closed", &Cloth::isClosed)
        .def("get_rest_volume", &Cloth::getRestVolume)
        .def("get_pin", &Cloth::getPin)
        .def("set_pin", &Cloth::setPin, py::arg("pin"))
        .def("set_rest_volume", &Cloth::setRestVolume, py::arg("rest_volume"))
        .def("set_material", &Cloth::setMaterial, py::arg("material"))
        .def("get_particle_indices", &Cloth::getParticleIndices)
        .def("get_aerofaces", &Cloth::getAeroFaces)
        .def("get_triangles",
             [](const Cloth& cloth) {
                 std::vector<int> flat;
                 for (const auto& t : cloth.getTriangles()) {
                     flat.push_back(t.a);
                     flat.push_back(t.b);
                     flat.push_back(t.c);
                 }
                 return flat;
             })
        .def("get_triangles_native",
             [](const Cloth& cloth) { return cloth.getTriangles(); });
}

} // namespace Tissu::Python
