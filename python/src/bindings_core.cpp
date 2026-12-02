// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include <memory>
#include <vector>

#include "io/SceneLoader.hpp"
#include "io/StateSerializer.hpp"
#include "math/Types.hpp"
#include "physics/AerodynamicForce.hpp"
#include "physics/Force.hpp"
#include "physics/GravityForce.hpp"

namespace Tissu::Python {

namespace py = pybind11;

void bind_core(py::module_& m) {
    py::class_<Triangle>(m, "Triangle")
        .def(py::init<int, int, int>(), py::arg("a"), py::arg("b"),
             py::arg("c"))
        .def_readwrite("a", &Triangle::a)
        .def_readwrite("b", &Triangle::b)
        .def_readwrite("c", &Triangle::c);

    py::enum_<PinMode>(m, "PinMode")
        .value("TOP_CORNERS", PinMode::TOP_CORNERS)
        .value("BY_HEIGHT", PinMode::BY_HEIGHT)
        .value("NONE", PinMode::NONE);

    py::class_<Pin>(m, "Pin")
        .def(py::init<const PinMode&, double, double>(), py::arg("pin_mode"),
             py::arg("compliance"), py::arg("threshold"))
        .def("get_pin_mode", &Pin::getPinMode)
        .def("get_compliance", &Pin::getCompliance)
        .def("get_threshold", &Pin::getThreshold)
        .def("set_mode", &Pin::setPinMode, py::arg("pin_mode"))
        .def("set_compliance", &Pin::setCompliance, py::arg("compliance"))
        .def("set_threshold", &Pin::setThreshold, py::arg("threshold"));

    py::class_<Tissu::ClothMaterial, std::shared_ptr<Tissu::ClothMaterial>>(
        m, "ClothMaterial")
        .def(py::init<double, double, double, double>(), py::arg("density"),
             py::arg("structural"), py::arg("shear"), py::arg("bending"))
        .def_property("density", &ClothMaterial::getDensity,
                      &ClothMaterial::setDensity)
        .def_property("structural_compliance",
                      &ClothMaterial::getStructuralCompliance,
                      &ClothMaterial::setStructuralCompliance)
        .def_property("shear_compliance", &ClothMaterial::getShearCompliance,
                      &ClothMaterial::setShearCompliance)
        .def_property("bending_compliance",
                      &ClothMaterial::getBendingCompliance,
                      &ClothMaterial::setBendingCompliance);

    py::class_<Tissu::AeroFace>(m, "AeroFace")
        .def(py::init<int, int, int>(), py::arg("a"), py::arg("b"),
             py::arg("c"))
        .def_readwrite("a", &AeroFace::a)
        .def_readwrite("b", &AeroFace::b)
        .def_readwrite("c", &AeroFace::c);

    py::class_<SceneHeader::FabricInfo>(m, "FabricInfo")
        .def_readonly("name", &SceneHeader::FabricInfo::name)
        .def_readonly("type", &SceneHeader::FabricInfo::type)
        .def_readonly("rows", &SceneHeader::FabricInfo::rows)
        .def_readonly("cols", &SceneHeader::FabricInfo::cols)
        .def_readonly("spacing", &SceneHeader::FabricInfo::spacing)
        .def_readonly("source", &SceneHeader::FabricInfo::source)
        .def_readonly("material", &SceneHeader::FabricInfo::material)
        .def_readonly("pin_mode", &SceneHeader::FabricInfo::pin_mode);

    py::class_<SceneHeader::ColliderInfo>(m, "ColliderInfo")
        .def_readonly("name", &SceneHeader::ColliderInfo::name)
        .def_readonly("type", &SceneHeader::ColliderInfo::type)
        .def_readonly("summary", &SceneHeader::ColliderInfo::summary);

    py::class_<SceneHeader>(m, "SceneHeader")
        .def_readonly("version", &SceneHeader::version)
        .def_readonly("name", &SceneHeader::name)
        .def_readonly("physics_preset", &SceneHeader::physics_preset)
        .def_readonly("fabrics", &SceneHeader::fabrics)
        .def_readonly("colliders", &SceneHeader::colliders);

    py::class_<Tissu::StateInfo>(m, "StateInfo")
        .def_property_readonly(
            "version",
            [](const StateInfo& si) { return static_cast<int>(si.version); })
        .def_readonly("frame", &StateInfo::frame)
        .def_readonly("timestamp", &StateInfo::timestamp)
        .def_readonly("particle_count", &StateInfo::particleCount);

    py::class_<Tissu::Force, std::shared_ptr<Tissu::Force>>(m, "Force");

    py::class_<Tissu::GravityForce, Tissu::Force,
               std::shared_ptr<Tissu::GravityForce>>(m, "GravityForce")
        .def(py::init<const Eigen::Vector3d&>(), py::arg("gravity"))
        .def("set_gravity", &GravityForce::setGravity, py::arg("gravity"))
        .def("get_gravity", &GravityForce::getGravity);

    py::class_<Tissu::AerodynamicForce, Tissu::Force,
               std::shared_ptr<Tissu::AerodynamicForce>>(m, "AerodynamicForce")
        .def(py::init<const std::vector<AeroFace>&, const Eigen::Vector3d&,
                      double>(),
             py::arg("faces"), py::arg("wind_velocity"),
             py::arg("air_density"));
}

} // namespace Tissu::Python
