// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

#include <memory>

#include "Application.hpp"
#include "Renderer.hpp"
#include "engine/Cloth.hpp"
#include "engine/ClothMesh.hpp"
#include "engine/World.hpp"
#include "physics/AerodynamicForce.hpp"
#include "physics/Solver.hpp"

namespace Tissu::Python {

namespace py = pybind11;

void bind_viewer(py::module_& m) {
    py::class_<Tissu::Viewer::Renderer,
               std::unique_ptr<Tissu::Viewer::Renderer>>(m, "Renderer")
        .def("set_shader_path", &Tissu::Viewer::Renderer::setShaderPath,
             py::arg("path"),
             "Sets the directory where .vert and .frag files are located.");

    py::class_<Viewer::Application>(m, "Application")
        .def(py::init<>())
        .def("init", &Tissu::Viewer::Application::init, py::arg("width"),
             py::arg("height"), py::arg("title"), py::arg("shader_path"))
        .def("run", &Tissu::Viewer::Application::run)
        .def("shutdown", &Tissu::Viewer::Application::shutdown)
        .def("sync_visual_topology",
             &Tissu::Viewer::Application::syncVisualTopology)
        .def("set_solver", &Tissu::Viewer::Application::setSolver,
             py::arg("solver"))
        .def("set_cloth", &Tissu::Viewer::Application::setCloth,
             py::arg("cloth"))
        .def("set_mesh", &Tissu::Viewer::Application::setMesh, py::arg("mesh"))
        .def("set_aero_force", &Tissu::Viewer::Application::setAeroForce,
             py::arg("force"))
        .def("set_world", &Tissu::Viewer::Application::setWorld,
             py::arg("world"))
        .def("get_renderer", &Tissu::Viewer::Application::getRenderer,
             py::return_value_policy::reference_internal);
}

} // namespace Tissu::Python
