// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "engine/Cloth.hpp"
#include "engine/World.hpp"
#ifdef TISSU_ENABLE_ALEMBIC
#include "io/AlembicExporter.hpp"
#endif
#include "io/ConfigLoader.hpp"
#include "io/OBJExporter.hpp"
#include "io/OBJLoader.hpp"
#include "io/SceneExporter.hpp"
#include "io/SceneLoader.hpp"
#include "io/StateSerializer.hpp"
#include "math/Types.hpp"
#include "physics/Solver.hpp"
#include "utils/Logger.hpp"

#ifdef _MSC_VER
using ssize_t = std::ptrdiff_t;
#endif

namespace Tissu::Python {

namespace py = pybind11;

void bind_io(py::module_& m) {
    py::class_<OBJLoader>(m, "OBJLoader")
        .def_static(
            "load",
            [](const std::string& path) {
                std::vector<Eigen::Vector3d> pos;
                std::vector<int> indices;
                bool success = Tissu::OBJLoader::load(path, pos, indices);

                return std::make_tuple(success, pos, indices);
            },
            py::arg("path"));

    py::class_<ConfigLoader>(m, "ConfigLoader")
        .def_static("load_material", &ConfigLoader::loadMaterial,
                    py::arg("filepath"), py::arg("material"))
        .def_static("load_physics", &ConfigLoader::loadPhysics,
                    py::arg("filepath"), py::arg("solver"), py::arg("world"))
        .def_static("save_material", &ConfigLoader::saveMaterial,
                    py::arg("filepath"), py::arg("material"), py::arg("name"))
        .def_static("save_physics", &ConfigLoader::savePhysics,
                    py::arg("filepath"), py::arg("solver"), py::arg("world"),
                    py::arg("name"));

    py::class_<SceneLoader>(m, "SceneLoader")
        .def_static("load_scene", &SceneLoader::loadScene, py::arg("filepath"),
                    py::arg("solver"), py::arg("world"))
        .def_static("get_scene_header", &SceneLoader::getSceneHeader,
                    py::arg("filepath"));

    py::class_<SceneExporter>(m, "SceneExporter")
        .def_static("save_scene", &SceneExporter::saveScene,
                    py::arg("filepath"), py::arg("name"), py::arg("solver"),
                    py::arg("world"));

    py::class_<StateSerializer>(m, "StateSerializer")
        .def_static("load", &StateSerializer::load, py::arg("path"),
                    py::arg("solver"), py::arg("world"))
        .def_static("save", &StateSerializer::save, py::arg("path"),
                    py::arg("solver"), py::arg("world"))
        .def_static("get_state_info", &StateSerializer::getStateInfo,
                    py::arg("path"));

    py::class_<Logger>(m, "Logger")
        .def_static("info", &Logger::info, py::arg("message"))
        .def_static("warn", &Logger::warn, py::arg("message"))
        .def_static("error", &Logger::error, py::arg("message"));

#ifdef TISSU_ENABLE_ALEMBIC
    py::class_<Tissu::AlembicExporter>(m, "AlembicExporter")
        .def(py::init<>())
        .def(
            "open",
            [](Tissu::AlembicExporter& self, const std::string& path,
               const std::vector<std::string>& names,
               py::array_t<double> global_positions,
               py::list global_indices_list, py::list particle_indices_list) {
                if (names.size() != global_indices_list.size() ||
                    names.size() != particle_indices_list.size()) {
                    throw std::runtime_error(
                        "names, global_indices_list, and particle_indices_list "
                        "must have the same length");
                }
                auto gp = global_positions.unchecked<2>();
                if (gp.shape(1) != 3) {
                    throw std::runtime_error(
                        "global_positions must have shape (N, 3)");
                }
                std::vector<Eigen::Vector3d> all_positions(gp.shape(0));
                for (ssize_t j = 0; j < gp.shape(0); ++j) {
                    all_positions[j] =
                        Eigen::Vector3d(gp(j, 0), gp(j, 1), gp(j, 2));
                }

                std::vector<std::vector<int>> all_global_indices;
                std::vector<std::vector<int>> all_particle_indices;
                all_global_indices.reserve(names.size());
                all_particle_indices.reserve(names.size());

                for (size_t i = 0; i < names.size(); ++i) {
                    auto indices =
                        global_indices_list[i].cast<py::array_t<int32_t>>();
                    auto idx = indices.unchecked<1>();
                    std::vector<int> iv(idx.shape(0));
                    for (ssize_t j = 0; j < idx.shape(0); ++j) {
                        iv[j] = idx(j);
                    }
                    all_global_indices.push_back(std::move(iv));

                    auto part_indices =
                        particle_indices_list[i].cast<py::array_t<int32_t>>();
                    auto pi = part_indices.unchecked<1>();
                    std::vector<int> pv(pi.shape(0));
                    for (ssize_t j = 0; j < pi.shape(0); ++j) {
                        pv[j] = pi(j);
                    }
                    all_particle_indices.push_back(std::move(pv));
                }
                return self.open(path, names, all_positions, all_global_indices,
                                 all_particle_indices);
            },
            py::arg("path"), py::arg("names"), py::arg("global_positions"),
            py::arg("global_indices"), py::arg("particle_indices"))
        .def(
            "write_frame",
            [](Tissu::AlembicExporter& self,
               py::array_t<double> global_positions, double time) {
                auto gp = global_positions.unchecked<2>();
                if (gp.shape(1) != 3) {
                    throw std::runtime_error(
                        "global_positions must have shape (N, 3)");
                }
                std::vector<Eigen::Vector3d> all_positions(gp.shape(0));
                for (ssize_t j = 0; j < gp.shape(0); ++j) {
                    all_positions[j] =
                        Eigen::Vector3d(gp(j, 0), gp(j, 1), gp(j, 2));
                }
                self.writeFrame(all_positions, time);
            },
            py::arg("global_positions"), py::arg("time"))
        .def("close", &Tissu::AlembicExporter::close);
#endif

    py::class_<OBJExporter>(m, "OBJExporter")
        .def(py::init<>())
        .def_static("export_obj", &OBJExporter::exportOBJ, py::arg("filename"),
                    py::arg("cloth"), py::arg("solver"),
                    "Exports a specific cloth instance to an OBJ file");
}

} // namespace Tissu::Python
