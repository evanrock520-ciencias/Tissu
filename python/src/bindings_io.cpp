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
#ifdef TISSU_HAS_ALEMBIC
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
                const bool success = Tissu::OBJLoader::load(path, pos, indices);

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

#ifdef TISSU_HAS_ALEMBIC
    py::class_<Tissu::AlembicExporter>(m, "AlembicExporter")
        .def(py::init<>())
        .def(
            "open",
            [](Tissu::AlembicExporter& self, const std::string& path,
               const std::vector<std::string>& names,
               py::array_t<double> globalPositions, py::list globalIndicesList,
               py::list particleIndicesList) {
                if (names.size() != globalIndicesList.size() ||
                    names.size() != particleIndicesList.size()) {
                    throw std::runtime_error(
                        "names, global_indices_list, and particle_indices_list "
                        "must have the same length");
                }
                const auto gp = globalPositions.unchecked<2>();
                if (gp.shape(1) != 3) {
                    throw std::runtime_error(
                        "global_positions must have shape (N, 3)");
                }
                std::vector<Eigen::Vector3d> allPositions(gp.shape(0));
                for (ssize_t j = 0; j < gp.shape(0); ++j) {
                    allPositions[j] =
                        Eigen::Vector3d(gp(j, 0), gp(j, 1), gp(j, 2));
                }

                std::vector<std::vector<int>> allGlobalIndices;
                std::vector<std::vector<int>> allParticleIndices;
                allGlobalIndices.reserve(names.size());
                allParticleIndices.reserve(names.size());

                for (size_t i = 0; i < names.size(); ++i) {
                    const auto indices =
                        globalIndicesList[i].cast<py::array_t<int32_t>>();
                    const auto idx = indices.unchecked<1>();
                    std::vector<int> iv(idx.shape(0));
                    for (ssize_t j = 0; j < idx.shape(0); ++j) {
                        iv[j] = idx(j);
                    }
                    allGlobalIndices.push_back(std::move(iv));

                    const auto partIndices =
                        particleIndicesList[i].cast<py::array_t<int32_t>>();
                    const auto pi = partIndices.unchecked<1>();
                    std::vector<int> pv(pi.shape(0));
                    for (ssize_t j = 0; j < pi.shape(0); ++j) {
                        pv[j] = pi(j);
                    }
                    allParticleIndices.push_back(std::move(pv));
                }
                return self.open(path, names, allPositions, allGlobalIndices,
                                 allParticleIndices);
            },
            py::arg("path"), py::arg("names"), py::arg("global_positions"),
            py::arg("global_indices"), py::arg("particle_indices"))
        .def(
            "write_frame",
            [](Tissu::AlembicExporter& self,
               py::array_t<double> globalPositions, double time) {
                const auto gp = globalPositions.unchecked<2>();
                if (gp.shape(1) != 3) {
                    throw std::runtime_error(
                        "global_positions must have shape (N, 3)");
                }
                std::vector<Eigen::Vector3d> allPositions(gp.shape(0));
                for (ssize_t j = 0; j < gp.shape(0); ++j) {
                    allPositions[j] =
                        Eigen::Vector3d(gp(j, 0), gp(j, 1), gp(j, 2));
                }
                self.writeFrame(allPositions, time);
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
