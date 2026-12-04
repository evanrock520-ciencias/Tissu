// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core> // IWYU pragma: keep
#include <cstddef>
#include <string>
#include <vector>
#define TINYOBJLOADER_IMPLEMENTATION
#include <tiny_obj_loader.h>

#include <iostream>

#include "io/OBJLoader.hpp"

namespace Tissu {

bool OBJLoader::load(const std::string& path,
                     std::vector<Eigen::Vector3d>& outPos,
                     std::vector<int>& outIndices) {
    tinyobj::attrib_t attrib;
    std::vector<tinyobj::shape_t> shapes;
    std::vector<tinyobj::material_t> materials;
    std::string warn;
    std::string err;

    const bool ret = tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err,
                                      path.c_str());

    if (!warn.empty())
        std::cout << "OBJ Warning: " << warn << '\n';
    if (!err.empty())
        std::cerr << "OBJ Error: " << err << '\n';
    if (!ret)
        return false;

    const size_t numVertices = attrib.vertices.size() / 3;
    outPos.reserve(numVertices);

    for (size_t i = 0; i < numVertices; ++i) {
        const auto vx = static_cast<double>(attrib.vertices[(3 * i) + 0]);
        const auto vy = static_cast<double>(attrib.vertices[(3 * i) + 1]);
        const auto vz = static_cast<double>(attrib.vertices[(3 * i) + 2]);

        outPos.emplace_back(vx, vy, vz);
    }

    for (const auto& shape : shapes) {
        for (const auto& index : shape.mesh.indices) {
            outIndices.push_back(index.vertex_index);
        }
    }

    return true;
}

} // namespace Tissu
