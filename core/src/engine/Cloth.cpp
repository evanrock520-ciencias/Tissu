// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "engine/Cloth.hpp"
#include "math/Types.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>

namespace Tissu {

Cloth::Cloth(std::string name, std::shared_ptr<ClothMaterial> material)
    : m_name(std::move(name)), m_material(std::move(material)) {}

void Cloth::setName(const std::string& name) {
    m_name = name;
}
void Cloth::setMaterial(std::shared_ptr<ClothMaterial> material) {
    m_material = std::move(material);
}
// Grid coordinates consistently use row, column order.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void Cloth::setGridDimensions(int rows, int cols) {
    m_gridCols = cols;
    m_gridRows = rows;
}
void Cloth::setTopology(ClothTopology topology) {
    m_topology = topology;
}

void Cloth::addParticleId(int id) {
    m_particleIndices.push_back(id);
}
void Cloth::addTriangle(const Triangle& tri) {
    m_triangles.push_back(tri);
}
void Cloth::addVisualEdge(unsigned int idA, unsigned int idB) {
    m_visualEdges.push_back(idA);
    m_visualEdges.push_back(idB);
}

bool Cloth::isClosed() const {
    std::map<Edge, int> edgeCount;
    for (const auto& tri : m_triangles) {
        edgeCount[{tri.a, tri.b}]++;
        edgeCount[{tri.b, tri.c}]++;
        edgeCount[{tri.c, tri.a}]++;
    }
    return std::all_of(edgeCount.begin(), edgeCount.end(),
                       [](const auto& entry) { return entry.second == 2; });
}

void Cloth::clear() {
    m_particleIndices.clear();
    m_triangles.clear();
    m_visualEdges.clear();
    m_faces.clear();
    m_edgeFaceCount.clear();
}
} // namespace Tissu
