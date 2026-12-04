// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "engine/ClothMesh.hpp"

#include <Eigen/Geometry> // IWYU pragma: keep
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "engine/Cloth.hpp"
#include "math/Types.hpp"
#include "physics/Particle.hpp"
#include "physics/Solver.hpp"

namespace Tissu {

// Keep the public grid factory signature used by C++ and Python.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void ClothMesh::initGrid(int rows, int cols, double spacing, Cloth& outCloth,
                         Solver& solver, const Eigen::Vector3d& translation,
                         const Eigen::Quaterniond& rotation) {
    std::vector<int> gridIndices;
    if (rows > 0 && cols > 0) {
        gridIndices.reserve(static_cast<std::size_t>(rows) *
                            static_cast<std::size_t>(cols));
    }
    const auto mat = outCloth.getMaterial();
    const double stComp = mat->getStructuralCompliance();
    const double shComp = mat->getShearCompliance();
    const double beComp = mat->getBendingCompliance();
    outCloth.clear();

    outCloth.setTopology(ClothTopology::Grid);
    outCloth.setGridDimensions(rows, cols);
    outCloth.setSpacing(spacing);

    const auto getLocalID = [&](int r, int c) {
        return gridIndices[(static_cast<std::size_t>(r) * cols) + c];
    };

    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            const Eigen::Vector3d localPos(c * spacing, r * spacing, 0.0);
            const Eigen::Vector3d pos = rotation * localPos + translation;
            const int id = solver.addParticle(Particle(pos));
            gridIndices.push_back(id);
            outCloth.addParticleId(id);
        }
    }

    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            if (c < cols - 1) {
                const int idA = getLocalID(r, c);
                const int idB = getLocalID(r, c + 1);
                solver.addDistanceConstraint(idA, idB, stComp);
                outCloth.addVisualEdge(idA, idB);
            }

            if (r < rows - 1) {
                const int idA = getLocalID(r, c);
                const int idB = getLocalID(r + 1, c);
                solver.addDistanceConstraint(idA, idB, stComp);
                outCloth.addVisualEdge(idA, idB);
            }

            if (r < rows - 1 && c < cols - 1) {
                const int upperLeft = getLocalID(r, c);
                const int upperRight = getLocalID(r, c + 1);
                const int lowerLeft = getLocalID(r + 1, c);
                const int lowerRight = getLocalID(r + 1, c + 1);
                solver.addDistanceConstraint(upperLeft, lowerRight, shComp);
                solver.addDistanceConstraint(upperRight, lowerLeft, shComp);

                solver.addBendingConstraint(upperLeft, lowerRight, upperRight,
                                            lowerLeft, 0.0, beComp);

                outCloth.addVisualEdge(upperLeft, lowerRight);
                outCloth.addVisualEdge(upperRight, lowerLeft);

                outCloth.addTriangle({upperLeft, upperRight, lowerRight});
                outCloth.addTriangle({upperLeft, lowerRight, lowerLeft});
            }
        }
    }

    outCloth.setTranslation(translation);
    outCloth.setRotation(rotation);

    computePhysicalAttributes(outCloth, solver);
}

void ClothMesh::buildFromMesh(const std::vector<Eigen::Vector3d>& positions,
                              const std::vector<int>& indices, Cloth& outCloth,
                              Solver& solver, const std::string& meshPath,
                              const Eigen::Vector3d& translation,
                              const Eigen::Quaterniond& rotation) {
    std::map<Edge, std::vector<std::size_t>> edgeToTriangles;
    std::vector<int> localToGlobal;
    localToGlobal.reserve(positions.size());
    outCloth.clear();
    outCloth.setTopology(ClothTopology::Mesh);
    outCloth.setGridDimensions(0, 0);
    outCloth.setMeshPath(meshPath);
    const auto mat = outCloth.getMaterial();
    const double stComp = mat->getStructuralCompliance();
    const double beComp = mat->getBendingCompliance();

    for (const auto& position : positions) {
        const Eigen::Vector3d pos = rotation * position + translation;
        const auto id = solver.addParticle(Particle(pos));
        outCloth.addParticleId(id);
        localToGlobal.push_back(id);
    }

    for (size_t i = 0; i < indices.size(); i += 3) {
        const int vA = localToGlobal[indices[i]];
        const int vB = localToGlobal[indices[i + 1]];
        const int vC = localToGlobal[indices[i + 2]];

        outCloth.addTriangle({vA, vB, vC});

        const auto currentTriId = outCloth.getTriangles().size() - 1;

        const std::array edges = {Edge{vA, vB}, Edge{vB, vC}, Edge{vC, vA}};
        for (const auto& edge : edges) {
            if (edgeToTriangles.find(edge) == edgeToTriangles.end()) {
                solver.addDistanceConstraint(edge.v1, edge.v2, stComp);
                outCloth.addVisualEdge(edge.v1, edge.v2);
            }
            edgeToTriangles[edge].push_back(currentTriId);
        }
    }

    for (auto const& [key, triList] : edgeToTriangles) {
        if (triList.size() == 2) {
            const int v1 = key.v1;
            const int v2 = key.v2;

            const Triangle& t1 = outCloth.getTriangles()[triList[0]];
            const Triangle& t2 = outCloth.getTriangles()[triList[1]];

            const int v3 = getOppositeVertex(t1, v1, v2);
            const int v4 = getOppositeVertex(t2, v1, v2);

            const double initialAngle =
                calculateInitialAngle(v1, v2, v3, v4, solver);

            solver.addBendingConstraint(v1, v2, v3, v4, initialAngle, beComp);
        }
    }

    outCloth.setTranslation(translation);
    outCloth.setRotation(rotation);

    computePhysicalAttributes(outCloth, solver);
}

int ClothMesh::getOppositeVertex(const Triangle& tri, int v1, int v2) {
    if (tri.a != v1 && tri.a != v2)
        return tri.a;
    if (tri.b != v1 && tri.b != v2)
        return tri.b;
    return tri.c;
}

double ClothMesh::calculateInitialAngle(int id1, int id2, int id3, int id4,
                                        const Solver& solver) {
    const auto& particles = solver.getParticles();

    const Eigen::Vector3d& p1 = particles[id1].getPosition();
    const Eigen::Vector3d& p2 = particles[id2].getPosition();
    const Eigen::Vector3d& p3 = particles[id3].getPosition();
    const Eigen::Vector3d& p4 = particles[id4].getPosition();

    const Eigen::Vector3d e = p2 - p1;
    if (e.isZero(1e-6))
        return 0.0;

    const Eigen::Vector3d n1 = e.cross(p3 - p1);
    const Eigen::Vector3d n2 = (p4 - p1).cross(e);

    const double len1 = n1.norm();
    const double len2 = n2.norm();

    if (len1 < 1e-6 || len2 < 1e-6)
        return 0.0;

    const double cosTheta = n1.dot(n2) / (len1 * len2);

    return std::acos(std::clamp(cosTheta, -1.0, 1.0));
}

void ClothMesh::computePhysicalAttributes(Cloth& cloth, Solver& solver) {
    const auto& particles = solver.getParticles();
    const auto& triangles = cloth.getTriangles();
    const double density = cloth.getMaterial()->getDensity();

    for (const auto& triangle : triangles) {
        const Particle& pA = particles[triangle.a];
        const Particle& pB = particles[triangle.b];
        const Particle& pC = particles[triangle.c];

        const Eigen::Vector3d v1 = pB.getPosition() - pA.getPosition();
        const Eigen::Vector3d v2 = pC.getPosition() - pA.getPosition();

        const double area = 0.5 * v1.cross(v2).norm();
        double massPerVertex = (area * density) / 3.0;
        massPerVertex = std::max(massPerVertex, 0.001);

        solver.addMassToParticle(triangle.a, massPerVertex);
        solver.addMassToParticle(triangle.b, massPerVertex);
        solver.addMassToParticle(triangle.c, massPerVertex);

        cloth.addAeroFace(triangle.a, triangle.b, triangle.c);
    }
}

} // namespace Tissu
