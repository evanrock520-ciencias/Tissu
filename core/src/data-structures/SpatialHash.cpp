// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "data-structures/SpatialHash.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include "physics/Particle.hpp"
#include "utils/Profiler.hpp"

namespace Tissu {

// Keep the public constructor taking a slot count and a cell size.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
SpatialHash::SpatialHash(int tableSize, double cellSize)
    : m_cellSize(cellSize),
      m_invCellSize((cellSize > 1e-12) ? (1.0 / cellSize) : 1.0) {
    const auto requestedSize =
        tableSize > 0 ? static_cast<unsigned int>(tableSize) : 1U;
    unsigned int slots = 1U;
    while (slots < requestedSize) {
        slots <<= 1U;
    }
    if (slots > std::numeric_limits<int>::max())
        throw std::length_error(
            "Spatial hash table size exceeds the supported range.");

    m_tableSize = static_cast<int>(slots);
    m_tableMask = slots - 1U;
}

void SpatialHash::build(const std::vector<Particle>& particles) {
    TISSU_PROFILE_ZONE("SpatialHash Build");
    if (particles.size() > std::numeric_limits<int>::max())
        throw std::length_error("Too many particles for spatial hash indices.");
    m_cellStart.assign(m_tableSize + 1, 0);
    m_particleHashes.resize(particles.size());
    m_particleIndices.resize(particles.size());
    m_occupiedCells.clear();

    // Per-particle grid coordinates (kept for occupied-cell detection).
    struct GridCoord {
        int gx, gy, gz;
    };
    std::vector<GridCoord> gridCoords(particles.size());

    for (size_t i = 0; i < particles.size(); ++i) {
        const Eigen::Vector3d& pos = particles[i].getPosition();

        const int gx = static_cast<int>(std::floor(pos.x() * m_invCellSize));
        const int gy = static_cast<int>(std::floor(pos.y() * m_invCellSize));
        const int gz = static_cast<int>(std::floor(pos.z() * m_invCellSize));

        const int h = hashCoords(gx, gy, gz);

        m_particleHashes[i] = h;
        gridCoords[i] = {gx, gy, gz};

        m_cellStart[h]++;
    }

    int sum = 0;
    for (int i = 0; i < m_tableSize; ++i) {
        const int count = m_cellStart[i];
        m_cellStart[i] = sum;
        sum += count;
    }
    m_cellStart[m_tableSize] = sum;

    m_cellOffset = m_cellStart;

    for (size_t i = 0; i < particles.size(); ++i) {
        const int hash = m_particleHashes[i];
        const int index = m_cellOffset[hash]++;
        m_particleIndices[index] = static_cast<int>(i);
    }

    // Record every occupied hash slot together with the grid coords of its
    // first particle (sufficient for 2x2x2 parity coloring).
    for (int slot = 0; slot < m_tableSize; ++slot) {
        if (m_cellStart[slot] < m_cellStart[slot + 1]) {
            const int firstParticle = m_particleIndices[m_cellStart[slot]];
            const auto& gc = gridCoords[firstParticle];
            m_occupiedCells.push_back({slot, gc.gx, gc.gy, gc.gz});
        }
    }
}

void SpatialHash::query(const std::vector<Particle>& particles,
                        const Eigen::Vector3d& pos, double radius,
                        std::vector<int>& outNeighbors) const {
    outNeighbors.clear();
    outNeighbors.reserve(32);
    const Eigen::Vector3d sphereRadius(radius, radius, radius);
    const Eigen::Vector3d pMin = pos - sphereRadius;
    const Eigen::Vector3d pMax = pos + sphereRadius;

    int mingx;
    int mingy;
    int mingz;
    int maxgx;
    int maxgy;
    int maxgz;

    posToGrid(pMin, mingx, mingy, mingz);
    posToGrid(pMax, maxgx, maxgy, maxgz);

    const double radiusSq = radius * radius;

    for (int x = mingx; x <= maxgx; ++x) {
        for (int y = mingy; y <= maxgy; ++y) {
            for (int z = mingz; z <= maxgz; ++z) {
                const int hash = hashCoords(x, y, z);
                const int start = m_cellStart[hash];
                const int end = m_cellStart[hash + 1];
                for (int m = start; m < end; ++m) {
                    const int pIndex = m_particleIndices[m];
                    const double distance =
                        (particles[pIndex].getPosition() - pos).squaredNorm();
                    if (distance < radiusSq)
                        outNeighbors.push_back(pIndex);
                }
            }
        }
    }
}

} // namespace Tissu