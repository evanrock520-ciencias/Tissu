// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/AerodynamicForce.hpp"
#include "physics/Particle.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <omp.h>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace Tissu {

AerodynamicForce::AerodynamicForce(const std::vector<AeroFace>& faces,
                                   Eigen::Vector3d wind, double airDensity)
    : m_faces(faces), m_wind(std::move(wind)), m_airDensity(airDensity) {}

void AerodynamicForce::apply(std::vector<Particle>& particles, double dt) {
    if (dt < 1e-6)
        return;

    m_time += dt;

    const double gust = (std::sin(m_time * 5.0) * 0.5) + 0.5;
    const Eigen::Vector3d currentWind = m_wind * (1.0 + gust);

    const auto faceCount = static_cast<std::ptrdiff_t>(m_faces.size());
#pragma omp parallel for default(none) \
    shared(faceCount, particles, dt, currentWind)
    for (std::ptrdiff_t i = 0; i < faceCount; ++i) {
        const auto& face = m_faces[i];
        Particle& pA = particles[face.a];
        Particle& pB = particles[face.b];
        Particle& pC = particles[face.c];

        const Eigen::Vector3d vFace =
            (pA.getVelocity(dt) + pB.getVelocity(dt) + pC.getVelocity(dt)) /
            3.0;

        const Eigen::Vector3d vRel = vFace - currentWind;
        const double vMag = vRel.norm();

        if (vMag < 1e-4)
            continue;

        const Eigen::Vector3d edge1 = pB.getPosition() - pA.getPosition();
        const Eigen::Vector3d edge2 = pC.getPosition() - pA.getPosition();

        const Eigen::Vector3d n = edge1.cross(edge2);
        const double area = 0.5 * n.norm();

        if (area < 1e-6)
            continue;

        const Eigen::Vector3d normal = n.normalized();

        const double pressure = vRel.dot(normal) / vMag;

        const Eigen::Vector3d force =
            -0.5 * m_airDensity * vMag * vMag * area * pressure * normal;

        const Eigen::Vector3d f = force / 3.0;

        pA.addForce(f);
        pB.addForce(f);
        pC.addForce(f);
    }
}

} // namespace Tissu
