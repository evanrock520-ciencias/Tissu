// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/GravityForce.hpp"

#include <cstddef>
#include <vector>

#include "physics/Particle.hpp"

namespace Tissu {

void GravityForce::apply(std::vector<Particle>& particles, double /*dt*/) {
    const auto particleCount = static_cast<std::ptrdiff_t>(particles.size());
#pragma omp parallel for default(none) shared(particles, particleCount)
    for (std::ptrdiff_t i = 0; i < particleCount; ++i) {
        auto& particle = particles[i];
        if (particle.getInverseMass() == 0.0)
            continue;

        particle.addForce(m_gravity);
    }
}

} // namespace Tissu
