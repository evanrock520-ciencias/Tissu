// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/GravityForce.hpp"
#include "physics/Particle.hpp"
#include <vector>

namespace Tissu {

void GravityForce::apply(std::vector<Particle>& particles, double /*dt*/) {
#pragma omp parallel for default(none) shared(particles)
    for (auto& particle : particles) {
        if (particle.getInverseMass() == 0.0)
            continue;

        particle.addForce(m_gravity);
    }
}

} // namespace Tissu