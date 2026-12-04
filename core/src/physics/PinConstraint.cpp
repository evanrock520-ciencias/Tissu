// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/PinConstraint.hpp"

#include <Eigen/Dense> // IWYU pragma: keep
#include <utility>
#include <vector>

#include "physics/Particle.hpp"

namespace Tissu {

PinConstraint::PinConstraint(int particleId, Eigen::Vector3d pinPosition,
                             double compliance)
    : m_particleId(particleId), m_pinPos(std::move(pinPosition)) {
    m_compliance = compliance;
}

void PinConstraint::solve(std::vector<Particle>& particles, double dt) {
    Particle& p = particles[m_particleId];
    const Eigen::Vector3d dir = p.getPosition() - m_pinPos;
    const double dist = dir.norm();

    if (dist < 1e-6)
        return;

    const Eigen::Vector3d n = dir / dist;

    const double alphaHat = m_compliance / (dt * dt);
    const double invMass = p.getInverseMass();
    const double denominator = invMass + alphaHat;

    if (denominator < 1e-12)
        return;

    const double deltaLambda = (-dist - (alphaHat * m_lambda)) / denominator;
    m_lambda += deltaLambda;

    p.setPosition(p.getPosition() + n * (p.getInverseMass() * deltaLambda));
}

} // namespace Tissu