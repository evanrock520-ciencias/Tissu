// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/DistanceConstraint.hpp"
#include "physics/Particle.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <vector>

namespace Tissu {

// Keep the public distance constraint constructor.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
DistanceConstraint::DistanceConstraint(int idA, int idB, double restLength,
                                       double compliance)
    // NOLINTEND(bugprone-easily-swappable-parameters)
    : m_idA(idA),
      m_idB(idB),
      m_restLength(restLength),
      m_compliance(compliance) {}

void DistanceConstraint::solve(std::vector<Particle>& particles, double dt) {
    Particle& pA = particles[m_idA];
    Particle& pB = particles[m_idB];

    const Eigen::Vector3d delta = pA.getPosition() - pB.getPosition();
    const double currentLength = delta.norm();

    if (currentLength < 1e-6)
        return;

    const double wA = pA.getInverseMass();
    const double wB = pB.getInverseMass();
    const double wSum = wA + wB;
    if (wSum == 0.0)
        return;

    const Eigen::Vector3d n = delta / currentLength;
    const double c = currentLength - m_restLength;

    const double alphaHat = m_compliance / (dt * dt);
    const double deltaLambda = (-c - (alphaHat * m_lambda)) / (wSum + alphaHat);
    m_lambda += deltaLambda;

    pA.setPosition(pA.getPosition() + wA * n * deltaLambda);
    pB.setPosition(pB.getPosition() - wB * n * deltaLambda);
}

} // namespace Tissu
