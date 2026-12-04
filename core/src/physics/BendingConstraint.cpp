// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/BendingConstraint.hpp"
#include "physics/Particle.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <cmath>
#include <vector>

namespace Tissu {

// Keep the constructor order of edge vertices, opposite vertices and
// coefficients. NOLINTBEGIN(bugprone-easily-swappable-parameters)
BendingConstraint::BendingConstraint(int idA, int idB, int idC, int idD,
                                     double restAngle, double compliance)
    // NOLINTEND(bugprone-easily-swappable-parameters)
    : m_idA(idA), m_idB(idB), m_idC(idC), m_idD(idD), m_restAngle(restAngle) {
    m_compliance = compliance;
}

void BendingConstraint::solve(std::vector<Particle>& particles, double dt) {
    if (dt < 1e-6)
        return;

    Particle& pA = particles[m_idA];
    Particle& pB = particles[m_idB];
    Particle& pC = particles[m_idC];
    Particle& pD = particles[m_idD];

    const Eigen::Vector3d& xA = pA.getPosition();
    const Eigen::Vector3d& xB = pB.getPosition();
    const Eigen::Vector3d& xC = pC.getPosition();
    const Eigen::Vector3d& xD = pD.getPosition();

    const Eigen::Vector3d e = xB - xA;
    const double len = e.norm();
    if (len < 1e-6)
        return;

    const Eigen::Vector3d n1 = e.cross(xC - xA);
    const Eigen::Vector3d n2 = e.cross(xD - xA);

    const double n1Sq = n1.squaredNorm();
    const double n2Sq = n2.squaredNorm();
    if (n1Sq < 1e-8 || n2Sq < 1e-8)
        return;

    const double invLenN = 1.0 / std::sqrt(n1Sq * n2Sq);
    const double cosTheta = n1.dot(n2) * invLenN;

    const Eigen::Vector3d crossN = n1.cross(n2);
    const double sinTheta = crossN.dot(e) / (len * std::sqrt(n1Sq * n2Sq));

    const double angle = std::atan2(sinTheta, cosTheta);

    const double c = angle - m_restAngle;

    if (std::abs(c) < 1e-6)
        return;

    const Eigen::Vector3d gradC = (len / n1Sq) * n1;
    const Eigen::Vector3d gradD = -(len / n2Sq) * n2;

    const double invLen2 = 1.0 / (len * len);

    const Eigen::Vector3d gradA = ((xC - xB).dot(e) * invLen2) * gradC +
                                  ((xD - xB).dot(e) * invLen2) * gradD;

    const Eigen::Vector3d gradB = ((xA - xC).dot(e) * invLen2) * gradC +
                                  ((xA - xD).dot(e) * invLen2) * gradD;

    const double wA = pA.getInverseMass();
    const double wB = pB.getInverseMass();
    const double wC = pC.getInverseMass();
    const double wD = pD.getInverseMass();

    const double alpha = m_compliance / (dt * dt);

    const double denom =
        (wA * gradA.squaredNorm()) + (wB * gradB.squaredNorm()) +
        (wC * gradC.squaredNorm()) + (wD * gradD.squaredNorm()) + alpha;

    if (denom < 1e-8)
        return;

    const double deltaLambda = -(c + (alpha * m_lambda)) / denom;
    m_lambda += deltaLambda;

    pA.setPosition(xA + wA * deltaLambda * gradA);
    pB.setPosition(xB + wB * deltaLambda * gradB);
    pC.setPosition(xC + wC * deltaLambda * gradC);
    pD.setPosition(xD + wD * deltaLambda * gradD);
}

} // namespace Tissu
