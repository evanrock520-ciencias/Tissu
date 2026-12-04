#include "physics/StitchConstraint.hpp"
#include "physics/Particle.hpp"
#include <Eigen/Core> // IWYU pragma: keep
#include <vector>

namespace Tissu {

// Keep the public stitch constructor with two endpoints and a compliance.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
StitchConstraint::StitchConstraint(int idA, int idB, double compliance)
    : m_idA(idA), m_idB(idB) {
    m_compliance = compliance;
}

void StitchConstraint::solve(std::vector<Particle>& particles, double dt) {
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

    const Eigen::Vector3d norm = delta / currentLength;
    const double c = currentLength;
    const double alphaHat = m_compliance / (dt * dt);
    const double deltaLambda = (-c - (alphaHat * m_lambda)) / (wSum + alphaHat);
    m_lambda += deltaLambda;

    pA.setPosition(pA.getPosition() + wA * norm * deltaLambda);
    pB.setPosition(pB.getPosition() - wB * norm * deltaLambda);
}

} // namespace Tissu