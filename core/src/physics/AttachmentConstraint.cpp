// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/AttachmentConstraint.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <memory>
#include <utility>
#include <vector>

#include "physics/Collider.hpp"
#include "physics/MeshCollider.hpp"
#include "physics/Particle.hpp"

namespace Tissu {

// Keep the public vertex attachment constructor.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
AttachmentConstraint::AttachmentConstraint(int particleId,
                                           std::shared_ptr<Collider> collider,
                                           int targetVertexId,
                                           double compliance, double restLength)
    // NOLINTEND(bugprone-easily-swappable-parameters)
    : m_particleId(particleId),
      m_collider(std::move(collider)),
      m_targetVertexId(targetVertexId),
      m_restLength(restLength) {
    m_compliance = compliance;
}

// Keep the public local-anchor attachment constructor.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
AttachmentConstraint::AttachmentConstraint(int particleId,
                                           std::shared_ptr<Collider> collider,
                                           Eigen::Vector3d localAnchor,
                                           double compliance, double restLength)
    // NOLINTEND(bugprone-easily-swappable-parameters)
    : m_particleId(particleId),
      m_collider(std::move(collider)),
      m_localAnchor(std::move(localAnchor)),
      m_restLength(restLength) {
    m_compliance = compliance;
}

Eigen::Vector3d AttachmentConstraint::computeWorldAnchor() const {
    // Vertex mode: read the world-space vertex directly from the MeshCollider
    if (m_targetVertexId >= 0) {
        const auto meshCollider =
            std::dynamic_pointer_cast<MeshCollider>(m_collider);
        if (meshCollider) {
            const auto& worldVerts = meshCollider->getWorldVertices();
            if (m_targetVertexId < static_cast<int>(worldVerts.size())) {
                return worldVerts[m_targetVertexId];
            }
        }
    }

    // Local anchor mode: transform from collider-local to world space
    return m_collider->getPosition() +
           m_collider->getRotation() * m_localAnchor;
}

void AttachmentConstraint::solve(std::vector<Particle>& particles, double dt) {
    Particle& p = particles[m_particleId];

    const Eigen::Vector3d worldAnchor = computeWorldAnchor();

    const Eigen::Vector3d dir = p.getPosition() - worldAnchor;
    const double dist = dir.norm();

    if (dist < 1e-6)
        return;

    const Eigen::Vector3d n = dir / dist;
    const double c = dist - m_restLength;

    const double alphaHat = m_compliance / (dt * dt);
    const double invMass = p.getInverseMass();
    const double denominator = invMass + alphaHat;

    if (denominator < 1e-12)
        return;

    const double deltaLambda = (-c - (alphaHat * m_lambda)) / denominator;
    m_lambda += deltaLambda;

    p.setPosition(p.getPosition() + n * (invMass * deltaLambda));
}

} // namespace Tissu