// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/PlaneCollider.hpp"

#include "physics/Collider.hpp"
#include "physics/Particle.hpp"
#include <Eigen/Geometry> // IWYU pragma: keep
#include <vector>

namespace Tissu {

// Keep the collider constructor used by C++ and Python.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
PlaneCollider::PlaneCollider(const Eigen::Vector3d& origin,
                             const Eigen::Vector3d& normal, double friction)
    : m_origin(origin), m_normal(normal.normalized()) {
    m_friction = friction;
    setPosition(origin);
    setPrevPosition(origin);
}

// The Collider virtual interface fixes the order of dt and thickness.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void PlaneCollider::resolve(std::vector<Particle>& particles, double dt,
                            double thickness) {
    const Eigen::Vector3d linearVel = getLinearVelocity(dt);
    const Eigen::Vector3d omega = getAngularVelocity(dt);

    for (auto& particle : particles) {
        const Eigen::Vector3d vec = particle.getPosition() - m_origin;
        const double distance = vec.dot(m_normal);

        if (distance <= thickness) {
            const double penetration = thickness - distance;
            const Eigen::Vector3d newPosition =
                particle.getPosition() + m_normal * penetration;
            particle.setPosition(newPosition);

            const Eigen::Vector3d colliderVelocity =
                linearVel + omega.cross(newPosition - m_position);
            const Eigen::Vector3d colliderDisplacement = colliderVelocity * dt;
            const Eigen::Vector3d particleDisplacement =
                particle.getPosition() - particle.getOldPosition();
            const Eigen::Vector3d relDisplacement =
                particleDisplacement - colliderDisplacement;

            const double normalVelMag = relDisplacement.dot(m_normal);
            const Eigen::Vector3d normalVel = m_normal * normalVelMag;
            const Eigen::Vector3d tangentVel = relDisplacement - normalVel;

            const Eigen::Vector3d newVelocity =
                normalVel + tangentVel * (1.0 - m_friction);

            particle.setOldPosition(particle.getPosition() - newVelocity);
        }
    }
}

void PlaneCollider::transform(const Eigen::Vector3d& position,
                              const Eigen::Quaterniond& rotation) {
    m_origin = position;
    m_normal = rotation * m_normal;
    Collider::transform(position, rotation);
}

} // namespace Tissu