// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/SphereCollider.hpp"

#include "physics/Collider.hpp"
#include "physics/Particle.hpp"
#include <Eigen/Geometry> // IWYU pragma: keep
#include <vector>

namespace Tissu {

// Keep the collider constructor used by C++ and Python.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
SphereCollider::SphereCollider(const Eigen::Vector3d& center, double radius,
                               double friction)
    : m_center(center), m_radius(radius) {
    m_friction = friction;
    setPosition(center);
    setPrevPosition(center);
}

// The Collider virtual interface fixes the order of dt and thickness.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void SphereCollider::resolve(std::vector<Particle>& particles, double dt,
                             double thickness) {
    const double collisionRadius = m_radius + thickness;
    const Eigen::Vector3d linearVel = getLinearVelocity(dt);
    const Eigen::Vector3d omega = getAngularVelocity(dt);

    for (auto& particle : particles) {
        Eigen::Vector3d vec = particle.getPosition() - m_center;
        double distance = vec.norm();

        if (distance <= 1e-6) {
            vec = Eigen::Vector3d::UnitY() * collisionRadius;
            distance = vec.norm();
        }

        if (distance <= collisionRadius) {
            const Eigen::Vector3d normal = vec.normalized();

            const Eigen::Vector3d newPosition =
                m_center + normal * collisionRadius;
            particle.setPosition(newPosition);

            const Eigen::Vector3d colliderVelocity =
                linearVel + omega.cross(newPosition - m_position);
            const Eigen::Vector3d colliderDisplacement = colliderVelocity * dt;
            const Eigen::Vector3d particleDisplacement =
                particle.getPosition() - particle.getOldPosition();
            const Eigen::Vector3d relDisplacement =
                particleDisplacement - colliderDisplacement;

            const double normalVelMag = relDisplacement.dot(normal);
            const Eigen::Vector3d normalVel = normal * normalVelMag;
            const Eigen::Vector3d tangentVel = relDisplacement - normalVel;

            const Eigen::Vector3d newVelocity =
                normalVel + tangentVel * (1.0 - m_friction);

            particle.setOldPosition(particle.getPosition() - newVelocity);
        }
    }
}

void SphereCollider::transform(const Eigen::Vector3d& position,
                               const Eigen::Quaterniond& rotation) {
    Collider::transform(position, rotation);
    m_center = position;
}

} // namespace Tissu