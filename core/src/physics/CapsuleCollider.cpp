// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/CapsuleCollider.hpp"

#include <Eigen/Dense> // IWYU pragma: keep
#include <cmath>
#include <vector>

#include "physics/Collider.hpp"
#include "physics/Particle.hpp"

namespace Tissu {

CapsuleCollider::CapsuleCollider(double radius, const Eigen::Vector3d& start,
                                 const Eigen::Vector3d& end, double friction)
    : m_radius(radius), m_start(start), m_end(end) {
    m_friction = friction;
    const Eigen::Vector3d center = 0.5 * (start + end);
    setPosition(center);
    setPrevPosition(center);
}

// The Collider virtual interface fixes the order of dt and thickness.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void CapsuleCollider::resolve(std::vector<Particle>& particles, double dt,
                              double thickness) {
    const double collisionRadius = m_radius + thickness;
    const double collisionRadiusSq = collisionRadius * collisionRadius;

    const Eigen::Vector3d linearVel = getLinearVelocity(dt);
    const Eigen::Vector3d omega = getAngularVelocity(dt);

    const Eigen::Vector3d segment = m_end - m_start;
    const double segmentLenSq = segment.squaredNorm();

    for (auto& particle : particles) {
        const Eigen::Vector3d pos = particle.getPosition();
        const Eigen::Vector3d pToA = pos - m_start;

        double t = 0.0;

        if (segmentLenSq > 1e-6)
            t = pToA.dot(segment) / segmentLenSq;

        if (t < 0.0) {
            t = 0.0;
        } else if (t > 1.0) {
            t = 1.0;
        }

        const Eigen::Vector3d closestPoint = m_start + (segment * t);

        const Eigen::Vector3d diff = pos - closestPoint;
        const double distSq = diff.squaredNorm();

        if (distSq < collisionRadiusSq && distSq > 1e-9) {
            const double dist = std::sqrt(distSq);
            const Eigen::Vector3d normal = diff / dist;

            const Eigen::Vector3d targetPos =
                closestPoint + (normal * collisionRadius);
            particle.setPosition(targetPos);

            const Eigen::Vector3d colliderVelocity =
                linearVel + omega.cross(targetPos - m_position);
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

void CapsuleCollider::transform(const Eigen::Vector3d& position,
                                const Eigen::Quaterniond& rotation) {
    m_start = position + rotation * (m_start - m_position);
    m_end = position + rotation * (m_end - m_position);
    Collider::transform(position, rotation);
}

} // namespace Tissu