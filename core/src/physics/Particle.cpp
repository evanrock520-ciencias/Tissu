// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "physics/Particle.hpp"
#include <Eigen/Core> // IWYU pragma: keep

namespace Tissu {

Particle::Particle(const Eigen::Vector3d& pos)
    : m_position(pos),
      m_oldPosition(pos),
      m_acceleration(Eigen::Vector3d::Zero()) {}

void Particle::addForce(const Eigen::Vector3d& force) {
    const double fx = force.x() * m_inverseMass;
    const double fy = force.y() * m_inverseMass;
    const double fz = force.z() * m_inverseMass;

#pragma omp atomic
    m_acceleration[0] += fx;
#pragma omp atomic
    m_acceleration[1] += fy;
#pragma omp atomic
    m_acceleration[2] += fz;
}

void Particle::clearForces() {
    m_acceleration = Eigen::Vector3d::Zero();
}

void Particle::integrate(double deltaTime) {
    if (m_inverseMass <= 0.0) {
        m_acceleration = Eigen::Vector3d::Zero();
        m_oldPosition = m_position;
        return;
    }

    const Eigen::Vector3d velocity = (m_position - m_oldPosition) * m_damping;
    const Eigen::Vector3d currentPos = m_position;

    m_position =
        m_position + velocity + m_acceleration * (deltaTime * deltaTime);

    m_oldPosition = currentPos;
    clearForces();
}

void Particle::setPosition(const Eigen::Vector3d& newPosition) {
    m_position = newPosition;
}

void Particle::setInverseMass(double invMass) {
    m_inverseMass = invMass;
}

void Particle::setOldPosition(const Eigen::Vector3d& newOldPosition) {
    m_oldPosition = newOldPosition;
}

void Particle::addMass(double mass) {
    if (m_inverseMass == 0.0)
        return;

    double currentMass = 1.0 / m_inverseMass;
    currentMass += mass;
    m_inverseMass = 1.0 / currentMass;
}

} // namespace Tissu
