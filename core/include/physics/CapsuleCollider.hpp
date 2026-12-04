/*
 * Copyright 2026 Evan M.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include "Eigen/Dense"
#include "physics/Collider.hpp"

namespace Tissu {

class CapsuleCollider : public Collider {
public:
    CapsuleCollider(double radius, const Eigen::Vector3d& start,
                    const Eigen::Vector3d& end, double friction);

    void resolve(std::vector<Particle>& particles, double dt,
                 double thickness) override;

    [[nodiscard]] double getRadius() const { return m_radius; }
    [[nodiscard]] const Eigen::Vector3d& getStart() const { return m_start; }
    [[nodiscard]] const Eigen::Vector3d& getEnd() const { return m_end; }

    void transform(const Eigen::Vector3d& position,
                   const Eigen::Quaterniond& rotation) override;

    void setStart(const Eigen::Vector3d& start) { m_start = start; }
    void setEnd(const Eigen::Vector3d& end) { m_end = end; }
    void setRadius(double radius) { m_radius = radius; }

private:
    double m_radius;
    Eigen::Vector3d m_start;
    Eigen::Vector3d m_end;
};

} // namespace Tissu