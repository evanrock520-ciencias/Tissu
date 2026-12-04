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

#include <algorithm>
#include <cstdint>
#include <utility>

#include "Eigen/Dense"

namespace Tissu {

/**
 * @brief Represents a triangle with vertices a,b,c.
 *
 */
struct Triangle {
    int a, b, c;
    // The constructor follows the vertex winding order (a, b, c).
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    Triangle(int a, int b, int c) : a(a), b(b), c(c) {}
};

struct Ray {
public:
    // Keep the public origin, direction constructor.
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    Ray(Eigen::Vector3d origin, const Eigen::Vector3d& direction)
        : m_origin(std::move(origin)), m_direction(direction.normalized()) {}

    [[nodiscard]] const Eigen::Vector3d& getOrigin() const { return m_origin; }
    [[nodiscard]] const Eigen::Vector3d& getDirection() const {
        return m_direction;
    }

private:
    Eigen::Vector3d m_origin;
    Eigen::Vector3d m_direction;
};

/**
 * @brief Represents a conecction between two vertices.
 *
 */
struct Edge {
    int v1, v2;
    Edge(int a, int b) : v1(std::min(a, b)), v2(std::max(a, b)) {}
    bool operator<(const Edge& other) const {
        return v1 < other.v1 || (v1 == other.v1 && v2 < other.v2);
    }
};

/**
 * @struct ClothMaterial
 * @brief Defines the physical properties of a simulated cloth.
 *
 */
struct ClothMaterial {
public:
    // The public C++ and Python constructors share this parameter order.
    // NOLINTBEGIN(bugprone-easily-swappable-parameters)
    ClothMaterial(double density, double structuralCompliance,
                  double shearCompliance, double bendingCompliance)
        // NOLINTEND(bugprone-easily-swappable-parameters)
        : m_density(density),
          m_structuralCompliance(structuralCompliance),
          m_shearCompliance(shearCompliance),
          m_bendingCompliance(bendingCompliance) {}

    /**
     * @brief Defines the properties of a cloth material.
     *
     */
    ClothMaterial()
        : m_density(0.1),
          m_structuralCompliance(1e-6),
          m_shearCompliance(1e-6),
          m_bendingCompliance(0.01) {}

    [[nodiscard]] double getDensity() const { return m_density; }
    [[nodiscard]] double getStructuralCompliance() const {
        return m_structuralCompliance;
    }
    [[nodiscard]] double getShearCompliance() const {
        return m_shearCompliance;
    }
    [[nodiscard]] double getBendingCompliance() const {
        return m_bendingCompliance;
    }

    void setDensity(double density) { m_density = density; }
    void setStructuralCompliance(double structuralCompliance) {
        m_structuralCompliance = structuralCompliance;
    }
    void setShearCompliance(double shearCompliance) {
        m_shearCompliance = shearCompliance;
    }
    void setBendingCompliance(double bendingCompliance) {
        m_bendingCompliance = bendingCompliance;
    }

private:
    double m_density; ///< Mass per unit area in kg/m². Controls how heavy the
                      ///< cloth feels under gravity.
    double
        m_structuralCompliance; ///< Resistance to stretching along edges. Lower
                                ///< = less stretch. Typical range: [0, 1e-6].
    double m_shearCompliance;   ///< Resistance to in-plane shearing (diagonal
                              ///< deformation). Lower = stiffer weave. Typical
                              ///< range: [0, 1e-6].
    double m_bendingCompliance; ///< Resistance to folding between adjacent
                                ///< triangles. Higher = softer drape. Typical
                                ///< range: [1e-4, 0.1].
};

enum PinMode : std::uint8_t { NONE, TOP_CORNERS, BY_HEIGHT };

struct Pin {
public:
    Pin() = default;
    // Keep the public pin constructor used by C++ and Python.
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    Pin(const PinMode& mode, double compliance, double threshold)
        : m_mode(mode), m_compliance(compliance), m_threshold(threshold) {}
    [[nodiscard]] const PinMode& getPinMode() const { return m_mode; }
    [[nodiscard]] double getCompliance() const { return m_compliance; }
    [[nodiscard]] double getThreshold() const { return m_threshold; }

    void setPinMode(const PinMode& mode) { m_mode = mode; }
    void setCompliance(double compliance) { m_compliance = compliance; }
    void setThreshold(double threshold) { m_threshold = threshold; }

private:
    PinMode m_mode = NONE;
    double m_compliance = 0.0;
    double m_threshold = 0.1;
};

} // namespace Tissu
