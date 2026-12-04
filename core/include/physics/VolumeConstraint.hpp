#pragma once

#include <vector>

#include "math/Types.hpp"
#include "physics/Constraint.hpp"
#include "physics/Particle.hpp"
namespace Tissu {

class VolumeConstraint : public Constraint {
public:
    VolumeConstraint(const std::vector<Triangle>& triangles,
                     const std::vector<Particle>& particles, double compliance);
    void solve(std::vector<Particle>& particles, double dt) override;

    [[nodiscard]] double getRestVolume() const { return m_restVolume; }

    [[nodiscard]] std::vector<int> getParticleIds() const override {
        return {};
    }

protected:
    [[nodiscard]] double
    computeVolume(const std::vector<Particle>& particles) const;

private:
    std::vector<Triangle> m_triangles;
    double m_restVolume;
};
} // namespace Tissu
