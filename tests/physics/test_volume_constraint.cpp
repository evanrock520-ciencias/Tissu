#include <string>

#include "physics/VolumeConstraint.hpp"
#include "utils/Logger.hpp"
#include "gtest/gtest.h"

using namespace Tissu;

class VolumeConstraintTest : public ::testing::Test {
protected:
    class TestableVolumeConstraint : public VolumeConstraint {
    public:
        using VolumeConstraint::computeVolume;
        using VolumeConstraint::VolumeConstraint;
    };

    void SetUp() override {
        m_particles.emplace_back(Eigen::Vector3d(1.0, 0.0, -0.707));
        m_particles.emplace_back(Eigen::Vector3d(-1.0, 0.0, -0.707));
        m_particles.emplace_back(Eigen::Vector3d(0.0, 1.0, 0.707));
        m_particles.emplace_back(Eigen::Vector3d(0.0, -1.0, 0.707));

        m_triangles.push_back({0, 1, 2});
        m_triangles.push_back({0, 2, 3});
        m_triangles.push_back({0, 3, 1});
        m_triangles.push_back({1, 3, 2});
    }

    std::vector<Particle> m_particles;
    std::vector<Triangle> m_triangles;
};

TEST_F(VolumeConstraintTest, ConvergesToRestVolume) {
    TestableVolumeConstraint constraint(m_triangles, m_particles, 0.0);
    const double restVolume = constraint.getRestVolume();

    for (int idx = 0; idx < 100; idx++)
        constraint.solve(m_particles, 0.016);

    const double currentVolume = constraint.computeVolume(m_particles);
    EXPECT_NEAR(currentVolume, restVolume, 1e-4);
}

TEST_F(VolumeConstraintTest, CompressionPushesOutward) {
    TestableVolumeConstraint constraint(m_triangles, m_particles, 0.0);

    for (auto& particle : m_particles) {
        particle.setPosition(particle.getPosition() * 0.5);
    }

    const double compressedVolume = constraint.computeVolume(m_particles);

    constexpr int iterations = 100;
    for (int idx = 0; idx < iterations; idx++)
        constraint.solve(m_particles, 0.016);

    const double finalVolume = constraint.computeVolume(m_particles);
    EXPECT_GT(finalVolume, compressedVolume);
}

TEST_F(VolumeConstraintTest, StaticParticlesDoNotMove) {
    TestableVolumeConstraint constraint(m_triangles, m_particles, 0.0);
    m_particles[0].setInverseMass(0.0);

    constexpr int iterations = 100;
    for (int idx = 0; idx < iterations; idx++)
        constraint.solve(m_particles, 0.016);

    EXPECT_EQ(m_particles[0].getPosition().x(), 1);
    EXPECT_EQ(m_particles[0].getPosition().y(), 0);
    EXPECT_NEAR(m_particles[0].getPosition().z(), -0.707, 1e-4);
}

TEST_F(VolumeConstraintTest, LowerComplianceConvergesFaster) {
    std::vector<Particle> particlesA = m_particles;
    std::vector<Particle> particlesB = m_particles;

    TestableVolumeConstraint constraintA(m_triangles, particlesA, 0.2);
    TestableVolumeConstraint constraintB(m_triangles, particlesB, 0.8);

    for (auto& p : particlesA)
        p.setPosition(p.getPosition() * 0.5);
    for (auto& p : particlesB)
        p.setPosition(p.getPosition() * 0.5);

    constexpr int iterations = 5;
    for (int idx = 0; idx < iterations; idx++) {
        constraintA.solve(particlesA, 0.016);
        constraintB.solve(particlesB, 0.016);
    }

    const double volA = constraintA.computeVolume(particlesA);
    const double volB = constraintB.computeVolume(particlesB);
    const double restVolume = constraintA.getRestVolume();

    const double errorA = std::abs(volA - restVolume);
    const double errorB = std::abs(volB - restVolume);

    EXPECT_LT(errorA, errorB);
}