// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "Camera.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <algorithm>
#include <cmath>
#include <utility>

#include "math/Types.hpp"

namespace Tissu::Viewer {

namespace {
constexpr float PI = 3.1415926535F;
constexpr float RAD_TO_DEG = 180.0F / PI;
constexpr float DEG_TO_RAD = PI / 180.0F;
} // namespace

// Keep the public camera position and target constructor.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
Camera::Camera(Eigen::Vector3f position, Eigen::Vector3f target)
    : m_position(std::move(position)),
      m_target(std::move(target)),
      m_up(0.0F, 1.0F, 0.0F) {
    Eigen::Vector3f dir = m_position - m_target;

    m_distance = dir.norm();

    if (m_distance < 0.001F) {
        m_distance = 1.0F;
        dir = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
    }

    dir.normalize();

    m_pitch = std::asin(dir.y()) * RAD_TO_DEG;

    m_yaw = std::atan2(dir.x(), dir.z()) * RAD_TO_DEG;

    updateCameraVectors();
}

Eigen::Matrix4f Camera::getProjectionMatrix() const {
    Eigen::Matrix4f projection = Eigen::Matrix4f::Zero();

    const float fovRad = m_fov * (PI / 180.0F);
    const float tanHalfFov = std::tan(fovRad / 2.0F);

    projection(0, 0) = 1.0F / (m_aspectRatio * tanHalfFov);
    projection(1, 1) = 1.0F / tanHalfFov;
    projection(2, 2) = -(m_far + m_near) / (m_far - m_near);
    projection(2, 3) = -(2.0F * m_far * m_near) / (m_far - m_near);
    projection(3, 2) = -1.0F;

    return projection;
}

Eigen::Matrix4f Camera::getViewMatrix() const {
    Eigen::Vector3f w = (m_position - m_target).normalized();
    Eigen::Vector3f u = m_up.cross(w).normalized();
    Eigen::Vector3f v = w.cross(u);

    Eigen::Matrix4f view;
    view << u.x(), u.y(), u.z(), -u.dot(m_position), v.x(), v.y(), v.z(),
        -v.dot(m_position), w.x(), w.y(), w.z(), -w.dot(m_position), 0, 0, 0, 1;

    return view;
}

void Camera::handleMouse(float xoffset, float yoffset) {
    constexpr float sensitivity = 0.1F;
    xoffset *= sensitivity;
    yoffset *= sensitivity;

    m_yaw += xoffset;
    m_pitch += yoffset;

    m_pitch = std::clamp(m_pitch, -89.0F, 89.0F);

    updateCameraVectors();
}

void Camera::handleZoom(float yoffset) {
    constexpr float zoomSpeed = 0.5F;
    m_distance -= yoffset * zoomSpeed;

    m_distance = std::clamp(m_distance, 0.1F, 100.0F);

    updateCameraVectors();
}

// Screen coordinates and dimensions follow the existing viewer interface.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
Ray Camera::screenToWorldRay(float mouseX, float mouseY, int screenWidth,
                             int screenHeight) {
    const double ndcX = ((2.0 * mouseX) / screenWidth) - 1.0;
    const double ndcY = 1.0 - ((2.0 * mouseY) / screenHeight);

    const Eigen::Matrix4d invMatrix =
        (getProjectionMatrix().cast<double>() * getViewMatrix().cast<double>())
            .inverse();

    const Eigen::Vector4d clipNear(ndcX, ndcY, -1.0, 1.0);
    Eigen::Vector4d worldNear = invMatrix * clipNear;
    worldNear /= worldNear.w();

    const Eigen::Vector4d clipFar(ndcX, ndcY, 1.0, 1.0);
    Eigen::Vector4d worldFar = invMatrix * clipFar;
    worldFar /= worldFar.w();

    Eigen::Vector4d rayDir = (worldFar - worldNear).normalized();
    Ray ray(this->m_position.cast<double>(), rayDir.head(3));

    return ray;
}

void Camera::updateCameraVectors() {
    const float yawRad = m_yaw * DEG_TO_RAD;
    const float pitchRad = m_pitch * DEG_TO_RAD;

    const float cosPitch = std::cos(pitchRad);
    const float y = m_distance * std::sin(pitchRad);
    const float x = m_distance * cosPitch * std::sin(yawRad);
    const float z = m_distance * cosPitch * std::cos(yawRad);

    const Eigen::Vector3f dis(x, y, z);
    m_position = m_target + dis;
}

} // namespace Tissu::Viewer
