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

#include <Eigen/Dense>
#include <vector>

#include "math/Types.hpp"

namespace Tissu {
class Particle;
}

namespace Tissu::Viewer {

class Camera {
public:
    explicit Camera(Eigen::Vector3f position = Eigen::Vector3f(0.0F, 5.0F,
                                                               15.0F),
                    Eigen::Vector3f target = Eigen::Vector3f(0.0F, 5.0F, 0.0F));

    [[nodiscard]] Eigen::Matrix4f getViewMatrix() const;
    [[nodiscard]] Eigen::Matrix4f getProjectionMatrix() const;

    void handleMouse(float xoffset, float yoffset);
    void handleZoom(float yoffset);

    Ray screenToWorldRay(float mouseX, float mouseY, int screenWidth,
                         int screenHeight);

    void setAspectRatio(float ratio) { m_aspectRatio = ratio; }

    [[nodiscard]] Eigen::Vector3f getPosition() const { return m_position; }

private:
    void updateCameraVectors();

    Eigen::Vector3f m_position;
    Eigen::Vector3f m_target;
    Eigen::Vector3f m_up;
    Eigen::Vector3f m_direction;

    float m_yaw;
    float m_pitch;
    float m_distance;

    float m_fov{45.0F};
    float m_aspectRatio{1.77F};
    float m_near{0.1F};
    float m_far{1000.0F};
};

} // namespace Tissu::Viewer
