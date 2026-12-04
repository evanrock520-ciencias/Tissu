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

#include <array>
#include <imgui.h>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "engine/Cloth.hpp"
#include "engine/World.hpp"
#include "math/Types.hpp"

struct GLFWwindow;

namespace Tissu {

class Solver;
class ClothMesh;
class World;
class GravityForce;

namespace Viewer {

class Renderer;
class Camera;

class Application {
public:
    Application();
    ~Application();

    bool init(int width, int height, const std::string& title,
              const std::string& shaderPath);
    void run();
    void shutdown();
    void syncVisualTopology();
    static int findClosestParticleToRay(const Ray& ray,
                                        const std::vector<Particle>& particles);

    void setWorld(std::shared_ptr<World> world) { m_world = std::move(world); }
    void setSolver(std::shared_ptr<Solver> solver) {
        m_solver = std::move(solver);
    }
    void setMesh(std::shared_ptr<ClothMesh> mesh) { m_mesh = std::move(mesh); }
    void setAeroForce(std::shared_ptr<AerodynamicForce> force) {
        m_aeroForce = std::move(force);
    }
    void setCloth(std::shared_ptr<Cloth> cloth) {
        m_cloth = std::move(cloth);
        m_initRows = m_cloth->getRows();
        m_initCols = m_cloth->getCols();
        m_clothMaterial = m_cloth->getMaterial();
    }
    Renderer& getRenderer() { return *m_renderer; }

private:
    void processInput();
    void update();
    void render();
    void drawUI();
    void drawConfigurationUI();
    void drawMaterialUI();
    void drawSelectionUI();
    void drawPhysicsUI();
    void drawWindUI();
    void resetSimulation();
    ImVec2 worldToScreen(const Eigen::Vector3d& worldPos,
                         const Eigen::Vector2i& bufferSize);
    int findClosestColliderVertex(const Ray& ray, const World& world);

    GLFWwindow* m_window{nullptr};
    std::shared_ptr<World> m_world;
    std::shared_ptr<Solver> m_solver;
    std::unique_ptr<Renderer> m_renderer;
    std::unique_ptr<Camera> m_camera;
    std::shared_ptr<ClothMesh> m_mesh;
    std::shared_ptr<Cloth> m_cloth;
    std::shared_ptr<ClothMaterial> m_clothMaterial;
    std::shared_ptr<AerodynamicForce> m_aeroForce;
    std::shared_ptr<GravityForce> m_gravityForce;
    double m_deltaTime{0.0};
    double m_lastFrame{0.0};

    double m_lastX = 0.0;
    double m_lastY = 0.0;
    bool m_firstMouse = true;

    bool m_isPaused{false};
    bool m_isGridScene;
    int m_initRows, m_initCols;
    double m_initSpacing;

    std::array<char, 256> m_configMaterialPath = {
        "data/configs/materials/silk.json",
    };
    std::array<char, 256> m_configPhysicsPath = {
        "data/configs/physics/realtime.json",
    };

    std::vector<Eigen::Vector3d> m_originalPositions;
    std::vector<int> m_originalIndices;

    double m_maxRadius = 1.0;

    int m_grabbedParticleIndex = -1;
    bool m_isGrabbing = false;
    bool m_leftMouseWasPressed = false;
    double m_grabDistance = 0.0;

    bool m_showColliders = true;
    int m_hoveredParticleIndex = -1;
    int m_hoveredColliderIndex = -1;
    int m_hoveredColliderVertexIndex = -1;
    bool m_showVertexInfo = true;
};

} // namespace Viewer
} // namespace Tissu