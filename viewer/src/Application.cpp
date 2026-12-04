// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "Application.hpp"

// clang-format off
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
// clang-format on
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <Eigen/Dense> // IWYU pragma: keep
#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "Camera.hpp"
#include "Renderer.hpp"
#include "engine/Cloth.hpp"
#include "engine/ClothMesh.hpp"
#include "io/ConfigLoader.hpp"
#include "io/OBJExporter.hpp"
#include "io/SceneExporter.hpp"
#include "io/StateSerializer.hpp"
#include "math/Types.hpp"
#include "physics/GravityForce.hpp"
#include "physics/MeshCollider.hpp"
#include "physics/Particle.hpp"
#include "physics/Solver.hpp"
#include "utils/Logger.hpp"

namespace Tissu::Viewer {

namespace {

constexpr ImU32 packColor(const std::array<ImU32, 4>& rgba) {
    return (rgba[0] << static_cast<unsigned int>(IM_COL32_R_SHIFT)) |
           (rgba[1] << static_cast<unsigned int>(IM_COL32_G_SHIFT)) |
           (rgba[2] << static_cast<unsigned int>(IM_COL32_B_SHIFT)) |
           (rgba[3] << static_cast<unsigned int>(IM_COL32_A_SHIFT));
}

} // namespace

Application::Application()
    : m_solver(nullptr), m_renderer(nullptr), m_camera(nullptr) {
    m_world = std::make_shared<World>();
    m_solver = std::make_shared<Solver>();
    m_isGridScene = true;
    m_initRows = 40;
    m_initCols = 40;
    m_initSpacing = 0.1;
    const auto defaultMat = std::make_shared<ClothMaterial>();
    m_cloth = std::make_shared<Cloth>("MainCloth", defaultMat);
}

Application::~Application() = default;

// Keep the viewer initialization signature used by Python.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
bool Application::init(int width, int height, const std::string& title,
                       const std::string& shaderPath) {
    if (glfwInit() == 0) {
        Logger::error("Failed to initialize GLFW");
        return false;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);

    m_window = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
    if (m_window == nullptr) {
        Logger::error("Failed to create GLFW window");
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(m_window);
    glfwSetWindowUserPointer(m_window, this);
    glfwSwapInterval(1);

    if (gladLoadGL(glfwGetProcAddress) == 0) {
        Logger::error("Failed to initialize GLAD");
        return false;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    ImGui::StyleColorsDark();

    constexpr float scale = 2.0F;
    io.Fonts->AddFontDefault();
    ImGui::GetStyle().ScaleAllSizes(scale);
    io.FontGlobalScale = 1.0F;

    ImGui_ImplGlfw_InitForOpenGL(m_window, false);
    ImGui_ImplOpenGL3_Init("#version 330");

    glfwSetCursorPosCallback(m_window, [](GLFWwindow* window, double xpos,
                                          double ypos) {
        ImGui_ImplGlfw_CursorPosCallback(window, xpos, ypos);

        if (ImGui::GetIO().WantCaptureMouse)
            return;

        auto* app = static_cast<Application*>(glfwGetWindowUserPointer(window));
        if (app->m_firstMouse) {
            app->m_lastX = xpos;
            app->m_lastY = ypos;
            app->m_firstMouse = false;
        }

        const auto xoffset = static_cast<float>(xpos - app->m_lastX);
        const auto yoffset = static_cast<float>(app->m_lastY - ypos);

        app->m_lastX = xpos;
        app->m_lastY = ypos;

        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
            app->m_camera->handleMouse(xoffset, yoffset);
        }
    });

    glfwSetMouseButtonCallback(m_window, ImGui_ImplGlfw_MouseButtonCallback);

    glfwSetScrollCallback(m_window, [](GLFWwindow* window, double xoffset,
                                       double yoffset) {
        ImGui_ImplGlfw_ScrollCallback(window, xoffset, yoffset);

        if (ImGui::GetIO().WantCaptureMouse)
            return;

        auto* app = static_cast<Application*>(glfwGetWindowUserPointer(window));
        app->m_camera->handleZoom(static_cast<float>(yoffset));
    });

    // GLFW specifies the order of these callback parameters.
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    glfwSetKeyCallback(m_window, [](GLFWwindow* window, int key, int scancode,
                                    int action, int mods) {
        ImGui_ImplGlfw_KeyCallback(window, key, scancode, action, mods);

        if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS)
            glfwSetWindowShouldClose(window, true);
    });

    glfwSetCharCallback(m_window, ImGui_ImplGlfw_CharCallback);

    // GLFW specifies the order of the framebuffer dimensions.
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    glfwSetFramebufferSizeCallback(m_window, [](GLFWwindow* window, int width,
                                                int height) {
        glViewport(0, 0, width, height);

        auto* app = static_cast<Application*>(glfwGetWindowUserPointer(window));
        if (app->m_camera && height > 0) {
            app->m_camera->setAspectRatio(static_cast<float>(width) /
                                          static_cast<float>(height));
        }
    });

    if (!m_world)
        m_world = std::make_shared<World>();
    if (!m_solver)
        m_solver = std::make_shared<Solver>();
    if (!m_mesh)
        m_mesh = std::make_shared<ClothMesh>();

    m_gravityForce =
        std::make_shared<GravityForce>(Eigen::Vector3d(0.0, -9.81, 0.0));
    m_world->addForce(m_gravityForce);

    m_renderer = std::make_unique<Renderer>();
    m_renderer->setShaderPath(shaderPath);

    if (!m_renderer->init()) {
        Logger::error("Failed to initialize Renderer with shader path: " +
                      shaderPath);
        return false;
    }

    int bufferWidth;
    int bufferHeight;
    glfwGetFramebufferSize(m_window, &bufferWidth, &bufferHeight);

    m_camera = std::make_unique<Camera>(Eigen::Vector3f(1.0F, 1.0F, 5.0F),
                                        Eigen::Vector3f(1.0F, 1.0F, 0.0F));

    if (bufferHeight > 0) {
        m_camera->setAspectRatio(static_cast<float>(bufferWidth) /
                                 static_cast<float>(bufferHeight));
        glViewport(0, 0, bufferWidth, bufferHeight);
    }

    return true;
}

void Application::run() {
    m_lastFrame = glfwGetTime();

    while (glfwWindowShouldClose(m_window) == 0) {
        const double currentFrame = glfwGetTime();
        m_deltaTime = currentFrame - m_lastFrame;
        m_lastFrame = currentFrame;
        m_deltaTime = std::min(m_deltaTime, 0.05);

        glfwPollEvents();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        drawUI();
        processInput();

        update();

        render();

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(m_window);
    }
}

void Application::processInput() {
    if (glfwGetKey(m_window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(m_window, 1);

    static bool spaceWasPressed = false;
    const bool spaceIsPressed =
        (glfwGetKey(m_window, GLFW_KEY_SPACE) == GLFW_PRESS);

    if (spaceIsPressed && !spaceWasPressed) {
        m_isPaused = !m_isPaused;
        Logger::info(m_isPaused ? "Simulation Paused" : "Simulation Resumed");
    }
    spaceWasPressed = spaceIsPressed;

    static bool sWasPressed = false;
    const bool sIsPressed = (glfwGetKey(m_window, GLFW_KEY_S) == GLFW_PRESS);

    if (sIsPressed && !sWasPressed) {
        const int frame = m_solver->getCurrentFrame();
        const std::string& clothName = m_cloth->getName();
        const std::string name = "data/snapshots/" + clothName + "On" +
                                 std::to_string(frame) + ".obj";
        OBJExporter::exportOBJ(name, *m_cloth, *m_solver);
        Logger::info("Taking snapshot: " + name);
    }
    sWasPressed = sIsPressed;

    static bool gWasPressed = false;
    const bool gIsPressed = (glfwGetKey(m_window, GLFW_KEY_G) == GLFW_PRESS);

    if (gIsPressed && !gWasPressed) {
        const int frame = m_solver->getCurrentFrame();
        const std::string name =
            "data/states/frame" + std::to_string(frame) + ".tissu";
        StateSerializer::save(name, *m_solver, *m_world);
        Logger::info("Saving state: " + name);
    }
    gWasPressed = gIsPressed;

    static bool rWasPressed = false;
    const bool rIsPressed = (glfwGetKey(m_window, GLFW_KEY_R) == GLFW_PRESS);

    if (rIsPressed && !rWasPressed) {
        resetSimulation();
    }
    rWasPressed = rIsPressed;

    const bool leftMousePressed =
        (glfwGetMouseButton(m_window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);

    if (leftMousePressed && !m_leftMouseWasPressed) {
        int bufferWidth;
        int bufferHeight;
        glfwGetFramebufferSize(m_window, &bufferWidth, &bufferHeight);

        const Ray ray = m_camera->screenToWorldRay(static_cast<float>(m_lastX),
                                                   static_cast<float>(m_lastY),
                                                   bufferWidth, bufferHeight);

        m_grabbedParticleIndex =
            findClosestParticleToRay(ray, m_solver->getParticles());
        if (m_grabbedParticleIndex != -1) {
            m_isGrabbing = true;
            const Particle& grabbed =
                m_solver->getParticles()[m_grabbedParticleIndex];
            const Eigen::Vector3d particlePos = grabbed.getPosition();
            const Eigen::Vector3d& rayOrigin = ray.getOrigin();
            const Eigen::Vector3d& rayDir = ray.getDirection();

            m_grabDistance = (particlePos - rayOrigin).dot(rayDir);
        }
    }

    if (m_isGrabbing && leftMousePressed) {
        int bufferWidth;
        int bufferHeight;
        glfwGetFramebufferSize(m_window, &bufferWidth, &bufferHeight);

        const Ray ray = m_camera->screenToWorldRay(static_cast<float>(m_lastX),
                                                   static_cast<float>(m_lastY),
                                                   bufferWidth, bufferHeight);

        const Eigen::Vector3d newPinPos =
            ray.getOrigin() + m_grabDistance * ray.getDirection().normalized();
        m_solver->addPin(m_grabbedParticleIndex, newPinPos);
    }

    if (!leftMousePressed && m_leftMouseWasPressed) {
        if (m_isGrabbing && m_grabbedParticleIndex != -1)
            m_solver->removePin(m_grabbedParticleIndex);

        m_grabbedParticleIndex = -1;
        m_isGrabbing = false;
    }

    // Hover detection for vertex info overlay
    if (!m_isGrabbing) {
        int bufferWidth;
        int bufferHeight;
        glfwGetFramebufferSize(m_window, &bufferWidth, &bufferHeight);

        const Ray hoverRay = m_camera->screenToWorldRay(
            static_cast<float>(m_lastX), static_cast<float>(m_lastY),
            bufferWidth, bufferHeight);

        m_hoveredParticleIndex =
            findClosestParticleToRay(hoverRay, m_solver->getParticles());
        m_hoveredColliderVertexIndex =
            findClosestColliderVertex(hoverRay, *m_world);
    }

    m_leftMouseWasPressed = leftMousePressed;
}

void Application::update() {
    if (!m_isPaused)
        m_solver->update(*m_world, 1.0 / 60.0);
}

void Application::render() {
    glClearColor(0.12F, 0.12F, 0.12F, 1.0F);
    glClear(static_cast<GLbitfield>(GL_COLOR_BUFFER_BIT) |
            static_cast<GLbitfield>(GL_DEPTH_BUFFER_BIT));

    m_renderer->render(*m_solver, *m_camera);
    m_renderer->renderColliders(*m_world, *m_camera);

    if (!m_showVertexInfo)
        return;

    int bufferWidth;
    int bufferHeight;
    glfwGetFramebufferSize(m_window, &bufferWidth, &bufferHeight);
    const Eigen::Vector2i bufferSize(bufferWidth, bufferHeight);
    ImDrawList* drawList = ImGui::GetForegroundDrawList();

    // Draw hovered particle info
    if (m_hoveredParticleIndex != -1) {
        const auto& p = m_solver->getParticles()[m_hoveredParticleIndex];
        const ImVec2 screenPos = worldToScreen(p.getPosition(), bufferSize);

        if (screenPos.x >= 0) {
            drawList->AddCircleFilled(screenPos, 6.0F,
                                      packColor({255, 60, 60, 255}));
            drawList->AddCircle(screenPos, 8.0F,
                                packColor({255, 255, 255, 200}), 0, 2.0F);

            std::array<char, 128> label{};
            std::snprintf(label.data(), label.size(), "Particle %d",
                          m_hoveredParticleIndex);
            drawList->AddText(ImVec2(screenPos.x + 14, screenPos.y - 10),
                              packColor({255, 255, 80, 255}), label.data());

            std::snprintf(label.data(), label.size(), "(%.3f, %.3f, %.3f)",
                          p.getPosition().x(), p.getPosition().y(),
                          p.getPosition().z());
            drawList->AddText(ImVec2(screenPos.x + 14, screenPos.y + 6),
                              packColor({200, 200, 200, 220}), label.data());
        }
    }

    // Draw hovered collider vertex info
    if (m_hoveredColliderVertexIndex != -1 && m_hoveredColliderIndex != -1) {
        const auto& colliders = m_world->getColliders();
        if (m_hoveredColliderIndex < static_cast<int>(colliders.size())) {
            const auto* mc = dynamic_cast<const MeshCollider*>(
                colliders[m_hoveredColliderIndex].get());
            if (mc != nullptr) {
                const auto& wv = mc->getWorldVertices();
                if (m_hoveredColliderVertexIndex <
                    static_cast<int>(wv.size())) {
                    const Eigen::Vector3d& vtxPos =
                        wv[m_hoveredColliderVertexIndex];
                    const ImVec2 screenPos = worldToScreen(vtxPos, bufferSize);

                    if (screenPos.x >= 0) {
                        drawList->AddCircleFilled(
                            screenPos, 6.0F, packColor({60, 220, 60, 255}));
                        drawList->AddCircle(screenPos, 8.0F,
                                            packColor({255, 255, 255, 200}), 0,
                                            2.0F);

                        std::array<char, 128> label{};
                        std::snprintf(label.data(), label.size(),
                                      "Collider Vertex %d",
                                      m_hoveredColliderVertexIndex);
                        drawList->AddText(
                            ImVec2(screenPos.x + 14, screenPos.y - 10),
                            packColor({80, 255, 120, 255}), label.data());

                        std::snprintf(label.data(), label.size(),
                                      "(%.3f, %.3f, %.3f)", vtxPos.x(),
                                      vtxPos.y(), vtxPos.z());
                        drawList->AddText(
                            ImVec2(screenPos.x + 14, screenPos.y + 6),
                            packColor({200, 200, 200, 220}), label.data());
                    }
                }
            }
        }
    }
}

void Application::shutdown() {
    if (m_window != nullptr) {
        glfwDestroyWindow(m_window);
    }
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwTerminate();
    Logger::info("Application shutdown complete.");
}

void Application::drawUI() {
    ImGui::Begin("Tissu Control Panel", nullptr,
                 ImGuiWindowFlags_AlwaysAutoResize);

    if (ImGui::CollapsingHeader("Configuration IO",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        drawConfigurationUI();
    }

    ImGui::Separator();

    if (ImGui::CollapsingHeader("Shader & Materials",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        drawMaterialUI();
    }

    ImGui::Separator();

    if (ImGui::CollapsingHeader("Debug", ImGuiTreeNodeFlags_DefaultOpen)) {
        static bool wireframe = false;

        if (ImGui::Checkbox("Wireframe mode", &wireframe)) {
            if (wireframe)
                glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
            else
                glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        }

        if (ImGui::Checkbox("Show Colliders", &m_showColliders)) {
            m_renderer->setShowColliders(m_showColliders);
        }
        ImGui::Checkbox("Show Vertex Info", &m_showVertexInfo);
    }

    ImGui::Separator();

    if (ImGui::CollapsingHeader("Statistics", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("Application FPS: %.1f", ImGui::GetIO().Framerate);
        ImGui::Text("Particles: %zu", m_solver->getParticles().size());
    }

    ImGui::Separator();

    if (ImGui::CollapsingHeader("Selection Info",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        drawSelectionUI();
    }

    ImGui::SeparatorText("Playback");
    ImGui::Checkbox("Pause Simulation", &m_isPaused);

    if (ImGui::Button("Reset Scene")) {
        resetSimulation();
    }

    if (ImGui::CollapsingHeader("Global Physics")) {
        drawPhysicsUI();
    }

    ImGui::End();
}

void Application::drawConfigurationUI() {
    ImGui::InputText("Material Path", m_configMaterialPath.data(),
                     m_configMaterialPath.size());

    if (ImGui::Button("Load material")) {
        try {
            ConfigLoader::loadMaterial(m_configMaterialPath.data(),
                                       *(m_cloth->getMaterial()));
            Logger::info("Material loaded from: " +
                         std::string(m_configMaterialPath.data()));
        } catch (const std::exception& e) {
            Logger::error("Failed to load config: " + std::string(e.what()));
        }
    }

    ImGui::SameLine();

    if (ImGui::Button("Save Material Settings")) {
        try {
            ConfigLoader::saveMaterial("exported_material.json",
                                       *(m_cloth->getMaterial()), "exported");
            Logger::info("Material saved to exported_material.json");
        } catch (const std::exception& e) {
            Logger::error("Failed to save config: " + std::string(e.what()));
        }
    }

    ImGui::InputText("Physics Path", m_configPhysicsPath.data(),
                     m_configPhysicsPath.size());

    if (ImGui::Button("Load physics")) {
        try {
            ConfigLoader::loadPhysics(m_configPhysicsPath.data(), *m_solver,
                                      *m_world);
            Logger::info("Physics loaded from: " +
                         std::string(m_configPhysicsPath.data()));
        } catch (const std::exception& e) {
            Logger::error("Failed to load config: " + std::string(e.what()));
        }
    }

    ImGui::SameLine();

    if (ImGui::Button("Save Physics Settings")) {
        try {
            ConfigLoader::savePhysics("exported_physics.json", *m_solver,
                                      *m_world, "exported");
            Logger::info("Physics saved to exported_physics.json");
        } catch (const std::exception& e) {
            Logger::error("Failed to save config: " + std::string(e.what()));
        }
    }

    if (ImGui::Button("Save Scene")) {
        try {
            SceneExporter::saveScene("exported_scene.json", "exported",
                                     *m_solver, *m_world);
            Logger::info("Scene saved to exported_scene.json");
        } catch (const std::exception& e) {
            Logger::error("Failed to save config: " + std::string(e.what()));
        }
    }
}

void Application::drawMaterialUI() {
    auto& meshes = m_renderer->getClothMeshes();
    for (size_t i = 0; i < meshes.size(); ++i) {
        auto color = meshes[i].color;
        const std::string label = "Color: " + meshes[i].name;
        if (ImGui::ColorEdit4(label.c_str(), color.data())) {
            m_renderer->updateColor(i, color.data());
        }
    }
    ImGui::Spacing();

    static float ambient = 0.4F;
    if (ImGui::SliderFloat("Ambient", &ambient, 0.0, 1.0))
        m_renderer->updateAmbient(ambient);

    static float diffuse = 0.8F;
    if (ImGui::SliderFloat("Difusse", &diffuse, 0.0, 1.0))
        m_renderer->updateDifusse(diffuse);

    static float sheenAmount = 0.2F;
    if (ImGui::SliderFloat("Sheen Amount", &sheenAmount, 0.0, 1.0))
        m_renderer->updateSheenAmount(sheenAmount);

    static float sheenWidth = 0.4F;
    if (ImGui::SliderFloat("Sheen Width", &sheenWidth, 0.0, 1.0))
        m_renderer->updateSheenWidth(sheenWidth);

    static float anisotropy = 0.8F;
    if (ImGui::SliderFloat("Anisotrophy", &anisotropy, 0.0, 1.0))
        m_renderer->updateAnisotropy(anisotropy);

    static float anisotropyWidth = 0.2F;
    if (ImGui::SliderFloat("Anisotrophy Width", &anisotropyWidth, 0.0, 1.0))
        m_renderer->updateAnisotropyWidth(anisotropyWidth);
}

void Application::drawSelectionUI() {
    if (m_hoveredParticleIndex != -1) {
        const auto& p = m_solver->getParticles()[m_hoveredParticleIndex];
        ImGui::Text("Particle ID: %d", m_hoveredParticleIndex);
        ImGui::Text("Position: (%.4f, %.4f, %.4f)", p.getPosition().x(),
                    p.getPosition().y(), p.getPosition().z());
        ImGui::Text("Inv Mass: %.6f", p.getInverseMass());
    } else if (m_hoveredColliderVertexIndex != -1) {
        ImGui::Text("Collider #%d  Vertex: %d", m_hoveredColliderIndex,
                    m_hoveredColliderVertexIndex);
        const auto& colliders = m_world->getColliders();
        if (m_hoveredColliderIndex < static_cast<int>(colliders.size())) {
            const auto* mc = dynamic_cast<const MeshCollider*>(
                colliders[m_hoveredColliderIndex].get());
            if ((mc != nullptr) &&
                m_hoveredColliderVertexIndex <
                    static_cast<int>(mc->getWorldVertices().size())) {
                const auto& vtx =
                    mc->getWorldVertices()[m_hoveredColliderVertexIndex];
                ImGui::Text("Position: (%.4f, %.4f, %.4f)", vtx.x(), vtx.y(),
                            vtx.z());
            }
        }
    } else {
        ImGui::TextDisabled("Hover over a vertex to inspect.");
    }
}

void Application::drawPhysicsUI() {
    static float gY = -9.81F;
    if (ImGui::SliderFloat("Gravity Y", &gY, -20.0F, 2.0F)) {
        const Eigen::Vector3d gravityVector(0, gY, 0);
        m_world->setGravity(gravityVector);
        if (m_gravityForce) {
            m_gravityForce->setGravity(gravityVector);
        }
    }

    static int subs = m_solver->getSubsteps();
    if (ImGui::InputInt("Substeps", &subs)) {
        subs = std::max(subs, 1);
        m_solver->setSubsteps(subs);
    }

    if (ImGui::CollapsingHeader("Wind", ImGuiTreeNodeFlags_DefaultOpen)) {
        drawWindUI();
    }
}

void Application::drawWindUI() {
    static bool windEnabled = false;
    static float windStrength = 1.0F;
    static std::array<float, 3> windDir = {
        static_cast<float>(m_world->getWind()[0]),
        static_cast<float>(m_world->getWind()[1]),
        static_cast<float>(m_world->getWind()[2]),
    };

    ImGui::Checkbox("Enable Wind", &windEnabled);

    ImGui::SliderFloat("Strength", &windStrength, 0.0F, 20.0F);

    ImGui::InputFloat3("Direction", windDir.data());

    Eigen::Vector3d dir(windDir[0], windDir[1], windDir[2]);

    if (dir.norm() > 1e-6) {
        dir.normalize();
    }

    if (windEnabled) {
        const Eigen::Vector3d wind = dir * windStrength;
        m_world->setWind(wind);
        if (m_aeroForce)
            m_aeroForce->setWind(wind);
    } else {
        m_world->setWind(Eigen::Vector3d::Zero());
        if (m_aeroForce)
            m_aeroForce->setWind(Eigen::Vector3d::Zero());
    }
}

void Application::resetSimulation() {
    m_solver->softReset();
    syncVisualTopology();
    Logger::info("Simulation reset to initial state.");
}

void Application::syncVisualTopology() {
    if (!m_world || !m_renderer) {
        Logger::warn(
            "Cannot sync topology: World or Renderer not initialized.");
        return;
    }

    m_renderer->clearClothMeshes();

    for (const auto& cloth : m_world->getCloths()) {
        std::vector<unsigned int> triangles;
        for (const auto& tri : cloth->getTriangles()) {
            triangles.push_back(tri.a);
            triangles.push_back(tri.b);
            triangles.push_back(tri.c);
        }
        m_renderer->addClothMesh(cloth->getName(), triangles);
    }
}

ImVec2 Application::worldToScreen(const Eigen::Vector3d& worldPos,
                                  const Eigen::Vector2i& bufferSize) {
    const Eigen::Matrix4f viewProj =
        m_camera->getProjectionMatrix() * m_camera->getViewMatrix();
    const Eigen::Vector4f pos4(static_cast<float>(worldPos.x()),
                               static_cast<float>(worldPos.y()),
                               static_cast<float>(worldPos.z()), 1.0F);
    Eigen::Vector4f clip = viewProj * pos4;

    if (clip.w() <= 0.0F)
        return {-1, -1};

    Eigen::Vector3f ndc = clip.head<3>() / clip.w();
    const float screenX =
        (ndc.x() + 1.0F) * 0.5F * static_cast<float>(bufferSize.x());
    const float screenY =
        (1.0F - ndc.y()) * 0.5F * static_cast<float>(bufferSize.y());

    return {screenX, screenY};
}

int Application::findClosestColliderVertex(const Ray& ray, const World& world) {
    const auto& colliders = world.getColliders();
    double minDist = 0.1;
    int bestVertex = -1;
    m_hoveredColliderIndex = -1;

    for (int ci = 0; ci < static_cast<int>(colliders.size()); ++ci) {
        const auto* mc = dynamic_cast<const MeshCollider*>(colliders[ci].get());
        if (mc == nullptr)
            continue;

        const auto& worldVerts = mc->getWorldVertices();
        const Eigen::Vector3d& rayOrigin = ray.getOrigin();
        const Eigen::Vector3d& rayDir = ray.getDirection();

        for (int vi = 0; vi < static_cast<int>(worldVerts.size()); ++vi) {
            const Eigen::Vector3d toVert = worldVerts[vi] - rayOrigin;
            const double t = toVert.dot(rayDir);
            if (t < 0)
                continue;
            double distSq = toVert.squaredNorm() - (t * t);
            distSq = std::max<double>(distSq, 0);
            const double dist = std::sqrt(distSq);
            if (dist < minDist) {
                minDist = dist;
                bestVertex = vi;
                m_hoveredColliderIndex = ci;
            }
        }
    }

    return bestVertex;
}

int Application::findClosestParticleToRay(
    const Ray& ray, const std::vector<Particle>& particles) {
    if (particles.empty())
        return -1;

    const Eigen::Vector3d& rayOrigin = ray.getOrigin();
    const Eigen::Vector3d& rayDir = ray.getDirection();

    int closestIndex = -1;
    double minDistance = std::numeric_limits<double>::max();

    const double clickTolerance = 0.1;

    for (int idx = 0; idx < static_cast<int>(particles.size()); ++idx) {
        const Eigen::Vector3d particlePos = particles[idx].getPosition();
        const Eigen::Vector3d toParticle = particlePos - rayOrigin;

        const double t = toParticle.dot(rayDir);

        if (t < 0)
            continue;
        double distSq = toParticle.squaredNorm() - (t * t);

        distSq = std::max<double>(distSq, 0);
        const double currentDistance = std::sqrt(distSq);

        if (currentDistance < clickTolerance && currentDistance < minDistance) {
            minDistance = currentDistance;
            closestIndex = idx;
        }
    }

    return closestIndex;
}

} // namespace Tissu::Viewer
