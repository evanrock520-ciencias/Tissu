// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "io/AlembicExporter.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "utils/Logger.hpp"
#include "utils/Profiler.hpp"
#include <Alembic/Abc/OArchive.h>
#include <Alembic/Abc/TypedArraySample.h>
#include <Alembic/AbcCoreAbstract/TimeSampling.h>
#include <Alembic/AbcCoreOgawa/ReadWrite.h>
#include <Alembic/AbcGeom/OPolyMesh.h>
#include <Alembic/AbcGeom/OXform.h>
#include <ImathVec.h>

namespace Tissu {

namespace Abc = Alembic::Abc;
namespace Geom = Alembic::AbcGeom;

namespace {

struct ExportedMesh {
    std::unique_ptr<Geom::OXform> xform;
    std::unique_ptr<Geom::OPolyMesh> mesh;

    Geom::OPolyMeshSchema schema;
    std::vector<int> particle_indices;
};

} // namespace

struct AlembicExporter::Impl {
    std::unique_ptr<Abc::OArchive> archive;
    std::vector<ExportedMesh> meshes;
};

AlembicExporter::AlembicExporter() : m_impl(std::make_unique<Impl>()) {}
AlembicExporter::~AlembicExporter() = default;

// Keep the mesh array arguments in the order exposed to Python.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
bool AlembicExporter::open(
    const std::string& path, const std::vector<std::string>& names,
    const std::vector<Eigen::Vector3d>& globalPositions,
    const std::vector<std::vector<int>>& globalIndices,
    const std::vector<std::vector<int>>& particleIndices) {
    // NOLINTEND(bugprone-easily-swappable-parameters)
    try {
        m_impl->archive = std::make_unique<Abc::OArchive>(
            Alembic::AbcCoreOgawa::WriteArchive(), path);

        constexpr double dt = 1.0 / 60.0;
        const Alembic::AbcCoreAbstract::TimeSampling ts(dt, 0.0);
        const uint32_t tsIndex = m_impl->archive->addTimeSampling(ts);

        m_impl->meshes.clear();
        m_impl->meshes.reserve(names.size());

        for (size_t i = 0; i < names.size(); ++i) {
            const auto& name = names[i];
            const auto& globalIdx = globalIndices[i];
            const auto& partIndices = particleIndices[i];

            ExportedMesh em;
            em.xform = std::make_unique<Geom::OXform>(*m_impl->archive,
                                                      name + "_xform", tsIndex);
            em.mesh = std::make_unique<Geom::OPolyMesh>(
                *em.xform, name + "_mesh", tsIndex);
            em.schema = em.mesh->getSchema();
            em.particle_indices = partIndices;

            // Extract local positions from global positions
            std::vector<Imath::V3f> initialPos;
            initialPos.reserve(partIndices.size());
            for (const int gid : partIndices) {
                const auto& p = globalPositions[gid];
                initialPos.emplace_back(static_cast<float>(p.x()),
                                        static_cast<float>(p.y()),
                                        static_cast<float>(p.z()));
            }

            // Map global indices to local 0-based indices for this cloth mesh
            int maxId = 0;
            for (const int id : partIndices) {
                maxId = std::max(id, maxId);
            }
            std::vector<int> globalToLocal(maxId + 1, -1);
            for (size_t localIdx = 0; localIdx < partIndices.size();
                 ++localIdx) {
                globalToLocal[partIndices[localIdx]] =
                    static_cast<int>(localIdx);
            }

            std::vector<int32_t> localIndices;
            localIndices.reserve(globalIdx.size());
            for (const int gid : globalIdx) {
                int lid = globalToLocal[gid];
                if (lid == -1) {
                    lid = 0;
                }
                localIndices.push_back(lid);
            }

            std::vector<int32_t> faceCounts(localIndices.size() / 3, 3);

            Geom::OPolyMeshSchema::Sample initialSample;
            initialSample.setPositions(
                Abc::V3fArraySample(initialPos.data(), initialPos.size()));
            initialSample.setFaceIndices(Abc::Int32ArraySample(
                localIndices.data(), localIndices.size()));
            initialSample.setFaceCounts(
                Abc::Int32ArraySample(faceCounts.data(), faceCounts.size()));

            em.schema.set(initialSample);

            m_impl->meshes.push_back(std::move(em));
        }

        return true;
    } catch (const std::exception& e) {
        Logger::error("Alembic Exception: " + std::string(e.what()));
        return false;
    }
}

void AlembicExporter::writeFrame(
    const std::vector<Eigen::Vector3d>& globalPositions, double /*time*/) {
    TISSU_PROFILE_ZONE("Alembic Write Frame");
    for (auto& em : m_impl->meshes) {
        std::vector<Imath::V3f> alembicPos;
        alembicPos.reserve(em.particle_indices.size());

        for (const int gid : em.particle_indices) {
            const auto& p = globalPositions[gid];
            alembicPos.emplace_back(static_cast<float>(p.x()),
                                    static_cast<float>(p.y()),
                                    static_cast<float>(p.z()));
        }

        Geom::OPolyMeshSchema::Sample frameSample;
        frameSample.setPositions(
            Abc::V3fArraySample(alembicPos.data(), alembicPos.size()));

        em.schema.set(frameSample);
    }
}

void AlembicExporter::close() {
    m_impl->meshes.clear();
    m_impl->archive = nullptr;
}

} // namespace Tissu
