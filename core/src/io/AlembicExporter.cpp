// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "io/AlembicExporter.hpp"

#include <Alembic/Abc/ErrorHandler.h>
#include <Alembic/AbcCoreOgawa/All.h>
#include <Alembic/AbcGeom/All.h>

#include "utils/Logger.hpp"
#include "utils/Profiler.hpp"

namespace Tissu {

using namespace Alembic::AbcGeom;

struct ExportedMesh {
    std::unique_ptr<OXform> xform;
    std::unique_ptr<OPolyMesh> mesh;

    OPolyMeshSchema schema;
    std::vector<int> particle_indices;
};

struct AlembicExporter::Impl {
    std::unique_ptr<OArchive> archive;
    std::vector<ExportedMesh> meshes;
};

AlembicExporter::AlembicExporter() : m_impl(std::make_unique<Impl>()) {}
AlembicExporter::~AlembicExporter() = default;

bool AlembicExporter::open(
    const std::string& path, const std::vector<std::string>& names,
    const std::vector<Eigen::Vector3d>& globalPositions,
    const std::vector<std::vector<int>>& globalIndices,
    const std::vector<std::vector<int>>& particleIndices) {
    try {
        m_impl->archive = std::make_unique<OArchive>(
            Alembic::AbcCoreOgawa::WriteArchive(), path);

        constexpr double dt = 1.0 / 60.0;
        const Abc::TimeSampling ts(dt, 0.0);
        const uint32_t tsIndex = m_impl->archive->addTimeSampling(ts);

        m_impl->meshes.clear();
        m_impl->meshes.reserve(names.size());

        for (size_t i = 0; i < names.size(); ++i) {
            const auto& name = names[i];
            const auto& globalIdx = globalIndices[i];
            const auto& partIndices = particleIndices[i];

            ExportedMesh em;
            em.xform = std::make_unique<OXform>(*m_impl->archive,
                                                name + "_xform", tsIndex);
            em.mesh =
                std::make_unique<OPolyMesh>(*em.xform, name + "_mesh", tsIndex);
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
                if (id > maxId)
                    maxId = id;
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

            OPolyMeshSchema::Sample initialSample;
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
    for (size_t i = 0; i < m_impl->meshes.size(); ++i) {
        auto& em = m_impl->meshes[i];

        std::vector<Imath::V3f> alembicPos;
        alembicPos.reserve(em.particle_indices.size());

        for (const int gid : em.particle_indices) {
            const auto& p = globalPositions[gid];
            alembicPos.emplace_back(static_cast<float>(p.x()),
                                    static_cast<float>(p.y()),
                                    static_cast<float>(p.z()));
        }

        OPolyMeshSchema::Sample frameSample;
        frameSample.setPositions(
            Abc::V3fArraySample(alembicPos.data(), alembicPos.size()));

        em.schema.set(frameSample);
    }
}

void AlembicExporter::close() {
    m_impl->meshes.clear();
    m_impl->archive.reset();
}

} // namespace Tissu
