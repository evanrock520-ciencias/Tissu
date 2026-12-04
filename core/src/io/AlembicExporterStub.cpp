// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "io/AlembicExporter.hpp"

#include <memory>

#include "utils/Logger.hpp"

namespace Tissu {

struct AlembicExporter::Impl {};

AlembicExporter::AlembicExporter() : m_impl(std::make_unique<Impl>()) {}
AlembicExporter::~AlembicExporter() = default;

bool AlembicExporter::open(const std::string& path,
                           const std::vector<std::string>&,
                           const std::vector<Eigen::Vector3d>&,
                           const std::vector<std::vector<int>>&,
                           const std::vector<std::vector<int>>&) {
    Logger::error("Alembic support is disabled in this build "
                  "(TISSU_ENABLE_ALEMBIC=OFF). Requested file: " +
                  path);
    return false;
}

void AlembicExporter::writeFrame(const std::vector<Eigen::Vector3d>&, double) {}

void AlembicExporter::close() {}

} // namespace Tissu
