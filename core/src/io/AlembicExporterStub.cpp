// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "io/AlembicExporter.hpp"

#include <Eigen/Core> // IWYU pragma: keep
#include <string>
#include <vector>

#include "utils/Logger.hpp"

namespace Tissu {

struct AlembicExporter::Impl {};

AlembicExporter::AlembicExporter() = default;
AlembicExporter::~AlembicExporter() = default;

// The Alembic-enabled build uses instance state behind the same API.
// NOLINTNEXTLINE(readability-convert-member-functions-to-static)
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
