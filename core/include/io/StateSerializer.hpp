#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "engine/World.hpp"
#include "physics/Particle.hpp"
#include "physics/Solver.hpp"

namespace Tissu {

struct StateInfo {
    uint8_t version;
    uint32_t frame;
    double timestamp;
    int particleCount;
};

class StateSerializer {
public:
    static bool save(const std::string& path, Solver& solver, World& world);

    static bool load(const std::string& path, Solver& solver, World& world);

    static bool validate(const std::string& path);

    static StateInfo getStateInfo(const std::string& path);

private:
    static constexpr std::array<uint8_t, 6> MAGIC = {
        'T', 'I', 'S', 'S', 'U', '\0',
    };
    static constexpr uint8_t VERSION = 2;
    static constexpr uint8_t FLAGS = 0;
    static constexpr std::size_t HEADER_SIZE = 32;
    static constexpr uint32_t CRC32_POLY = 0xEDB88320U;

    static bool hasValidChecksum(std::vector<uint8_t>& bytes);
    static uint32_t computeCRC32(const uint8_t* data, std::size_t length);
};

} // namespace Tissu