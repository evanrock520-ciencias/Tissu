#include "io/StateSerializer.hpp"

#include <Eigen/Geometry> // IWYU pragma: keep
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <ios>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "engine/World.hpp"
#include "physics/CapsuleCollider.hpp"
#include "physics/Collider.hpp"
#include "physics/MeshCollider.hpp"
#include "physics/Particle.hpp"
#include "physics/PlaneCollider.hpp"
#include "physics/Solver.hpp"
#include "physics/SphereCollider.hpp"
#include "utils/Logger.hpp"

namespace Tissu {

namespace {
constexpr std::size_t CRC_OFFSET = 24;
} // namespace

bool StateSerializer::save(const std::string& path, Solver& solver,
                           World& world) {
    std::vector<uint8_t> buf;
    buf.reserve(std::size_t{1024} * 1024);

    const auto write = [&](const void* data, size_t size) {
        const auto* ptr = reinterpret_cast<const uint8_t*>(data);
        buf.insert(buf.end(), ptr, ptr + size);
    };

    // Header
    write(MAGIC.data(), MAGIC.size());
    write(&VERSION, 1);
    write(&FLAGS, 1);
    uint32_t frame = solver.getCurrentFrame();
    double time = solver.getCurrentTime();
    uint32_t count = solver.getParticleCount();
    write(&frame, sizeof(uint32_t));
    write(&time, sizeof(double));
    write(&count, sizeof(uint32_t));

    const size_t crcOffset = buf.size();
    uint32_t crcPlaceholder = 0x00000000;
    write(&crcPlaceholder, sizeof(uint32_t));

    uint32_t padding = 0x00000000;
    write(&padding, sizeof(uint32_t));

    // World
    Eigen::Vector3d gravity = world.getGravity();
    Eigen::Vector3d wind = world.getWind();
    double density = world.getAirDensity();
    double thickness = world.getThickness();
    write(gravity.data(), 3 * sizeof(double));
    write(wind.data(), 3 * sizeof(double));
    write(&density, sizeof(double));
    write(&thickness, sizeof(double));

    // Colliders
    const auto& colliders = world.getColliders();
    auto colliderCount = static_cast<uint32_t>(colliders.size());
    write(&colliderCount, sizeof(uint32_t));

    for (const auto& collider : colliders) {
        double friction = collider->getFriction();

        auto pos = collider->getPosition();
        auto rot = collider->getRotation();
        auto prevPos = collider->getPrevPosition();
        auto prevRot = collider->getPrevRotation();

        write(pos.data(), 3 * sizeof(double));
        write(rot.coeffs().data(), 4 * sizeof(double));
        write(prevPos.data(), 3 * sizeof(double));
        write(prevRot.coeffs().data(), 4 * sizeof(double));

        std::string name = collider->getName();
        auto nameLength = static_cast<uint32_t>(name.size());
        write(&nameLength, sizeof(uint32_t));
        if (nameLength > 0) {
            write(name.data(), nameLength);
        }

        if (const auto* s =
                dynamic_cast<const SphereCollider*>(collider.get())) {
            uint8_t type = 0;
            Eigen::Vector3d center = s->getCenter();
            double radius = s->getRadius();
            write(&type, sizeof(uint8_t));
            write(&friction, sizeof(double));
            write(center.data(), 3 * sizeof(double));
            write(&radius, sizeof(double));
        } else if (const auto* p =
                       dynamic_cast<const PlaneCollider*>(collider.get())) {
            uint8_t type = 1;
            Eigen::Vector3d origin = p->getOrigin();
            Eigen::Vector3d normal = p->getNormal();
            write(&type, sizeof(uint8_t));
            write(&friction, sizeof(double));
            write(origin.data(), 3 * sizeof(double));
            write(normal.data(), 3 * sizeof(double));
        } else if (const auto* c =
                       dynamic_cast<const CapsuleCollider*>(collider.get())) {
            uint8_t type = 2;
            Eigen::Vector3d start = c->getStart();
            Eigen::Vector3d end = c->getEnd();
            double radius = c->getRadius();
            write(&type, sizeof(uint8_t));
            write(&friction, sizeof(double));
            write(start.data(), 3 * sizeof(double));
            write(end.data(), 3 * sizeof(double));
            write(&radius, sizeof(double));
        } else if (dynamic_cast<const MeshCollider*>(collider.get()) !=
                   nullptr) {
            uint8_t type = 3;
            write(&type, sizeof(uint8_t));
            write(&friction, sizeof(double));
        }
    }

    // Particles
    const auto& particles = solver.getParticles();
    for (const auto& p : particles) {
        Eigen::Vector3d pos = p.getPosition();
        Eigen::Vector3d oldPos = p.getOldPosition();
        double invMass = p.getInverseMass();
        write(pos.data(), 3 * sizeof(double));
        write(oldPos.data(), 3 * sizeof(double));
        write(&invMass, sizeof(double));
    }

    // Constraints
    const auto& constraints = solver.getConstraints();
    auto constraintsCount = static_cast<uint32_t>(constraints.size());
    write(&constraintsCount, sizeof(uint32_t));

    for (const auto& c : constraints) {
        double lambda = c->getLambda();
        write(&lambda, sizeof(double));
    }

    uint32_t crc = computeCRC32(buf.data(), buf.size());
    std::memcpy(buf.data() + crcOffset, &crc, sizeof(uint32_t));

    std::ofstream file(path, std::ios::binary);
    if (!file.is_open())
        throw std::runtime_error("Invalid directory.");
    if (buf.size() >
        static_cast<std::size_t>(std::numeric_limits<std::streamsize>::max()))
        throw std::length_error("State is too large to write.");
    file.write(reinterpret_cast<const char*>(buf.data()),
               static_cast<std::streamsize>(buf.size()));

    return file.good();
}

namespace {

class StateReader {
public:
    StateReader(const std::vector<uint8_t>& bytes, std::size_t offset)
        : m_bytes(bytes), m_offset(offset) {}

    bool skip(std::size_t size) {
        if (size > m_bytes.size() - m_offset)
            return false;
        m_offset += size;
        return true;
    }

    template <typename T> bool read(T& value) {
        return readBytes(&value, sizeof(value));
    }

    bool readVector(Eigen::Vector3d& value) {
        return readBytes(value.data(), 3 * sizeof(double));
    }

    bool readRotation(Eigen::Quaterniond& value) {
        return readBytes(value.coeffs().data(), 4 * sizeof(double));
    }

    bool readString(std::string& value) {
        uint32_t size;
        if (!read(size))
            return false;
        const auto start = m_offset;
        if (!skip(size))
            return false;
        value.assign(reinterpret_cast<const char*>(m_bytes.data() + start),
                     size);
        return true;
    }

private:
    bool readBytes(void* destination, std::size_t size) {
        const auto start = m_offset;
        if (!skip(size))
            return false;
        std::memcpy(destination, m_bytes.data() + start, size);
        return true;
    }

    const std::vector<uint8_t>& m_bytes;
    std::size_t m_offset;
};

bool loadWorldSettings(StateReader& reader, World& world) {
    Eigen::Vector3d gravity;
    Eigen::Vector3d wind;
    double density;
    double thickness;
    if (!reader.readVector(gravity) || !reader.readVector(wind) ||
        !reader.read(density) || !reader.read(thickness))
        return false;

    world.setGravity(gravity);
    world.setWind(wind);
    world.setAirDensity(density);
    world.setThickness(thickness);
    return true;
}

bool loadColliderShape(StateReader& reader, Collider& collider, uint8_t type) {
    switch (type) {
    case 0: {
        Eigen::Vector3d center;
        double radius;
        if (!reader.readVector(center) || !reader.read(radius))
            return false;

        auto* sphere = dynamic_cast<SphereCollider*>(&collider);
        if (sphere == nullptr) {
            Logger::error("Missing collider slot for sphere.");
            return false;
        }
        sphere->setCenter(center);
        sphere->setRadius(radius);
        return true;
    }
    case 1: {
        Eigen::Vector3d origin;
        Eigen::Vector3d normal;
        if (!reader.readVector(origin) || !reader.readVector(normal))
            return false;

        auto* plane = dynamic_cast<PlaneCollider*>(&collider);
        if (plane == nullptr) {
            Logger::error("Missing collider slot for plane.");
            return false;
        }
        plane->setOrigin(origin);
        plane->setNormal(normal);
        return true;
    }
    case 2: {
        Eigen::Vector3d start;
        Eigen::Vector3d end;
        double radius;
        if (!reader.readVector(start) || !reader.readVector(end) ||
            !reader.read(radius))
            return false;

        auto* capsule = dynamic_cast<CapsuleCollider*>(&collider);
        if (capsule == nullptr) {
            Logger::error("Missing collider slot for capsule.");
            return false;
        }
        capsule->setStart(start);
        capsule->setEnd(end);
        capsule->setRadius(radius);
        return true;
    }
    case 3: {
        auto* mesh = dynamic_cast<MeshCollider*>(&collider);
        if (mesh == nullptr) {
            Logger::error("Missing collider slot for mesh.");
            return false;
        }
        mesh->transform(mesh->getPosition(), mesh->getRotation());
        return true;
    }
    default:
        Logger::error("Unknown collider type in save file: " +
                      std::to_string(type));
        return false;
    }
}

bool loadColliders(StateReader& reader, const World& world) {
    uint32_t count;
    if (!reader.read(count))
        return false;
    const auto& colliders = world.getColliders();
    if (colliders.size() < count) {
        Logger::error("Not enough collider slots: '" + std::to_string(count) +
                      "' rather than '" + std::to_string(colliders.size()) +
                      "'");
        return false;
    }

    for (std::size_t i = 0; i < count; ++i) {
        Eigen::Vector3d pos;
        Eigen::Quaterniond rot;
        Eigen::Vector3d prevPos;
        Eigen::Quaterniond prevRot;
        std::string name;
        uint8_t type;
        double friction;

        if (!reader.readVector(pos) || !reader.readRotation(rot) ||
            !reader.readVector(prevPos) || !reader.readRotation(prevRot) ||
            !reader.readString(name) || !reader.read(type) ||
            !reader.read(friction))
            return false;

        auto& collider = *colliders[i];
        collider.setPosition(pos);
        collider.setRotation(rot);
        collider.setPrevPosition(prevPos);
        collider.setPrevRotation(prevRot);
        collider.setName(name);
        collider.setFriction(friction);

        if (!loadColliderShape(reader, collider, type))
            return false;
    }
    return true;
}

bool loadParticles(StateReader& reader, Solver& solver, uint32_t count) {
    auto& particles = solver.getParticles();
    if (particles.size() != count) {
        Logger::error("Particles size mismatch: '" + std::to_string(count) +
                      "' rather than '" + std::to_string(particles.size()) +
                      "'");
        return false;
    }

    for (auto& particle : particles) {
        Eigen::Vector3d pos;
        Eigen::Vector3d oldPos;
        double invMass;
        if (!reader.readVector(pos) || !reader.readVector(oldPos) ||
            !reader.read(invMass))
            return false;

        particle.setPosition(pos);
        particle.setOldPosition(oldPos);
        particle.setInverseMass(invMass);
    }
    return true;
}

bool loadConstraints(StateReader& reader, const Solver& solver) {
    uint32_t count;
    if (!reader.read(count))
        return false;
    const auto& constraints = solver.getConstraints();
    if (constraints.size() != count) {
        Logger::error("Constraints size mismatch: '" + std::to_string(count) +
                      "' rather than '" + std::to_string(constraints.size()) +
                      "'");
        return false;
    }

    for (const auto& constraint : constraints) {
        double lambda;
        if (!reader.read(lambda))
            return false;
        constraint->setLambda(lambda);
    }
    return true;
}

} // namespace

bool StateSerializer::load(const std::string& path, Solver& solver,
                           World& world) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open())
        throw std::runtime_error("File not found.");

    std::vector<uint8_t> buf(std::istreambuf_iterator<char>(file), {});
    if (buf.size() < HEADER_SIZE)
        return false;

    if (std::memcmp(buf.data(), MAGIC.data(), MAGIC.size()) != 0) {
        Logger::error("Invalid magic number.");
        return false;
    }
    if (!hasValidChecksum(buf)) {
        Logger::error("CRC mismatch.");
        return false;
    }

    StateReader reader(buf, MAGIC.size());
    uint8_t version;
    uint8_t flags;
    uint32_t frame;
    double time;
    uint32_t count;
    if (!reader.read(version) || !reader.read(flags) || !reader.read(frame) ||
        !reader.read(time) || !reader.read(count) ||
        !reader.skip(HEADER_SIZE - CRC_OFFSET))
        return false;

    if (frame > std::numeric_limits<int>::max())
        return false;
    solver.setCurrentFrame(static_cast<int>(frame));
    solver.setCurrentTime(time);

    if (version != VERSION) {
        Logger::error("Version mismatch");
        return false;
    }

    return loadWorldSettings(reader, world) && loadColliders(reader, world) &&
           loadParticles(reader, solver, count) &&
           loadConstraints(reader, solver);
}

uint32_t StateSerializer::computeCRC32(const uint8_t* data,
                                       std::size_t length) {
    static constexpr auto table = [] {
        std::array<uint32_t, 256> entries{};
        for (uint32_t i = 0; i < entries.size(); ++i) {
            uint32_t crc = i;
            for (int bit = 0; bit < 8; ++bit) {
                if ((crc & 1U) != 0U)
                    crc = (crc >> 1U) ^ CRC32_POLY;
                else
                    crc >>= 1U;
            }
            entries[i] = crc;
        }
        return entries;
    }();

    uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0; i < length; ++i)
        crc = (crc >> 8U) ^ table[(crc ^ data[i]) & 0xFFU];
    return crc ^ 0xFFFFFFFFU;
}

bool StateSerializer::hasValidChecksum(std::vector<uint8_t>& bytes) {
    uint32_t storedCrc;
    std::memcpy(&storedCrc, bytes.data() + CRC_OFFSET, sizeof(storedCrc));
    std::memset(bytes.data() + CRC_OFFSET, 0, sizeof(storedCrc));
    const auto computedCrc = computeCRC32(bytes.data(), bytes.size());
    std::memcpy(bytes.data() + CRC_OFFSET, &storedCrc, sizeof(storedCrc));
    return storedCrc == computedCrc;
}

bool StateSerializer::validate(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open())
        return false;

    std::vector<uint8_t> buf(std::istreambuf_iterator<char>(file), {});
    return buf.size() >= HEADER_SIZE &&
           std::memcmp(buf.data(), MAGIC.data(), MAGIC.size()) == 0 &&
           hasValidChecksum(buf) && buf[MAGIC.size()] == VERSION;
}

StateInfo StateSerializer::getStateInfo(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open())
        throw std::runtime_error("File not found.");

    std::array<uint8_t, HEADER_SIZE> header{};
    if (!file.read(reinterpret_cast<char*>(header.data()), HEADER_SIZE))
        throw std::runtime_error("File too small");

    StateInfo info;
    info.version = header[MAGIC.size()];
    std::memcpy(&info.frame, header.data() + 8, sizeof(info.frame));
    std::memcpy(&info.timestamp, header.data() + 12, sizeof(info.timestamp));

    uint32_t particleCount;
    std::memcpy(&particleCount, header.data() + 20, sizeof(particleCount));
    if (particleCount > std::numeric_limits<int>::max())
        throw std::out_of_range("Particle count exceeds the supported range.");
    info.particleCount = static_cast<int>(particleCount);
    return info;
}

} // namespace Tissu
