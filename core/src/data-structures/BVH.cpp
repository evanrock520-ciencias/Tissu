#include "data-structures/BVH.hpp"

#include <Eigen/Geometry> // IWYU pragma: keep
#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "math/Geometry.hpp"
#include "math/Types.hpp"

namespace Tissu {

namespace {
// Median splits halve the largest remaining range at each level.
constexpr auto MAX_TREE_DEPTH = std::numeric_limits<int>::digits + 1;
} // namespace

void BVH::build(const std::vector<Eigen::Vector3d>& vertices,
                const std::vector<Triangle>& triangles) {
    if (triangles.empty())
        return;
    if (triangles.size() > std::numeric_limits<int>::max() / 2)
        throw std::length_error("Too many triangles for BVH indices.");

    m_triangles = triangles;
    m_nodes.clear();
    m_nodes.reserve(triangles.size() * 2);
    m_nodes.emplace_back();
    m_rootIndex = 0;

    struct PendingNode {
        int index;
        int start;
        int end;
    };
    std::array<PendingNode, MAX_TREE_DEPTH> pending;
    std::size_t pendingCount = 1;
    const auto triangleCount = static_cast<int>(triangles.size());
    pending[0] = {m_rootIndex, 0, triangleCount};

    while (pendingCount > 0) {
        const auto [index, start, end] = pending[--pendingCount];
        auto& node = m_nodes[index];
        const int numTriangles = end - start;
        if (numTriangles <= LEAF_SIZE) {
            node.triangleIndex = start;
            node.primitiveCount = numTriangles;
            for (int i = start; i < end; ++i) {
                const auto& tri = m_triangles[i];
                node.bbox.extend(vertices[tri.a]);
                node.bbox.extend(vertices[tri.b]);
                node.bbox.extend(vertices[tri.c]);
            }
            continue;
        }

        const auto centroid =
            [&vertices](const Triangle& tri) -> Eigen::Vector3d {
            return (vertices[tri.a] + vertices[tri.b] + vertices[tri.c]) / 3.0;
        };
        Eigen::AlignedBox3d centroidBounds;
        for (int i = start; i < end; ++i) {
            centroidBounds.extend(centroid(m_triangles[i]));
        }

        int longestAxis = 0;
        const Eigen::Vector3d diagonal = centroidBounds.diagonal();
        if (diagonal.y() > diagonal.x() && diagonal.y() > diagonal.z())
            longestAxis = 1;
        else if (diagonal.z() > diagonal.x() && diagonal.z() > diagonal.y())
            longestAxis = 2;

        const int mid = start + (numTriangles / 2);
        std::nth_element(m_triangles.begin() + start, m_triangles.begin() + mid,
                         m_triangles.begin() + end,
                         [&centroid, longestAxis](const Triangle& first,
                                                  const Triangle& second) {
                             return centroid(first)[longestAxis] <
                                    centroid(second)[longestAxis];
                         });

        const auto left = static_cast<int>(m_nodes.size());
        const int right = left + 1;
        node.left = left;
        node.right = right;
        m_nodes.emplace_back();
        m_nodes.emplace_back();
        pending[pendingCount++] = {right, mid, end};
        pending[pendingCount++] = {left, start, mid};
    }

    // Children follow their parents in storage, so merge their boxes in
    // reverse.
    for (auto it = m_nodes.rbegin(); it != m_nodes.rend(); ++it) {
        if (!it->isLeaf()) {
            it->bbox.extend(m_nodes[it->left].bbox);
            it->bbox.extend(m_nodes[it->right].bbox);
        }
    }
}

void BVH::query(const Eigen::Vector3d& point, double radius,
                std::vector<int>& outTriangles) const {
    outTriangles.clear();
    if (m_rootIndex == -1 || m_nodes.empty())
        return;

    const double squaredRadius = radius * radius;
    std::array<int, MAX_TREE_DEPTH> pending;
    std::size_t pendingCount = 0;
    pending[pendingCount++] = m_rootIndex;

    while (pendingCount > 0) {
        const auto& node = m_nodes[pending[--pendingCount]];
        if (node.bbox.squaredExteriorDistance(point) > squaredRadius)
            continue;

        if (node.isLeaf()) {
            for (int i = 0; i < node.primitiveCount; ++i) {
                outTriangles.push_back(node.triangleIndex + i);
            }
            continue;
        }

        const double leftDistance =
            m_nodes[node.left].bbox.squaredExteriorDistance(point);
        const double rightDistance =
            m_nodes[node.right].bbox.squaredExteriorDistance(point);
        if (leftDistance < rightDistance) {
            pending[pendingCount++] = node.right;
            pending[pendingCount++] = node.left;
        } else {
            pending[pendingCount++] = node.left;
            pending[pendingCount++] = node.right;
        }
    }
}

int BVH::closestTriangle(const Eigen::Vector3d& point,
                         const std::vector<Eigen::Vector3d>& vertices) const {
    if (m_rootIndex == -1 || m_nodes.empty())
        return -1;

    double bestDistSq = std::numeric_limits<double>::max();
    int bestTri = -1;
    std::array<int, MAX_TREE_DEPTH> pending;
    std::size_t pendingCount = 0;
    pending[pendingCount++] = m_rootIndex;

    while (pendingCount > 0) {
        const auto& node = m_nodes[pending[--pendingCount]];
        if (node.bbox.squaredExteriorDistance(point) > bestDistSq)
            continue;

        if (node.isLeaf()) {
            for (int i = 0; i < node.primitiveCount; ++i) {
                const int triIdx = node.triangleIndex + i;
                const auto& tri = m_triangles[triIdx];
                const Eigen::Vector3d closest = closestPointOnTriangle(
                    point, vertices[tri.a], vertices[tri.b], vertices[tri.c]);
                const double distance = (point - closest).squaredNorm();
                if (distance < bestDistSq) {
                    bestDistSq = distance;
                    bestTri = triIdx;
                }
            }
            continue;
        }

        int first = node.left;
        int second = node.right;
        if (m_nodes[first].bbox.squaredExteriorDistance(point) >
            m_nodes[second].bbox.squaredExteriorDistance(point)) {
            std::swap(first, second);
        }
        pending[pendingCount++] = second;
        pending[pendingCount++] = first;
    }
    return bestTri;
}

} // namespace Tissu
