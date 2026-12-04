#pragma once

#include "Eigen/Dense"
#include "Types.hpp"

namespace Tissu {

inline Eigen::Vector3d closestPointOnTriangle(const Eigen::Vector3d& point,
                                              const Eigen::Vector3d& a,
                                              const Eigen::Vector3d& b,
                                              const Eigen::Vector3d& c) {
    const Eigen::Vector3d ab = b - a;
    const Eigen::Vector3d ac = c - a;
    const Eigen::Vector3d ap = point - a;

    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);

    if (d1 <= 0.0 && d2 <= 0.0)
        return a;

    const Eigen::Vector3d bp = point - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);

    if (d3 >= 0.0 && d4 <= d3)
        return b;

    const Eigen::Vector3d cp = point - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);

    if (d6 >= 0.0 && d5 <= d6)
        return c;

    const double vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double t = d1 / (d1 - d3);
        return a + t * ab;
    }

    const double vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double t = d2 / (d2 - d6);
        return a + t * ac;
    }

    const double va = (d3 * d6) - (d5 * d4);
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + t * (c - b);
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    return a + v * ab + w * ac;
}

} // namespace Tissu