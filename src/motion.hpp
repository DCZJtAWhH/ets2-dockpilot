#pragma once
#include "world.hpp"

namespace dp {
struct Knot {
    Rig rig;
    double s, steer, speed;
    std::array<double, 4> gain{};
};
struct TravelSegment {
    int direction;
    std::vector<Knot> knots;
};
struct SearchStats {
    unsigned stage{}, nodes{}, collision{}, fold{}, pruned{};
    double length{}, minimum{};
};
struct Route {
    std::vector<TravelSegment> segments;
    SearchStats stats;
    unsigned changes{};
};

inline Pose poseError(Pose actual, Pose reference) {
    double c = std::cos(reference.angle), s = std::sin(reference.angle);
    double dx = actual.x - reference.x, dy = actual.y - reference.y;
    return {c * dx + s * dy, c * dy - s * dx, wrap(actual.angle - reference.angle)};
}

inline bool atTarget(const Rig& rig, Pose target) {
    auto e = poseError(rig.trailer, target);
    return std::abs(e.x) <= .23 && std::abs(e.y) <= .22 && std::abs(e.angle) <= .045 &&
        std::abs(rig.articulation) < .48;
}

// Midpoint integration in signed tractor metres. The hitch velocity has
// a lateral component d * curvature. Preserve any measured pin residual.
inline Rig advanceRig(const Vehicle& v, Rig rig, double ds, double steer) {
    const double k = std::tan(steer) / v.wheelbase;
    auto trailerRate = [&](double beta) {
        return (std::sin(beta) + v.hitch * k * std::cos(beta)) / v.drawbar;
    };
    auto oldHook = offset(rig.trailer, v.drawbar);
    auto pin = offset(rig.truck, v.hitch);
    double beta = rig.articulation;
    double mid = beta + ds * .5 * (k - trailerRate(beta));
    rig.truck.angle += ds * .5 * k;
    rig.truck = offset(rig.truck, ds);
    rig.truck.angle = wrap(rig.truck.angle + ds * .5 * k);
    auto next = offset(rig.truck, v.hitch);
    next.angle = wrap(rig.trailer.angle + ds * trailerRate(mid));
    next.x += oldHook.x - pin.x;
    next.y += oldHook.y - pin.y;
    rig.trailer = offset(next, -v.drawbar);
    rig.articulation = wrap(rig.truck.angle - rig.trailer.angle);
    return rig;
}

inline bool sweep(const Scene& scene, Rig from, double ds, double steer,
                  double speedMps, double ageSeconds, double& minimum, bool stopping = false) {
    const auto& v = scene.vehicle;
    const double required = stoppingDistance(v, speedMps, ageSeconds);
    const auto limit = ds < 0 && !stopping ? v.recoverable : v.hard;
    if (!(std::abs(from.articulation) < limit && std::abs(steer) <= v.maxSteer)) return false;
    // Bound every corner's travel from the midpoint, including cab swing and
    // trailer overhang. Subdivide near obstacles to tighten the bound.
    const double curvature = std::abs(std::tan(steer) / v.wheelbase);
    const double pinRate = 1 + std::abs(v.hitch) * curvature;
    double bound = 1;
    for (auto& b : v.bodies) {
        double radius = std::hypot(std::abs(b.forward - (b.trailer ? v.drawbar : 0)) + b.halfLength,
                                   std::abs(b.left) + b.halfWidth);
        bound = std::max(bound, b.trailer ? pinRate * (1 + radius / v.drawbar) : 1 + curvature * radius);
    }
    int count = 1;
    while (count <= 32) {
        const double step = ds / count;
        const double half = std::abs(step) * .5;
        double gap = INFINITY;
        for (int i = 0; i < count; ++i) {
            auto mid = advanceRig(v, from, (i + .5) * step, steer);
            if (!(std::abs(mid.articulation) + half * (curvature + pinRate / v.drawbar) < limit)) {
                gap = -INFINITY;
                break;
            }
            gap = std::min(gap, clearance(scene, mid) - half * bound);
            if (!(gap > required)) break;
        }
        if (gap > required) {
            minimum = std::min(minimum, gap);
            return true;
        }
        count *= 2;
    }
    return false;
}
}
