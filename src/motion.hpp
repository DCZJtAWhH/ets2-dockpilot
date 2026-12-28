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

struct ParkingAction {
    int direction;
    Pose trailer; // SDK reference in yard coordinates.
    double articulation;
};

inline Pose poseError(Pose actual, Pose reference) {
    double c = std::cos(reference.angle), s = std::sin(reference.angle);
    double dx = actual.x - reference.x, dy = actual.y - reference.y;
    return {c * dx + s * dy, c * dy - s * dx, wrap(actual.angle - reference.angle)};
}

inline bool withinArrivalPose(Pose error, const Arrival& arrival) {
    return std::abs(error.x) <= arrival.longitudinalMetres && std::abs(error.y) <= arrival.lateralMetres &&
        std::abs(error.angle) <= arrival.headingRadians;
}

inline bool atTarget(const Rig& rig, Pose target, const Arrival& arrival = {}) {
    return withinArrivalPose(poseError(rig.trailer, target), arrival) &&
        std::abs(rig.articulation) < arrival.finalArticulationRadians;
}

inline bool atActionStop(const Scene& scene, const Rig& rig, const ParkingAction& action) {
    const auto& arrival = scene.vehicle.arrival;
    return withinArrivalPose(poseError(trailerSdkPose(scene, rig.trailer), action.trailer), arrival) &&
        std::abs(wrap(rig.articulation - action.articulation)) <= arrival.actionArticulationRadians;
}

struct AxleStep {
    double slope{}, slopeBeta{}, nextAngle{};
};

// Midpoint lateral velocity and its partial derivative at fixed starting wheel angle.
inline AxleStep predictAxle(const Vehicle& v, const Rig& rig, double ds) {
    if (!v.axle) return {};
    const auto& axle = *v.axle;
    const auto gain = ds < 0 ? axle.reverseGain : axle.forwardGain;
    const auto demand = std::clamp(gain * rig.articulation, -axle.maxAngle, axle.maxAngle);
    const auto midDecay = std::exp(-.5 * std::abs(ds) / axle.relaxationMetres);
    const double residual = rig.axleAngle - demand;
    const auto slope = std::tan(axle.effectiveRatio * (demand + residual * midDecay));
    const auto derivative = std::abs(demand) < axle.maxAngle ?
        (1 + slope * slope) * axle.effectiveRatio * gain * (1 - midDecay) : 0.;
    return {slope, derivative, demand + residual * midDecay * midDecay};
}

// Midpoint integration in signed tractor metres. The hitch velocity has
// a lateral component d * curvature. Preserve any measured pin residual.
inline Rig advanceRig(const Vehicle& v, Rig rig, double ds, double steer) {
    const double k = std::tan(steer) / v.wheelbase;
    // Signed distance changes the gain, while the measured axle state survives a gear change.
    const auto axle = predictAxle(v, rig, ds);
    rig.axleAngle = axle.nextAngle;
    auto trailerRate = [&](double beta) {
        const auto along = std::cos(beta) - v.hitch * k * std::sin(beta);
        return (std::sin(beta) + v.hitch * k * std::cos(beta) - along * axle.slope) / v.drawbar;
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

struct SweepClearance {
    Pose trailer;
    double available, required;
    std::optional<cv::Point2d> limitingObstacle{}; // Center of the mapped region, in yard coordinates.
};

inline bool sweep(const Scene& scene, Rig from, double ds, double steer,
                  double speedMps, double ageSeconds, double& minimum, bool stopping = false,
                  std::optional<SweepClearance>* conflict = nullptr) {
    if (conflict) conflict->reset();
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
        bound = std::max(bound, b.trailer ? pinRate + v.yawBound(pinRate) * radius : 1 + curvature * radius);
    }
    constexpr int maxSubdivisions = 32;
    int count = 1;
    while (count <= maxSubdivisions) {
        const bool recordConflict = conflict && count == maxSubdivisions;
        const double step = ds / count;
        const double half = std::abs(step) * .5;
        double gap = INFINITY;
        for (int i = 0; i < count; ++i) {
            auto mid = advanceRig(v, from, (i + .5) * step, steer);
            if (!(std::abs(mid.articulation) + half * (curvature + v.yawBound(pinRate)) < limit)) {
                gap = -INFINITY;
                break;
            }
            std::optional<cv::Point2d> limitingObstacle;
            gap = std::min(gap, clearance(scene, mid, recordConflict ? &limitingObstacle : nullptr) - half * bound);
            if (!(gap > required)) {
                if (recordConflict && std::isfinite(gap))
                    *conflict = SweepClearance{trailerSdkPose(scene, mid.trailer), gap, required, limitingObstacle};
                break;
            }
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
