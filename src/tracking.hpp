#pragma once
#include "control.hpp"
#include "motion.hpp"
#include <algorithm>
#include <stdexcept>

namespace dp {
class Response {
    Id version;
    std::array<double, 5> wheel;
    double throttleGain;
    static constexpr std::array<double, 5> commands{-1, -.5, 0, .5, 1};

    static double lookup(double x, const auto& from, const auto& to) {
        x = std::clamp(x, from.front(), from.back());
        for (size_t i = 1; i < from.size(); ++i) {
            if (x <= from[i])
                return std::lerp(to[i - 1], to[i], (x - from[i - 1]) / (from[i] - from[i - 1]));
        }
        return x; // Preserve invalid telemetry (NaN) for rejection at the input boundary.
    }
public:
    Response(Id worldVersion, std::array<double, 5> angles, double throttlePerMps)
        : version(worldVersion), wheel(angles), throttleGain(throttlePerMps) {
        if (!version || wheel[2] != 0 || !(throttleGain > 0 && throttleGain <= 1) ||
            !(wheel.front() > -std::numbers::pi / 2 && wheel.back() < std::numbers::pi / 2))
            throw std::invalid_argument("invalid control calibration");
        for (size_t i = 1; i < wheel.size(); ++i)
            if (!(wheel[i] > wheel[i - 1])) throw std::invalid_argument("invalid steering curve");
    }
    bool validFor(const Scene& scene) const {
        return version == scene.version && std::abs(wheel.front() + scene.vehicle.maxSteer) < 1e-6 &&
            std::abs(wheel.back() - scene.vehicle.maxSteer) < 1e-6;
    }
    double angle(double normalized) const { return lookup(normalized, commands, wheel); }
    double input(double radians) const { return lookup(radians, wheel, commands); }
    double throttle(double mps) const { return throttleGain * mps; }
};

struct Feedback {
    float steer{}, throttle{}, brake{};
    double progress{}, overshoot{}, lateral{}, heading{}, articulation{}, referenceSpeed{};
    bool saturated{}, arrived{};
    Rig expected{};
    double referenceSteer{};
};

namespace tracking {
using State = std::array<double, 4>;
using Matrix = std::array<State, 4>;

inline State product(const Matrix& matrix, const State& x) {
    State result{};
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j) result[i] += matrix[i][j] * x[j];
    return result;
}

// Finite-horizon Riccati recursion in signed tractor metres. State errors
// are trailer cross-track, trailer yaw, articulation and actual wheel angle.
inline void gains(int direction, const Vehicle& v, std::vector<Knot>& path) {
    Matrix cost{};
    constexpr State terminal{40., 100., 15., .2};
    constexpr State running{1., 5., 2., .1};
    for (size_t j = 0; j < 4; ++j) cost[j][j] = terminal[j];
    for (size_t i = path.size() - 1; i > 0; --i) {
        auto& current = path[i - 1];
        const auto& next = path[i];
        double length = next.s - current.s;
        double ds = direction * length;
        double delta = .5 * (current.steer + next.steer);
        double k = std::tan(delta) / v.wheelbase;
        double dk = 1. / (v.wheelbase * std::cos(delta) * std::cos(delta));
        double beta = current.rig.articulation;
        double along = std::cos(beta) - v.hitch * k * std::sin(beta);
        const auto axle = predictAxle(v, current.rig, ds);
        const auto lateral = std::sin(beta) + v.hitch * k * std::cos(beta);
        double yawBeta = (along * (1 - axle.slopeBeta) + lateral * axle.slope) / v.drawbar;
        double yawSteer = v.hitch * (std::cos(beta) + axle.slope * std::sin(beta)) * dk / v.drawbar;
        double lag = std::max(current.speed, v.creep) * v.lag;
        double decay = std::exp(-length / lag);
        // Average first-order steering response over this interval.
        double held = lag * (1 - decay) / length;
        Matrix a{{
            {1, ds * along, 0, 0},
            {0, 1, ds * yawBeta, ds * yawSteer * held},
            {0, 0, 1 - ds * yawBeta, ds * (dk - yawSteer) * held},
            {0, 0, 0, decay}
        }};
        State b{0, ds * yawSteer * (1 - held), ds * (dk - yawSteer) * (1 - held), 1 - decay};
        auto pb = product(cost, b);
        double scale = .8 * length;
        for (size_t j = 0; j < 4; ++j) scale += b[j] * pb[j];

        // K = (R + B'PB)^-1 B'PA, P = Q + A'P(A - BK).
        Matrix updated{};
        for (size_t j = 0; j < 4; ++j) {
            State column{};
            for (size_t row = 0; row < 4; ++row) column[row] = a[row][j];
            double gain = 0;
            for (size_t row = 0; row < 4; ++row) gain += pb[row] * column[row];
            current.gain[j] = gain / scale;
            for (size_t row = 0; row < 4; ++row) column[row] -= b[row] * current.gain[j];
            const auto weighted = product(cost, column);
            updated[j][j] = running[j] * length;
            for (size_t row = 0; row < 4; ++row)
                for (size_t n = 0; n < 4; ++n) updated[row][j] += a[n][row] * weighted[n];
        }
        cost = updated;
    }
}
}

inline bool profile(TravelSegment& segment, const Scene& scene, double ageSeconds, double& minimum,
                    std::optional<SweepClearance>* conflict = nullptr) {
    const auto& v = scene.vehicle;
    auto& path = segment.knots;
    if (path.size() < 2) return false;
    path.back().speed = 0;
    const double deceleration = std::min(.6, 1. / v.stopSeconds);
    for (size_t i = path.size() - 1; i > 0; --i) {
        auto& current = path[i - 1];
        auto& next = path[i];
        double ds = next.s - current.s;
        if (!(ds > 0)) return false;
        double remaining = path.back().s - current.s;
        auto error = poseError(current.rig.trailer, scene.target);
        bool docking = segment.direction < 0 && std::hypot(error.x, error.y) <= 1.8;
        double cap = docking || remaining <= 1.8 || std::abs(current.rig.articulation) > .8 * v.recoverable
            ? .24 : 1.2;
        double change = std::abs(current.steer - next.steer);
        if (change > 0) cap = std::min(cap, .8 * v.steerRate * ds / change);
        double steer = .5 * (current.steer + next.steer);
        // Reduce cruise speed for tight swept envelopes before propagating
        // the braking constraint back from the next knot.
        while (!sweep(scene, current.rig, segment.direction * ds, steer, cap, ageSeconds, minimum, false, conflict)) {
            if (cap <= v.creep) return false;
            cap = std::max(v.creep, .5 * cap);
        }
        next.speed = std::min(next.speed, cap);
        current.speed = std::min(cap, std::sqrt(next.speed * next.speed + 2 * deceleration * ds));
    }
    tracking::gains(segment.direction, v, path);
    return true;
}

inline bool profile(Route& route, const Scene& scene, double ageSeconds) {
    for (auto& segment : route.segments)
        if (!profile(segment, scene, ageSeconds, route.stats.minimum)) return false;
    return !route.segments.empty();
}

class GearTiming {
    int selected, engine;
    bool separateDashboard;
public:
    explicit GearTiming(const Telemetry& t)
        : selected(t.selectedGear()), engine(t.engineGear),
          separateDashboard(t.dashboardSubscribed() && t.has(displayedGear)) {}

    double shiftAndEngagementSeconds(int direction) {
        const bool needsSelection = direction * double(selected) <= 0;
        double intervals = separateDashboard && (needsSelection || direction * double(engine) <= 0) ? 1 : 0;
        if (needsSelection)
            intervals += std::abs(double(selected) - direction);
        selected = direction;
        // Each action ends under service brake. The automatic can disengage before the next action.
        engine = 0;
        return intervals * double(Command::shiftTimeoutUs) / 1e6;
    }
};

inline double estimatedSegmentSeconds(const TravelSegment& leg, const Vehicle& v, GearTiming& gear, double age) {
    double seconds = v.stopSeconds + v.reactionDelay(age) + gear.shiftAndEngagementSeconds(leg.direction);
    for (size_t i = 1; i < leg.knots.size(); ++i) {
        const auto& a = leg.knots[i - 1];
        const auto& b = leg.knots[i];
        const auto speed = a.speed + b.speed;
        if (!(speed > 0 && std::isfinite(speed))) return INFINITY;
        seconds += 2 * (b.s - a.s) / speed;
    }
    return seconds;
}

inline bool hasAdjustmentSpace(const Scene& scene, const Knot& stop, double age) {
    const auto& v = scene.vehicle;
    if (!(std::abs(stop.rig.articulation) < v.recoverable)) return false;
    // Prove room to make a meaningful crawl in at least one direction while
    // retaining the verified wheel angle. The probe is never an action.
    constexpr double step = .2;
    constexpr unsigned checks = 9;
    for (const int direction : {-1, 1}) {
        Rig rig = stop.rig;
        double minimum = INFINITY;
        unsigned i{};
        for (; i < checks; ++i) {
            if (!sweep(scene, rig, direction * step, stop.steer, v.creep, age, minimum)) break;
            rig = advanceRig(v, rig, direction * step, stop.steer);
        }
        if (i == checks && std::abs(rig.articulation) < v.recoverable) return true;
    }
    return false;
}

class Tracking {
    double integral{};
    size_t index{};
    bool started{};

    // Project on the local tractor path only, even at self-intersections.
    double match(const TravelSegment& segment, Pose truck) {
        const auto& path = segment.knots;
        size_t limit = std::min(index + 3, path.size() - 2);
        while (index < limit && segment.direction * poseError(truck, path[index + 1].rig.truck).x >= 0)
            ++index;
        const auto& current = path[index];
        return current.s + segment.direction * poseError(truck, current.rig.truck).x;
    }

public:
    Feedback follow(const TravelSegment& segment, const Scene& scene, const Telemetry& t, double dt,
                    const Response& response) {
        Feedback result;
        const auto& path = segment.knots;
        const auto& v = scene.vehicle;
        result.progress = match(segment, scene.rig.truck);
        const auto& reference = path[index];
        const auto& next = path[index + 1];
        double remaining = path.back().s - result.progress;
        result.overshoot = std::max(0., -remaining);
        result.arrived = remaining <= .035;

        double ds = next.s - reference.s;
        double distance = std::clamp(result.progress - reference.s, 0., ds);
        double wheel = std::lerp(reference.steer, next.steer, distance / ds);
        auto expected = advanceRig(v, reference.rig, segment.direction * distance, .5 * (reference.steer + wheel));
        result.expected = expected;
        result.referenceSteer = wheel;
        auto error = poseError(scene.rig.trailer, expected.trailer);
        result.lateral = error.y;
        result.heading = error.angle;
        result.articulation = wrap(scene.rig.articulation - expected.articulation);

        if (result.arrived || t.parked || !t.canDrive(segment.direction)) {
            integral = 0;
            result.brake = 1;
            return result;
        }
        double measured = response.angle(t.steer);
        const auto& k = reference.gain;
        double request = wheel - k[0] * result.lateral - k[1] * result.heading -
            k[2] * result.articulation - k[3] * (measured - wheel);
        result.referenceSpeed = reference.speed;
        const double beta = scene.rig.articulation;
        if (segment.direction < 0 && std::abs(beta) > .8 * v.recoverable) {
            result.referenceSpeed = std::min(.2, result.referenceSpeed);
            // Solve tractor curvature = trailer yaw rate at the measured axle lock.
            const auto slope = predictAxle(v, scene.rig, 0).slope;
            const auto numerator = std::sin(beta) - slope * std::cos(beta);
            const auto denominator = v.drawbar - v.hitch * (std::cos(beta) + slope * std::sin(beta));
            double correction = std::atan2(v.wheelbase * std::abs(numerator), denominator) + .04;
            request = std::copysign(std::max(correction, beta > 0 ? request : -request), beta);
        }
        result.saturated = std::abs(request) > v.maxSteer;
        double target = std::clamp(request, -v.maxSteer, v.maxSteer);
        double slew = v.steerRate * dt;
        result.steer = float(response.input(std::clamp(target, measured - slew, measured + slew)));
        if (!started && std::abs(target - measured) > .02) {
            result.brake = 1;
            return result;
        }
        started = true;
        double speedError = result.referenceSpeed - segment.direction * t.speedMps;
        // Calibrated steady-state throttle, plus conditional integration.
        double demand = response.throttle(result.referenceSpeed) + speedGain * speedError + integral;
        if (std::abs(demand) < 1. || demand * speedError < 0)
            integral = std::clamp(integral + .35 * speedError * dt, -.12, .12);
        result.throttle = float(std::clamp(demand, 0., 1.));
        result.brake = float(std::clamp(-demand, 0., 1.));
        return result;
    }
};
}
