#pragma once
#include "motion.hpp"
#include <format>
#include <ostream>

namespace dp {
// Static survey identity is independent of the driving catalog and dynamic axle response.
struct RigSurvey {
    Id version;
    Origin origin;
    std::string build, city, company, truck, trailer;
    double wheelbase, hitch;
    AxleLayout layout;

    std::string_view match(const Telemetry& t) const {
        const auto& g = t.geometry;
        if (!matchesCode(g.build, build)) return "wrong_build";
        if (!matchesJob(t, city, company)) return "wrong_job";
        if (!t.has(coupling) || !t.connected || !t.rearKnown || !matchesRig(g, truck, trailer) ||
            !(std::abs(g.wheelbase - wheelbase) < layout.tolerance && std::abs(g.hitch - hitch) < layout.tolerance))
            return "wrong_rig";
        if (g.config.source == TrailerConfig::Source::legacy) return "legacy";
        return layout.matches(g) ? "matched" : "wrong_rig";
    }
};

struct ServiceStop {
    Id onset{}, response{};
    double startSpeed{}, distance{};

    const char* fault(const Telemetry& before, const Telemetry& now) const {
        if (!before.has(brake) || !before.has(parkingBrake) || !before.has(throttle) ||
            !now.has(brake) || !now.has(parkingBrake) || !now.has(throttle)) return "missing_channel";
        if (before.parked || now.parked) return "parking_brake";
        if (before.accelerator || now.accelerator) return "throttle";
        if (!(now.serviceBrake > 0 && now.serviceBrake <= 1)) return "release";
        if ((onset ? startSpeed : before.speedMps) * now.speedMps < 0 && std::abs(now.speedMps) > .02)
            return "reversal";
        return nullptr;
    }
    void update(std::ostream& out, const Telemetry& before, const Telemetry& now) {
        if (auto reason = fault(before, now)) {
            if (onset || (!before.serviceBrake && now.serviceBrake && std::abs(before.speedMps) > .02))
                out << std::format(R"(,"stop_rejected":"{}")", reason);
            *this = {};
            return;
        }
        if (!before.serviceBrake && std::abs(now.speedMps) > .02 &&
            std::abs(before.speedMps) > .02 && before.speedMps * now.speedMps > 0)
            *this = {now.captured, 0, now.speedMps};
        if (!onset || onset == now.captured) return;
        const double a = std::abs(before.speedMps), b = std::abs(now.speedMps);
        if (!response && b < a) response = before.captured;
        if (!response) return;
        distance += (a + b) * .5 * double(now.captured - before.captured) / 1e6;
        if (a > .02 || b > .02) return;
        out << std::format(R"(,"stop":{{"onset_us":{},"start_mps":{},"delay_us":{},"duration_us":{},"distance_m":{}}})",
                           onset, startSpeed, response - onset, now.captured - response, distance);
        *this = {};
    }
};

inline std::string overhangs(const Vehicle& v, const RigGeometry& g) {
    double truckFront = -INFINITY, truckRear = -INFINITY, trailerFront = -INFINITY, trailerRear = -INFINITY;
    for (const auto& b : v.bodies) {
        auto& front = b.trailer ? trailerFront : truckFront;
        auto& rear = b.trailer ? trailerRear : truckRear;
        front = std::max(front, b.forward + b.halfLength);
        rear = std::max(rear, b.halfLength - b.forward);
    }
    const auto& c = g.config;
    const double origin = v.drawbar + c.hook.z;
    const double first = origin - std::min(c.wheels[0].z, c.wheels[1].z);
    const double last = origin - std::max(c.wheels[4].z, c.wheels[5].z);
    return std::format(R"(,"overhang_m":{{"truck_front":{},"truck_rear":{},"trailer_front":{},"trailer_rear":{}}})",
                       truckFront - g.wheelbase, truckRear, trailerFront - first, trailerRear + last);
}

inline double cornerError(const Vehicle& v, const Rig& predicted, const Rig& measured) {
    double worst{};
    for (const auto& b : v.bodies) {
        for (double x : {b.forward - b.halfLength, b.forward + b.halfLength}) {
            for (double y : {b.left - b.halfWidth, b.left + b.halfWidth}) {
                auto p = offset(b.trailer ? predicted.trailer : predicted.truck, x, y);
                auto q = offset(b.trailer ? measured.trailer : measured.truck, x, y);
                worst = std::max(worst, std::hypot(p.x - q.x, p.y - q.y));
            }
        }
    }
    return worst;
}

inline int direction(const Telemetry& t) {
    return std::abs(t.speedMps) <= .02 ? 0 : (t.speedMps > 0 ? 1 : -1);
}

inline bool continuous(const Telemetry& a, const Telemetry& b) {
    return b.captured > a.captured && b.captured - a.captured <= 200000 && b.sim > a.sim &&
           b.epoch == a.epoch && b.job == a.job && b.geometry == a.geometry && !a.paused && !b.paused;
}

struct MeasuredTurn { double ds, steer; };

struct ModelError {
    double corners{}, angle{};

    void compare(const Vehicle& v, const Rig& start, MeasuredTurn arc, const Rig& measured) {
        const auto predicted = advanceRig(v, start, arc.ds, arc.steer);
        corners = std::max(corners, cornerError(v, predicted, measured));
        angle = std::max(angle, std::abs(predicted.axleAngle - measured.axleAngle));
    }
    bool within(const Vehicle& v) const {
        return v.axle ? corners <= v.axle->sweepError && angle <= v.axle->angleTolerance : corners <= v.margin;
    }
};

inline std::optional<MeasuredTurn> measuredTurn(const Telemetry& a, Pose from, const Telemetry& b, Pose to) {
    const int initial = direction(a), final = direction(b);
    if ((!initial && !final) || initial * final < 0 || !a.has(gear) || !b.has(gear) ||
        initial * double(a.engineGear) < 0 || final * double(b.engineGear) < 0) return {};
    const double yaw = wrap(to.angle - from.angle);
    from.angle += .5 * yaw;
    const auto delta = poseError(to, from);
    if (delta.x * (final ? final : initial) <= 0) return {};
    const double ds = yaw == 0 ? delta.x : delta.x * .5 * yaw / std::sin(.5 * yaw);
    return MeasuredTurn{ds, std::atan(b.geometry.wheelbase * yaw / ds)};
}

class YardReview {
    Telemetry prior{};
    Scene start{};
    Id frameTime{};
    double age{};

    std::string segment(const Observation& obs, const Scene& end, double currentAge,
                        const std::deque<Telemetry>& samples, Origin origin) const {
        const auto& t = obs.sample;
        if (!start.targetId || start.targetId != end.targetId || !continuous(prior, t)) return {};
        auto turn = measuredTurn(prior, start.rig.truck, t, end.rig.truck);
        if (!turn) return {};
        const auto [ds, steer] = *turn;
        auto speedBound = std::max(std::abs(t.speedMps), std::abs(prior.speedMps));
        // Observer drops its history on pause, job or coupling changes. Never bridge a lost baseline.
        auto it = std::ranges::find(samples, prior.captured, &Telemetry::captured);
        if (it == samples.end()) return {};
        const auto& v = start.vehicle;
        const double limit = ds < 0 ? v.recoverable : v.hard;
        bool withinLimit = std::abs(end.rig.articulation) < limit;
        ModelError error;
        double progress{};
        const auto trailerOffset = poseError(start.rig.trailer, local(prior.trailer, origin)).x;
        for (++it; it != samples.end() && it->captured < t.captured; ++it) {
            const auto& mid = *it;
            if (!continuous(prior, mid) || !continuous(mid, t) || !mid.has(speed) || !mid.has(gear) ||
                !mid.has(truckPose) || !mid.has(trailerPose) || !mid.rearKnown ||
                !(direction(mid) * ds > 0) || mid.engineGear * ds < 0) return {};
            Rig measured{local(mid.truck, origin, mid.rearZ), local(mid.trailer, origin)};
            measured.articulation = wrap(measured.truck.angle - measured.trailer.angle);
            measured.trailer = offset(measured.trailer, trailerOffset);
            if (v.axle) {
                measured.axleAngle = .5 * (mid.angles.radians[4] + mid.angles.radians[5]);
                if (!v.axle->matches(mid, measured.axleAngle)) return {};
            }
            auto partial = measuredTurn(prior, start.rig.truck, mid, measured.truck);
            if (!partial || std::abs(partial->ds) <= progress || std::abs(partial->ds) >= std::abs(ds)) return {};
            progress = std::abs(partial->ds);
            error.compare(v, start.rig, {partial->ds, steer}, measured);
            withinLimit = withinLimit && std::abs(measured.articulation) < limit;
            speedBound = std::max(speedBound, std::abs(mid.speedMps));
        }
        double gap = INFINITY;
        auto clear = withinLimit && start.reason == "clear" && end.reason == "clear" &&
                     sweep(start, start.rig, ds, steer, speedBound, age, gap) &&
                     sweep(end, start.rig, ds, steer, speedBound, currentAge, gap);
        error.compare(v, start.rig, *turn, end.rig);
        clear = clear && error.within(v);
        return std::format(R"(,"sweep_clear":{},"sweep_min_m":{},"corner_error_m":{})",
                           clear, clear ? std::format("{}", gap) : "null", error.corners);
    }
public:
    std::string operator()(const Observation& obs, const Frame& frame, const Scene& scene,
                           const std::deque<Telemetry>& samples, Origin origin) {
        const auto currentAge = double(std::max(obs.age, obs.frameAge)) / 1e6;
        std::string result;
        if (frame.captured > frameTime && frame.captured - frameTime <= 200000)
            result = segment(obs, scene, currentAge, samples, origin);
        frameTime = frame.captured;
        age = currentAge;
        prior = obs.sample;
        start = scene;
        return result;
    }
};

class CalibrationRun {
    Id last{};
    std::optional<Telemetry> previous;
    Rig priorRig{};
    int lastDirection{};
    ServiceStop stop;

    void reset() {
        previous.reset();
        lastDirection = 0;
        stop = {};
    }

    void turn(std::ostream& out, const Telemetry& t, const Rig& rig) const {
        auto arc = measuredTurn(*previous, priorRig.truck, t, rig.truck);
        if (!arc) return;
        auto [ds, steer] = *arc;
        const bool reversal = !direction(*previous) && direction(t) * lastDirection < 0;
        out << std::format(R"(,"travel_m":{},"steer_rad":{},"reversal":{},"trailer_yaw_rad":{})",
                           ds, steer, reversal, wrap(rig.trailer.angle - priorRig.trailer.angle));
        const auto* model = world.axleModelFor(t, rig.axleAngle);
        if (!model || !world.axleModelFor(*previous, priorRig.axleAngle)) return;
        const auto& axle = *model->axle;
        out << overhangs(*model, t.geometry);
        auto convert = [&](Rig r) {
            r.trailer = offset(r.trailer, -t.geometry.config.hook.z - model->drawbar);
            return r;
        };
        ModelError error;
        error.compare(*model, convert(priorRig), *arc, convert(rig));
        out << std::format(R"(,"world_version":{},"axle_model":{},"corner_error_m":{},"axle_error_rad":{},"within_model":{})",
                           world.worldVersion(), axle.version, error.corners, error.angle,
                           error.within(*model) && std::abs(steer) <= model->maxSteer);
    }

    void motion(std::ostream& out, const Telemetry& t, const Rig& rig) {
        out << std::format(R"(,"cargo_kg":{},"speed_mps":{},"gear":{})", t.geometry.cargoKg, t.speedMps, t.engineGear);
        if (t.has(displayedGear)) out << std::format(R"(,"displayed_gear":{})", t.dashboardGear);
        else out << R"(,"displayed_gear":null)";
        if (t.has(steering)) out << std::format(R"(,"steering":{})", t.steer);
        if (previous && !continuous(*previous, t)) {
            if (stop.onset || (!previous->serviceBrake && t.serviceBrake))
                out << R"(,"stop_rejected":"sample_gap")";
            reset();
        }
        if (previous) {
            stop.update(out, *previous, t);
            turn(out, t, rig);
        }
        if (direction(t)) lastDirection = direction(t);
        priorRig = rig;
        previous = t;
    }
public:
    WorldModel world;

    void finish(std::ostream& out, std::string_view recording) const {
        if (stop.onset)
            out << std::format(R"({{"recording_id":"{}","onset_us":{},"stop_rejected":"unconfirmed"}})",
                               recording, stop.onset) << '\n';
    }

    void write(std::ostream& out, std::string_view recording, Id id, const RigSurvey& survey, const Telemetry& t,
               std::string_view owner) {
        if (!t.captured || t.captured == last) return;
        if (t.captured < last) throw std::invalid_argument("out of order telemetry");
        last = t.captured;
        const auto reason = survey.match(t);
        out << std::format(R"({{"recording_id":"{}","observation_id":{},"captured_us":{},"rig_version":{},"match":"{}")",
                           recording, id, last, survey.version, reason) << owner;
        if (reason == "matched" && t.has(truckPose) && t.has(trailerPose)) {
            const auto& g = t.geometry;
            const auto rear = local(t.truck, survey.origin, t.rearZ);
            const auto body = local(t.trailer, survey.origin);
            const auto pin = offset(rear, g.hitch), hook = offset(body, -g.config.hook.z);
            const auto& a = t.angles;
            const auto measured = [&](unsigned i) { return a.measured(i); };
            out << std::format(R"(,"wheel_status":"{}","wheel_valid":{},"wheel_subscribed":{},"epoch":{},"job":{})",
                               a.status(), a.valid, a.subscribed, t.epoch, t.job);
            if (t.has(brake)) out << std::format(R"(,"brake":{})", t.serviceBrake);
            if (t.has(throttle)) out << std::format(R"(,"throttle":{})", t.accelerator);
            if (t.has(parkingBrake)) out << std::format(R"(,"parking_brake":{})", !!t.parked);
            Rig rig{rear, body, wrap(rear.angle - body.angle)};
            if (measured(4) && measured(5)) rig.axleAngle = .5 * (double(a.radians[4]) + a.radians[5]);
            out << std::format(R"(,"truck_x_m":{},"truck_y_m":{},"truck_rad":{},"trailer_x_m":{},"trailer_y_m":{})"
                               R"(,"trailer_rad":{},"articulation_rad":{},"pin_error_m":{})"
                               R"(,"left_rad":{},"right_rad":{},"axle_angle_rad":{})",
                               rear.x, rear.y, rear.angle, body.x, body.y, body.angle, rig.articulation,
                               std::hypot(pin.x - hook.x, pin.y - hook.y),
                               measured(4) ? std::format("{}", a.radians[4]) : "null",
                               measured(5) ? std::format("{}", a.radians[5]) : "null",
                               measured(4) && measured(5) ? std::format("{}", rig.axleAngle) : "null");
            if (!t.paused && t.has(speed) && t.has(gear) && std::isfinite(t.speedMps) && g.cargoKg >= 0)
                motion(out, t, rig);
            else {
                if (stop.onset) out << R"(,"stop_rejected":"invalid_motion")";
                reset();
            }
        } else {
            if (stop.onset) out << R"(,"stop_rejected":"rig_changed")";
            reset();
        }
        out << "}\n";
    }
};
}
