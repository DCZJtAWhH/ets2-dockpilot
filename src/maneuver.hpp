#pragma once
#include "control.hpp"
#include "search.hpp"
#include "tracking.hpp"

namespace dp {
struct PlanStart {
    Id observation{}, captured{};
    Rig rig{};
};

struct FailedAction {
    unsigned number;
    ParkingAction action;
    Id observation;
    std::optional<SweepClearance> clearance{};
};

struct Decision {
    Command command;
    const char* reason{""};
    SearchStats search{};
    std::optional<Feedback> tracking{};
    Id plan{}, elapsedUs{}, changes{}, segment{}, retries{};
    Id saturationUs{}, remainingUs{}, resumeUs{}, blockedSince{};
    double ageSeconds{};
    PlanStart planStart{};
    const char* recoveryReason{};
    int firstDirection{};
    bool preferPull{};
    bool replan{};
    std::optional<ParkingAction> stopTarget{};
    Id stoppedAction{};
    std::optional<FailedAction> failedAction{};
};

enum class Strategy { reverse, pullForward };

class Maneuver {
    Strategy preference;
    std::optional<AxleResponse> model;
    using Clock = std::chrono::steady_clock;
    static constexpr Id timeLimit = Command::parkingLimitUs, waitLimit = Countdown::waitLimitUs;
    struct Tick {
        Command hold;
        Id observation;
        const Telemetry& t;
        const Scene& scene;
        double age, dt;
        Countdown countdown;
        Clock::time_point started;
        bool stopped() const { return std::abs(t.speedMps) <= .02; }
        Decision finish(const char* reason) const {
            auto command = hold;
            command.stop = true;
            return {command, reason};
        }
    };

    Search search;
    Response response;
    Id current{}, last{}, target{}, resumeRound{}, blocked{}, plan{}, elapsed{};
    std::vector<Box> obstruction;
    Route route;
    std::vector<ParkingAction> prescribed;
    bool stage{};
    Id stopSample{};
    PlanStart planStart;
    size_t segment{};
    bool prepared{}, braking{}, plannedLastTick{};
    Tracking tracking;
    std::optional<Feedback> feedback;
    unsigned retries{};
    Id progressAt{}, saturated{};
    const char* recovery{};
    std::optional<FailedAction> failedRouteAction;
    double progress{}, bestError{INFINITY};

    void describePlan(Decision& result) const {
        result.plan = plan;
        result.planStart = planStart;
        result.elapsedUs = elapsed;
        result.search = route.stats;
        result.changes = route.changes;
        result.preferPull = preference == Strategy::pullForward;
        result.firstDirection = route.segments.empty() ? 0 : route.segments.front().direction;
        result.segment = segment;
    }

    bool predictedSafe(const Tick& tick, const Command& cmd, bool stopping = false) const {
        const auto& v = tick.scene.vehicle;
        const double speedAlong = std::max(std::abs(tick.t.speedMps), v.creep);
        const double horizon = stoppingDistance(v, speedAlong, tick.age) - v.margin;
        double minimum = INFINITY;
        for (double steer : {response.angle(tick.t.steer), response.angle(cmd.steer)}) {
            Rig rig = tick.scene.rig;
            for (double distance = 0; distance < horizon; distance += .2) {
                const double ds = cmd.direction * std::min(.2, horizon - distance);
                if (!sweep(tick.scene, rig, ds, steer, speedAlong, tick.age, minimum, stopping)) return false;
                rig = advanceRig(v, rig, ds, steer);
            }
        }
        return true;
    }

    Decision brake(const Tick& tick, const char* reason) const {
        auto cmd = tick.hold;
        if (!tick.stopped()) {
            // While rolling, brake in the measured direction with the current lock.
            cmd.direction = tick.t.speedMps > 0 ? 1 : -1;
            cmd.steer = float(tick.t.steer);
            // Emergency braking already requests full service brake. Keep it
            // applied even if the remaining stop envelope is unconfirmed.
            if (!predictedSafe(tick, cmd, true)) return {cmd, "UNCONFIRMED"};
        }
        return {cmd, reason};
    }

    // A short-lived obstacle must cancel the countdown even if the next
    // telemetry sample already has a clear view.
    void obstructed(Id at) {
        if (!blocked) blocked = at;
        resumeRound = 0;
        prepared = false;
        obstruction.clear();
        if (!prescribed.empty()) progressAt = saturated = 0;
    }
    Decision wait(const Tick& tick) {
        obstructed(tick.t.captured);
        obstruction = tick.scene.obstacles;
        return brake(tick, "BLOCKED");
    }

    void startSegment() {
        tracking = {};
        feedback.reset();
        progressAt = saturated = 0;
        braking = false;
        stopSample = 0;
    }

    void startPlan(Id observation, const Telemetry& t, const Scene& scene) {
        ++plan;
        planStart = {observation, t.captured, scene.rig};
        segment = 0;
        startSegment();
    }

    Decision makePlan(const Tick& tick, Id remaining, Id waitRemaining) {
        const auto& scene = tick.scene;
        const bool pull = std::abs(scene.rig.articulation) >= scene.vehicle.recoverable ||
            (recovery && std::string_view(recovery) == "PULL_REQUIRED");
        const auto start = Clock::now();
        const auto budget = tick.started + std::chrono::microseconds(std::min(remaining, waitRemaining));
        const auto deadline = std::min(start + std::chrono::seconds(4), budget);
        const auto timeout = waitRemaining < remaining ? "BLOCKED_TIMEOUT" : "EXPIRED";
        if (start >= budget) return tick.finish(timeout);
        startPlan(tick.observation, tick.t, scene);
        route = search.plan(scene, tick.age, response.angle(tick.t.steer), deadline, pull,
                            plan == 1 && preference == Strategy::pullForward);
        const auto end = Clock::now();
        elapsed = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
        plannedLastTick = true;
        if (end >= budget) return tick.finish(timeout);
        if (route.segments.empty() || end >= deadline) {
            if (blocked) return wait(tick);
            return tick.finish(end >= deadline ? "PLAN_TIMEOUT" : "NO_SAFE_PLAN");
        }
        prepared = true;
        recovery = nullptr;
        return {tick.hold};
    }

    FailedAction failedAt(const Tick& tick, size_t index, std::optional<SweepClearance> clearance = {}) const {
        return {static_cast<unsigned>(index + 1), prescribed[index], tick.observation, std::move(clearance)};
    }

    Decision recover(const Tick& tick, const char* reason, std::optional<FailedAction> failed = {}) {
        recovery = reason;
        if (!tick.stopped()) return brake(tick, reason);
        if (!prescribed.empty()) {
            if (failed) failedRouteAction = std::move(failed);
            Decision stopped{tick.hold, reason};
            stopped.replan = true;
            stopped.stopTarget = prescribed[segment];
            stopped.stoppedAction = segment + 1;
            stopped.failedAction = failedRouteAction.value_or(failedAt(tick, segment));
            route.segments.clear();
            return stopped;
        }
        auto e = poseError(tick.scene.rig.trailer, tick.scene.target);
        const double error = std::hypot(e.x, e.y) + tick.scene.vehicle.drawbar * std::abs(e.angle);
        if (error + .25 < bestError) {
            retries = 0;
            bestError = error;
        }
        route.segments.clear();
        if (++retries >= 3) return tick.finish(reason);
        return {tick.hold, reason};
    }

    const char* failure(const Tick& tick, int direction, const Feedback& f) {
        const auto now = tick.t.captured;
        if ((!progressAt && f.throttle) || (progressAt && f.progress > progress + .1)) {
            progress = f.progress;
            progressAt = now;
        }
        if (!f.saturated) saturated = 0;
        else if (!saturated) saturated = now;
        if (direction < 0 && std::abs(tick.scene.rig.articulation) >= tick.scene.vehicle.recoverable)
            return "PULL_REQUIRED";
        if (f.overshoot > .25) return "OVERSHOOT";
        if (std::abs(f.lateral) > .45 || std::abs(f.heading) > .13 || std::abs(f.articulation) > .18)
            return "DEVIATION";
        if (saturated && now - saturated >= 500000) return "SATURATION";
        if (progressAt && !braking && now - progressAt >= 3000000) return "NO_PROGRESS";
        return nullptr;
    }

    // Recheck the same remaining actions from the measured stop without
    // choosing any new direction or endpoint.
    std::optional<FailedAction> recheckSuffix(const Tick& tick, size_t first, std::optional<double> progressAlong = {}) {
        auto suffix = std::vector<TravelSegment>(route.segments.begin() + first, route.segments.end());
        auto rig = tick.scene.rig;
        auto steer = response.angle(tick.t.steer);
        const auto& v = tick.scene.vehicle;
        double minimum = INFINITY;
        double seconds = estimatedEngagementSeconds(tick.t, suffix.front().direction);
        auto withinBudget = [&] {
            const double attemptSeconds = double(tick.t.captured - tick.hold.authorization) / 1e6 + tick.age +
                std::chrono::duration<double>(Clock::now() - tick.started).count();
            return seconds + attemptSeconds < double(timeLimit) / 1e6;
        };
        int gear = tick.t.selectedGear();
        if (progressAlong) {
            auto& path = suffix.front().knots;
            auto next = std::ranges::upper_bound(path, *progressAlong + 1e-6, {}, &Knot::s);
            if (next == path.end()) return failedAt(tick, first);
            if (next != path.begin()) path.erase(path.begin() + 1, next);
            path.front().s = std::max(0., *progressAlong);
        }
        for (size_t i = 0; i < suffix.size(); ++i) {
            auto& leg = suffix[i];
            auto& knots = leg.knots;
            knots.front().rig = rig;
            knots.front().steer = steer;
            for (size_t j = 1; j < knots.size(); ++j) {
                const double ds = leg.direction * (knots[j].s - knots[j - 1].s);
                rig = advanceRig(v, rig, ds, .5 * (steer + knots[j].steer));
                knots[j].rig = rig;
                steer = knots[j].steer;
            }
            const auto index = first + i;
            if (!atActionStop(tick.scene, rig, prescribed[index])) return failedAt(tick, index);
            std::optional<SweepClearance> conflict;
            if (!profile(leg, tick.scene, tick.age, minimum, &conflict)) return failedAt(tick, index, std::move(conflict));
            seconds += estimatedSegmentSeconds(leg, v, gear, tick.age);
            if (!withinBudget()) return failedAt(tick, index);
            gear = leg.direction;
        }
        const bool validEnd = stage ? hasAdjustmentSpace(tick.scene, suffix.back().knots.back(), tick.age)
                                    : atTarget(rig, tick.scene.target, v.arrival);
        if (!validEnd || !withinBudget()) return failedAt(tick, prescribed.size() - 1);
        std::move(suffix.begin(), suffix.end(), route.segments.begin() + first);
        return {};
    }

    Decision follow(const Tick& tick) {
        const auto& leg = route.segments[segment];
        feedback = tracking.follow(leg, tick.scene, tick.t, tick.dt, response);
        const auto& f = *feedback;
        if (model && std::abs(tick.scene.rig.axleAngle - f.expected.axleAngle) > model->angleTolerance)
            return prescribed.empty() ? tick.finish("DEVIATION") : recover(tick, "DEVIATION");
        if (auto reason = recovery ? recovery : failure(tick, leg.direction, f)) return recover(tick, reason);
        if (braking || f.arrived) {
            braking = true;
            if (!tick.stopped()) {
                stopSample = 0;
                return brake(tick, "");
            }
            if (!prescribed.empty()) {
                if (!tick.t.has(dp::brake) || !(tick.t.serviceBrake >= .95)) return {tick.hold};
                if (!stopSample) {
                    stopSample = tick.t.captured;
                    return {tick.hold};
                }
                if (tick.t.captured <= stopSample) return {tick.hold};
                if (!atActionStop(tick.scene, tick.scene.rig, prescribed[segment]))
                    return recover(tick, "DEVIATION");
                if (segment + 1 == route.segments.size()) {
                    if (!stage && !atTarget(tick.scene.rig, tick.scene.target, tick.scene.vehicle.arrival))
                        return recover(tick, "DEVIATION");
                    Decision stopped{tick.hold, stage ? "STAGE_REACHED" : "ALIGNED"};
                    stopped.replan = stage;
                    stopped.stopTarget = prescribed[segment];
                    stopped.stoppedAction = segment + 1;
                    return stopped;
                }
                if (auto failed = recheckSuffix(tick, segment + 1)) return recover(tick, "PLAN_CHANGED", std::move(failed));
                Decision stopped{tick.hold, "ACTION_STOPPED"};
                stopped.stopTarget = prescribed[segment];
                stopped.stoppedAction = segment + 1;
                ++segment;
                startSegment();
                return stopped;
            }
            if (atTarget(tick.scene.rig, tick.scene.target, tick.scene.vehicle.arrival)) return tick.finish("ALIGNED");
            if (segment + 1 == route.segments.size()) return recover(tick, "DEVIATION");
            ++segment;
            startSegment();
            return {tick.hold};
        }

        auto cmd = tick.hold;
        cmd.direction = leg.direction;
        cmd.steer = f.steer;
        cmd.brake = f.brake;
        cmd.throttle = f.throttle;
        if (!predictedSafe(tick, cmd)) return wait(tick);
        return {cmd};
    }

    bool stillBlocked(const Scene& scene) const {
        return obstruction.size() > scene.fixedCount && std::ranges::equal(obstruction, scene.obstacles, [](Box a, Box b) {
            return a.center.x == b.center.x && a.center.y == b.center.y && a.center.angle == b.center.angle &&
                a.halfLength == b.halfLength && a.halfWidth == b.halfWidth;
        });
    }

    Decision decide(const Tick& tick, Id remaining, Id ageUs) {
        const auto& scene = tick.scene;
        const auto& t = tick.t;
        if (!remaining) return tick.finish("EXPIRED");
        if (last && (t.captured <= last || t.captured - last > 160000 + (plannedLastTick ? elapsed : 0)))
            return tick.finish("STALE_TELEMETRY");
        plannedLastTick = false;
        if (!(std::abs(t.steer) <= 1) || t.paused ||
            !t.connected || !t.has(speed) || !t.has(steering) || !t.has(gear))
            return tick.finish("STALE_TELEMETRY");
        if (scene.targetId != target) return tick.finish("TARGET_CHANGED");
        if (!target || (scene.reason != "clear" && scene.reason != "blocked")) return tick.finish("UNCONFIRMED");
        if (scene.vehicle.axle != model) return tick.finish("INVALID_PROFILE");
        if (model ? !model->matches(t, scene.rig.axleAngle) : t.geometry.axleType() == AxleType::steerable)
            return tick.finish("STEERABLE_TRAILER");
        if (!response.validFor(scene)) return tick.finish("INVALID_PROFILE");
        if (!(std::abs(scene.rig.articulation) < scene.vehicle.hard)) return tick.finish("FOLD_LIMIT");
        Id waitRemaining = remaining;
        if (blocked) {
            const auto waiting = t.captured - blocked;
            if (waiting >= waitLimit || ageUs >= waitLimit - waiting) return tick.finish("BLOCKED_TIMEOUT");
            waitRemaining = waitLimit - waiting - ageUs;
        }
        const bool safe = scene.reason == "clear" &&
            clearance(scene, scene.rig) > stoppingDistance(scene.vehicle, t.speedMps, tick.age);
        // A confirmed grant may already be waiting on an obstruction during brake handover.
        if (!last && (!tick.stopped() || (!safe && !blocked))) return tick.finish("NOT_READY");
        if (!safe || (blocked && (!tick.stopped() || (prescribed.empty() && !prepared && stillBlocked(scene)))))
            return wait(tick);
        if (!prescribed.empty() && route.segments.empty()) return recover(tick, recovery ? recovery : "PLAN_CHANGED");

        if (prescribed.empty() && (route.segments.empty() || (blocked && !prepared))) {
            if (!tick.stopped()) return brake(tick, "UNCONFIRMED");
            if (atTarget(scene.rig, scene.target, scene.vehicle.arrival)) return tick.finish("ALIGNED");
            return makePlan(tick, remaining, waitRemaining);
        }
        if (!prescribed.empty() && blocked) {
            auto preview = tracking;
            auto projected = preview.follow(route.segments[segment], scene, t, tick.dt, response);
            if (auto failed = recheckSuffix(tick, segment, projected.progress)) {
                if (scene.moving || !t.has(dp::brake) || !(t.serviceBrake >= .95 && t.serviceBrake <= 1))
                    return wait(tick);
                return recover(tick, "PLAN_CHANGED", std::move(failed));
            }
            tracking = {};
        }
        if (prepared && !profile(route, scene, tick.age)) return wait(tick);
        if (blocked) {
            if (!resumeRound) resumeRound = t.captured;
            // Require a new, safe scene captured after the full visible notice.
            // Never advance tracking while a display acknowledgement is pending.
            if (tick.countdown.remaining(resumeRound, t.captured)) return {tick.hold, "RESUMING"};
        }
        prepared = false;
        auto decision = follow(tick);
        // The final sweep may have found a new obstruction and cancelled this round.
        if (decision.command.direction && resumeRound) blocked = 0;
        return decision;
    }

public:
    explicit Maneuver(Response limits, Search precomputed = {}, Strategy preferred = Strategy::reverse)
        : preference(preferred), search(std::move(precomputed)), response(limits) {}
    bool followsModel() const { return !prescribed.empty(); }
    void useValidatedRoute(Id authorization, const Telemetry& sample, const Scene& scene,
                           Id observation, Route verified, std::vector<ParkingAction> actions, bool staged) {
        current = authorization;
        target = scene.targetId;
        model = scene.vehicle.axle;
        route = std::move(verified);
        prescribed = std::move(actions);
        stage = staged;
        last = blocked = resumeRound = 0;
        elapsed = 0;
        recovery = nullptr;
        failedRouteAction.reset();
        prepared = false;
        startPlan(observation, sample, scene);
    }
    void refreshValidatedStart(Route verified) {
        route = std::move(verified);
        // No directional command has left the session. Rebase the first
        // action while retaining any obstruction and countdown history.
        segment = 0;
        last = 0;
        startSegment();
        recovery = nullptr;
        failedRouteAction.reset();
    }
    // ParkingSession may ask for one longitudinal correction after waiting
    // for a game prompt. Profile and follow it through the usual sweep checks.
    bool refine(const Scene& scene, const Telemetry& t, Id observation, Decision& result) {
        const auto error = poseError(scene.rig.trailer, scene.target);
        const double length = std::abs(error.x);
        if (scene.reason != "clear" || !atTarget(scene.rig, scene.target, scene.vehicle.arrival) || length < .08 ||
            std::abs(error.y) > .10 || std::abs(error.angle) > .03 ||
            std::abs(t.speedMps) > .02 || std::abs(t.steer) > .02) return false;
        auto end = advanceRig(scene.vehicle, scene.rig, -error.x, 0);
        if (!atTarget(end, scene.target, scene.vehicle.arrival)) return false;
        startPlan(observation, t, scene);
        elapsed = 0;
        prepared = true;
        route = {};
        route.stats.length = length;
        route.stats.minimum = INFINITY;
        route.segments.push_back({error.x > 0 ? -1 : 1, {{scene.rig}, {end, length}}});
        recovery = nullptr;
        describePlan(result);
        result.tracking.reset();
        result.saturationUs = 0;
        return true;
    }

    Decision next(Id instance, Id authorization, Id seq, const Telemetry& t, const Scene& scene, double age,
                  Countdown countdown, Id lastObstruction = 0, Id observation = 0) {
        if (!authorization) return {};
        const auto started = Clock::now();
        if (current != authorization) {
            *this = Maneuver(response, std::move(search), preference);
            current = authorization;
            target = scene.targetId;
            model = scene.vehicle.axle;
        }
        if (lastObstruction) obstructed(lastObstruction);
        const auto now = t.captured;
        const bool validAge = age >= 0 && age <= .2;
        Id remaining{}, ageUs{};
        if (validAge && now >= authorization && now - authorization < timeLimit) {
            // Round fractional microseconds up, but preserve whole microseconds
            // that passed through double(us) / 1e6 in the observation worker.
            ageUs = static_cast<Id>(age * 1e6);
            if (double(ageUs) / 1e6 < age) ++ageUs;
            const auto atCapture = timeLimit - (now - authorization);
            if (atCapture > ageUs) remaining = atCapture - ageUs;
        }
        Command hold{instance, authorization, seq, now, now + Command::lifetimeUs, 0, 0, 0, 1};
        feedback.reset();
        Tick tick{hold, observation, t, scene, age, std::min(.16, double(now - last) / 1e6), countdown, started};
        const auto waitUntil = blocked ? blocked + waitLimit : 0;
        const bool recovering = recovery != nullptr;
        auto result = validAge ? decide(tick, remaining, ageUs) : tick.finish("STALE_TELEMETRY");
        if (!recovering) result.recoveryReason = recovery;
        if (result.command.direction)
            result.command.expires = Command::motionExpiry(authorization, now, waitUntil);
        last = now;
        describePlan(result);
        result.retries = retries;
        result.tracking = feedback;
        result.saturationUs = saturated && now >= saturated ? now - saturated : 0;
        result.remainingUs = remaining;
        result.blockedSince = blocked;
        result.command.status.resumeRound = resumeRound;
        if (blocked && resumeRound) result.resumeUs = countdown.remaining(resumeRound, now);
        result.ageSeconds = age;
        return result;
    }
};
}
