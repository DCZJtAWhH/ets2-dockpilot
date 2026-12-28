#pragma once
#include "astra.hpp"
#include <utility>

namespace dp::astra {
struct PlanSnapshot {
    const Scene& scene;
    const Observation& observation;
    Id instance, attempt, number, captured;
    bool targetVerified;
};

enum class RejectPlan { observation, identity, target, profile, notStopped, action, noRoute, nodeLimit, timeout,
                        fold, unsafe, stageSpace };

struct PlanRejection {
    RejectPlan reason;
    unsigned action{};
    std::optional<cv::Point2d> conflict{};
    std::optional<double> available{}, required{};
    std::vector<std::string> missing{};

    const char* code() const {
        switch (reason) {
            case RejectPlan::observation: return "PLAN_OBSERVATION";
            case RejectPlan::identity: return "PLAN_IDENTITY";
            case RejectPlan::target: return "TARGET_CHANGED";
            case RejectPlan::profile: return "INVALID_PROFILE";
            case RejectPlan::notStopped: return "NOT_STOPPED";
            case RejectPlan::action: return "PLAN_ACTION";
            case RejectPlan::noRoute: return "NO_SAFE_PLAN";
            case RejectPlan::nodeLimit: return "PLAN_NODE_LIMIT";
            case RejectPlan::timeout: return "PLAN_TIMEOUT";
            case RejectPlan::fold: return "FOLD_LIMIT";
            case RejectPlan::stageSpace: return "STAGE_NO_SPACE";
            case RejectPlan::unsafe: return "PLAN_UNSAFE";
        }
        return "PLAN_UNSAFE";
    }

    Rejected feedback() const {
        Rejected result{action, code(), conflict, {}, required, available, missing};
        if (available && required) result.shortfall = std::max(0., *required - *available);
        return result;
    }
};

struct PlanBinding {
    Id instance, attempt, job, epoch, target, world, profile;
    unsigned view;
    Pose targetPose;
    double sdkToModel;
    RigGeometry geometry;
    Vehicle vehicle;

    explicit PlanBinding(const PlanSnapshot& snapshot)
        : instance(snapshot.instance), attempt(snapshot.attempt), job(snapshot.observation.sample.job),
          epoch(snapshot.observation.sample.epoch), target(snapshot.scene.targetId), world(snapshot.scene.version),
          profile(snapshot.observation.profileVersion), view(snapshot.observation.view),
          targetPose(snapshot.scene.target), sdkToModel(snapshot.scene.trailerSdkToModel),
          geometry(snapshot.observation.sample.geometry), vehicle(snapshot.scene.vehicle) {}

    bool matches(const PlanSnapshot& latest) const {
        const auto& t = latest.observation.sample;
        const auto& scene = latest.scene;
        return instance == latest.instance && attempt == latest.attempt && job == t.job && epoch == t.epoch &&
            target == scene.targetId && world == scene.version && profile == latest.observation.profileVersion &&
            view == latest.observation.view && targetPose.x == scene.target.x && targetPose.y == scene.target.y &&
            targetPose.angle == scene.target.angle && sdkToModel == scene.trailerSdkToModel &&
            geometry == t.geometry && vehicle == scene.vehicle;
    }
};

struct ValidatedPlan {
    Route route;
    std::vector<Action> actions;
    Kind kind;
    PlanBinding binding;
    Id observation, captured;
    Rig requestRig;
};

using PlanValidation = std::variant<ValidatedPlan, PlanRejection>;

namespace plan_validation {
using Clock = std::chrono::steady_clock;

inline bool stoppedAtSamePose(const Rig& original, const Rig& latest, const AxleResponse& axle) {
    auto unchanged = [](Pose a, Pose b) {
        return std::hypot(a.x - b.x, a.y - b.y) <= .02 && std::abs(wrap(a.angle - b.angle)) <= .005;
    };
    return unchanged(original.truck, latest.truck) && unchanged(original.trailer, latest.trailer) &&
        std::abs(original.axleAngle - latest.axleAngle) <= axle.angleTolerance;
}

inline PlanRejection unavailable(std::string_view field) {
    return {RejectPlan::observation, 0, {}, {}, {}, {std::string(field)}};
}

inline PlanRejection blocked(unsigned action, double available, double required,
                             std::optional<cv::Point2d> limitingObstacle,
                             RejectPlan reason = RejectPlan::unsafe) {
    PlanRejection result{reason, action, limitingObstacle};
    if (std::isfinite(available)) result.available = available;
    if (std::isfinite(required)) result.required = required;
    return result;
}

inline PlanRejection unsafe(unsigned action, const std::optional<SweepClearance>& conflict,
                            RejectPlan reason = RejectPlan::unsafe) {
    if (!conflict) return {reason, action};
    return blocked(action, conflict->available, conflict->required, conflict->limitingObstacle, reason);
}

inline std::optional<PlanRejection> occupancyCoverage(const Scene& scene) {
    if (scene.fixedCount > scene.obstacles.size() || scene.occupiedCount > scene.obstacles.size() - scene.fixedCount)
        return unavailable("occupancy");
    const auto mappedUnknown = scene.obstacles.size() - scene.fixedCount - scene.occupiedCount;
    if (scene.unknown <= mappedUnknown) return {};
    const auto& visible = scene.yard;
    const auto& mapped = scene.calibratedYard;
    const auto intrusion = scene.intrusionMetres;
    // The usual reaction margin also shrinks the yard. Only clipping to a
    // surveyed view can account for an unknown region outside its boundary.
    const bool unseenBoundary = mapped.halfLength > 0 && mapped.halfWidth > 0 &&
        (visible.halfLength < std::max(0., mapped.halfLength - intrusion) ||
         visible.halfWidth < std::max(0., mapped.halfWidth - intrusion) ||
         visible.center.x != mapped.center.x || visible.center.y != mapped.center.y);
    if (!unseenBoundary || scene.unknown - mappedUnknown > 1) return unavailable("unknown_space");
    return {};
}

inline std::optional<PlanRejection> preflight(const PlanSnapshot& snapshot, const Response& response, Id now) {
    const auto& scene = snapshot.scene;
    const auto& obs = snapshot.observation;
    const auto& t = obs.sample;
    if (!snapshot.number || !snapshot.captured || snapshot.captured > t.captured || t.captured > now ||
        now - snapshot.captured >= Command::lifetimeUs || !obs.inspected || !obs.view ||
        obs.age > 200000 || obs.frameAge > 200000)
        return unavailable("synchronized_observation");
    if (!snapshot.targetVerified || !scene.targetId || (scene.matches && scene.matches != 1))
        return PlanRejection{RejectPlan::target};
    if (!t.job || t.paused || !t.connected || !t.rearKnown || obs.accepted ||
        obs.prompt != "none" || !t.has(coupling) || !t.has(truckPose) || !t.has(trailerPose) ||
        !t.has(speed) || !t.has(steering) || !t.has(gear) || !t.has(brake) || !t.has(parkingBrake) ||
        !std::isfinite(t.steer) || std::abs(t.steer) > 1)
        return unavailable("vehicle_telemetry");
    if (!(std::abs(t.speedMps) <= .02 && t.serviceBrake >= .95 && t.serviceBrake <= 1))
        return PlanRejection{RejectPlan::notStopped};
    const auto& v = scene.vehicle;
    if (!obs.profileVersion || !v.axle || !response.validFor(scene) ||
        !(v.stopSeconds > 0 && std::isfinite(v.stopSeconds)) ||
        !(v.stopMetres > 0 && std::isfinite(v.stopMetres)) ||
        !(t.geometry.cargoKg >= 0 && std::isfinite(t.geometry.cargoKg)))
        return PlanRejection{RejectPlan::profile};
    if (!v.axle->matches(t, scene.rig.axleAngle)) return unavailable("rear_axle_angles");
    if (!(std::abs(scene.rig.articulation) < v.hard)) return PlanRejection{RejectPlan::fold};
    if (scene.reason != "clear" && scene.reason != "blocked") return unavailable("occupancy");
    if (auto bad = occupancyCoverage(scene)) return bad;
    const auto age = double(now - snapshot.captured) / 1e6;
    std::optional<cv::Point2d> limitingObstacle;
    const auto gap = clearance(scene, scene.rig, &limitingObstacle);
    const auto required = stoppingDistance(scene.vehicle, 0, age);
    if (!(gap > required)) return blocked(0, gap, required, limitingObstacle);
    if (scene.reason == "blocked" || scene.targetOccupied) return PlanRejection{RejectPlan::unsafe};
    return {};
}

inline Clock::time_point roomInAttempt(Id attempt, Id now, Clock::time_point started) {
    if (!attempt || attempt > now || now - attempt >= Command::parkingLimitUs) return started;
    return started + std::chrono::microseconds(Command::parkingLimitUs - (now - attempt));
}

inline Rig atRequestedStop(const Scene& scene, const Action& action) {
    auto trailer = trailerModelPose(scene, action.trailer);
    auto pin = offset(trailer, scene.vehicle.drawbar);
    pin.angle = wrap(pin.angle + action.articulation);
    return {offset(pin, -scene.vehicle.hitch), trailer, action.articulation};
}

inline PlanRejection cannotSolve(const ActionPlan& failure, const Proposal& proposal, const Scene& scene, double age) {
    const auto action = static_cast<unsigned>(failure.action);
    switch (failure.failure) {
        case PlanFailure::timeout: return {RejectPlan::timeout, action};
        case PlanFailure::nodeLimit: return unsafe(action, failure.conflict, RejectPlan::nodeLimit);
        case PlanFailure::targetChanged: return {RejectPlan::target, action};
        case PlanFailure::invalidScene: return unavailable("planning_scene");
        case PlanFailure::reverseUnrecoverable: return {RejectPlan::fold, action};
        case PlanFailure::noSolution: {
            const auto stop = atRequestedStop(scene, proposal.actions.at(action - 1));
            std::optional<cv::Point2d> limitingObstacle;
            const auto gap = clearance(scene, stop, &limitingObstacle);
            const auto required = stoppingDistance(scene.vehicle, 0, age);
            if (gap <= required) return blocked(action, gap, required, limitingObstacle);
            return unsafe(action, failure.conflict, RejectPlan::noRoute);
        }
        default: return {RejectPlan::action, action};
    }
}

inline std::optional<PlanRejection> checkRoute(ValidatedPlan& plan, const Scene& scene, const Telemetry& sample,
                                               double age, Clock::time_point deadline, Clock::time_point verifyUntil) {
    if (plan.route.segments.size() != plan.actions.size() || plan.actions.empty())
        return PlanRejection{RejectPlan::action};
    const auto& v = scene.vehicle;
    auto& route = plan.route;
    for (size_t i = 0; i < route.segments.size(); ++i) {
        const auto& leg = route.segments[i];
        const auto& action = plan.actions[i];
        const auto actionId = static_cast<unsigned>(i + 1);
        if (leg.direction != action.direction || leg.knots.size() < 2 ||
            !atActionStop(scene, leg.knots.back().rig, action)) return PlanRejection{RejectPlan::action, actionId};
    }
    const auto& stop = route.segments.back().knots.back();
    const auto finalAction = static_cast<unsigned>(plan.actions.size());
    if (plan.kind == Kind::full && !atTarget(stop.rig, scene.target, v.arrival))
        return PlanRejection{RejectPlan::target, finalAction};
    route.stats.minimum = INFINITY;
    double seconds = sample.parked ? double(Command::unparkTimeoutUs) / 1e6 : 0;
    seconds += estimatedEngagementSeconds(sample, route.segments.front().direction);
    auto gear = sample.selectedGear();
    for (size_t i = 0; i < route.segments.size(); ++i) {
        auto& leg = route.segments[i];
        const auto actionId = static_cast<unsigned>(i + 1);
        if (Clock::now() >= verifyUntil) return PlanRejection{RejectPlan::timeout, actionId};
        std::optional<SweepClearance> conflict;
        if (!profile(leg, scene, age, route.stats.minimum, &conflict)) return unsafe(actionId, conflict);
        seconds += estimatedSegmentSeconds(leg, v, gear, age);
        if (!std::isfinite(seconds)) return PlanRejection{RejectPlan::unsafe, actionId};
        gear = leg.direction;
        for (size_t j = 1; j < leg.knots.size(); ++j) {
            if (Clock::now() >= verifyUntil) return PlanRejection{RejectPlan::timeout, actionId};
            const auto& a = leg.knots[j - 1];
            const auto& b = leg.knots[j];
            const auto ds = b.s - a.s;
            const auto speed = std::max(a.speed, b.speed);
            const auto steer = .5 * (a.steer + b.steer);
            if (!sweep(scene, a.rig, leg.direction * ds, steer, speed, age, route.stats.minimum, false, &conflict))
                return unsafe(actionId, conflict);
        }
        if (!(seconds < std::chrono::duration<double>(deadline - Clock::now()).count()))
            return PlanRejection{RejectPlan::timeout, actionId};
    }
    if (plan.kind == Kind::stage && !hasAdjustmentSpace(scene, stop, age))
        return PlanRejection{RejectPlan::stageSpace, finalAction};
    return {};
}
}

inline PlanValidation validatePlan(Search& search, const Proposal& proposal, const PlanSnapshot& source,
                                   const PlanSnapshot& latest, const Response& response, Id nowUs,
                                   std::chrono::steady_clock::time_point deadline,
                                   std::chrono::steady_clock::time_point verifyUntil = std::chrono::steady_clock::time_point::max()) {
    using namespace plan_validation;
    deadline = std::min(deadline, roomInAttempt(latest.attempt, nowUs, Clock::now()));
    verifyUntil = std::min(verifyUntil, deadline);
    if (Clock::now() >= verifyUntil) return PlanRejection{RejectPlan::timeout};
    if (auto bad = preflight(latest, response, nowUs)) return *std::move(bad);
    PlanBinding binding(source);
    if (!binding.matches(latest) || !latest.instance) return PlanRejection{RejectPlan::identity};
    if (!source.targetVerified || proposal.targetId != source.scene.targetId) return PlanRejection{RejectPlan::target};
    if (!source.number || source.number >= latest.number || !source.captured ||
        source.captured >= latest.captured || source.captured < source.attempt ||
        !stoppedAtSamePose(source.scene.rig, latest.scene.rig, *latest.scene.vehicle.axle))
        return unavailable("fresh_stopped_pose");
    if (proposal.kind != Kind::stage && proposal.kind != Kind::full) return PlanRejection{RejectPlan::action};
    const auto& sample = latest.observation.sample;
    const double age = double(nowUs - latest.captured) / 1e6;
    auto found = search.planActions(latest.scene, proposal.actions, proposal.targetId, proposal.kind == Kind::full,
                                    age, response.angle(sample.steer), verifyUntil);
    if (found.failure != PlanFailure::none) return cannotSolve(found, proposal, latest.scene, age);
    ValidatedPlan plan{std::move(found.route), proposal.actions, proposal.kind, std::move(binding),
                       latest.number, latest.captured, source.scene.rig};
    if (auto bad = checkRoute(plan, latest.scene, sample, age, deadline, verifyUntil)) return *std::move(bad);
    return plan;
}

// Refresh after solving and before releasing the first segment. Never emit a
// route if rebasing on the fresh stopped pose invalidates any later action.
inline PlanValidation recheckPlan(ValidatedPlan plan, const PlanSnapshot& latest, const Response& response, Id nowUs,
                                  std::chrono::steady_clock::time_point deadline,
                                  std::chrono::steady_clock::time_point verifyUntil = std::chrono::steady_clock::time_point::max()) {
    using namespace plan_validation;
    const auto started = Clock::now();
    deadline = std::min(deadline, roomInAttempt(latest.attempt, nowUs, started));
    verifyUntil = std::min(verifyUntil, deadline);
    if (Clock::now() >= verifyUntil) return PlanRejection{RejectPlan::timeout};
    if (!plan.binding.matches(latest)) return PlanRejection{RejectPlan::identity};
    if (auto bad = preflight(latest, response, nowUs)) return *std::move(bad);
    if (latest.number < plan.observation || latest.captured < plan.captured ||
        (latest.number == plan.observation && latest.captured != plan.captured) ||
        !stoppedAtSamePose(plan.requestRig, latest.scene.rig, *latest.scene.vehicle.axle))
        return unavailable("fresh_stopped_pose");

    const auto& sample = latest.observation.sample;
    const auto& v = latest.scene.vehicle;
    const double age = double(nowUs - latest.captured) / 1e6;
    auto rig = latest.scene.rig;
    auto steer = response.angle(sample.steer);
    for (auto& leg : plan.route.segments) {
        auto& path = leg.knots;
        if (path.size() < 2) return PlanRejection{RejectPlan::action};
        path.front().rig = rig;
        path.front().steer = steer;
        for (size_t i = 1; i < path.size(); ++i) {
            const double ds = path[i].s - path[i - 1].s;
            auto& next = path[i];
            rig = advanceRig(v, rig, leg.direction * ds, .5 * (steer + next.steer));
            next.rig = rig;
            steer = next.steer;
        }
    }
    if (auto bad = checkRoute(plan, latest.scene, sample, age, deadline, verifyUntil)) return *std::move(bad);
    if (Clock::now() - started >= std::chrono::microseconds(Command::lifetimeUs - (nowUs - latest.captured)))
        return unavailable("synchronized_observation");
    plan.observation = latest.number;
    plan.captured = latest.captured;
    return plan;
}
}
