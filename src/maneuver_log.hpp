#pragma once
#include "log.hpp"
#include "maneuver.hpp"

namespace dp {
inline ObservationData maneuverData(Id observation, const Decision& d, const Telemetry& t, const Scene& scene) {
    std::string fields;
    fields.reserve(1800);
    auto add = [&](std::string_view key, auto value, bool known = true) {
        if constexpr (std::is_floating_point_v<decltype(value)>) known = known && std::isfinite(value);
        fields += std::format(R"(,"{}":)", key);
        fields += known ? std::format("{}", value) : "null";
    };
    auto pose = [&](std::string_view name, Pose p, bool known) {
        add(std::format("{}_x_m", name), p.x, known);
        add(std::format("{}_y_m", name), p.y, known);
        add(std::format("{}_rad", name), p.angle, known);
    };

    const auto& c = d.command;
    add("authorization_id", c.authorization, c.authorization != 0);
    add("command_id", c.seq, c.seq != 0);
    add("observation_id", observation, observation != 0);
    if (c.status.trace.round) add("astra_round", c.status.trace.round);
    add("captured_us", t.captured, t.captured != 0);
    add("age_us", d.ageSeconds * 1e6, d.ageSeconds >= 0);
    add("world_version", scene.version, scene.version != 0);
    add("remaining_us", d.remainingUs, c.authorization != 0);
    add("resume_us", d.resumeUs, d.resumeUs != 0);
    add("retries", d.retries);

    const auto& s = d.search;
    bool planned = d.plan != 0;
    bool path = planned && s.length > 0;
    add("plan_id", d.plan, planned);
    const auto& start = d.planStart;
    add("plan_observation_id", start.observation, start.observation != 0);
    add("plan_captured_us", start.captured, start.captured != 0);
    pose("plan_truck", start.rig.truck, planned);
    pose("plan_trailer", start.rig.trailer, planned);
    add("plan_articulation_rad", start.rig.articulation, planned);
    add("prefer_pull", d.preferPull, planned);
    add("search_stage", s.stage, planned && s.stage != 0);
    add("planning_us", d.elapsedUs, planned && !c.status.trace.round);
    add("nodes", s.nodes, planned);
    add("collision_rejects", s.collision, planned);
    add("fold_rejects", s.fold, planned);
    add("pruned", s.pruned, planned);
    add("path_m", s.length, path);
    add("changes", d.changes, path);
    add("segment", d.segment, path);
    add("minimum_m", s.minimum, path);

    bool located = scene.reason == "clear" || scene.reason == "blocked";
    auto error = poseError(scene.rig.trailer, scene.target);
    pose("truck", scene.rig.truck, located);
    pose("trailer", scene.rig.trailer, located);
    add("articulation_rad", scene.rig.articulation, located);
    add("target_id", scene.targetId, located && scene.targetId != 0);
    pose("target", scene.target, located);
    add("target_longitudinal_m", error.x, located);
    add("target_lateral_m", error.y, located);
    add("target_heading_rad", error.angle, located);
    add("available_m", clearance(scene, scene.rig), located);
    add("required_m", stoppingDistance(scene.vehicle, t.speedMps, d.ageSeconds),
        located && t.has(speed) && std::isfinite(t.speedMps) && d.ageSeconds >= 0);
    add("margin_m", scene.vehicle.margin, located);
    add("recoverable_rad", scene.vehicle.recoverable, located);
    add("hard_rad", scene.vehicle.hard, located);

    bool following = d.tracking.has_value();
    auto f = d.tracking.value_or(Feedback{});
    if (scene.vehicle.axle) {
        add("axle_model", scene.vehicle.axle->version);
        add("axle_angle_rad", scene.rig.axleAngle);
        add("axle_error_rad", scene.rig.axleAngle - f.expected.axleAngle, following);
    }
    pose("reference_truck", f.expected.truck, following);
    pose("reference_trailer", f.expected.trailer, following);
    add("reference_articulation_rad", f.expected.articulation, following);
    add("reference_steer_rad", f.referenceSteer, following);
    add("reference_mps", f.referenceSpeed, following);
    add("progress_m", f.progress, following);
    add("lateral_m", f.lateral, following);
    add("heading_rad", f.heading, following);
    add("articulation_error_rad", f.articulation, following);
    add("overshoot_m", f.overshoot, following);
    add("saturated", f.saturated, following);
    add("saturation_us", d.saturationUs, following);

    // The sample predates this request. Guard submissions have their own input.applied events.
    add("speed_mps", t.speedMps, t.has(speed));
    add("gear", t.engineGear, t.has(gear));
    add("displayed_gear", t.dashboardGear, t.has(displayedGear));
    add("steering", t.steer, t.has(steering));
    add("brake", t.serviceBrake, t.has(brake));
    add("throttle", t.accelerator, t.has(throttle));
    add("parking_brake", t.parked != 0, t.has(parkingBrake));
    add("connected", t.connected != 0, t.has(coupling));
    add("issued_us", c.issued, c.seq != 0);
    add("expires_us", c.expires, c.seq != 0);
    add("target_steering", c.steer, c.seq != 0);
    add("target_throttle", c.throttle, c.seq != 0);
    add("target_brake", c.brake, c.seq != 0);
    add("direction", c.direction, c.seq != 0);
    add("stop", c.stop, c.seq != 0);
    return {std::move(fields), t.sim};
}

inline void recordManeuver(Log& log, Id attempt, Id observation, const Decision& d,
                           const Telemetry& t, const Scene& scene) {
    log.record("maneuver", d.reason, attempt, {}, maneuverData(observation, d, t, scene));
}
}
