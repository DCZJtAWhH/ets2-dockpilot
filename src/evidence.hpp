#pragma once
#include "world.hpp"
#include <format>

namespace dp {
inline std::string evidence(Id id, const Observation& obs, const Frame& f, const Scene& scene) {
    const auto& t = obs.sample;
    auto value = [](bool known, auto v) { return known ? std::format("{}", v) : std::string("null"); };
    std::string fields = std::format(
        R"(,"observation_id":{},"source":"scs","captured_us":{},"age_us":{},"epoch":{},"job_id":{},"paused":{})"
        R"(,"connected":{},"speed_mps":{},"gear":{},"steering":{},"brake":{},"parking_brake":{},"throttle":{})",
        id, value(t.captured, t.captured), value(t.captured, obs.age),
        value(t.captured, t.epoch), value(t.captured && t.job, t.job), value(t.captured, !!t.paused),
        value(t.has(coupling), !!t.connected), value(t.has(speed), t.speedMps), value(t.has(gear), t.engineGear),
        value(t.has(steering), t.steer), value(t.has(brake), t.serviceBrake), value(t.has(parkingBrake), !!t.parked),
        value(t.has(throttle), t.accelerator));
    fields += std::format(
        R"(,"displayed_gear":{},"subscribed":{},"available":{},"profile_version":{},"marker_threshold":{},"patch_threshold":{})",
        value(t.has(displayedGear), t.dashboardGear),
        value(t.captured, t.subscribed), value(t.captured, t.available),
        value(obs.profileVersion, obs.profileVersion), markerThreshold, patchThreshold);
    const auto& g = t.geometry;
    fields += std::format(
        R"(,"wheelbase_m":{},"hitch_m":{},"drawbar_m":{},"axle_z_m":{},"cargo_kg":{},"trailer_wheels":{})",
        value(g.wheelbase > 0, g.wheelbase), value(g.wheelbase > 0, g.hitch),
        value(g.drawbar > 0, g.drawbar), value(g.drawbar > 0, g.axleZ),
        value(g.cargoKg >= 0, g.cargoKg), value(g.config.countKnown || g.trailerWheels, g.trailerWheels));
    const auto& c = g.config;
    using ConfigSource = TrailerConfig::Source;
    const auto source = c.source == ConfigSource::trailer ? "trailer" :
                        c.source == ConfigSource::trailer0 ? "trailer.0" : "none";
    const bool snapshot = c.source == ConfigSource::trailer || c.source == ConfigSource::trailer0;
    const auto type = g.axleType();
    const auto mean = g.meanZ();
    fields += std::format(
        R"(,"trailer_config_source":"{}","trailer_config_reason":"{}","trailer_axle_type":"{}")"
        R"(,"trailer_position_mask":{},"trailer_steer_known_mask":{},"trailer_steerable_mask":{})"
        R"(,"trailer_hook_x_m":{},"trailer_hook_y_m":{},"trailer_hook_z_m":{},"trailer_mean_z_m":{},"trailer_span_m":{})",
        source, g.trailerReason(), type == AxleType::fixed ? "fixed" : type == AxleType::steerable ? "steerable" : "unknown",
        value(snapshot, c.positions), value(snapshot, c.steerKnown), value(snapshot, c.steerable),
        value(c.hookKnown, c.hook.x), value(c.hookKnown, c.hook.y), value(c.hookKnown, c.hook.z),
        value(mean.has_value(), mean.value_or(0)), value(mean && c.hookKnown, mean.value_or(0) - c.hook.z));
    fields += R"(,"trailer_positions_m":[)";
    bool first = true;
    for (unsigned i = 0; i < c.wheels.size(); ++i) {
        if (!(c.positions & (1u << i))) continue;
        const auto& p = c.wheels[i];
        if (!first) fields += ',';
        fields += std::format(R"({{"index":{},"x":{},"y":{},"z":{}}})", i, p.x, p.y, p.z);
        first = false;
    }
    fields += ']';
    if (scene.vehicle.axle)
        fields += std::format(R"(,"axle_model":{},"axle_angle_rad":{},"axle_sweep_error_m":{})",
            scene.vehicle.axle->version, scene.rig.axleAngle, scene.vehicle.axle->sweepError);
    const auto& a = t.angles;
    fields += std::format(R"(,"trailer_angle_subscribed":{},"trailer_angle_mask":{},"trailer_angles_us":{},"trailer_angles_rad":[)",
        a.subscribed, a.valid, value(a.valid, t.captured));
    for (unsigned i = 0; i < a.radians.size() && i < g.trailerWheels; ++i) {
        if (i) fields += ',';
        fields += value(a.valid & (1u << i), a.radians[i]);
    }
    fields += ']';
    if (obs.rig) {
        const auto& r = *obs.rig;
        fields += std::format(
            R"(,"truck_x_m":{},"truck_y_m":{},"truck_rad":{},"rear_known":{})"
            R"(,"trailer_x_m":{},"trailer_y_m":{},"trailer_rad":{},"articulation_rad":{})",
            r.truck.x, r.truck.y, r.truck.angle, !!t.rearKnown, r.trailer.x, r.trailer.y, r.trailer.angle, r.articulation);
    }
    fields += std::format(
        R"(,"frame_us":{},"frame_age_us":{},"width":{},"height":{},"view":{},"candidates":{},"score":{})"
        R"(,"visual_reason":"{}","prompt":"{}","accepted":{})",
        value(f.captured, f.captured), value(f.captured, obs.frameAge), value(f.captured, f.image.cols), value(f.captured, f.image.rows),
        value(obs.view, obs.view), value(obs.inspected, obs.candidates), value(obs.candidates, obs.score), obs.reason, obs.prompt, obs.accepted);
    if (obs.arcs) fields += parking_arcs::pixels(*obs.arcs, f.image.cols / 1920.0);
    if (obs.marker) fields += std::format(R"(,"marker_x_px":{},"marker_y_px":{},"marker_rad":{})",
        obs.marker->x, obs.marker->y, obs.marker->angle);
    fields += std::format(
        R"(,"world_version":{},"world_reason":"{}","target_id":{},"target_x_m":{},"target_y_m":{},"target_rad":{})"
        R"(,"obstacles":{},"moving":{},"unknown_areas":{},"available_m":{},"required_m":{},"margin_m":{})",
        value(scene.version, scene.version), scene.reason, value(scene.targetId, scene.targetId),
        value(scene.targetId, scene.target.x), value(scene.targetId, scene.target.y), value(scene.targetId, scene.target.angle),
        value(scene.targetId, scene.obstacles.size()), value(scene.targetId, scene.moving), value(scene.targetId, scene.unknown),
        value(scene.targetId, scene.available), value(scene.targetId, scene.required), value(scene.targetId, scene.vehicle.margin));
    fields += std::format(
        R"(,"map_candidates":{},"position_limit_m":{},"heading_limit_rad":{},"position_error_m":{},"heading_error_rad":{})"
        R"(,"safe_x_m":{},"safe_y_m":{},"safe_half_length_m":{},"safe_half_width_m":{})",
        value(scene.matches.has_value(), scene.matches.value_or(0)), Scene::positionLimit, Scene::headingLimit,
        value(scene.targetId, scene.positionError), value(scene.targetId, scene.headingError),
        value(scene.targetId, scene.yard.center.x), value(scene.targetId, scene.yard.center.y),
        value(scene.targetId, scene.yard.halfLength), value(scene.targetId, scene.yard.halfWidth));
    return fields;
}
}
