#pragma once
#include "observation.hpp"
#include <format>

namespace dp {
inline std::string evidence(Id id, const Observation& obs, const Frame& f) {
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
        R"(,"subscribed":{},"available":{},"profile_version":{},"marker_threshold":{},"patch_threshold":{})",
        value(t.captured, t.subscribed), value(t.captured, t.available),
        value(obs.profileVersion, obs.profileVersion), markerThreshold, patchThreshold);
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
    if (obs.marker) fields += std::format(R"(,"marker_x_px":{},"marker_y_px":{},"marker_rad":{})",
        obs.marker->x, obs.marker->y, obs.marker->angle);
    return fields;
}
}
