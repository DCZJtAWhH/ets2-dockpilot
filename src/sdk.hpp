#pragma once
#include "log.hpp"
#include <scssdk_telemetry.h>
#include <eurotrucks2/scssdk_telemetry_eut2.h>
#include <cmath>

namespace dp {
class Sampler {
    struct Subscription {
        const char* name;
        scs_value_type_t type;
        Channel field;
    };
    static constexpr Subscription channels[]{
        {SCS_TELEMETRY_TRUCK_CHANNEL_world_placement, SCS_VALUE_TYPE_dplacement, truckPose},
        {SCS_TELEMETRY_TRAILER_CHANNEL_world_placement, SCS_VALUE_TYPE_dplacement, trailerPose},
        {SCS_TELEMETRY_TRAILER_CHANNEL_connected, SCS_VALUE_TYPE_bool, coupling},
        {SCS_TELEMETRY_TRUCK_CHANNEL_speed, SCS_VALUE_TYPE_float, speed},
        {SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering, SCS_VALUE_TYPE_float, steering},
        {SCS_TELEMETRY_TRUCK_CHANNEL_engine_gear, SCS_VALUE_TYPE_s32, gear},
        {SCS_TELEMETRY_TRUCK_CHANNEL_effective_brake, SCS_VALUE_TYPE_float, brake},
        {SCS_TELEMETRY_TRUCK_CHANNEL_parking_brake, SCS_VALUE_TYPE_bool, parkingBrake},
        {SCS_TELEMETRY_TRUCK_CHANNEL_input_throttle, SCS_VALUE_TYPE_float, throttle}
    };
    static constexpr scs_event_t events[]{SCS_TELEMETRY_EVENT_configuration, SCS_TELEMETRY_EVENT_started,
        SCS_TELEMETRY_EVENT_paused, SCS_TELEMETRY_EVENT_frame_end};
    Telemetry current, published, input;
    void (*interrupt)(){};
    void reset() {
        ++current.epoch;
        input.paused = current.paused;
        input.epoch = current.epoch;
        input.available = 0;
        interrupt();
    }
    Id jobSequence{};
    bool coupled{};
    std::mutex mutex;
    size_t registered{};
    scs_telemetry_unregister_from_event_t removeEvent{};
    scs_telemetry_unregister_from_channel_t removeChannel{};

    static SCSAPI_VOID channel(scs_string_t name, scs_u32_t, const scs_value_t* value, scs_context_t ctx) {
        if (!value) return;
        auto& t = static_cast<Sampler*>(ctx)->current;
        for (auto sub : channels) {
            if (sub.name != std::string_view(name) || value->type != sub.type) continue;
            if (sub.type == SCS_VALUE_TYPE_float && !std::isfinite(value->value_float.value)) return;
            switch (sub.field) {
            case truckPose:
            case trailerPose: {
                const auto& pose = value->value_dplacement;
                const auto& p = pose.position;
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                    !std::isfinite(pose.orientation.heading)) return;
                (sub.field == truckPose ? t.truck : t.trailer) = {p.x, p.y, p.z, pose.orientation.heading};
                break;
            }
            case coupling: t.connected = value->value_bool.value; break;
            case speed: t.speedMps = value->value_float.value; break;
            case steering: t.steer = value->value_float.value; break;
            case gear: t.engineGear = value->value_s32.value; break;
            case brake: t.serviceBrake = value->value_float.value; break;
            case parkingBrake: t.parked = value->value_bool.value; break;
            case throttle: t.accelerator = value->value_float.value; break;
            default: return;
            }
            t.available |= 1u << sub.field;
            return;
        }
    }

    void configure(const scs_telemetry_configuration_t& cfg) {
        if (std::string_view(cfg.id) == SCS_TELEMETRY_CONFIG_truck) {
            // Vehicle-local +Z points backwards. The last axle is the rear axle on a 4x2.
            current.rearKnown = 0;
            for (auto a = cfg.attributes; a->name; ++a) {
                if (std::string_view(a->name) != SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position ||
                    a->value.type != SCS_VALUE_TYPE_fvector) continue;
                auto z = a->value.value_fvector.z;
                if (!std::isfinite(z)) continue;
                if (!current.rearKnown || z > current.rearZ) current.rearZ = z;
                current.rearKnown = 1;
            }
        }
        if (std::string_view(cfg.id) != SCS_TELEMETRY_CONFIG_job) return;
        current.job = cfg.attributes->name ? ++jobSequence : 0;
        input.job = current.job;
        current.city = current.company = {};
        for (auto a = cfg.attributes; a->name; ++a) {
            if (a->value.type != SCS_VALUE_TYPE_string) continue;
            auto name = std::string_view(a->name);
            auto id = a->value.value_string.value;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_city_id)
                strncpy_s(current.city.data(), current.city.size(), id, _TRUNCATE);
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_company_id)
                strncpy_s(current.company.data(), current.company.size(), id, _TRUNCATE);
        }
    }

    static SCSAPI_VOID event(scs_event_t id, const void* info, scs_context_t ctx) {
        auto& self = *static_cast<Sampler*>(ctx);
        if (id == SCS_TELEMETRY_EVENT_configuration)
            self.configure(*static_cast<const scs_telemetry_configuration_t*>(info));
        else if (id == SCS_TELEMETRY_EVENT_frame_end) {
            // Preserve the discontinuity even when the pipe worker skips an intermediate frame.
            bool attached = self.current.has(coupling) && self.current.connected;
            if (self.coupled && !attached) ++self.current.epoch;
            self.coupled = attached;
            self.input = self.current;
            std::unique_lock lock(self.mutex, std::try_to_lock);
            if (lock) self.published = self.current;
        } else {
            self.current.paused = id == SCS_TELEMETRY_EVENT_paused;
            self.reset();
        }
    }
public:
    bool subscribe(const scs_telemetry_init_params_v100_t& sdk, void (*onReset)()) {
        interrupt = onReset;
        removeEvent = sdk.unregister_from_event;
        removeChannel = sdk.unregister_from_channel;
        if (!sdk.register_for_channel) return false;
        for (auto id : events) {
            if (sdk.register_for_event(id, event, this) != SCS_RESULT_ok) return false;
            ++registered;
        }
        for (auto sub : channels) {
            if (sdk.register_for_channel(sub.name, SCS_U32_NIL, sub.type,
                    SCS_TELEMETRY_CHANNEL_FLAG_each_frame | SCS_TELEMETRY_CHANNEL_FLAG_no_value,
                    channel, this) == SCS_RESULT_ok)
                current.subscribed |= 1u << sub.field;
        }
        return true;
    }
    void unsubscribe() {
        while (registered) removeEvent(events[--registered]);
        if (removeChannel)
            for (auto sub : channels)
                if (current.subscribed & (1u << sub.field)) removeChannel(sub.name, SCS_U32_NIL, sub.type);
    }
    void begin(const scs_telemetry_frame_start_t& start) {
        current.captured = monoUs();
        if ((start.flags & SCS_TELEMETRY_FRAME_START_FLAG_timer_restart) || start.simulation_time < current.sim)
            reset();
        current.sim = start.simulation_time;
        current.available = 0;
    }
    // The SDK's main thread always sees its own complete frame, even if the
    // worker occupied the publication lock when that frame ended.
    const Telemetry& forInput() const { return input; }
    Telemetry latest() {
        std::lock_guard lock(mutex);
        return published;
    }
};
}
