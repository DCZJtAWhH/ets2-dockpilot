#pragma once
#include "log.hpp"
#include <scssdk_telemetry.h>
#include <eurotrucks2/scssdk_telemetry_eut2.h>
#include <cmath>
#include <numbers>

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
        {SCS_TELEMETRY_TRUCK_CHANNEL_displayed_gear, SCS_VALUE_TYPE_s32, displayedGear},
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

    static SCSAPI_VOID wheelAngle(scs_string_t, scs_u32_t index, const scs_value_t* value, scs_context_t ctx) {
        auto& a = static_cast<Sampler*>(ctx)->current.angles;
        if (index >= a.radians.size()) return;
        a.valid &= ~(1u << index);
        if (!value || value->type != SCS_VALUE_TYPE_float) return;
        float turns = value->value_float.value;
        if (!(std::abs(turns) <= .25f)) return;
        a.radians[index] = turns * (2 * std::numbers::pi_v<float>);
        a.valid |= 1u << index;
    }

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
            case displayedGear: t.dashboardGear = value->value_s32.value; break;
            case brake: t.serviceBrake = value->value_float.value; break;
            case parkingBrake: t.parked = value->value_bool.value; break;
            case throttle: t.accelerator = value->value_float.value; break;
            default: return;
            }
            t.available |= 1u << sub.field;
            return;
        }
    }

    using Source = TrailerConfig::Source;
    void clearTrailer(Source source) {
        auto& g = current.geometry;
        current.angles.valid = 0;
        g.trailer = {};
        g.trailerWheels = 0;
        g.drawbar = g.axleZ = 0;
        g.config = {.source = source};
    }

    void trailer(const scs_named_value_t* attrs, Source source) {
        // Both aliases are full snapshots. Never fill gaps with another event's wheels.
        clearTrailer(source);
        auto& g = current.geometry;
        auto& c = g.config;
        if (!attrs || !attrs->name) {
            c.empty = 1;
            return;
        }
        auto point = [](const scs_value_t& value, TrailerConfig::Point& out) {
            if (value.type != SCS_VALUE_TYPE_fvector) return false;
            const auto& p = value.value_fvector;
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
            out = {p.x, p.y, p.z};
            return true;
        };
        for (auto a = attrs; a->name; ++a) {
            const std::string_view name(a->name);
            const auto& v = a->value;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_id && v.type == SCS_VALUE_TYPE_string &&
                v.value_string.value && strlen(v.value_string.value) < g.trailer.size())
                strcpy_s(g.trailer.data(), g.trailer.size(), v.value_string.value);
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count && v.type == SCS_VALUE_TYPE_u32) {
                g.trailerWheels = v.value_u32.value;
                c.countKnown = 1;
            }
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position)
                c.hookKnown = point(v, c.hook);
            if (a->index >= c.wheels.size()) continue;
            const auto bit = 1u << a->index;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position && point(v, c.wheels[a->index]))
                c.positions |= bit;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_steerable && v.type == SCS_VALUE_TYPE_bool) {
                c.steerKnown |= bit;
                if (v.value_bool.value) c.steerable |= bit;
            }
        }
        g.updateTrailerModel();
    }

    void truck(const scs_named_value_t* attrs) {
        auto& g = current.geometry;
        auto& id = g.truck;
        id = {};
        g.wheelbase = g.hitch = 0;
        current.rearKnown = 0;
        struct Wheel { double z{}; bool present{}; int steer{-1}, powered{-1}; };
        std::array<Wheel, 12> wheels{};
        unsigned count{};
        double hook{};
        bool hitched{};
        for (auto a = attrs; a->name; ++a) {
            std::string_view name(a->name);
            const auto& v = a->value;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_id && v.type == SCS_VALUE_TYPE_string &&
                v.value_string.value && strlen(v.value_string.value) < id.size())
                strcpy_s(id.data(), id.size(), v.value_string.value);
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count && v.type == SCS_VALUE_TYPE_u32)
                count = v.value_u32.value;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position && v.type == SCS_VALUE_TYPE_fvector) {
                hook = v.value_fvector.z;
                hitched = std::isfinite(hook);
            }
            if (a->index >= wheels.size()) continue;
            auto& wheel = wheels[a->index];
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position && v.type == SCS_VALUE_TYPE_fvector &&
                std::isfinite(v.value_fvector.z)) {
                wheel.z = v.value_fvector.z;
                wheel.present = true;
                if (!current.rearKnown || wheel.z > current.rearZ) {
                    current.rearZ = wheel.z;
                    current.rearKnown = 1;
                }
            }
            if (v.type != SCS_VALUE_TYPE_bool) continue;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_steerable) wheel.steer = v.value_bool.value;
            if (name == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_powered) wheel.powered = v.value_bool.value;
        }
        if (!hitched || count != 4) return;
        double sum{};
        unsigned rear{};
        for (unsigned i = 0; i < count; ++i) {
            const auto& w = wheels[i];
            if (!w.present) return;
            bool driven = std::abs(w.z - current.rearZ) < 0.02;
            if (w.steer != int(!driven) || w.powered != int(driven)) return;
            rear += driven;
            sum += w.z;
        }
        // In vehicle-local coordinates +Z points backwards. d is positive ahead of the axle.
        if (rear == 2) {
            g.wheelbase = 2 * current.rearZ - sum / 2;
            g.hitch = current.rearZ - hook;
        }
    }

    void configure(const scs_telemetry_configuration_t& cfg) {
        std::string_view key(cfg.id);
        if (key == SCS_TELEMETRY_CONFIG_truck) return truck(cfg.attributes);
        if (key == SCS_TELEMETRY_CONFIG_trailer) return trailer(cfg.attributes, Source::trailer);
        if (key == "trailer.0") return trailer(cfg.attributes, Source::trailer0);
        if (key == "trailer.1") current.geometry.additionalTrailer = cfg.attributes->name != nullptr;
        if (key != SCS_TELEMETRY_CONFIG_job) return;
        current.geometry.cargoKg = -1;
        current.job = cfg.attributes->name ? ++jobSequence : 0;
        input.job = current.job;
        current.city = current.company = {};
        for (auto a = cfg.attributes; a->name; ++a) {
            if (std::string_view(a->name) == SCS_TELEMETRY_CONFIG_ATTRIBUTE_cargo_mass &&
                a->value.type == SCS_VALUE_TYPE_float && std::isfinite(a->value.value_float.value))
                current.geometry.cargoKg = a->value.value_float.value;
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
            if (self.coupled && !attached) {
                ++self.current.epoch;
                self.clearTrailer(Source::detached);
            }
            self.current.angles.valid &= attached ? self.current.geometry.wheelMask() : 0;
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
        auto& build = current.geometry.build;
        strcpy_s(build.data(), build.size(), gameVersion().c_str());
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
        for (unsigned i = 0; i < current.angles.radians.size(); ++i)
            if (sdk.register_for_channel(SCS_TELEMETRY_TRAILER_CHANNEL_wheel_steering, i, SCS_VALUE_TYPE_float,
                    SCS_TELEMETRY_CHANNEL_FLAG_each_frame | SCS_TELEMETRY_CHANNEL_FLAG_no_value,
                    wheelAngle, this) == SCS_RESULT_ok)
                current.angles.subscribed |= 1u << i;
        return true;
    }
    void unsubscribe() {
        while (registered) removeEvent(events[--registered]);
        if (!removeChannel) return;
        for (unsigned i = 0; i < current.angles.radians.size(); ++i)
            if (current.angles.subscribed & (1u << i))
                removeChannel(SCS_TELEMETRY_TRAILER_CHANNEL_wheel_steering, i, SCS_VALUE_TYPE_float);
        for (auto sub : channels)
            if (current.subscribed & (1u << sub.field)) removeChannel(sub.name, SCS_U32_NIL, sub.type);
    }
    void begin(const scs_telemetry_frame_start_t& start) {
        current.captured = monoUs();
        if ((start.flags & SCS_TELEMETRY_FRAME_START_FLAG_timer_restart) || start.simulation_time < current.sim)
            reset();
        current.sim = start.simulation_time;
        current.available = 0;
        current.angles.valid = 0;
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
