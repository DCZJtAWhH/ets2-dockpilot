#include <scssdk_telemetry.h>
#include <eurotrucks2/scssdk_telemetry_eut2.h>
#include <eurotrucks2/scssdk_eut2.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <string_view>

namespace {
scs_log_t writeLog{};
unsigned sequence{};
struct Wheel { double z{}; bool position{}, steerKnown{}, steerable{}; };

// Observe each alias separately. Do not merge attributes across configuration events.
SCSAPI_VOID configuration(scs_event_t, const void* info, scs_context_t) {
    const auto& cfg = *static_cast<const scs_telemetry_configuration_t*>(info);
    const std::string_view name(cfg.id);
    if (name != SCS_TELEMETRY_CONFIG_trailer && name != "trailer.0") return;
    std::array<Wheel, 12> wheels{};
    unsigned count{}, positions{}, flags{}, steering{}, badType{}, outOfRange{};
    bool hasCount{}, hasHook{};
    double hook{};
    for (auto a = cfg.attributes; a && a->name; ++a) {
        const std::string_view key(a->name);
        const auto& v = a->value;
        if (key == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count) {
            if (v.type != SCS_VALUE_TYPE_u32) { ++badType; continue; }
            count = v.value_u32.value;
            hasCount = true;
        } else if (key == SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position) {
            if (v.type != SCS_VALUE_TYPE_fvector) { ++badType; continue; }
            hook = v.value_fvector.z;
            hasHook = std::isfinite(hook);
        } else if (key == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position ||
                   key == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_steerable) {
            if (a->index >= wheels.size()) { ++outOfRange; continue; }
            auto& wheel = wheels[a->index];
            if (key == SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position) {
                if (v.type != SCS_VALUE_TYPE_fvector) { ++badType; continue; }
                if (std::isfinite(v.value_fvector.z)) {
                    wheel.position = true;
                    wheel.z = v.value_fvector.z;
                }
            } else {
                if (v.type != SCS_VALUE_TYPE_bool) { ++badType; continue; }
                wheel.steerKnown = true;
                wheel.steerable = v.value_bool.value != 0;
            }
        }
    }
    double sum{};
    for (unsigned i = 0; i < wheels.size(); ++i) {
        const auto& w = wheels[i];
        if (w.position) positions |= 1u << i;
        if (w.steerKnown) flags |= 1u << i;
        if (w.steerable) steering |= 1u << i;
        if (i < count) sum += w.z;
    }
    const bool valid = count > 0 && count <= wheels.size() && count % 2 == 0;
    const unsigned mask = valid ? (1u << count) - 1 : 0;
    const bool complete = valid && (positions & mask) == mask;
    const double mean = complete ? sum / count : 0;
    const char* result = !cfg.attributes || !cfg.attributes->name ? "empty" :
        !hasCount ? "missing_count" : !valid ? "unsupported_count" :
        !hasHook ? "missing_hook" : !complete ? "missing_position" :
        (steering & mask) ? "steerable" : (flags & mask) != mask ? "missing_steer" :
        mean <= hook ? "nonpositive_length" : "ok";
    char line[384], hookZ[32] = "?", meanZ[32] = "?", span[32] = "?", number[16] = "?";
    if (hasCount) std::snprintf(number, sizeof number, "%u", count);
    if (hasHook) std::snprintf(hookZ, sizeof hookZ, "%.6g", hook);
    // Descriptive values only, never signal a calibrated axle or permit driving.
    if (complete) std::snprintf(meanZ, sizeof meanZ, "%.6g", mean);
    if (complete && hasHook) std::snprintf(span, sizeof span, "%.6g", mean - hook);
    std::snprintf(line, sizeof line,
        "AxleProbe #%u %s result=%s count=%s hookZ=%s expected=0x%X positions=0x%X "
        "steerKnown=0x%X steerTrue=0x%X badType=%u badIndex=%u meanZ=%s span=%s",
        ++sequence, cfg.id, result, number, hookZ, mask, positions, flags, steering,
        badType, outOfRange, meanZ, span);
    writeLog(SCS_LOG_TYPE_message, line);
}
}

SCSAPI_RESULT scs_telemetry_init(scs_u32_t version, const scs_telemetry_init_params_t* base) {
    if (version != SCS_TELEMETRY_VERSION_CURRENT && version != SCS_TELEMETRY_VERSION_1_00)
        return SCS_RESULT_unsupported;
    auto p = static_cast<const scs_telemetry_init_params_v100_t*>(base);
    if (!p || !p->common.log || !p->register_for_event || !p->common.game_id)
        return SCS_RESULT_invalid_parameter;
    if (std::string_view(p->common.game_id) != SCS_GAME_ID_EUT2) return SCS_RESULT_unsupported;
    writeLog = p->common.log;
    sequence = 0;
    return p->register_for_event(SCS_TELEMETRY_EVENT_configuration, configuration, nullptr);
}

SCSAPI_VOID scs_telemetry_shutdown() {
    writeLog = nullptr;
}
