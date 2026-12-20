#include "check.hpp"
#include "sdk.hpp"
#include <bit>
#include <map>

namespace {
struct Event {
    scs_telemetry_event_callback_t callback;
    scs_context_t context;
    void operator()(scs_event_t id, const void* data) const { callback(id, data, context); }
};
std::map<scs_event_t, Event> events;
std::string message;
SCSAPI_VOID report(scs_log_type_t, scs_string_t line) { message += line; }
SCSAPI_RESULT subscribe(scs_event_t id, scs_telemetry_event_callback_t callback, scs_context_t context) {
    CHECK(events.emplace(id, Event{callback, context}).second);
    return SCS_RESULT_ok;
}
SCSAPI_RESULT unsubscribe(scs_event_t id) {
    events.erase(id);
    return SCS_RESULT_ok;
}
SCSAPI_RESULT ignoreChannel(scs_string_t, scs_u32_t, scs_value_type_t, scs_u32_t,
                            scs_telemetry_channel_callback_t, scs_context_t) {
    return SCS_RESULT_unsupported;
}

// Three axle pairs at Z = 4, 5 and 6 m, with the connection point at -3 m.
struct Trailer {
    scs_named_value_t attrs[15]{};
    auto& position(unsigned i) { return attrs[2 + 2 * i]; }
    auto& steer(unsigned i) { return attrs[3 + 2 * i]; }
    Trailer() {
        auto& count = attrs[0];
        auto& hook = attrs[1];
        count.name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count;
        count.value.type = SCS_VALUE_TYPE_u32;
        count.value.value_u32.value = 6;
        hook.name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position;
        hook.value.type = SCS_VALUE_TYPE_fvector;
        hook.value.value_fvector.z = -3;
        for (unsigned i = 0; i < 6; ++i) {
            position(i).name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position;
            position(i).index = i;
            position(i).value.type = SCS_VALUE_TYPE_fvector;
            position(i).value.value_fvector.z = 4.f + static_cast<float>(i / 2);
            steer(i).name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_steerable;
            steer(i).index = i;
            steer(i).value.type = SCS_VALUE_TYPE_bool;
        }
    }
};
}

int wmain(int argc, wchar_t** argv) try {
    CHECK(argc == 2);
    auto dll = LoadLibraryW(argv[1]);
    CHECK(dll && !GetProcAddress(dll, "scs_input_init"));
    auto init = std::bit_cast<decltype(&scs_telemetry_init)>(GetProcAddress(dll, "scs_telemetry_init"));
    auto stop = std::bit_cast<decltype(&scs_telemetry_shutdown)>(GetProcAddress(dll, "scs_telemetry_shutdown"));
    CHECK(init && stop);
    scs_telemetry_init_params_v101_t sdk{};
    sdk.common.game_id = "eut2";
    sdk.common.log = report;
    sdk.register_for_event = subscribe;
    sdk.unregister_from_event = unsubscribe;
    CHECK(init(SCS_TELEMETRY_VERSION_CURRENT, &sdk) == SCS_RESULT_ok);
    CHECK(events.size() == 1);
    auto probe = events.at(SCS_TELEMETRY_EVENT_configuration);
    events.clear();

    // Compare the same SDK event before and after DockPilot's fixed-axle checks.
    dp::Sampler sampler;
    sdk.register_for_channel = ignoreChannel;
    CHECK(sampler.subscribe(sdk, [] {}));
    auto send = [&](const char* id, const scs_named_value_t* attributes, const char* expected) {
        scs_telemetry_configuration_t config{id, attributes};
        message.clear();
        probe(SCS_TELEMETRY_EVENT_configuration, &config);
        events.at(SCS_TELEMETRY_EVENT_configuration)(SCS_TELEMETRY_EVENT_configuration, &config);
        events.at(SCS_TELEMETRY_EVENT_frame_end)(SCS_TELEMETRY_EVENT_frame_end, nullptr);
        auto g = sampler.latest().geometry;
        std::cout << message << " | Sampler wheels=" << g.trailerWheels
                  << " axleZ=" << g.axleZ << " drawbar=" << g.drawbar << '\n';
        CHECK(message.find(std::string(id) + " result=" + expected + " ") != std::string::npos);
        return g;
    };
    Trailer t;
    auto fixed = send("trailer", t.attrs, "ok");
    CHECK(fixed.trailerWheels == 6 && fixed.axleZ == 5 && fixed.drawbar == 8);
    CHECK(message.find("meanZ=5 span=8") != std::string::npos);
    t.steer(4).value.value_bool.value = t.steer(5).value.value_bool.value = 1;
    for (auto id : {"trailer", "trailer.0"}) {
        send(id, t.attrs, "steerable");
        CHECK(message.find("count=6 hookZ=-3 expected=0x3F positions=0x3F "
                           "steerKnown=0x3F steerTrue=0x30") != std::string::npos);
        CHECK(message.find("meanZ=5 span=8") != std::string::npos);
    }
    t = {};
    t.steer(0).name = "unused";
    send("trailer.0", t.attrs, "missing_steer");
    CHECK(message.find("steerKnown=0x3E steerTrue=0x0") != std::string::npos);
    CHECK(message.find("meanZ=5 span=8") != std::string::npos);
    for (unsigned i = 0; i < 6; ++i) t.steer(i).name = "unused";
    send("trailer", t.attrs, "missing_steer");
    CHECK(message.find("steerKnown=0x0") != std::string::npos);
    t = {};
    t.attrs[1].name = "unused";
    send("trailer", t.attrs, "missing_hook");
    CHECK(message.find("meanZ=5 span=?") != std::string::npos);
    t = {};
    t.position(0).name = "unused";
    send("trailer", t.attrs, "missing_position");
    CHECK(message.find("meanZ=? span=?") != std::string::npos);
    t = {};
    t.attrs[0].name = "unused";
    send("trailer", t.attrs, "missing_count");
    t = {};
    t.attrs[0].value.value_u32.value = 14;
    send("trailer", t.attrs, "unsupported_count");
    t = {};
    t.attrs[1].value.value_fvector.z = 5;
    send("trailer", t.attrs, "nonpositive_length");
    t = {};
    t.position(0).index = 12;
    t.steer(0).value.type = SCS_VALUE_TYPE_float;
    send("trailer", t.attrs, "missing_position");
    CHECK(message.find("badType=1 badIndex=1") != std::string::npos);
    scs_named_value_t empty{};
    send("trailer.0", &empty, "empty");
    CHECK(message.find("count=? hookZ=?") != std::string::npos);
    CHECK(message.find("meanZ=? span=?") != std::string::npos);
    sampler.unsubscribe();
    stop();
    FreeLibrary(dll);
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
