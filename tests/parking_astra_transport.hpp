#pragma once
#include "astra.hpp"
#include "decode.hpp"
#include "lyon_starts.hpp"
#include "parking_signals.hpp"

namespace fixture {
struct ScriptStop {
    int direction;
    double x, y{}, heading{}, articulation{};
};

inline std::string parkingReply(std::string_view kind, std::initializer_list<ScriptStop> stops = {}) {
    dp::JsonObject plan = dp::JsonObject::Parse(LR"({"version":1,"units":"m,rad","frame":"target","reference":"trailer_sdk","target_id":1,"view":1,"reason":"Synthetic parking scenario","evidence":{"status":"complete","corners":[[755,60],[845,60],[740,140],[860,140],[732,183],[868,183]],"front_rad":-1.5707963267948966,"conflict":false,"obstacles":[],"unknown":[]}})");
    using namespace winrt::Windows::Data::Json;
    plan.SetNamedValue(L"kind", JsonValue::CreateStringValue(winrt::to_hstring(kind)));
    if (stops.size()) {
        JsonArray actions;
        for (const auto stop : stops) {
            JsonObject action;
            action.SetNamedValue(L"direction", JsonValue::CreateStringValue(stop.direction > 0 ? L"forward" : L"reverse"));
            action.SetNamedValue(L"x_m", JsonValue::CreateNumberValue(stop.x));
            action.SetNamedValue(L"y_m", JsonValue::CreateNumberValue(stop.y));
            action.SetNamedValue(L"heading_rad", JsonValue::CreateNumberValue(stop.heading));
            action.SetNamedValue(L"articulation_rad", JsonValue::CreateNumberValue(stop.articulation));
            actions.Append(action);
        }
        plan.SetNamedValue(L"actions", actions);
    }
    if (kind == "stage") {
        plan.SetNamedValue(L"improvement", JsonValue::CreateStringValue(L"Obtain space for the reverse approach"));
        JsonArray checks;
        checks.Append(JsonValue::CreateStringValue(L"Measure lateral deviation at the first stop"));
        plan.SetNamedValue(L"recheck", checks);
    }
    const auto text = winrt::to_string(JsonValue::CreateStringValue(plan.Stringify()).Stringify());
    return std::format(
        R"(data: {{"type":"response.completed","response":{{"status":"completed","model":"gpt-6.3-astra","usage":{{"input_tokens":0,"output_tokens":0}},"output":[{{"type":"message","content":[{{"type":"output_text","text":{}}}]}}]}}}})",
        text) + "\n\n";
}

inline dp::JsonObject parkingRequest(std::string_view body) {
    const auto envelope = dp::JsonObject::Parse(winrt::to_hstring(body));
    const auto content = envelope.GetNamedArray(L"input").GetObjectAt(0).GetNamedArray(L"content");
    const auto text = winrt::to_string(content.GetObjectAt(0).GetNamedString(L"text"));
    return dp::JsonObject::Parse(winrt::to_hstring(text.substr(text.find('\n') + 1)));
}

inline std::string lyonProbeReply(bool staged, unsigned calls, const dp::JsonObject& request) {
    CHECK(request.GetNamedArray(L"obstacles").Size() == 0 && request.GetNamedArray(L"unknown").Size() == 0);
    const auto trailer = request.GetNamedArray(L"trailer");
    const auto angle = trailer.GetNumberAt(2);
    CHECK(std::abs(request.GetNamedNumber(L"speed_mps")) <= .02);
    if (calls == 1) {
        if (!staged) return parkingReply("full", {{-1, 0}});
        constexpr double pull = 1.6;
        return parkingReply("stage", {{1, trailer.GetNumberAt(0) + pull * std::cos(angle),
            trailer.GetNumberAt(1) + pull * std::sin(angle), angle,
            request.GetNamedNumber(L"articulation_rad") * .8}});
    }
    const auto previous = request.GetNamedObject(L"previous");
    const auto result = previous.GetNamedString(L"result");
    if (result == L"rejected") {
        CHECK(calls <= (staged ? 3u : 2u));
        CHECK(!previous.GetNamedString(L"reason").empty());
        return parkingReply("hold");
    }
    CHECK(staged && calls == 2 && result == L"arrived");
    const auto actual = previous.GetNamedArray(L"actual");
    const auto expected = previous.GetNamedArray(L"expected");
    CHECK(std::hypot(actual.GetNumberAt(0) - expected.GetNumberAt(0),
                     actual.GetNumberAt(1) - expected.GetNumberAt(1)) <= .32);
    CHECK(std::abs(dp::wrap(actual.GetNumberAt(2) - expected.GetNumberAt(2))) <= .046);
    CHECK(std::abs(dp::wrap(actual.GetNumberAt(3) - expected.GetNumberAt(3))) <= .061);
    CHECK(std::hypot(actual.GetNumberAt(0) - trailer.GetNumberAt(0),
                     actual.GetNumberAt(1) - trailer.GetNumberAt(1)) <= .025);
    CHECK(std::abs(dp::wrap(actual.GetNumberAt(2) - angle)) <= .005);
    CHECK(std::abs(dp::wrap(actual.GetNumberAt(3) - request.GetNamedNumber(L"articulation_rad"))) <= .005);
    return parkingReply("full", {{-1, 0}});
}

inline dp::astra::Transport astraTransport(DWORD game) {
    char scenario[64]{};
    const auto size = GetEnvironmentVariableA("PEER_FAULT", scenario, DWORD(std::size(scenario)));
    if (!size || size >= std::size(scenario)) return {};
    std::string mode(scenario, size);
    if (!mode.starts_with("parking_astra_")) return {};
    const auto probe = lyonProbe(mode);
    return [game, mode = std::move(mode), probe, calls = 0u, initialSeconds = 0., firstAt = dp::Id{}]
           (std::string body) mutable {
        const auto request = parkingRequest(body);
        CHECK(request.GetNamedNumber(L"target_id") == 1 && request.GetNamedNumber(L"view") == 1);
        const auto seconds = request.GetNamedNumber(L"remaining_s");
        ++calls;
        if (calls == 1) {
            initialSeconds = seconds;
            firstAt = dp::monoUs();
        } else CHECK(seconds < initialSeconds);
        if (probe) {
            if (calls == 1) {
                CHECK(std::abs(request.GetNamedNumber(L"articulation_rad") - probe->start.articulation) <= .0001);
            } else {
                const auto elapsed = double(dp::monoUs() - firstAt) / 1e6;
                CHECK(std::abs(initialSeconds - seconds - elapsed) <= .5);
            }
            return lyonProbeReply(probe->staged, calls, request);
        }
        if (calls == 1) {
            if (mode == "parking_astra_disconnect") throw std::runtime_error("synthetic transport disconnected");
            if (mode == "parking_astra_late") {
                ImageSignal received{game, L"astra-received"};
                ImageSignal returnReply{game, L"astra-return"};
                received.set();
                eventually([&] { return returnReply.visible(); });
                return parkingReply("full", {{-1, 0}});
            }
            if (mode == "parking_astra_recorded_stage") {
                const auto trailer = request.GetNamedArray(L"trailer");
                const auto angle = trailer.GetNumberAt(2);
                constexpr double pull = 1.6;
                return parkingReply("stage", {{1, trailer.GetNumberAt(0) + pull * std::cos(angle),
                                               trailer.GetNumberAt(1) + pull * std::sin(angle), angle, 0}});
            }
            if (mode == "parking_astra_full" || mode == "parking_astra_narrow" || mode == "parking_astra_saturation" ||
                mode == "parking_astra_recorded" ||
                mode.starts_with("parking_astra_oblique_")) return parkingReply("full", {{-1, 0}});
            if (mode == "parking_astra_shift") return parkingReply("full", {{1, 7}, {-1, 0}});
            if (mode == "parking_astra_multi") return parkingReply("full", {{1, 7}, {-1, 5}, {1, 7}, {-1, 0}});
            if (mode == "parking_astra_reject") return parkingReply("full", {{1, 7}, {1, 12}, {-1, 0}});
            return parkingReply("stage", {{1, 7}});
        }
        const auto previous = request.GetNamedObject(L"previous");
        if (mode == "parking_astra_recorded") {
            if (calls == 2 && previous.GetNamedString(L"result") == L"rejected" &&
                previous.GetNamedString(L"reason") == L"PLAN_NODE_LIMIT")
                return parkingReply("stage", {{-1, 17.9, .45, .115, -.01}});
            CHECK(calls <= 3);
            return parkingReply("hold");
        }
        CHECK(calls == 2);
        if (mode == "parking_astra_reject") {
            CHECK(previous.GetNamedString(L"result") == L"rejected" && previous.GetNamedNumber(L"action") == 2);
            CHECK(previous.GetNamedArray(L"failed_action").GetStringAt(0) == L"forward");
            CHECK(previous.GetNamedNumber(L"required_m") > previous.GetNamedNumber(L"available_m"));
            return parkingReply("hold");
        }
        if (mode == "parking_astra_saturation") {
            CHECK(previous.GetNamedString(L"result") == L"rejected" && previous.GetNamedString(L"reason") == L"SATURATION");
            return parkingReply("hold");
        }
        CHECK(previous.GetNamedString(L"result") == L"arrived");
        const auto actual = previous.GetNamedArray(L"actual");
        const auto expected = previous.GetNamedArray(L"expected");
        if (mode == "parking_astra_recorded_stage") {
            CHECK(std::hypot(actual.GetNumberAt(0) - expected.GetNumberAt(0),
                             actual.GetNumberAt(1) - expected.GetNumberAt(1)) <= .23);
            CHECK(actual.GetNumberAt(0) > 25);
            return parkingReply("hold");
        }
        CHECK(std::abs(expected.GetNumberAt(0) - 7) < .001);
        CHECK(std::abs(actual.GetNumberAt(0) - 7) < .23);
        const auto lateral = actual.GetNumberAt(1);
        CHECK(std::abs(lateral) >= .015 && std::abs(lateral) <= .22);
        return lateral > 0 ? parkingReply("full", {{1, 9}, {-1, 0}}) : parkingReply("full", {{-1, 0}});
    };
}
}
