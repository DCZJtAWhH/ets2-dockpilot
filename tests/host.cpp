#include "check.hpp"
#include "hint.hpp"
#include "parking_signals.hpp"
#include "control.hpp"
#include "parking_astra.hpp"
#include <scssdk_telemetry.h>
#include <scssdk_input.h>
#include <eurotrucks2/scssdk_telemetry_eut2.h>
#include <map>
#include <tlhelp32.h>
#include <bit>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <vector>
#include <opencv2/imgcodecs.hpp>
namespace fs = std::filesystem;

std::string messages;
scs_telemetry_event_callback_t frame;
struct Event {
    scs_telemetry_event_callback_t callback;
    scs_context_t context;
};
std::map<scs_event_t, Event> events;
bool rejectFrameEnd{};
struct Channel {
    scs_value_type_t type;
    scs_telemetry_channel_callback_t callback;
    scs_context_t context;
};
std::map<std::string, Channel> channels;
std::map<unsigned, Channel> angles;
bool trial{}, heavy{}, missingWheel{}, astraParking{};
std::optional<fixture::LyonPlant> lyon;
SCSAPI_RESULT channel(scs_string_t name, scs_u32_t index, scs_value_type_t type, scs_u32_t,
                      scs_telemetry_channel_callback_t callback, scs_context_t context) {
    if (name == std::string_view(SCS_TELEMETRY_TRAILER_CHANNEL_wheel_steering) && index < 6 &&
        type == SCS_VALUE_TYPE_float) {
        angles[index] = {type, callback, context};
        return SCS_RESULT_ok;
    }
    if (index != SCS_U32_NIL) return SCS_RESULT_unsupported;
    channels[name] = {type, callback, context};
    return SCS_RESULT_ok;
}
void emit(scs_event_t id, const void* info = nullptr) {
    CHECK(events.contains(id));
    auto event = events.at(id);
    event.callback(id, info, event.context);
}
void emitWheelAngles(float previousSteer = 0) {
    for (auto& [index, input] : angles) {
        if (missingWheel && index == 5) continue;
        scs_value_t v{};
        v.type = input.type;
        v.value_float.value = index == 4 ? .03125f : index == 5 ? -.015625f : 0.f;
        if (trial) v.value_float.value = index >= 4 ? previousSteer * (index == 4 ? -.07f : -.08f) : 0.f;
        if (lyon) v.value_float.value = index >= 4 ? float(lyon->rig.axleAngle / (2 * std::numbers::pi)) : 0.f;
        input.callback(SCS_TELEMETRY_TRAILER_CHANNEL_wheel_steering, index, &v, input.context);
    }
}
void drive(std::string_view scenario = {}) {
    scs_named_value_t job[4]{};
    job[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_cargo_mass;
    job[2].value.type = SCS_VALUE_TYPE_float;
    job[2].value.value_float.value = 14500;
    if (trial) job[2].value.value_float.value = heavy ? 10000.f : 5428.5f;
    if (astraParking) job[2].value.value_float.value = 8000.f;
    job[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_city_id;
    job[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_company_id;
    for (int i = 0; i < 2; ++i) {
        job[i].value.type = SCS_VALUE_TYPE_string;
        job[i].value.value_string.value = i ? "company" : "city";
        if (trial || astraParking) job[i].value.value_string.value = i ? "tradeaux" : "lyon";
    }
    scs_telemetry_configuration_t config{SCS_TELEMETRY_CONFIG_job, job};
    emit(SCS_TELEMETRY_EVENT_configuration, &config);
    for (bool truck : {true, false}) {
        const bool six = !truck && (trial || astraParking || scenario == "parking_steerable" || scenario == "parking_unknown_axles");
        scs_named_value_t wheels[22]{};
        wheels[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_id;
        wheels[0].value.type = SCS_VALUE_TYPE_string;
        wheels[0].value.value_string.value = truck ? "truck" : "trailer";
        if (trial || astraParking) wheels[0].value.value_string.value = truck ? "vehicle.volvo.fh_2024" : "vehicle.scs.box";
        wheels[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count;
        wheels[1].value.type = SCS_VALUE_TYPE_u32;
        wheels[1].value.value_u32.value = six ? 6 : 4;
        wheels[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position;
        wheels[2].value.type = SCS_VALUE_TYPE_fvector;
        wheels[2].value.value_fvector.z = truck ? 1.0f : six ? -5.06578f : -3.0f;
        if (trial || astraParking) wheels[2].value.value_fvector.z = truck ? 1.039237f : -5.065781f;
        for (int i = 0; i < (six ? 6 : 4); ++i) {
            auto* w = &wheels[3 + i * 3];
            w[0].index = w[1].index = w[2].index = i;
            w[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position;
            w[0].value.type = SCS_VALUE_TYPE_fvector;
            w[0].value.value_fvector.z = truck ? (i < 2 ? -2.0f : 1.5f) : (i < 2 ? 4.0f : 6.0f);
            w[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_steerable;
            w[1].value.type = SCS_VALUE_TYPE_bool;
            w[1].value.value_bool.value = truck && i < 2;
            if (trial || astraParking) {
                constexpr float z[]{1.541647f, 2.857392f, 4.622883f};
                w[0].value.value_fvector.x = i % 2 ? .82f : -.82f;
                w[0].value.value_fvector.z = truck ? (i < 2 ? -2.32406f : 1.5f) : z[i / 2];
                if (!truck) w[1].value.value_bool.value = i >= 4;
            } else if (six) {
                w[0].value.value_fvector.x = i % 2 ? 1.f : -1.f;
                w[0].value.value_fvector.z = 2.00731f + static_cast<float>(i / 2);
                if (scenario == "parking_steerable") w[1].value.value_bool.value = i >= 4;
                else if (i == 4) w[1].name = "unused";
            }
            w[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_powered;
            w[2].value.type = SCS_VALUE_TYPE_bool;
            w[2].value.value_bool.value = truck && i >= 2;
        }
        config = {truck ? SCS_TELEMETRY_CONFIG_truck : SCS_TELEMETRY_CONFIG_trailer, wheels};
        emit(SCS_TELEMETRY_EVENT_configuration, &config);
        if (six) {
            config = {"trailer.0", wheels};
            emit(SCS_TELEMETRY_EVENT_configuration, &config);
        }
    }
    emit(SCS_TELEMETRY_EVENT_started);
    scs_telemetry_frame_start_t info{};
    info.simulation_time = 42000;
    emit(SCS_TELEMETRY_EVENT_frame_start, &info);
    for (auto& [name, input] : channels) {
        scs_value_t value{};
        value.type = input.type;
        switch (input.type) {
        case SCS_VALUE_TYPE_dplacement:
            value.value_dplacement.position = {12, 3, name.starts_with("truck") ? 20.0 : 25.0};
            break;
        case SCS_VALUE_TYPE_s32: value.value_s32.value = -1; break;
        case SCS_VALUE_TYPE_bool: value.value_bool.value = 1; break;
        case SCS_VALUE_TYPE_float: value.value_float.value = name == "truck.speed" ? -2.5f : 0.25f; break;
        }
        input.callback(name.c_str(), SCS_U32_NIL, &value, input.context);
    }
    emitWheelAngles();
    emit(SCS_TELEMETRY_EVENT_frame_end);
}
SCSAPI_VOID report(scs_log_type_t, scs_string_t text) {
    messages += std::string(text) + "\n";
}
SCSAPI_RESULT subscribe(scs_event_t event, scs_telemetry_event_callback_t callback, scs_context_t context) {
    if (rejectFrameEnd && event == SCS_TELEMETRY_EVENT_frame_end) return SCS_RESULT_unsupported;
    events[event] = {callback, context};
    if (event == SCS_TELEMETRY_EVENT_frame_start) frame = callback;
    return SCS_RESULT_ok;
}
SCSAPI_RESULT unsubscribe(scs_event_t event) {
    events.erase(event);
    if (event == SCS_TELEMETRY_EVENT_frame_start) frame = nullptr;
    return SCS_RESULT_ok;
}
std::vector<DWORD> children() {
    HANDLE list = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    CHECK(list != INVALID_HANDLE_VALUE);
    PROCESSENTRY32W item{};
    item.dwSize = sizeof(item);
    std::vector<DWORD> result;
    if (Process32FirstW(list, &item)) {
        do {
            if (item.th32ParentProcessID == GetCurrentProcessId() &&
                std::wstring_view(item.szExeFile) == L"dockpilot-core.exe")
                result.push_back(item.th32ProcessID);
        } while (Process32NextW(list, &item));
    }
    CloseHandle(list);
    return result;
}

void expect(std::string_view message) {
    eventually([&] {
        CHECK(frame);
        if (message == "VERSION_MISMATCH") CHECK(messages.find("STANDBY") == std::string::npos);
        frame(SCS_TELEMETRY_EVENT_frame_start, nullptr, nullptr);
        return messages.find(message) != std::string::npos;
    });
    messages.erase(0, messages.find(message) + message.size());
}

std::string readLogs(const fs::path& root, std::string_view prefix) {
    auto folder = root / "DockPilot" / "logs";
    std::string text;
    if (!fs::exists(folder)) return text;
    for (auto& file : fs::recursive_directory_iterator(folder)) {
        if (file.path().extension() != ".jsonl" || !file.path().filename().string().starts_with(prefix))
            continue;
        std::ifstream input(file.path());
        text.append(std::istreambuf_iterator<char>(input), {});
    }
    return text;
}

scs_input_device_t device;
bool parking{};
unsigned viewPulse{};
double trailerX{-10.2};
SCSAPI_RESULT registerDevice(const scs_input_device_t* info) {
    device = *info;
    CHECK(device.type == SCS_INPUT_DEVICE_TYPE_generic && device.input_count == (parking ? 8u : 6u));
    const char* names[]{"steering", "throttle", "brake", "up", "down", "park"};
    for (unsigned i = 0; i < 6; ++i) {
        CHECK(std::string_view(device.inputs[i].name) == names[i]);
        CHECK(device.inputs[i].value_type == (i < 3 ? SCS_VALUE_TYPE_float : SCS_VALUE_TYPE_bool));
    }
    return SCS_RESULT_ok;
}

dp::Output poll(std::initializer_list<const char*> keySamples = {}) {
    viewPulse = 0;
    dp::Output out;
    scs_input_event_t event{};
    auto flags = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    unsigned corrections = 0;
    auto keys = keySamples.begin();
    for (unsigned i = 0; ; ++i) {
        if (keys != keySamples.end()) CHECK(SetEnvironmentVariableA("SIM_KEYS", *keys++));
        auto result = device.input_event_callback(&event, flags, device.callback_context);
        flags = 0;
        if (result == SCS_RESULT_not_found) {
            CHECK(i == device.input_count);
            return out;
        }
        CHECK(result == SCS_RESULT_ok);
        // A disconnect can occur between two calls. Allow the transitions
        // to protective braking and then to player takeover within this frame.
        if (i && !event.input_index) {
            CHECK(++corrections <= 2);
            i = 0;
        }
        CHECK(i < device.input_count && event.input_index == i);
        if (corrections) {
            if (i == 2) CHECK(event.value_float.value == 0 || event.value_float.value == 1);
            else if (i < 3) CHECK(!event.value_float.value);
            else CHECK(!event.value_bool.value);
        }
        switch (i) {
        case 0: out.steer = event.value_float.value; break;
        case 1: out.throttle = event.value_float.value; break;
        case 2: out.brake = event.value_float.value; break;
        case 3: out.up = event.value_bool.value != 0; break;
        case 4: out.down = event.value_bool.value != 0; break;
        case 5: out.park = event.value_bool.value != 0; break;
        case 6:
        case 7:
            if (event.value_bool.value) viewPulse = i - 5;
            break;
        }
    }
}

void telemetry(dp::Output feedback, int gear, float speed, bool parked, bool coupled = true) {
    scs_telemetry_frame_start_t info{};
    info.simulation_time = GetTickCount64() * 1000;
    emit(SCS_TELEMETRY_EVENT_frame_start, &info);
    for (auto& [name, input] : channels) {
        scs_value_t value{};
        value.type = input.type;
        if (parking && input.type == SCS_VALUE_TYPE_bool) value.value_bool.value = true;
        if ((parking || trial) && name == SCS_TELEMETRY_TRAILER_CHANNEL_connected) value.value_bool.value = coupled;
        if (trial && input.type == SCS_VALUE_TYPE_dplacement) {
            value.value_dplacement.position = {trailerX + (name.starts_with("truck") ? 0. : -6.105018), 0, 25932};
            value.value_dplacement.orientation.heading = -.25f;
        }
        if (parking && input.type == SCS_VALUE_TYPE_dplacement) {
            value.value_dplacement.position = {trailerX + (name.starts_with("truck") ? 9. : 5.), 0, 0};
            value.value_dplacement.orientation.heading = -.25f;
        }
        if (lyon && input.type == SCS_VALUE_TYPE_dplacement) {
            const auto p = name.starts_with("truck") ? dp::offset(lyon->rig.truck, 1.5) :
                dp::offset(lyon->rig.trailer, -fixture::sdkToAxle);
            value.value_dplacement.position = {p.x, 0, -p.y};
            value.value_dplacement.orientation.heading = float(p.angle / (2 * std::numbers::pi) - .25);
        }
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_speed) value.value_float.value = speed;
        // Real automatic keeps the selection on the dashboard while stopped under brake.
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_engine_gear)
            value.value_s32.value = trial && !speed && feedback.brake ? 0 : gear;
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_displayed_gear) value.value_s32.value = gear;
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering) value.value_float.value = feedback.steer;
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_effective_brake) value.value_float.value = feedback.brake;
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_input_throttle) value.value_float.value = feedback.throttle;
        if (name == SCS_TELEMETRY_TRUCK_CHANNEL_parking_brake) value.value_bool.value = parked;
        input.callback(name.c_str(), SCS_U32_NIL, &value, input.context);
    }
    // Synthetic countersteer, one frame after tractor feedback.
    static float previousSteer{};
    emitWheelAngles(previousSteer);
    previousSteer = feedback.steer;
    emit(SCS_TELEMETRY_EVENT_frame_end);
}

dp::Output sample(const char* keys, dp::Output feedback = {}, int gear = 1, float speed = 0,
                  bool parked = false) {
    CHECK(SetEnvironmentVariableA("SIM_KEYS", keys));
    telemetry(feedback, gear, speed, parked);
    return poll();
}

dp::Output pullAway() {
    CHECK(sample("S") == dp::Output{});
    auto result = sample("ZS");
    CHECK(result.brake == 1);
    eventually([&] {
        result = sample("Z", result);
        return result.throttle > 0;
    });
    CHECK(result.steer > 0 && result.brake == 0);
    return result;
}

void interruption(const fs::path& root, bool duplicate) {
    auto out = pullAway();
    auto pid = children().at(0);
    if (!duplicate) {
        // Build up feedback between normal diagnostic samples before the fault.
        for (int n = 0; n < 12; ++n) {
            Sleep(20);
            out = sample("Z", out, 1, .5f);
            CHECK(out.throttle > 0);
        }
        HANDLE process = OpenProcess(PROCESS_TERMINATE, FALSE, pid);
        CHECK(process && TerminateProcess(process, 42));
        CloseHandle(process);
    }
    eventually([&] {
        out = sample("Z", out, 1, .5f);
        return out.brake > 0;
    });
    CHECK(out.throttle == 0 && out.steer == 0 && !out.park);
    eventually([&] {
        out = sample("Z", out);
        CHECK(!out.throttle && out.brake > 0);
        return out.park;
    });
    CHECK(sample("Z", out, 1, 0, true) == dp::Output{});
    eventually([&] {
        auto evidence = readLogs(root, "plugin-");
        CHECK(evidence.find("attempt.finished") == evidence.rfind("attempt.finished"));
        if (duplicate && (evidence.find("input.rejected") == std::string::npos ||
                          evidence.find("INVALID_COMMAND") == std::string::npos)) return false;
        return evidence.find("authorization.revoked") != std::string::npos &&
               evidence.find("safety.stopped") != std::string::npos &&
               evidence.find("safety.parked") != std::string::npos;
    });
    if (!duplicate) {
        expect("STANDBY");
        CHECK(children().at(0) != pid);
        CHECK(sample("Z") == dp::Output{});
    }
}

void exercise() {
    auto out = pullAway();
    int gear = 1;
    float speed = .5f;
    bool reversed = false;
    eventually([&] {
        out = sample("Z", out, gear, speed);
        if (out.brake) speed = 0;
        if (out.down) {
            CHECK(!out.throttle && !speed);
            --gear;
        }
        if (gear < 0 && out.throttle) {
            CHECK(out.steer < 0);
            reversed = true;
            speed = -.5f;
        }
        return out.park;
    });
    CHECK(reversed && !speed && gear == -1);
    CHECK(sample("Z", out, gear, speed, true) == dp::Output{});
    CHECK(sample("Z", {}, gear, speed, true) == dp::Output{});
    CHECK(messages.find("safety.parked") != std::string::npos);
}

void partialInput(bool restart) {
    CHECK(sample("") == dp::Output{});
    auto hold = sample("Z");
    CHECK(hold.brake == 1);
    scs_input_event_t event{};
    eventually([&] {
        telemetry(hold, 1, 0, false);
        CHECK(device.input_event_callback(&event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame,
                                          device.callback_context) == SCS_RESULT_ok);
        CHECK(event.input_index == 0);
        if (event.value_float.value > 0) return true;
        for (unsigned i = 1; i < device.input_count; ++i) {
            CHECK(device.input_event_callback(&event, 0, device.callback_context) == SCS_RESULT_ok);
            CHECK(event.input_index == i);
        }
        return false;
    });
    if (restart) {
        // Start the next frame before the SDK has polled throttle.
        CHECK(poll() == hold);
        CHECK(sample("X") == dp::Output{});
        return;
    }
    // Take over before the SDK can poll throttle, with fresh brake feedback.
    CHECK(SetEnvironmentVariableA("SIM_KEYS", "X"));
    telemetry(hold, 1, 0, false);
    CHECK(device.input_event_callback(&event, 0, device.callback_context) == SCS_RESULT_ok);
    CHECK(event.input_index == 0 && !event.value_float.value);
    CHECK(sample("X") == dp::Output{});
}

void midFrameHandover() {
    const dp::Output hold{.brake = 1};
    auto start = [&](const char* brakes) {
        CHECK(sample(brakes) == dp::Output{});
        CHECK(sample((std::string("Z") + brakes).c_str(), hold) == hold);
        messages.clear();
    };
    auto takeover = [](dp::Output out) {
        CHECK(out == dp::Output{});
        CHECK(messages.find("authorization.revoked BRAKE") != std::string::npos);
        CHECK(messages.find("takeover.player BRAKE") != std::string::npos);
    };
    start("S");
    takeover(poll({"ZS", "Z", "ZS"}));

    start("S\x28"); // S and the down arrow.
    takeover(poll({"ZS\x28", "ZS", "ZS\x28"}));

    start("S");
    CHECK(poll({"ZS", "Z"}) == hold);
    takeover(sample("ZS", hold));

    start("S");
    CHECK(poll({"ZS", "Z"}) == hold);
    CHECK(messages.find("brake.released") == std::string::npos);
    CHECK(poll() == hold); // No telemetry from after release yet.
    eventually([&] { return sample("Z", hold).throttle > 0; });
    auto release = messages.find("brake.released");
    CHECK(release != std::string::npos && release == messages.rfind("brake.released"));
    CHECK(sample("X") == dp::Output{});
}

void midFrameInterruption(bool delay, bool restart = false) {
    auto moving = pullAway();
    telemetry(moving, 1, .5f, false);
    scs_input_event_t event{};
    CHECK(device.input_event_callback(&event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame,
                                      device.callback_context) == SCS_RESULT_ok);
    CHECK(event.input_index == 0 && event.value_float.value > 0);
    if (restart) {
        CHECK(poll() == dp::Output{.brake = 1});
        CHECK(sample("X") == dp::Output{});
        return;
    }
    if (delay) Sleep(170);
    else CHECK(SetEnvironmentVariableA("SIM_KEYS", "X"));
    for (unsigned i = 0; i < 6; ++i) {
        CHECK(device.input_event_callback(&event, 0, device.callback_context) == SCS_RESULT_ok);
        CHECK(event.input_index == i);
        if (delay && i == 2) CHECK(event.value_float.value == 1);
        else if (i < 3) CHECK(!event.value_float.value);
        else CHECK(!event.value_bool.value);
    }
    CHECK(device.input_event_callback(&event, 0, device.callback_context) == SCS_RESULT_not_found);
    CHECK(sample("X") == dp::Output{});
}

void calibrated(const fs::path& profile, unsigned world = 1, int origin = 0) {
    fs::create_directories(profile);
    std::ofstream(profile / "profile.txt") << origin << " 0 400 300 0 0 0 0 20 0 30 0 40 0 7";
    for (auto name : {"view1.png", "view2.png", "acceptance.png", "detach.png", "skip.png"}) {
        cv::Mat patch(8, 8, CV_8UC3, cv::Scalar::all(std::string_view(name) == "view1.png" ? 80 : 140));
        CHECK(cv::imwrite((profile / name).string(), patch));
    }
    std::ofstream(profile / "world.txt") << world << " 7 1.62.0.65535 city company truck trailer " << origin << R"( 0
3.5 0.5 8 4 0
0.6 0.8 0.12 0.15 0.85 1.15 0.1
1 20000 0.35 0.5
3 0 3 0 1 1  0 0.5 0 1.5 1  1 3 0 5 1
0 0 18 13
0
1 1 -8 0 0 3 5 1.5 0.23 1.65
1 400 300
20 20 -18 13
380 20 18 13
380 280 18 -13
20 280 -18 -13
80 80 80 8 2
)";
    std::ofstream(profile / "parking.txt") << world << " -0.6 -0.3 0 0.3 0.6 0.175";
}

void catalog(const fs::path& root, std::string_view scenario) {
    auto folder = root / "calibration";
    fs::create_directories(folder);
    std::ofstream list(folder / "catalog.txt");
    list << "DP1\n";
    for (unsigned i = 1; i <= 5; ++i) {
        int x = 500 - int(i) * 100;
        calibrated(folder / std::to_string(i), i, x);
        const char* build = scenario == "parking_build" ? "1.61.0.65535" : "1.62.0.65535";
        list << i << " 7 " << i + 100 << " 21 " << build << " city company truck trailer keyboard 400 300 1 "
             << x << " 0 20\n";
    }
}

void rejectedStarts() {
    auto reject = [](std::wstring_view detail, float speed, bool coupled, bool stale) {
        CHECK(sample("") == dp::Output{});
        telemetry({}, 1, speed, false, coupled);
        if (stale) Sleep(170);
        CHECK(SetEnvironmentVariableA("SIM_KEYS", "Z"));
        CHECK(poll() == dp::Output{});
        eventually([&] { return hint().find(detail) != std::wstring::npos; });
        CHECK(hint().find(L"未启动") != std::wstring::npos);
        CHECK(hint().find(L"玩家驾驶") != std::wstring::npos);
    };
    reject(L"请先停稳", .5f, true, false);
    reject(L"挂车未连接", 0, false, false);
    reject(L"遥测中断", 0, true, true);
    scs_named_value_t empty{};
    scs_telemetry_configuration_t config{SCS_TELEMETRY_CONFIG_job, &empty};
    emit(SCS_TELEMETRY_EVENT_configuration, &config);
    reject(L"没有货运任务", 0, true, false);
    CHECK(messages.find("authorization.granted") == std::string::npos);
}

void blockedDuringHandover(ParkingSignals& signals, bool release) {
    CHECK(sample("S") == dp::Output{});
    auto out = sample("ZS", {.brake = 1});
    eventually([&] {
        out = sample("ZS", out);
        CHECK(out == (dp::Output{.brake = 1}));
        return messages.find("authorization.granted") != std::string::npos;
    });
    auto hold = [&](const char* keys) {
        for (int i = 0; i < 8; ++i) {
            Sleep(20);
            out = sample(keys, out);
            CHECK(out == (dp::Output{.brake = 1}));
        }
    };
    hold("ZS"); // Allow the grant to cross the pipe before blocking the scene.
    // The driver has not released the original brake. No tracking work is queued.
    const auto start = GetTickCount64();
    signals.blocked.set();
    eventually([&] {
        out = sample("ZS", out);
        CHECK(out == (dp::Output{.brake = 1}));
        auto prompt = hint();
        return prompt.find(L"遇阻等待") != std::wstring::npos &&
               prompt.find(L"松开行车制动后复核") != std::wstring::npos;
    });
    if (release) {
        auto wait = [&](std::wstring_view prompt) {
            eventually([&] {
                out = sample("Z", out);
                CHECK(out == (dp::Output{.brake = 1}));
                return hint().find(prompt) != std::wstring::npos;
            });
        };
        wait(L"遇阻等待");
        // Keep the obstruction visible through new observations after brake release.
        hold("Z");
        signals.blocked.set(false);
        wait(L"3 秒后继续");
        const auto displayed = GetTickCount64();
        int gear = 1;
        eventually([&] {
            if (out.down) --gear;
            out = sample("Z", out, gear);
            if (GetTickCount64() - displayed < 3000) CHECK(out == (dp::Output{.brake = 1}));
            return out.throttle > 0;
        });
        CHECK(gear == -1 && sample("X", out, gear) == dp::Output{});
        return;
    }
    while (!out.park && GetTickCount64() - start < 16000) {
        Sleep(20);
        out = sample("ZS", out);
        CHECK(out.brake == 1 && !out.throttle && !out.up && !out.down);
    }
    CHECK(out.park && GetTickCount64() - start >= 14900);
    CHECK(sample("ZS", out, 1, 0, true) == dp::Output{});
    CHECK(messages.find("attempt.finished BLOCKED_TIMEOUT") != std::string::npos);
    eventually([] { return hint().find(L"遇阻等待超时") != std::wstring::npos; });
}

dp::Output startReverse() {
    auto out = sample("Z", {}, -1);
    eventually([&] {
        out = sample("Z", out, -1);
        return out.throttle > 0;
    });
    return out;
}

void preload(const fs::path& root) {
    eventually([&] {
        CHECK(sample("") == dp::Output{});
        return readLogs(root, "core-").find("\"observation\"") != std::string::npos;
    });
    CHECK(readLogs(root, "core-").find("profile.loaded") == std::string::npos);
    trailerX = -10.2;
    eventually([&] {
        CHECK(sample("") == dp::Output{});
        return readLogs(root, "core-").find("profile.loaded") != std::string::npos;
    });
    CHECK(messages.find("authorization.granted") == std::string::npos);
    CHECK(readLogs(root, "core-").find("\"view\":1") == std::string::npos);
    auto out = startReverse();
    CHECK(sample("X", out, -1) == dp::Output{});
    eventually([&] {
        CHECK(sample("") == dp::Output{});
        return readLogs(root, "core-").find("profile.released") != std::string::npos;
    });
    auto log = readLogs(root, "core-");
    CHECK(log.find("profile.loaded") == log.rfind("profile.loaded"));
}

dp::Id observationIn(std::string_view row, std::string_view field) {
    const auto pos = row.find(field);
    CHECK(pos != row.npos);
    const auto end = row.data() + row.size();
    dp::Id value{};
    const auto [parsed, error] = std::from_chars(row.data() + pos + field.size(), end, value);
    CHECK(error == std::errc{} && parsed < end && value);
    return value;
}

void parkWithAstra(const fs::path& root, ParkingSignals& signals, std::string_view scenario,
                   const std::optional<fixture::LyonProbe>& probe) {
    signals.lyon.set();
    if (scenario == "parking_astra_adjacent") signals.alternateView.set();
    if (scenario == "parking_astra_unknown") signals.blocked.set();
    auto& plant = *lyon;
    auto tick = [&](std::string_view keys, dp::Output feedback) {
        return sample(keys.data(), feedback, plant.gear, plant.speed, plant.parked);
    };
    eventually([&] {
        CHECK(tick("", {}) == dp::Output{});
        return readLogs(root, "core-").find("self_check.passed") != std::string::npos;
    });
    const bool rejected = scenario == "parking_astra_reject";
    const bool unverified = scenario == "parking_astra_adjacent" || scenario == "parking_astra_unknown";
    const bool disconnect = scenario == "parking_astra_disconnect";
    const bool late = scenario == "parking_astra_late";
    const bool noMotion = rejected || unverified || disconnect || late;
    const bool recordedStage = scenario == "parking_astra_recorded_stage";
    const bool recorded = scenario == "parking_astra_recorded";
    const bool stressed = scenario == "parking_astra_saturation" || recorded || recordedStage;
    ImageSignal received{GetCurrentProcessId(), L"astra-received"};
    ImageSignal returnReply{GetCurrentProcessId(), L"astra-return"};
    const bool multi = scenario == "parking_astra_multi";
    const int side = scenario == "parking_astra_stage_left" ? 1 :
                     scenario == "parking_astra_stage_right" ? -1 : 0;
    const auto start = GetTickCount64();
    auto previous = start;
    auto out = tick("Z", {});
    CHECK(out.brake == 1);
    std::vector<int> directions;
    bool stoppedBetween{};
    double drift{};
    double minimum = INFINITY;
    dp::Scene safety;
    safety.vehicle = fixture::lyonVehicle;
    safety.yard = fixture::lyonSafetyYard(probe.has_value());
    if (rejected) safety.obstacles.push_back({{0,-20,0}, 21,.2});
    if (scenario == "parking_astra_narrow")
        safety.obstacles = {{{-2.5,-24,0}, .2,15}, {{2.5,-24,0}, .2,15}};
    while (messages.find("attempt.finished") == std::string::npos) {
        if (GetTickCount64() - start >= (probe ? 183000u : 55000u))
            throw std::runtime_error("native simulation did not terminate\n" + messages);
        Sleep(20);
        const auto now = GetTickCount64();
        const auto dt = double(now - previous) / 1000;
        if (noMotion) CHECK(!out.throttle && !out.steer && !out.up && !out.down && !out.park);
        plant.apply(out, dt);
        previous = now;
        if (side && directions.size() == 1 && plant.distance > 1.4 && plant.speed > .02) {
            // A small lateral slip during the first stop. It acts on both
            // bodies over elapsed plant steps and preserves the hitch.
            const auto lateral = std::min(.06 - drift, .45 * dt);
            drift += lateral;
            plant.rig.truck.x += side * lateral;
            plant.rig.trailer.x += side * lateral;
        }
        if (std::abs(plant.speed) <= .02) stoppedBetween = true;
        else if (directions.empty() || directions.back() != plant.gear) {
            CHECK(directions.empty() || stoppedBetween);
            directions.push_back(plant.gear);
            stoppedBetween = false;
        }
        const auto clearance = dp::clearance(safety, plant.rig);
        minimum = std::min(minimum, clearance);
        CHECK(clearance > 0);
        if (plant.distance > .10 && plant.inBay()) signals.allowed.set();
        if (late && received.visible()) {
            out = tick("X", out);
        } else out = tick("", out);
    }
    if (late) {
        // Let the real pipe publish the cleared attempt before the model responds.
        for (int i = 0; i < 5; ++i) {
            Sleep(20);
            const auto waiting = tick("", {});
            CHECK(waiting == dp::Output{});
        }
        returnReply.set();
        eventually([&] {
            CHECK(tick("", {}) == dp::Output{});
            return readLogs(root, "core-").find("SUPERSEDED") != std::string::npos;
        });
    }
    const bool modelHeld = (stressed || probe) && messages.find("attempt.finished ASTRA_STOP") != messages.npos;
    const bool recordedRefused = (recorded || probe) && modelHeld &&
        messages.find("authorization.granted") == messages.npos;
    const auto terminal = rejected || modelHeld ? "ASTRA_STOP" : disconnect ? "ASTRA_UNAVAILABLE" :
        late ? "EXIT" : scenario == "parking_astra_adjacent" ? "ASTRA_VIEW_UNAVAILABLE" :
        scenario == "parking_astra_unknown" ? "BLOCKED" : "COMPLETED";
    if (messages.find(std::string("attempt.finished ") + terminal) == std::string::npos)
        throw std::runtime_error(messages + "\n" + readLogs(root, "core-"));
    if (noMotion || recordedRefused) CHECK(plant.distance == 0 && messages.find("authorization.granted") == messages.npos);
    else {
        CHECK(plant.parked && std::abs(plant.speed) <= .02 && plant.distance > 1);
        CHECK(modelHeld || plant.inBay());
        CHECK(messages.find("authorization.granted") != messages.npos &&
              messages.find("authorization.granted") == messages.rfind("authorization.granted"));
        if (recordedStage) CHECK(modelHeld && directions == std::vector{1});
        else if (probe && probe->staged) {
            CHECK((directions == std::vector{1, -1} || (modelHeld && directions == std::vector{1})));
        } else if (multi) CHECK((directions == std::vector{1, -1, 1, -1}));
        else if (side || scenario == "parking_astra_shift") CHECK((directions == std::vector{1, -1}));
        else CHECK(directions == std::vector{-1});
        if (side) {
            CHECK(drift >= .04);
            CHECK(side > 0 ? plant.distance > 11 : plant.distance < 11);
        }
    }
    CHECK(out == dp::Output{});
    CHECK(messages.find("attempt.requested") != messages.npos &&
          messages.find("attempt.requested") == messages.rfind("attempt.requested"));
    const auto expectedCalls = unverified ? 0u : side || rejected || modelHeld ? 2u : 1u;
    auto logs = readLogs(root, "core-");
    unsigned calls{};
    for (size_t pos = 0; (pos = logs.find(R"("event":"astra.review")", pos)) != logs.npos; ++pos) ++calls;
    if (recorded && modelHeld) CHECK(calls == 2 || calls == 3);
    else if (probe) {
        CHECK(calls == (probe->staged ? 2u : 1u) + unsigned(modelHeld) ||
              (probe->staged && modelHeld && calls == 2));
        if (probe->staged && calls == 3)
            CHECK(logs.find(R"("reason_code":"STAGE_REACHED")") != logs.npos);
    } else CHECK(calls == expectedCalls);
    if (side || recordedStage) CHECK(logs.find(R"("reason_code":"STAGE_REACHED")") != logs.npos);
    if (scenario == "parking_astra_adjacent")
        CHECK(logs.find(R"("arc_reason":"multiple_outlines")") != logs.npos);
    if (rejected) CHECK(logs.find(R"("failed_action":2)") != logs.npos);
    if (stressed && modelHeld && !recorded && !recordedStage)
        CHECK(logs.find(R"("reason_code":"SATURATION")") != logs.npos);
    const auto& endpoint = plant.rig.trailer;
    const auto shifts = directions.empty() ? 0 : directions.size() - 1;
    const auto placement = probe ? std::format(R"(,"start_observation":{},"strategy":"{}")",
        probe->start.observation, probe->staged ? "staged" : "full") : std::string{};
    const auto result = std::format(
        R"({{"source":"native_transport_double","scenario":"{}","elapsed_ms":{},"requests":{},"shifts":{},"minimum_static_clearance_m":{},"distance_m":{},"final_error_m":{},"final_heading_error_rad":{},"terminal":"{}"{}}})",
        scenario, previous - start, calls, shifts, minimum, plant.distance,
        std::hypot(endpoint.x, endpoint.y), std::abs(dp::wrap(endpoint.angle - fixture::heading)), terminal, placement);
    std::ofstream rounds(root / "astra-rounds.jsonl");
    std::istringstream rows(logs);
    std::string row;
    dp::Id arrivedObservation{};
    while (std::getline(rows, row)) {
        const bool review = row.find(R"("event":"astra.review")") != row.npos;
        if (!review && row.find(R"("event":"astra.route")") == row.npos) continue;
        if (probe && probe->staged) {
            if (!review && row.find(R"("reason_code":"STAGE_REACHED")") != row.npos) {
                arrivedObservation = observationIn(row, R"("observation_id":)");
            } else if (review && arrivedObservation) {
                CHECK(observationIn(row, R"("request_observation":)") > arrivedObservation);
                arrivedObservation = 0;
            }
        }
        rounds << row << '\n';
    }
    CHECK(!arrivedObservation);
    rounds.close();
    CHECK(rounds.good());
    std::ofstream summary(root / "astra-summary.json");
    summary << result << '\n';
    summary.close();
    CHECK(summary.good());
    std::cout << result << '\n';
}

void park(ParkingSignals& signals, std::string_view scenario = "parking_complete") {
    bool recognize = scenario != "parking_unrecognized";
    bool early = scenario == "parking_early_prompt";
    bool lateFailure = scenario == "parking_post_contact" || scenario == "parking_lost_prompt";
    if (lateFailure) trailerX = -10.73;
    if (!recognize) trailerX = -10.8; // Inside the geometric tolerance.
    auto out = sample("Z");
    CHECK(out.brake == 1);
    int gear = 1;
    float speed{};
    bool parked{}, accepted{};
    auto deadline = GetTickCount64() + 9000;
    while (messages.find("attempt.finished") == std::string::npos) {
        CHECK(GetTickCount64() < deadline);
        Sleep(20);
        CHECK(!out.up && (!out.down || !speed));
        if (out.down) --gear;
        CHECK(!out.throttle || (gear == -1 && !parked));
        if (out.park) {
            CHECK((accepted || !recognize) && !speed && !parked);
            if (lateFailure) {
                if (scenario == "parking_lost_prompt") signals.allowed.set(false);
                else signals.contact.set();
            }
            parked = true;
        }
        speed = -std::max(0.f, -speed + .02f * (2 * out.throttle + .35f * speed - 3 * out.brake));
        trailerX += .02 * speed;
        if (recognize && trailerX <= (early ? -10.30 : -10.82) && !accepted) {
            accepted = true;
            signals.allowed.set();
        }
        if (early && messages.find("safety.brake_requested") != std::string::npos)
            CHECK(!out.throttle && !out.up && !out.down && out.brake == 1);
        out = sample("Z", out, gear, speed, parked);
    }
    CHECK(parked && !speed && out == dp::Output{});
    if (lateFailure || early) {
        if (early) CHECK(trailerX > -10.5); // Still over half a metre short of the target axle.
        CHECK(messages.find(scenario == "parking_post_contact" ? "attempt.finished CONTACT_RISK" :
                            "attempt.finished UNCONFIRMED") != std::string::npos);
        CHECK(messages.find("COMPLETED") == std::string::npos);
        if (scenario == "parking_lost_prompt" || early) {
            if (early) signals.allowed.set(false);
            messages.clear();
            trailerX = -10.2;
            CHECK(sample("") == dp::Output{});
            out = sample("Z");
            CHECK(out.brake == 1);
            eventually([&] {
                out = sample("Z", out);
                return messages.find("authorization.granted") != std::string::npos;
            });
            CHECK(sample("X", out) == dp::Output{});
        }
    } else if (recognize) {
        CHECK(accepted && messages.find("attempt.finished COMPLETED") != std::string::npos);
        CHECK(sample("", {}, gear, 0, true) == dp::Output{});
        CHECK(sample("Z", {}, gear, 0, true) == dp::Output{});
        CHECK(messages.find("attempt.finished ALREADY_ACCEPTED") != std::string::npos);
    } else {
        CHECK(trailerX < -10.90 && trailerX > -11.08);
        CHECK(messages.find("COMPLETED") == std::string::npos);
        CHECK(messages.find("attempt.finished NOT_RECOGNIZED") != std::string::npos);
    }
}

#include "parking_camera.hpp"
#include "parking_exit.hpp"

void stalePrompt(ParkingSignals& signals) {
    signals.allowed.set();
    auto out = sample("Z");
    eventually([&] {
        out = sample("Z", out);
        CHECK(!out.throttle && !out.up && !out.down && !out.park);
        return messages.find("attempt.finished") != std::string::npos;
    });
    CHECK(messages.find("attempt.finished OLD_PROMPT") != std::string::npos);
    CHECK(messages.find("authorization.granted") == std::string::npos);
    signals.allowed.set(false);
    CHECK(sample("") == dp::Output{});
    eventually([&] {
        out = sample("Z", out);
        return messages.find("authorization.granted") != std::string::npos;
    });
    CHECK(sample("X", out) == dp::Output{});
}

void exitOnIntrusion(ParkingSignals& signals, dp::Output out) {
    signals.intrusion.set();
    eventually([&] {
        out = sample("Z", out, -1);
        return out.brake == 1 && hint().find(L"遇阻等待") != std::wstring::npos;
    });
    CHECK(!out.throttle && sample("X", out, -1) == dp::Output{});
    signals.intrusion.set(false);
}

void interruptedView(ParkingSignals& signals, std::string_view scene) {
    auto out = startReverse();
    if (scene == "parking_intrusion") return exitOnIntrusion(signals, out);
    bool blocked = scene == "parking_blocked";
    if (blocked) signals.blocked.set();
    else if (scene == "parking_blind") signals.blind.set();
    else signals.contact.set();
    float speed = -.08f;
    eventually([&] {
        speed = std::min(0.f, speed + .06f * out.brake);
        trailerX += speed * .02;
        out = sample("Z", out, -1, speed);
        return blocked ? !speed && out.brake == 1 && hint().find(L"遇阻等待") != std::wstring::npos : out.park;
    });
    CHECK(!speed && out.brake == 1 && !out.throttle);
    if (blocked) {
        auto wait = [&](std::wstring_view text) {
            eventually([&] {
                out = sample("Z", out, -1);
                CHECK(!out.throttle && out.brake == 1 && !out.park);
                return hint().find(text) != std::wstring::npos;
            });
        };
        signals.blocked.set(false);
        wait(L"3 秒后继续");
        signals.paced.set();
        wait(L"2 秒后继续");
        signals.brief.set();
        wait(L"3 秒后继续");
        signals.paced.set(false);
        signals.blocked.set();
        wait(L"遇阻等待");
        auto clear = GetTickCount64();
        signals.blocked.set(false);
        wait(L"3 秒后继续");
        auto displayed = GetTickCount64();
        eventually([&] {
            out = sample("Z", out, -1);
            if (GetTickCount64() - displayed < 3000)
                CHECK(!out.throttle && out.brake == 1 && !out.up && !out.down && !out.park);
            return out.throttle > 0;
        });
        CHECK(GetTickCount64() - clear >= 3000);
        CHECK(GetTickCount64() - displayed >= 3000);
        CHECK(sample("X", out, -1) == dp::Output{});
        return;
    }
    CHECK(sample("Z", out, -1, 0, true) == dp::Output{});
    CHECK(messages.find(scene == "parking_blind" ? "attempt.finished VIEW_LOST" :
                        "attempt.finished CONTACT_RISK") != std::string::npos);
    CHECK(messages.find("COMPLETED") == std::string::npos);
}

int main(int argc, char** argv) try {
    CHECK(argc == 2);
    const std::string scenario = argv[1];
    const auto root = fs::absolute("host-" + scenario + "-" + std::to_string(GetCurrentProcessId()) +
                                   "-" + std::to_string(GetTickCount64()));
    fs::create_directories(root);
    if (scenario == "recover") {
        std::vector<wchar_t> history(32768);
        CHECK(GetEnvironmentVariableW(L"DOCKPILOT_TEST_HISTORY", history.data(), 32768));
        CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", history.data()));
    } else CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_PROBE", scenario == "probe" ? L"1" : L"0"));
    if (scenario == "unwritable" || scenario == "no_frames" || scenario == "parking_unwritable")
        std::ofstream(root / "DockPilot") << "blocked";
    wchar_t record[2]{};
    bool slowFrame = scenario == "parking_slow_frame" || scenario == "parking_slow_start";
    bool axleCheck = scenario == "parking_steerable" || scenario == "parking_unknown_axles";
    bool recording = scenario == "record" || scenario == "parking_record" || slowFrame || axleCheck ||
        scenario == "parking_slow_disk" || scenario == "parking_record_failure" || scenario == "parking_attempts" ||
        scenario == "parking_low_rate" || (scenario == "exercise" &&
        GetEnvironmentVariableW(L"DOCKPILOT_TEST_RECORD", record, 2) == 1 && record[0] == '1');
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_RECORD", recording ? L"1" : L"0"));
    auto plugin = root / "dockpilot.dll";
    parking = scenario.starts_with("parking_");
    astraParking = scenario.starts_with("parking_astra_");
    const auto probe = fixture::lyonProbe(scenario);
    if (astraParking) {
        const int angleSide = scenario == "parking_astra_oblique_left" ? 1 :
                              scenario == "parking_astra_oblique_right" ? -1 : 0;
        if (probe) lyon.emplace(fixture::LyonPlant::fromRecordedStart(probe->start));
        else if (scenario.starts_with("parking_astra_recorded"))
            lyon.emplace(fixture::LyonPlant::fromRecordedStart(lyonStarts.back()));
        else if (scenario == "parking_astra_saturation") lyon.emplace(11, .6, .10, .04);
        else lyon.emplace(5, angleSide * .15, angleSide * .03);
        fixture::lyonCalibration(root, scenario, probe.has_value());
    }
    bool simulatedView = parking && scenario != "parking_reject";
    if (scenario == "parking_catalog" || scenario == "parking_preload" || scenario == "parking_unwritable" ||
        scenario == "parking_record" || scenario == "parking_changed" || scenario == "parking_build") catalog(root, scenario);
    else if (simulatedView && !astraParking) calibrated(root / "DockPilot" / "profile");
    if (scenario == "parking_record_failure") std::ofstream(root / "DockPilot" / "recordings") << "blocked";
    if (scenario == "parking_unverified") simulatedView = false;
    bool partialPoll = scenario == "partial_input" || scenario == "restart_input";
    heavy = scenario == "trial_heavy";
    trial = scenario == "trial" || heavy;
    bool simulation = trial || parking || scenario == "takeover" || scenario == "exercise" ||
                      scenario == "duplicate" || scenario == "interruption" || partialPoll;
    fs::copy_file(simulation ? "simulated.dll" : "dockpilot.dll", plugin);
    bool faulty = scenario == "timeout" || scenario == "disconnect" || scenario == "version";
    CHECK(SetEnvironmentVariableA("PEER_FAULT", scenario.c_str()));
    if (scenario != "missing" && scenario != "no_frames" && scenario != "bindings")
        fs::copy_file(faulty || scenario == "duplicate" ? "peer.exe" :
                      simulatedView ? "parking-core.exe" : "dockpilot-core.exe",
                      root / "dockpilot-core.exe");
    HMODULE dll = LoadLibraryW(plugin.c_str());
    CHECK(dll);
    auto init = std::bit_cast<decltype(&scs_telemetry_init)>(GetProcAddress(dll, "scs_telemetry_init"));
    auto shutdown = std::bit_cast<decltype(&scs_telemetry_shutdown)>(GetProcAddress(dll, "scs_telemetry_shutdown"));
    auto inputInit = std::bit_cast<decltype(&scs_input_init)>(GetProcAddress(dll, "scs_input_init"));
    auto inputShutdown = std::bit_cast<decltype(&scs_input_shutdown)>(GetProcAddress(dll, "scs_input_shutdown"));
    CHECK(init && shutdown && inputInit && inputShutdown);
    scs_input_init_params_v100_t input{};
    input.common.game_id = "eut2";
    input.common.log = report;
    input.register_device = registerDevice;
    for (auto name : {"DOCKPILOT_START_KEY", "DOCKPILOT_EXIT_KEY", "DOCKPILOT_DRIVING_KEYS", "DOCKPILOT_BRAKE_KEYS"})
        SetEnvironmentVariableA(name, nullptr);
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_TEST_DRIVE", L"0"));
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_PARKING", L"0"));
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_INPUT_CHECK", L"0"));
    CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
    CHECK(!device.input_count);
    inputShutdown();
    if (scenario == "bindings") {
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_INPUT_CHECK", L"1"));
        for (auto mode : {L"DOCKPILOT_TEST_DRIVE", L"DOCKPILOT_PARKING"}) {
            CHECK(SetEnvironmentVariableW(mode, L"1"));
            CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_invalid_parameter);
            CHECK(!device.input_count);
            CHECK(SetEnvironmentVariableW(mode, L"0"));
        }
        fs::create_directories(root / "DockPilot");
        auto plan = root / "DockPilot" / "trial.txt";
        std::ofstream(plan) << "M4 7 1 1 5428.5 -22408 25932 -.25 5 1 .3 .12 .2 15 1 0";
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_invalid_parameter);
        CHECK(!device.input_count);
        fs::remove(plan);
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
        CHECK(device.input_count == 6);
        scs_input_event_t event{};
        for (unsigned i = 0; i < 2; ++i) {
            event.value_float.value = 1;
            CHECK(device.input_event_callback(&event, i ? 0 : SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame,
                                              device.callback_context) == SCS_RESULT_ok);
            CHECK(event.input_index == i && event.value_float.value == 0);
        }
        CHECK(messages.find("six neutral inputs") == std::string::npos);
        device.input_active_callback(0, device.callback_context);
        device.input_active_callback(1, device.callback_context);
        CHECK(poll() == dp::Output{});
        CHECK(poll() == dp::Output{});
        CHECK(messages.find("six neutral inputs") != std::string::npos);
        CHECK(messages.find("six neutral inputs") == messages.rfind("six neutral inputs"));
        inputShutdown();
        device = {};
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_INPUT_CHECK", L"0"));
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_TEST_DRIVE", L"1"));
        for (auto invalid : {L"", L"221", L"83", L"65", L"160", L"999", L"91,92", L"bad"}) {
            CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", invalid));
            CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_invalid_parameter);
            CHECK(!device.input_count);
        }
        CHECK(messages.find("INVALID_BINDINGS") != std::string::npos);
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", L"90"));
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
        CHECK(device.input_count == 6);
        CHECK(poll() == dp::Output{}); // Input SDK can load before telemetry.
        inputShutdown();
        FreeLibrary(dll);
        return 0;
    }
    scs_telemetry_init_params_v101_t params{};
    params.common.game_id = "eut2";
    params.common.log = report;
    params.common.game_version = SCS_MAKE_VERSION(1, 2);
    params.register_for_event = subscribe;
    params.register_for_channel = channel;
    params.unregister_from_event = unsubscribe;
    CHECK(init(0, &params) == SCS_RESULT_unsupported);
    if (scenario == "telemetry") {
        rejectFrameEnd = true;
        CHECK(init(SCS_TELEMETRY_VERSION_CURRENT, &params) == SCS_RESULT_generic_error);
        CHECK(!frame && events.empty());
        rejectFrameEnd = false;
    }
    auto start = [&] { CHECK(init(SCS_TELEMETRY_VERSION_CURRENT, &params) == SCS_RESULT_ok); };
    start();
    CHECK(init(SCS_TELEMETRY_VERSION_CURRENT, &params) == SCS_RESULT_already_registered);
    if (scenario == "no_frames") {
        Sleep(3000);
        frame(SCS_TELEMETRY_EVENT_frame_start, nullptr, nullptr);
        CHECK(messages.find("RESTART_LIMIT") != std::string::npos);
        CHECK(messages.find("START_FAILED") != std::string::npos);
        CHECK(messages.find("DIAGNOSTICS_LIMITED") != std::string::npos);
        shutdown();
        FreeLibrary(dll);
        return 0;
    }
    if (scenario == "missing") {
        expect("START_FAILED");
        CHECK(children().empty());
        shutdown();
        FreeLibrary(dll);
        return 0;
    }
    if (scenario == "version") {
        expect("VERSION_MISMATCH");
        shutdown();
        FreeLibrary(dll);
        return 0;
    }
    expect("STANDBY");
    CHECK(children().size() == 1);
    if (trial) {
        fs::create_directories(root / "DockPilot");
        std::ofstream(root / "DockPilot/trial.txt") << "M4 7 1 1 " << (heavy ? 10000. : 5428.5)
            << " -22408 25932 -.25 5 1 .3 .12 .2 15 1 0";
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", L"90"));
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
        CHECK(device.input_count == 6);
        drive();
        trailerX = -22408;
        missingWheel = true;
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z") == dp::Output{});
        CHECK(messages.find("WHEEL_MISSING") != std::string::npos);
        CHECK(messages.find("authorization.granted") == std::string::npos);
        eventually([&] {
            CHECK(sample("") == dp::Output{});
            const auto recordings = root / "DockPilot/recordings";
            return readLogs(root, "core-").find("WHEEL_MISSING") != std::string::npos &&
                fs::exists(recordings) && !fs::is_empty(recordings);
        });
        missingWheel = false;
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z") == dp::Output{}); // Correct vehicle alone cannot identify the save.
        CHECK(messages.find("SAVE_NOT_VERIFIED") != std::string::npos);
        auto run = fs::directory_iterator(root / "DockPilot/logs")->path().filename().string();
        auto verify = [&](dp::Id instance) {
            std::ofstream(root / "DockPilot/trial.ready") << run << " 7 1 1 1 " << instance;
        };
        verify(1); // Same game, job and epoch, but a previous plugin/core session.
        Sleep(500);
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z") == dp::Output{});
        for (auto& file : fs::directory_iterator(root / "DockPilot/logs" / run)) {
            auto name = file.path().filename().string();
            if (name.starts_with("core-")) verify(std::stoull(name.substr(5)));
        }
        Sleep(500);
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z", {.steer = .95f}) == dp::Output{});
        CHECK(messages.find("STEER_LIMIT") != std::string::npos);
        CHECK(sample("") == dp::Output{});
        auto out = sample("Z");
        CHECK(out.brake == 1);
        int gear = 1;
        float speed = 0;
        bool left{}, right{}, centered{}, reverse{}, parked{};
        for (int i = 0; i < 900 && !parked; ++i) {
            Sleep(20);
            trailerX += speed * .02;
            out = sample("", out, gear, speed);
            if (out.down) {
                CHECK(!speed && out.brake);
                --gear;
            }
            if (out.throttle) {
                CHECK(!out.brake && gear && std::abs(out.steer) <= .12f);
                speed = gear * std::min(.27f, std::abs(speed) + .03f);
                if (gear < 0) reverse = true;
            }
            left |= out.steer > .05f;
            right |= out.steer < -.05f;
            centered |= left && !out.steer && !out.brake && speed > 0;
            if (out.brake) speed = std::copysign(std::max(0.f, std::abs(speed) - (heavy ? .025f : .035f)), speed);
            if (out.park) {
                CHECK(!speed && reverse && left && right && centered);
                parked = true;
            }
        }
        CHECK(parked);
        CHECK(sample("", out, gear, 0, true) == dp::Output{});
        CHECK(sample("", {}, gear, 0, true) == dp::Output{});
        CHECK(messages.find("TRIAL_COMPLETE") != std::string::npos);
        trailerX = -22408;
        CHECK(sample("") == dp::Output{});
        auto restart = sample("Z");
        CHECK(restart.brake == 1);
        eventually([&] {
            restart = sample("", restart);
            return restart.throttle > 0;
        });
        trailerX += 4.1;
        CHECK(sample("", restart, 1, .25f).brake == 1);
        CHECK(messages.find("NO_CLEARANCE") != std::string::npos);
        CHECK(sample("A") == dp::Output{});
        CHECK(messages.find("takeover.player") != std::string::npos);
        trailerX = -22408;
        CHECK(sample("") == dp::Output{});
        restart = sample("Z");
        eventually([&] {
            restart = sample("", restart);
            return restart.throttle > 0;
        });
        missingWheel = true;
        CHECK(sample("", restart, 1, .25f).brake == 1);
        CHECK(sample("A") == dp::Output{});
        missingWheel = false;
        CHECK(sample("") == dp::Output{});
        restart = sample("Z");
        eventually([&] {
            restart = sample("", restart);
            return restart.throttle > 0;
        });
        if (heavy) {
            Sleep(180);
            CHECK(poll().brake == 1);
            CHECK(sample("A") == dp::Output{});
            CHECK(sample("") == dp::Output{});
            restart = sample("Z");
            eventually([&] {
                restart = sample("", restart);
                return restart.throttle > 0;
            });
            auto pid = children().at(0);
            HANDLE coreProcess = OpenProcess(PROCESS_TERMINATE, FALSE, pid);
            CHECK(coreProcess && TerminateProcess(coreProcess, 42));
            CloseHandle(coreProcess);
            eventually([&] {
                restart = sample("", restart, 1, .25f);
                return restart.brake == 1;
            });
            CHECK(sample("A") == dp::Output{});
            expect("STANDBY");
            CHECK(sample("") == dp::Output{});
            CHECK(sample("Z") == dp::Output{});
            dp::Id peer{};
            for (auto& file : fs::directory_iterator(root / "DockPilot/logs" / run)) {
                auto name = file.path().filename().string();
                if (name.starts_with("core-")) peer = std::max(peer, std::stoull(name.substr(5)));
            }
            verify(peer);
            Sleep(500);
            CHECK(sample("") == dp::Output{});
            restart = sample("Z");
            eventually([&] {
                restart = sample("", restart);
                return restart.throttle > 0;
            });
        }
        emit(SCS_TELEMETRY_EVENT_paused);
        emit(SCS_TELEMETRY_EVENT_started);
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z") == dp::Output{});
        eventually([&] { return readLogs(root, "core-").find("trial.recording") != std::string::npos; });
        CHECK(!fs::is_empty(root / "DockPilot/recordings"));
        fs::remove(root / "DockPilot/trial.txt");
        fs::remove(root / "DockPilot/trial.ready");
        Sleep(1300);
        const auto closed = readLogs(root, "core-").rfind("trial.preflight");
        for (int i = 0; i < 12; ++i) {
            CHECK(sample("") == dp::Output{});
            Sleep(35);
        }
        CHECK(readLogs(root, "core-").rfind("trial.preflight") == closed);
        inputShutdown();
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        std::cout << root.filename().string() << "\n";
        return 0;
    }
    if (parking) {
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_PARKING", L"1"));
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", L"90"));
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_EXIT_KEY", L"88"));
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
        CHECK(device.input_count == 8);
        drive(scenario);
        if (scenario == "parking_preload") trailerX = 900;
        CHECK(sample("") == dp::Output{});
        if (simulatedView && scenario != "parking_build") {
            ParkingSignals signals{GetCurrentProcessId()};
            if (scenario == "parking_camera") signals.alternateView.set();
            if (astraParking) {
                try { parkWithAstra(root, signals, scenario, probe); }
                catch (const std::exception&) {
                    std::ofstream(root / "astra-failure.txt") << scenario << '\n' << messages;
                    throw;
                }
            } else if (slowFrame) {
                // Queue a gap either before the first post-request sample or between two later samples.
                signals.slowFrame.set();
                eventually([&] {
                    CHECK(sample("S") == dp::Output{});
                    return !signals.slowFrame.visible();
                });
                auto out = sample("ZS", {.brake = 1});
                if (scenario == "parking_slow_frame") out = sample("ZS", out);
                CHECK(out == (dp::Output{.brake = 1}));
                Sleep(75);
                eventually([&] {
                    out = sample("ZS", out);
                    CHECK(out == (dp::Output{.brake = 1}));
                    return messages.find("authorization.granted") != std::string::npos;
                });
                CHECK(sample("X", out) == dp::Output{});
                CHECK(messages.find("takeover.player EXIT") != std::string::npos);
            } else if (axleCheck) {
                const std::string reason = scenario == "parking_steerable" ? "STEERABLE_TRAILER" : "UNKNOWN_TRAILER_AXLES";
                eventually([&] {
                    CHECK(sample("") == dp::Output{});
                    return readLogs(root, "core-").find("\"trailer_wheels\":6") != std::string::npos;
                });
                CHECK(sample("Z") == dp::Output{});
                eventually([&] {
                    CHECK(sample("Z") == dp::Output{});
                    return messages.find("attempt.finished " + reason) != std::string::npos;
                });
                CHECK(messages.find("authorization.granted") == std::string::npos);
            } else if (scenario == "parking_attempts") {
                exitOnIntrusion(signals, startReverse());
                trailerX = -10;
                for (int i = 0; i < 6; ++i) {
                    Sleep(20);
                    CHECK(sample("") == dp::Output{});
                }
                // The capture queue still contains images from manual driving.
                signals.delayed.set();
                auto out = sample("Z", {}, -1);
                for (int i = 0; i < 3; ++i) {
                    Sleep(20);
                    out = sample("Z", out, -1);
                }
                signals.delayed.set(false);
                eventually([&] {
                    out = sample("Z", out, -1);
                    return out.throttle > 0;
                });
                CHECK(sample("X", out, -1) == dp::Output{});
            } else if (scenario == "parking_record_failure") {
                exitOnIntrusion(signals, startReverse());
            } else if (scenario == "parking_slow_disk") {
                auto out = startReverse();
                ImageSignal slowDisk{children().at(0), L"slow-disk"};
                slowDisk.set();
                eventually([&] {
                    out = sample("Z", out, -1);
                    CHECK(out.throttle && !out.brake);
                    return readLogs(root, "core-").find("recording.sampled") != std::string::npos;
                });
                slowDisk.set(false);
                for (int i = 0; i < 10; ++i) {
                    Sleep(20);
                    out = sample("Z", out, -1);
                    CHECK(out.throttle && !out.brake);
                }
                exitOnIntrusion(signals, out);
            } else if (scenario == "parking_record" || scenario == "parking_low_rate" || scenario == "parking_changed") {
                auto out = startReverse();
                if (scenario == "parking_changed") {
                    // Same job and bay number but a different depot with identical local coordinates.
                    trailerX += 400;
                    eventually([&] {
                        out = sample("Z", out, -1);
                        return out.brake == 1 && messages.find("authorization.revoked TARGET_CHANGED") != std::string::npos;
                    });
                    CHECK(!out.throttle && sample("X", out, -1) == dp::Output{});
                } else if (scenario == "parking_low_rate") {
                    // Low frame rate with input callbacks still inside the 160 ms deadline.
                    signals.blocked.set();
                    Sleep(100);
                    out = sample("Z", out, -1, -.1f);
                    CHECK(out.brake == 1 && !out.throttle);
                    Sleep(100);
                    CHECK(sample("X", out, -1, -.1f) == dp::Output{});
                    CHECK(messages.find("takeover.player EXIT") != std::string::npos);
                    CHECK(readLogs(root, "core-").find("recording.suspended") != std::string::npos);
                } else {
                    exitOnIntrusion(signals, out);
                    trailerX += 400;
                    eventually([&] {
                        CHECK(sample("") == dp::Output{});
                        return readLogs(root, "core-").find("\"world_version\":1,") != std::string::npos;
                    });
                }
            } else if (scenario == "parking_preload") preload(root);
            else if (scenario == "parking_camera") camera(signals);
            else if (scenario == "parking_handover_timeout" || scenario == "parking_handover_resume")
                blockedDuringHandover(signals, scenario == "parking_handover_resume");
            else if (scenario == "parking_preconditions") rejectedStarts();
            else if (scenario == "parking_old") stalePrompt(signals);
            else if (scenario == "parking_blind" || scenario == "parking_blocked" ||
                     scenario == "parking_contact" || scenario == "parking_intrusion")
                interruptedView(signals, scenario);
            else if (scenario == "parking_exit" || scenario == "parking_lost")
                exitParking(root, signals, scenario == "parking_lost");
            else park(signals, scenario);
            if (scenario == "parking_unwritable")
                CHECK(messages.find("DIAGNOSTICS_LIMITED") != std::string::npos);
            inputShutdown();
            shutdown();
            FreeLibrary(dll);
            eventually([] { return children().empty(); });
            std::cout << root.filename().string() << "\n";
            return 0;
        }
        auto out = sample("Z");
        const std::string reason = scenario == "parking_reject" ? "INVALID_PROFILE" :
            scenario == "parking_build" ? "UNSUPPORTED_BUILD" : "UNSUPPORTED";
        eventually([&] {
            out = sample("Z", out);
            CHECK(!out.throttle && !out.steer && !out.park && !out.up && !out.down);
            return messages.find("attempt.finished " + reason) != std::string::npos;
        });
        CHECK(out == dp::Output{});
        CHECK(messages.find("authorization.granted") == std::string::npos);
        CHECK(messages.find("attempt.requested") == messages.rfind("attempt.requested"));
        inputShutdown();
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        CHECK(readLogs(root, "core-").find(reason) != std::string::npos);
        return 0;
    }
    if (simulation) {
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_TEST_DRIVE", L"1"));
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", L"83"));
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_invalid_parameter);
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_START_KEY", L"90")); // Z
        CHECK(SetEnvironmentVariableW(L"DOCKPILOT_EXIT_KEY", L"88")); // X
        CHECK(inputInit(SCS_INPUT_VERSION_CURRENT, &input) == SCS_RESULT_ok);
        eventually([&] {
            auto evidence = readLogs(root, "plugin-");
            return evidence.find("bindings.checked") != evidence.rfind("bindings.checked") &&
                   evidence.find("INVALID_BINDINGS") != std::string::npos;
        });
        emit(SCS_TELEMETRY_EVENT_started);
        if (scenario != "takeover") {
            if (scenario == "exercise") exercise();
            else if (partialPoll) partialInput(scenario == "restart_input");
            else interruption(root, scenario == "duplicate");
            inputShutdown();
            shutdown();
            FreeLibrary(dll);
            eventually([] { return children().empty(); });
            std::cout << root.filename().string() << "\n";
            return 0;
        }
        CHECK(sample("Z") == dp::Output{});
        CHECK(sample("") == dp::Output{});
        CHECK(sample("Z").brake == 1);
        CHECK(device.input_active_callback);
        device.input_active_callback(0, device.callback_context);
        device.input_active_callback(1, device.callback_context);
        CHECK(sample("Z") == dp::Output{});
        CHECK(sample("") == dp::Output{});
        CHECK(sample("ZS") == dp::Output{}); // The brake was not held before starting.
        CHECK(sample("S") == dp::Output{});
        CHECK(sample("ZS").brake == 1);
        CHECK(sample("ZS").brake == 1);
        CHECK(sample("X") == dp::Output{});
        CHECK(sample("Z").brake == 1);
        messages.clear();
        emit(SCS_TELEMETRY_EVENT_paused);
        CHECK(messages.find("TAKE OVER NOW") != std::string::npos);
        CHECK(poll() == dp::Output{});
        emit(SCS_TELEMETRY_EVENT_started);
        CHECK(sample("Z") == dp::Output{});
        auto lost = pullAway();
        messages.clear();
        scs_input_event_t partial{};
        CHECK(device.input_event_callback(&partial, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame,
                                          device.callback_context) == SCS_RESULT_ok);
        CHECK(partial.input_index == 0 && partial.value_float.value > 0);
        for (int i = 0; i < 10; ++i) {
            Sleep(20);
            telemetry(lost, 1, .5f, false);
        }
        CHECK(messages.find("TAKE OVER NOW - stop unconfirmed INPUT_TIMEOUT") != std::string::npos);
        CHECK(device.input_event_callback(&partial, 0, device.callback_context) == SCS_RESULT_ok);
        CHECK(partial.input_index == 0 && !partial.value_float.value);
        CHECK(poll() == dp::Output{});
        CHECK(sample("Z") == dp::Output{});
        midFrameHandover();
        midFrameInterruption(false);
        midFrameInterruption(true);
        midFrameInterruption(false, true);
        const std::pair<const char*, const char*> actions[]{
            {"A", "STEERING"}, {"D", "STEERING"}, {"W", "THROTTLE"}, {"\x10", "SHIFT"},
            {" ", "PARK"}, {"S", "BRAKE"}, {"X", "EXIT"}
        };
        for (auto [key, action] : actions) {
            auto out = pullAway();
            messages.clear();
            CHECK(sample(key, out, 1, .5f) == dp::Output{});
            CHECK(messages.find(std::string("takeover.player ") + action) != std::string::npos);
            CHECK(sample("", {}, 1, .5f) == dp::Output{});
        }
        auto moving = pullAway();
        CHECK(sample("-", moving, 1, .5f).brake == 1);
        CHECK(sample("X", {}, 1, .5f) == dp::Output{});
        inputShutdown();
    }
    if (scenario == "record") {
        drive();
        eventually([&] { return readLogs(root, "core-").find("observation_id") != std::string::npos; });
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        eventually([&] { return readLogs(root, "plugin-").find("plugin.stopped") != std::string::npos; });
        std::cout << root.filename().string() << "\n";
        return 0;
    }
    if (scenario == "telemetry") {
        drive();
        eventually([&] {
            return readLogs(root, "core-").find("\"speed_mps\":-2.5") != std::string::npos;
        });
        auto log = readLogs(root, "core-");
        CHECK(log.find("\"sim_time\":42000") != std::string::npos);
        CHECK(log.find("\"connected\":true") != std::string::npos);
        CHECK(log.find("\"gear\":-1") != std::string::npos);
        CHECK(log.find("\"steering\":0.25") != std::string::npos);
        CHECK(log.find("\"brake\":0.25") != std::string::npos);
        CHECK(log.find("\"parking_brake\":true") != std::string::npos);
        CHECK(log.find("\"job_id\":1") != std::string::npos);
        CHECK(log.find("\"observation_id\":1") != std::string::npos);
        CHECK(log.find("\"truck_y_m\":-21.5") != std::string::npos);
        CHECK(log.find("\"wheelbase_m\":3.5") != std::string::npos);
        CHECK(log.find("\"hitch_m\":0.5") != std::string::npos);
        CHECK(log.find("\"drawbar_m\":8") != std::string::npos);
        CHECK(log.find("\"cargo_kg\":14500") != std::string::npos);
        CHECK(log.find("\"articulation_rad\":0") != std::string::npos);
        CHECK(log.find("\"visual_reason\":\"no_frame\"") != std::string::npos);
        CHECK(!fs::exists(root / "DockPilot" / "recordings"));
    }
    if (scenario == "recover") {
        // Allow the asynchronous writer to drain after the startup scan.
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        return 0;
    }
    if (scenario == "quit") {
        std::cout << children().front() << std::endl;
        ExitProcess(0); // No shutdown callback or grace period.
    }
    if (scenario == "unwritable") {
        expect("DIAGNOSTICS_LIMITED");
        CHECK(fs::remove(root / "DockPilot"));
        expect("DIAGNOSTICS_RESTORED");
    }
    if (scenario == "probe") {
        expect("M1_DISABLED");
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        std::string pluginLog, coreLog;
        eventually([&] {
            pluginLog = readLogs(root, "plugin-");
            coreLog = readLogs(root, "core-");
            return pluginLog.find("plugin.stopped") != std::string::npos &&
                   coreLog.find("core.stopped") != std::string::npos;
        });
        CHECK(pluginLog.find("attempt.requested") != std::string::npos);
        CHECK(pluginLog.find("attempt.finished") == pluginLog.rfind("attempt.finished"));
        CHECK(pluginLog.find("attempt.finished") != std::string::npos);
        CHECK(coreLog.find("attempt.rejected") != std::string::npos);
        CHECK(coreLog.find("self_check.passed") != std::string::npos);
        auto id = [](const std::string& text) {
            auto pos = text.find("\"attempt_id\":", text.find("\"attempt_id\":null") + 1);
            while (pos != std::string::npos && text[pos + 13] == 'n')
                pos = text.find("\"attempt_id\":", pos + 1);
            CHECK(pos != std::string::npos);
            return std::stoull(text.substr(pos + 13));
        };
        CHECK(id(pluginLog) > 0 && id(pluginLog) == id(coreLog));
        std::cout << root.filename().string() << "\n";
        CHECK((pluginLog + coreLog).find("authorization_id") == std::string::npos);
        return 0;
    }
    if (faulty) {
        expect(scenario == "timeout" ? "HEARTBEAT_TIMEOUT" : "PIPE_LOST");
        shutdown();
        FreeLibrary(dll);
        eventually([] { return children().empty(); });
        return 0;
    }
    if (scenario == "crash") {
        for (int i = 0; i < 4; ++i) {
            auto pid = children().at(0);
            eventually([&] {
                int count = 0;
                for (auto& file : fs::recursive_directory_iterator(root / "DockPilot" / "logs"))
                    if (file.path().filename().string().starts_with("core-")) ++count;
                return count == i + 1;
            });
            HANDLE process = OpenProcess(PROCESS_TERMINATE, FALSE, pid);
            CHECK(process && TerminateProcess(process, 42));
            CloseHandle(process);
            expect("CORE_EXITED");
            if (i < 3) {
                expect("STANDBY");
                CHECK(children().size() == 1 && children()[0] != pid);
            }
        }
        expect("RESTART_LIMIT");
        std::string evidence;
        eventually([&] {
            evidence = readLogs(root, "plugin-");
            return evidence.find("RESTART_LIMIT") != std::string::npos;
        });
        CHECK(evidence.find("\"exit_code\":42") != std::string::npos);
        CHECK(evidence.find("\"last_message_seq\":") != std::string::npos);
        int instances = 0;
        for (auto& file : fs::recursive_directory_iterator(root / "DockPilot" / "logs")) {
            auto name = file.path().filename().string();
            if (!name.starts_with("core-")) continue;
            CHECK(evidence.find("\"peer_instance_id\":\"" + name.substr(5, name.find('-', 5) - 5) + "\"")
                  != std::string::npos);
            ++instances;
        }
        CHECK(instances == 4);
        CHECK(children().empty());
    }
    shutdown();
    CHECK(!frame);
    start();
    expect("STANDBY");
    CHECK(children().size() == 1);
    shutdown();
    shutdown();
    FreeLibrary(dll);
    eventually([] { return children().empty(); });
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << "\n" << messages;
    return 1;
}
