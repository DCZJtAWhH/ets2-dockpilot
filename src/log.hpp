#pragma once
#include "link.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <format>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace dp {
using Write = std::function<bool(std::string_view)>;
inline bool enabled(const wchar_t* name) {
    wchar_t flag[2]{};
    return GetEnvironmentVariableW(name, flag, 2) == 1 && flag[0] == '1';
}

inline Id monoUs() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

struct Connection {
    Id peer{}, lastSeq{};
    std::optional<DWORD> exitCode{};
    std::string fields() const {
        return std::format(R"("peer_instance_id":{},"last_message_seq":{},"exit_code":{})",
            peer ? std::format("\"{}\"", peer) : "null", peer ? std::to_string(lastSeq) : "null",
            exitCode ? std::to_string(*exitCode) : "null");
    }
};

struct ObservationData {
    std::string fields;
    std::optional<Id> simulation;
    Id recording{};
};

struct ControlData {
    Id authorization{}, command{};
    Output output{};
    Telemetry sample{};
    Command request{};
    bool detailed{true};
    std::string fields() const {
        auto value = [](bool known, auto v) { return known ? std::format("{}", v) : "null"; };
        const auto& t = sample;
        auto result = std::format(R"(,"authorization_id":{},"command_id":{},"captured_us":{})",
            value(authorization, authorization), value(command, command), value(t.captured, t.captured));
        if (request.status.phase != Phase::idle)
            result += std::format(R"(,"phase_id":{},"resume_seconds":{},"view":{},"requested_view":{})",
                unsigned(request.status.phase), value(request.status.seconds, request.status.seconds),
                value(request.status.view, request.status.view),
                value(request.status.requestedView, request.status.requestedView));
        if (request.status.firstAcceptance)
            result += std::format(R"(,"first_acceptance_us":{})", request.status.firstAcceptance);
        if (!detailed || !t.captured) return result;
        result += std::format(R"(,"connected":{})", value(t.has(coupling), !!t.connected));
        result += std::format(
            R"(,"speed_mps":{},"gear":{})"
            R"(,"steering":{},"brake":{},"throttle":{},"parking_brake":{})"
            R"(,"target_steering":{},"target_throttle":{},"target_brake":{},"up":{},"down":{},"park":{})",
            value(t.has(speed), t.speedMps), value(t.has(gear), t.engineGear), value(t.has(steering), t.steer),
            value(t.has(brake), t.serviceBrake), value(t.has(throttle), t.accelerator),
            value(t.has(parkingBrake), !!t.parked), output.steer, output.throttle, output.brake,
            output.up, output.down, output.park);
        if (request.seq)
            result += std::format(R"(,"direction":{},"stop":{},"issued_us":{},"expires_us":{})",
                request.direction, request.stop, request.issued, request.expires);
        return result;
    }
};

struct Row {
    std::string process, instance, event, reason, utc;
    Id seq, mono, attempt, dropped, failures, peak;
    Connection connection{};
    std::string modVersion{}, gameBuild{};
    Id protocol{}, gameSdk{};

    ObservationData observation{};
    bool control{};
    bool accepted{}, parked{}, promptConflict{}, clear{}, moving{};
    Id authorization{}, captured{}, frame{};
    std::optional<Id> reportedAcceptance{};
    bool invalidAcceptance{};
    struct Target {
        Id job{}, world{}, bay{}, depot{}, rig{};
        bool operator==(const Target&) const = default;
    } target;
    bool warning() const {
        return !reason.empty() && reason != "COMPLETED" && reason != "ALIGNED" &&
               reason != "RESUMING" && reason != "SUPERSEDED" && reason != "REVOKED";
    }
    std::string encode(std::string_view run) const {
        auto optionalText = [](const std::string& text) {
            return text.empty() ? "null" : std::format("\"{}\"", text);
        };
        auto& [fields, simulation, recording] = observation;
        bool m2 = event.starts_with("observation") || event == "profile.invalid" || event == "recording.failed";
        return std::format(
            R"({{"schema_version":1,"run_id":"{}","process":"{}","instance_id":"{}","seq":{},)"
            R"("mod_version":{},"protocol_version":{},"game_sdk_version":{},"game_build":{},)"
            R"("utc":"{}","mono_us":{},"sim_time":{},"attempt_id":{},"recording_id":{},"level":"{}",)"
            R"("module":"runtime","event":"{}","stage":"{}","reason_code":"{}",)"
            R"("data":{{"dropped":{},"queue_peak":{},"write_failures":{},{}{}}}}})" "\n",
            run, process, instance, seq, optionalText(modVersion), protocol ? std::to_string(protocol) : "null",
            gameSdk ? std::to_string(gameSdk) : "null", optionalText(gameBuild),
            utc, mono, simulation ? std::to_string(*simulation) : "null", attempt ? std::to_string(attempt) : "null",
            recording ? std::to_string(recording) : "null", warning() ? "warning" : "info",
            event, event == "maneuver" ? "M5" : control ? "M3" : m2 ? "M2" : "M1",
            reason, dropped, peak, failures, connection.fields(), fields);
    }
};

// Executed only by plugin workers. The SDK version is separate
// from the product version stored in the host executable.
inline std::string gameVersion() {
    std::vector<wchar_t> exe(32768);
    if (!GetModuleFileNameW(nullptr, exe.data(), 32768)) return {};
    DWORD unused{};
    auto bytes = GetFileVersionInfoSizeW(exe.data(), &unused);
    if (!bytes) return {};
    std::vector<char> info(bytes);
    void* block{};
    UINT size{};
    if (!GetFileVersionInfoW(exe.data(), 0, bytes, info.data()) ||
        !VerQueryValueW(info.data(), L"\\", &block, &size) || size < sizeof(VS_FIXEDFILEINFO)) return {};
    auto& version = *static_cast<VS_FIXEDFILEINFO*>(block);
    return std::format("{}.{}.{}.{}", HIWORD(version.dwProductVersionMS), LOWORD(version.dwProductVersionMS),
                       HIWORD(version.dwProductVersionLS), LOWORD(version.dwProductVersionLS));
}

struct Source {
    Id run, instance;
    const char* process;
    Id gameSdk{};
};

class Log {
    struct Event {
        const char* name;
        std::string reason;
        Id seq, attempt;
        Connection connection;
        ObservationData observation;
        std::optional<ControlData> control;
        Id mono = monoUs();
        SYSTEMTIME utc{};
    };
    Write write;
    Source source;
    std::mutex mutex;
    std::condition_variable changed;
    std::deque<Event> queue;
    bool stopping{};
    Id seq{}, dropped{}, peak{};
    Id failures{};
    std::atomic<bool> limited{};
    const bool recording = enabled(L"DOCKPILOT_RECORD");
    std::array<Id, 3> nextDetail{};
    Id protectionUntil{};
    std::thread writer;

    std::string encode(const Event& e, Id lost, Id high) const {
        const auto& t = e.utc;
        auto utc = std::format("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:03}Z", t.wYear, t.wMonth,
                               t.wDay, t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
        static const auto build = source.gameSdk ? gameVersion() : std::string{};
        Row row{source.process, std::to_string(source.instance), e.name, e.reason, utc, e.seq, e.mono, e.attempt,
                lost, failures, high, e.connection, DOCKPILOT_VERSION, build, Message{}.version, source.gameSdk};
        row.observation = e.observation;
        if (e.control) {
            row.control = true;
            row.observation.fields = e.control->fields();
            if (e.control->sample.captured) row.observation.simulation = e.control->sample.sim;
        }
        if (row.event == "attempt.requested") {
            row.observation.fields += std::format(R"(,"debug_recording":{})", recording);
            if (e.control && e.control->sample.job)
                row.observation.fields += std::format(R"(,"job_id":{})", e.control->sample.job);
        }
        return row.encode(std::to_string(source.run));
    }

    void drain() {
        std::unique_lock lock(mutex);
        for (;;) {
            changed.wait(lock, [&] { return stopping || !queue.empty(); });
            if (queue.empty()) return;
            auto item = std::move(queue.front());
            queue.pop_front();
            auto lost = dropped, high = peak;
            for (;;) {
                bool lastTry = stopping;
                lock.unlock();
                try {
                    limited = !write(encode(item, lost, high));
                } catch (...) {
                    limited = true;
                }
                lock.lock();
                if (!limited) break;
                ++failures;
                if (lastTry) return;
                changed.wait_for(lock, std::chrono::milliseconds(250), [&] { return stopping; });
            }
        }
    }
public:
    bool degraded() const { return limited; }
    Log(Write sink, Source identity)
        : write(std::move(sink)), source(identity), writer([this] { drain(); }) {}
    ~Log() {
        {
            std::lock_guard lock(mutex);
            stopping = true;
        }
        changed.notify_one();
        writer.join();
    }

    // Only stable event names and reason codes from the runtime enter the log.
    void record(const char* name, const char* reason = "", Id attempt = 0, Connection connection = {},
                ObservationData observation = {}, std::optional<ControlData> control = {}) {
        std::lock_guard lock(mutex);
        ++seq;
        std::string_view event = name;
        const size_t stream = event == "control.request" ? 0 : event == "input.applied" ? 1 :
                              event == "input.feedback" ? 2 : nextDetail.size();
        const bool sample = event == "heartbeat" || event == "observation" || event == "maneuver" ||
                            stream < nextDetail.size();
        if (queue.size() >= (sample ? 112u : 128u)) {
            ++dropped;
            return;
        }
        queue.push_back({name, reason, seq, attempt, connection, std::move(observation), control});
        auto& item = queue.back();
        if (event == "authorization.granted") {
            protectionUntil = 0;
            nextDetail = {};
        }
        if (event == "authorization.revoked") protectionUntil = item.mono + 2000000;
        if (!recording && item.control && stream < nextDetail.size()) {
            auto& evidence = *item.control;
            const auto& out = evidence.output;
            evidence.detailed = item.mono >= nextDetail[stream] || item.mono < protectionUntil ||
                                out.up || out.down || out.park || evidence.request.stop || *reason;
            if (evidence.detailed) nextDetail[stream] = item.mono + 200000;
        }
        GetSystemTime(&queue.back().utc);
        peak = std::max<Id>(peak, queue.size());
        changed.notify_one();
    }
};
}
