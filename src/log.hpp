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
inline constexpr size_t astraDiagnosticActionLimit = 64;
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
    enum class Change { none, target, acceptance, lost, parked, blocked, routeCheck } change{};
};

inline std::string planTraceFields(PlanTrace trace) {
    if (!trace.round) return {};
    return std::format(R"(,"astra_round":{},"observation_id":{})", trace.round, trace.observation);
}

struct ControlData {
    static constexpr size_t contextLimit = 24;
    Id authorization{}, command{};
    Output output{};
    Telemetry sample{};
    Command request{};
    bool detailed{true};
    PlanTrace trace{};
    Id axleModel{};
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
        result += planTraceFields(request.status.trace.round ? request.status.trace : trace);
        const auto model = request.status.rearAxle.version ? request.status.rearAxle.version : axleModel;
        if (model) result += std::format(R"(,"axle_model":{})", model);
        // Keep the control fields needed to verify Astra view transitions even
        // when the rest of the telemetry sample is deferred to fault context.
        const bool detailedSample = detailed && t.captured;
        const bool viewEvidence = request.seq && (request.status.phase == Phase::switching ||
            (request.status.trace.round && !request.direction && output.brake == 1 && output.throttle == 0));
        if (request.seq && (detailedSample || viewEvidence)) {
            result += std::format(R"(,"direction":{},"stop":{},"issued_us":{},"expires_us":{})",
                request.direction, request.stop, request.issued, request.expires);
        }
        if (detailedSample || viewEvidence) {
            result += std::format(R"(,"target_throttle":{},"target_brake":{})", output.throttle, output.brake);
        }
        if (!detailedSample) return result;
        result += std::format(R"(,"connected":{},"sample_epoch":{},"sample_job":{})",
                              value(t.has(coupling), !!t.connected), t.epoch, t.job);
        if (model || t.angles.subscribed)
            result += std::format(R"(,"wheel_subscribed":{},"wheel_valid":{},"left_rad":{},"right_rad":{})",
                t.angles.subscribed, t.angles.valid, value(t.angles.measured(4), t.angles.radians[4]),
                value(t.angles.measured(5), t.angles.radians[5]));
        result += std::format(
            R"(,"speed_mps":{},"gear":{},"displayed_gear":{})"
            R"(,"steering":{},"brake":{},"throttle":{},"parking_brake":{})"
            R"(,"target_steering":{},"up":{},"down":{},"park":{})",
            value(t.has(speed), t.speedMps), value(t.has(gear), t.engineGear),
            value(t.has(displayedGear), t.dashboardGear), value(t.has(steering), t.steer),
            value(t.has(brake), t.serviceBrake), value(t.has(throttle), t.accelerator),
            value(t.has(parkingBrake), !!t.parked), output.steer, output.up, output.down, output.park);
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
    Id authorization{}, captured{}, frame{}, observationId{}, view{}, requestedView{}, issued{};
    bool requestedViewTransition{}, commandHold{}, heldBrake{}, promptFree{};
    std::optional<Id> reportedAcceptance{};
    bool invalidAcceptance{}, invalidManeuverIdentity{};
    struct Target {
        Id job{}, world{}, bay{}, depot{}, rig{};
        bool operator==(const Target&) const = default;
    } target;
    static bool isWarning(std::string_view code) {
        return !code.empty() && code != "COMPLETED" && code != "ALIGNED" &&
               code != "RESUMING" && code != "STAGE_REACHED" && code != "ACTION_STOPPED" &&
               code != "SUPERSEDED" && code != "REVOKED";
    }
    bool warning() const { return isWarning(reason); }
    static bool isManeuverEvidence(std::string_view name) {
        return name == "maneuver" || name == "plan" || name == "recovery";
    }
    bool maneuverEvidence() const { return isManeuverEvidence(event); }
    std::string encode(std::string_view run) const {
        auto optionalText = [](const std::string& text) {
            return text.empty() ? "null" : std::format("\"{}\"", text);
        };
        bool m2 = event.starts_with("observation") || event == "profile.invalid" ||
                  event == "recording.failed" || event == "recording.sampled";
        return std::format(
            R"({{"schema_version":1,"run_id":"{}","process":"{}","instance_id":"{}","seq":{},)"
            R"("mod_version":{},"protocol_version":{},"game_sdk_version":{},"game_build":{},)"
            R"("utc":"{}","mono_us":{},"sim_time":{},"attempt_id":{},"recording_id":{},"level":"{}",)"
            R"("module":"runtime","event":"{}","stage":"{}","reason_code":"{}",)"
            R"("data":{{"dropped":{},"queue_peak":{},"write_failures":{},{}{}}}}})" "\n",
            run, process, instance, seq, optionalText(modVersion), protocol ? std::to_string(protocol) : "null",
            gameSdk ? std::to_string(gameSdk) : "null", optionalText(gameBuild),
            utc, mono, observation.simulation ? std::to_string(*observation.simulation) : "null",
            attempt ? std::to_string(attempt) : "null", observation.recording ? std::to_string(observation.recording) : "null",
            warning() ? "warning" : "info",
            event, event.starts_with("astra.") ? "M6" : maneuverEvidence() ? "M5" : control ? "M3" : m2 ? "M2" : "M1",
            reason, dropped, peak, failures, connection.fields(), observation.fields);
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
    struct Sample {
        Id seq{}, mono{};
        ControlData evidence{};
    };
    struct Event {
        const char* name;
        std::string reason;
        Id seq, attempt;
        Connection connection;
        ObservationData observation;
        std::optional<ControlData> control;
        bool reserved;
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
    std::atomic<bool> recording{enabled(L"DOCKPILOT_RECORD")};
    // Writer-owned. Only fill in details omitted from the original events.
    std::array<Sample, ControlData::contextLimit> recent{};
    size_t cursor{};
    Id sampledAttempt{};
    std::array<Id, 3> nextDetail{};
    Id protectionUntil{};
    std::thread writer;

    static size_t streamIndex(std::string_view event) {
        return event == "control.request" ? 0 : event == "input.applied" ? 1 :
               event == "input.feedback" ? 2 : 3;
    }

    static constexpr size_t sampleLimit = 112;
    enum class Priority { sample, fault, stop, up, down, park, brake, observation, event, terminal };
    static Priority priority(std::string_view event, std::string_view reason,
                             ObservationData::Change change, const std::optional<ControlData>& control) {
        if (event == "attempt.finished" || event == "plugin.stopped" || event == "core.stopped")
            return Priority::terminal;
        if (event == "observation")
            return change == ObservationData::Change::none ? Priority::sample : Priority::observation;
        if (event == "control.request" && control && control->request.stop) return Priority::stop;
        if (event == "control.request" || event == "maneuver" || event == "input.rejected")
            return Row::isWarning(reason) ? Priority::fault : Priority::sample;
        if (event == "input.applied" && control) {
            const auto& out = control->output;
            if (out.up) return Priority::up;
            if (out.down) return Priority::down;
            if (out.park) return Priority::park;
            if (out.brake == 1) return Priority::brake;
        }
        if (event == "heartbeat" || streamIndex(event) < 3)
            return Priority::sample;
        return Priority::event;
    }

    // Inspect at most the reserved 16 entries. Keep the last pair for the
    // attempt terminal and process shutdown even when several faults overlap.
    bool reserve(std::string_view event, std::string_view reason, Id attempt,
                 ObservationData::Change change, const std::optional<ControlData>& control) const {
        if (queue.size() >= 128) return false;
        auto kind = priority(event, reason, change, control);
        if (kind == Priority::sample || (kind == Priority::fault && queue.size() >= 120) ||
            (kind != Priority::terminal && queue.size() >= 126)) return false;
        // A route diagnostic cites the specific observation rather than any
        // earlier observation of the same kind from this attempt.
        if (change == ObservationData::Change::routeCheck) return true;
        for (size_t i = sampleLimit; i < queue.size(); ++i) {
            const auto& prior = queue[i];
            if (prior.attempt == attempt && event == prior.name && reason == prior.reason &&
                change == prior.observation.change && kind == priority(event, reason, change, prior.control)) return false;
        }
        return true;
    }

    void attachContext(Event& item) {
        std::string fields;
        for (size_t i = cursor > recent.size() ? cursor - recent.size() : 0; i < cursor; ++i) {
            const auto& prior = recent[i % recent.size()];
            if (item.mono - prior.mono > 1000000) continue;
            fields += fields.empty() ? R"(,"context":[)" : ",";
            fields += std::format(R"({{"seq":{},"mono_us":{}{}}})", prior.seq, prior.mono, prior.evidence.fields());
        }
        if (!fields.empty()) item.observation.fields += fields + ']';
        cursor = 0;
    }

    void sample(Event& item) {
        if (recording || !item.attempt) return;
        if (sampledAttempt != item.attempt) {
            sampledAttempt = item.attempt;
            protectionUntil = cursor = 0;
            nextDetail = {};
        }
        std::string_view event = item.name;
        if (event == "authorization.granted") nextDetail = {};
        const bool revoked = event == "authorization.revoked";
        const bool blocked = event == "observation" && item.reason == "BLOCKED";
        const bool fault = (revoked || blocked || event == "control.request" || event.starts_with("astra.") ||
                            Row::isManeuverEvidence(event)) &&
                           Row::isWarning(item.reason) && item.reason != "TEST_STOP";
        if (revoked || fault) protectionUntil = item.mono + 2000000;
        if (fault) attachContext(item);
        const auto stream = streamIndex(event);
        if (!item.control || stream == nextDetail.size()) return;
        auto& evidence = *item.control;
        const auto& out = evidence.output;
        if (item.reserved || item.mono >= nextDetail[stream] || item.mono < protectionUntil ||
            out.up || out.down || out.park || evidence.request.stop || !item.reason.empty()) {
            nextDetail[stream] = item.mono + 200000;
        } else {
            if (evidence.sample.captured) recent[cursor++ % recent.size()] = {item.seq, item.mono, evidence};
            evidence.detailed = false;
        }
    }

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
            row.observation.fields += e.control->fields();
            if (e.control->sample.captured) row.observation.simulation = e.control->sample.sim;
        }
        if (row.event == "attempt.requested") {
            row.observation.fields += std::format(R"(,"debug_recording":{})", recording.load());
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
            bool prepared = false;
            for (;;) {
                bool lastTry = stopping;
                lock.unlock();
                try {
                    if (!prepared) {
                        sample(item);
                        prepared = true;
                    }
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
    void recordDetails() { recording = true; }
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
    bool record(const char* name, const char* reason = "", Id attempt = 0, Connection connection = {},
                ObservationData observation = {}, std::optional<ControlData> control = {}) {
        std::lock_guard lock(mutex);
        ++seq;
        std::string_view event = name;
        const bool reserved = queue.size() >= sampleLimit;
        if (reserved && !reserve(event, reason, attempt, observation.change, control)) {
            ++dropped;
            return false;
        }
        queue.push_back({name, reason, seq, attempt, connection, std::move(observation), control, reserved});
        GetSystemTime(&queue.back().utc);
        peak = std::max<Id>(peak, queue.size());
        changed.notify_one();
        return true;
    }
};
}
