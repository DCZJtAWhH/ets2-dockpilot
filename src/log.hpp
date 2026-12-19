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

struct Row {
    std::string process, instance, event, reason, utc;
    Id seq, mono, attempt, dropped, failures, peak;
    Connection connection{};
    std::string modVersion{}, gameBuild{};
    Id protocol{}, gameSdk{};

    ObservationData observation{};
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
            recording ? std::to_string(recording) : "null", reason.empty() ? "info" : "warning",
            event, m2 ? "M2" : "M1", reason, dropped, peak, failures, connection.fields(), fields);
    }
};

// Executed only by the plugin's log writer. The SDK version is separate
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
        const char* reason;
        Id seq, attempt;
        Connection connection;
        ObservationData observation;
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
    std::thread writer;

    std::string encode(const Event& e, Id lost, Id high) const {
        const auto& t = e.utc;
        auto utc = std::format("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:03}Z", t.wYear, t.wMonth,
                               t.wDay, t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
        static const auto build = source.gameSdk ? gameVersion() : std::string{};
        Row row{source.process, std::to_string(source.instance), e.name, e.reason, utc, e.seq, e.mono, e.attempt,
                lost, failures, high, e.connection, DOCKPILOT_VERSION, build, Message{}.version, source.gameSdk};
        row.observation = e.observation;
        return row.encode(std::to_string(source.run));
    }

    void drain() {
        std::unique_lock lock(mutex);
        for (;;) {
            changed.wait(lock, [&] { return stopping || !queue.empty(); });
            if (queue.empty()) return;
            auto item = queue.front();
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
                ObservationData observation = {}) {
        std::lock_guard lock(mutex);
        ++seq;
        const bool sample = std::string_view(name) == "heartbeat" || !observation.fields.empty();
        if (queue.size() >= (sample ? 112u : 128u)) {
            ++dropped;
            return;
        }
        queue.push_back({name, reason, seq, attempt, connection, std::move(observation)});
        GetSystemTime(&queue.back().utc);
        peak = std::max<Id>(peak, queue.size());
        changed.notify_one();
    }
};
}
