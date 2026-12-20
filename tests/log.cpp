#include "check.hpp"
#include "files.hpp"
#include <fstream>
#include <atomic>
#include <vector>

using namespace dp;
int main(int argc, char** argv) try {
    std::string lines;
    if (argc > 1 && std::string_view(argv[1]) == "rotation") {
        auto root = fs::absolute("rotation-" + std::to_string(monoUs()));
        CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
        auto folder = logsRoot() / "123";
        fs::create_directories(folder);
        auto expired = folder / "plugin-111-0.jsonl";
        std::ofstream(expired) << "old";
        fs::last_write_time(expired, fs::file_time_type::clock::now() - std::chrono::days(31));
        auto big = folder / "core-222-0.jsonl";
        std::ofstream(big) << "full";
        fs::resize_file(big, 65 * 1024 * 1024);
        Files files({123, 456, "core"});
        CHECK(files(std::string(1024 * 1024 - 1, 'x') + "\n"));
        CHECK(files("{}\n"));
        CHECK(fs::exists(folder / "core-456-1.jsonl"));
        CHECK(!fs::exists(big) && !fs::exists(expired));
        std::ofstream(big) << "near capacity";
        fs::resize_file(big, 63 * 1024 * 1024 - 4);
        fs::last_write_time(big, fs::file_time_type::clock::now() - std::chrono::days(1));
        Files next({123, 789, "plugin"});
        CHECK(next("{}\n"));
        CHECK(!fs::exists(big));
        CHECK(fs::exists(folder / "core-456-1.jsonl"));
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "full") {
        std::atomic<bool> full{true};
        std::atomic<int> calls{};
        auto failing = [&](std::string_view row) {
            ++calls;
            if (full) return false;
            lines += row;
            return true;
        };
        {
            Log log(failing, {123, 456, "core"});
            log.record("self_check.passed");
            eventually([&] { return calls.load() > 0; });
            full = false;
            log.record("core.stopped");
        }
        CHECK(lines.find("self_check.passed") != std::string::npos);
        CHECK(lines.find("\"write_failures\":1") != std::string::npos);
        CHECK(lines.find("core.stopped") != std::string::npos);
        return 0;
    }
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_RECORD", L"0"));
    std::atomic<bool> writing{};
    auto disk = [&](std::string_view row) {
        if (!writing.exchange(true)) Sleep(800);
        lines += row;
        return true;
    };
    {
        Log log(disk, {123, 456, "plugin"});
        auto start = GetTickCount64();
        log.record("plugin.loaded");
        eventually([&] { return writing.load(); });
        log.record("attempt.requested", "", 42, {}, {}, ControlData{});
        log.record("authorization.granted", "", 42, {}, {}, ControlData{42});
        for (int i = 0; i < 10000; ++i) log.record("heartbeat");
        log.record("brake.handover", "", 42);
        log.record("brake.released", "", 42);
        ControlData action{42, 2, {.down = true}, Telemetry{.captured = monoUs()}};
        for (int n = 0; n < 64; ++n) {
            log.record("input.applied", "", 42, {}, {}, action);
            log.record("input.rejected", "SUPERSEDED", 42);
        }
        log.record("input.motion", "", 42);
        action.output = {.brake = 1};
        log.record("input.applied", "", 42, {}, {}, action);
        log.record("recording.failed", "RECORDING_BACKLOG", 42, {}, {R"(,"observation_id":17)", {}, 51});
        log.record("safety.last_input", "CORE_LOST", 42);
        log.record("safety.last_feedback", "CORE_LOST", 42);
        log.record("authorization.revoked", "CORE_LOST", 42);
        log.record("safety.brake_requested", "CORE_LOST", 42);
        log.record("safety.stopped", "", 42);
        action.output = {.brake = 1, .park = true};
        log.record("input.applied", "", 42, {}, {}, action);
        log.record("safety.parked", "", 42);
        log.record("input.cleared", "CORE_LOST", 42);
        log.record("attempt.finished", "CORE_LOST", 42);
        log.record("plugin.stopped");
        CHECK(GetTickCount64() - start < 400);
    }
    CHECK(lines.find("\"attempt_id\":42") != std::string::npos);
    CHECK(lines.find(R"("down":true)") != std::string::npos);
    CHECK(lines.find(R"("park":true)") != std::string::npos);
    CHECK(lines.find("input.cleared") != std::string::npos);
    CHECK(lines.find("attempt.finished") != std::string::npos);
    CHECK(lines.find("plugin.stopped") != std::string::npos);
    CHECK(lines.find("RECORDING_BACKLOG") != std::string::npos);
    CHECK(lines.find(R"("dropped":10017,"queue_peak":128)") != std::string::npos);
    CHECK(lines.size() < 100000);
    if (argc > 1 && std::string_view(argv[1]) == "backlog") {
        std::cout << lines;
        return 0;
    }
    lines.clear();
    writing = false;
    {
        Log log(disk, {123, 789, "core"});
        log.record("core.started");
        eventually([&] { return writing.load(); });
        ControlData c{42, 1, {}, Telemetry{.captured = monoUs()}};
        log.record("control.request", "", 42, {}, {}, c);
        ++c.command;
        log.record("control.request", "", 42, {}, {}, c);
        for (int n = 0; n < 256; ++n) log.record("heartbeat");
        for (int n = 0; n < 64; ++n) {
            log.record("maneuver", "BLOCKED", 42);
            ++c.command;
            log.record("control.request", "BLOCKED", 42, {}, {}, c);
        }
        c.request.stop = true;
        c.request.seq = ++c.command;
        log.record("control.request", "BLOCKED", 42, {}, {}, c);
        log.record("observation", "", 42, {}, {R"(,"accepted":true,"parking_brake":false)", {}, 0,
                                                ObservationData::Change::acceptance});
        log.record("observation", "", 42, {}, {R"(,"accepted":true,"parking_brake":true)", {}, 0,
                                                ObservationData::Change::parked});
        log.record("core.stopped");
    }
    CHECK(lines.find(R"("event":"maneuver")") != std::string::npos);
    CHECK(lines.find(R"("context":[{"seq":3,)") != std::string::npos);
    CHECK(lines.find(R"("command_id":3,)") != std::string::npos);
    CHECK(lines.find(R"("stop":true)") != std::string::npos);
    CHECK(lines.find(R"("accepted":true,"parking_brake":false)") != std::string::npos);
    CHECK(lines.find(R"("accepted":true,"parking_brake":true)") != std::string::npos);
    CHECK(lines.find("core.stopped") != std::string::npos);

    std::vector<std::string> rows;
    {
        Log log([&](std::string_view row) { rows.emplace_back(row); return true; }, {123, 789, "core"});
        ControlData c{42, 1, {}, Telemetry{.captured = monoUs()}};
        log.record("control.request", "", 42, {}, {}, c);
        log.record("plan", "", 42);
        ++c.command;
        log.record("control.request", "", 42, {}, {}, c);
        log.record("plan", "NO_SAFE_PLAN", 42);
        ++c.command;
        log.record("control.request", "", 42, {}, {}, c);
        log.record("maneuver", "NO_SAFE_PLAN", 42);
    }
    CHECK(rows.size() == 6);
    CHECK(rows[2].find("target_brake") == std::string::npos);
    CHECK(rows[3].find(R"("context":[{"seq":3,)") != std::string::npos);
    CHECK(rows[4].find("target_brake") != std::string::npos);
    CHECK(rows[5].find("context") == std::string::npos);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
