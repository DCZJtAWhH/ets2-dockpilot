#include "check.hpp"
#include "files.hpp"
#include <fstream>
#include <atomic>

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
    if (argc > 1) {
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
        for (int i = 0; i < 10000; ++i) log.record("heartbeat");
        log.record("recording.failed", "RECORDING_BACKLOG", 42, {}, {R"(,"observation_id":17)", {}, 51});
        log.record("attempt.finished", "M1_DISABLED", 42);
        CHECK(GetTickCount64() - start < 400);
    }
    CHECK(lines.find("\"attempt_id\":42") != std::string::npos);
    CHECK(lines.find("M1_DISABLED") != std::string::npos);
    CHECK(lines.find("RECORDING_BACKLOG") != std::string::npos);
    CHECK(lines.find("\"dropped\":9") != std::string::npos);
    CHECK(lines.find("\"queue_peak\":") != std::string::npos);
    CHECK(lines.size() < 100000);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
