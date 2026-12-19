#include "check.hpp"
#include <scssdk_telemetry.h>
#include <tlhelp32.h>
#include <bit>
#include <filesystem>
#include <fstream>
#include <vector>
namespace fs = std::filesystem;

std::string messages;
scs_telemetry_event_callback_t frame;
SCSAPI_VOID report(scs_log_type_t, scs_string_t text) {
    messages += std::string(text) + "\n";
}
SCSAPI_RESULT subscribe(scs_event_t event, scs_telemetry_event_callback_t callback, scs_context_t) {
    if (event != SCS_TELEMETRY_EVENT_frame_start || frame) return SCS_RESULT_unsupported;
    frame = callback;
    return SCS_RESULT_ok;
}
SCSAPI_RESULT unsubscribe(scs_event_t) {
    frame = nullptr;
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

int main(int argc, char** argv) try {
    CHECK(argc == 2);
    const std::string scenario = argv[1];
    const auto root = fs::absolute("host-" + scenario + "-" + std::to_string(GetCurrentProcessId()) +
                                   "-" + std::to_string(GetTickCount64()));
    fs::create_directories(root);
    if (scenario == "recover") {
        wchar_t history[32768]{};
        CHECK(GetEnvironmentVariableW(L"DOCKPILOT_TEST_HISTORY", history, 32768));
        CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", history));
    } else CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
    CHECK(SetEnvironmentVariableW(L"DOCKPILOT_PROBE", scenario == "probe" ? L"1" : L"0"));
    if (scenario == "unwritable" || scenario == "no_frames") std::ofstream(root / "DockPilot") << "blocked";
    auto plugin = root / "dockpilot.dll";
    fs::copy_file("dockpilot.dll", plugin);
    bool faulty = scenario == "timeout" || scenario == "disconnect" || scenario == "version";
    CHECK(SetEnvironmentVariableA("PEER_FAULT", scenario.c_str()));
    if (scenario != "missing" && scenario != "no_frames")
        fs::copy_file(faulty ? "peer.exe" : "dockpilot-core.exe", root / "dockpilot-core.exe");
    HMODULE dll = LoadLibraryW(plugin.c_str());
    CHECK(dll);
    auto init = std::bit_cast<decltype(&scs_telemetry_init)>(GetProcAddress(dll, "scs_telemetry_init"));
    auto shutdown = std::bit_cast<decltype(&scs_telemetry_shutdown)>(GetProcAddress(dll, "scs_telemetry_shutdown"));
    CHECK(init && shutdown && !GetProcAddress(dll, "scs_input_init"));
    scs_telemetry_init_params_v101_t params{};
    params.common.game_id = "eut2";
    params.common.log = report;
    params.common.game_version = SCS_MAKE_VERSION(1, 2);
    params.register_for_event = subscribe;
    params.unregister_from_event = unsubscribe;
    CHECK(init(0, &params) == SCS_RESULT_unsupported);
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
