#include "child.hpp"
#include "files.hpp"
#include "sdk.hpp"
#include <eurotrucks2/scssdk_eut2.h>
#include <array>
#include <atomic>
#include <memory>
#include <mutex>

namespace {
using namespace dp;
struct Session {
    Sampler sampler;
    HMODULE module{};
    Handle stop{CreateEventW(nullptr, TRUE, FALSE, nullptr)};
    // The worker is the only producer. The SDK drains one notice per frame.
    std::array<std::string, 16> notices{};
    std::atomic<unsigned> head{}, tail{};
    void notify(const char* text) {
        auto next = (tail + 1) % notices.size();
        if (next == head) return;
        notices[tail] = text;
        tail = static_cast<unsigned>(next);
    }
    std::atomic<const char*> disabled{};
    std::atomic<bool> limited{};
    bool reportedLimited{};
    Id gameSdk{};
    bool probe{};
    scs_log_t log{};
    scs_telemetry_unregister_from_event_t unsubscribe{};
};

std::shared_ptr<Session> active; // Accessed only in SDK calls.
std::mutex owner; // Serializes workers across rapid unload/reload.

const char* serve(Session& session, Id run, Log& log, Connection& connection) {
    log.record("core.launch");
    Handle pipe(CreateNamedPipeW(pipeName(run).c_str(),
        PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED | FILE_FLAG_FIRST_PIPE_INSTANCE,
        PIPE_TYPE_MESSAGE | PIPE_READMODE_MESSAGE | PIPE_REJECT_REMOTE_CLIENTS,
        1, 1024, 1024, 0, nullptr));
    Child core;
    if (!pipe || !core.launch(session.module, run)) return "START_FAILED";
    auto disconnect = [&]() {
        DWORD code{};
        if (WaitForSingleObject(core.process.value, 20) == WAIT_OBJECT_0 &&
            GetExitCodeProcess(core.process.value, &code)) {
            connection.exitCode = code;
            return "CORE_EXITED";
        }
        return "PIPE_LOST";
    };
    Link link(pipe.value);
    ULONG peer{};
    if (!link.connect() || !GetNamedPipeClientProcessId(pipe.value, &peer) || peer != core.pid) return disconnect();
    Message message{Message{}.version, Kind::hello, run}, response;
    if (!link.send(message) || !link.receive(response))
        return disconnect();
    if (response.version != message.version) return "VERSION_MISMATCH";
    message.kind = Kind::ready;
    message.instance = response.instance;
    if (!message.instance || message != response) return "SELF_CHECK_FAILED";
    connection.peer = message.instance;
    log.record("core.ready", "", 0, connection);
    session.notify("DockPilot STANDBY (manual driving)");
    if (session.probe) {
        session.probe = false;
        message.kind = Kind::probe;
        ++message.seq;
        message.attempt = monoUs();
        log.record("attempt.requested", "", message.attempt);
        bool received = link.send(message) && link.receive(response);
        message.kind = Kind::rejected;
        bool valid = received && response == message;
        const char* reason = valid ? "M1_DISABLED" : "PIPE_LOST";
        log.record("attempt.finished", reason, message.attempt);
        session.notify(std::format("DockPilot attempt {} rejected: {}", message.attempt, reason).c_str());
        if (!valid) return reason;
        connection.lastSeq = message.seq;
        message.attempt = 0;
    }
    HANDLE signals[]{session.stop.value, core.process.value};
    Id lastSent{}, lastBeat = monoUs();
    for (;;) {
        auto signal = WaitForMultipleObjects(2, signals, FALSE, 20);
        if (signal == WAIT_OBJECT_0 + 1) return disconnect();
        auto sample = session.sampler.latest();
        if (signal == WAIT_TIMEOUT && sample.captured == lastSent && monoUs() - lastBeat < 200000) continue;
        ++message.seq;
        message.sample = {};
        if (signal == WAIT_OBJECT_0) {
            message.kind = Kind::stop;
            link.send(message);
            return nullptr;
        }
        if (sample.captured != lastSent) {
            message.sample = sample;
            lastSent = sample.captured;
        }
        lastBeat = monoUs();
        message.kind = Kind::ping;
        if (!link.send(message) || !link.receive(response)) {
            if (link.timedOut) return "HEARTBEAT_TIMEOUT";
            return disconnect();
        }
        bool peerLimited = response.kind == Kind::pongLimited;
        message.kind = peerLimited ? Kind::pongLimited : Kind::pong;
        if (response != message) return "INVALID_HEARTBEAT";
        connection.lastSeq = message.seq;
        session.limited = log.degraded() || peerLimited;
        if (message.seq % 25 == 0) log.record("heartbeat");
    }
}

DWORD WINAPI worker(void* context) {
    HMODULE module;
    {
        std::unique_ptr<std::shared_ptr<Session>> holder(static_cast<std::shared_ptr<Session>*>(context));
        auto& session = **holder;
        module = session.module;
        try {
            auto run = processStart();
            Source source{run, monoUs(), "plugin", session.gameSdk};
            Files files(source);
            Log log(std::ref(files), source);
            log.record("plugin.loaded");
            wchar_t probe[2]{};
            session.probe = GetEnvironmentVariableW(L"DOCKPILOT_PROBE", probe, 2) == 1 && probe[0] == '1';
            std::lock_guard lock(owner);
            unsigned failures = 0;
            while (WaitForSingleObject(session.stop.value, 0) == WAIT_TIMEOUT) {
                auto start = GetTickCount64();
                Connection connection;
                auto failure = serve(session, run, log, connection);
                if (!failure || WaitForSingleObject(session.stop.value, 0) != WAIT_TIMEOUT) break;
                log.record("core.disconnected", failure, 0, connection);
                session.limited = log.degraded();
                session.notify(failure);
                if (GetTickCount64() - start >= 30000) failures = 0;
                if (++failures > 3) {
                    log.record("core.disabled", "RESTART_LIMIT");
                    session.disabled = failure;
                    break;
                }
                log.record("core.restart");
                if (WaitForSingleObject(session.stop.value, 250u << (failures - 1)) != WAIT_TIMEOUT) break;
            }
            log.record("plugin.stopped");
        } catch (...) {
            session.notify("DockPilot INTERNAL_ERROR");
        }
    }
    FreeLibraryAndExitThread(module, 0);
}

SCSAPI_VOID frame(scs_event_t, const void* info, scs_context_t) {
    if (info) active->sampler.begin(*static_cast<const scs_telemetry_frame_start_t*>(info));
    if (bool limited = active->limited; limited != active->reportedLimited) {
        active->reportedLimited = limited;
        active->log(SCS_LOG_TYPE_message,
                    limited ? "DockPilot DIAGNOSTICS_LIMITED" : "DockPilot DIAGNOSTICS_RESTORED");
    }
    if (auto reason = active->disabled.exchange(nullptr)) {
        active->head = active->tail.load();
        active->log(SCS_LOG_TYPE_warning, reason);
        active->log(SCS_LOG_TYPE_warning, "DockPilot RESTART_LIMIT (disabled)");
        return;
    }
    if (active->head == active->tail) return;
    auto index = active->head.load();
    active->log(SCS_LOG_TYPE_message, active->notices[index].c_str());
    active->head = static_cast<unsigned>((index + 1) % active->notices.size());
}
}

SCSAPI_RESULT scs_telemetry_init(scs_u32_t version, const scs_telemetry_init_params_t* base) try {
    if (version != SCS_TELEMETRY_VERSION_CURRENT && version != SCS_TELEMETRY_VERSION_1_00)
        return SCS_RESULT_unsupported;
    if (active) return SCS_RESULT_already_registered;
    auto params = static_cast<const scs_telemetry_init_params_v100_t*>(base);
    if (!params || !params->common.log || !params->register_for_event ||
        !params->unregister_from_event || !params->common.game_id) return SCS_RESULT_invalid_parameter;
    if (std::string_view(params->common.game_id) != SCS_GAME_ID_EUT2) return SCS_RESULT_unsupported;

    auto session = std::make_shared<Session>();
    auto context = std::make_unique<std::shared_ptr<Session>>(session);
    session->gameSdk = params->common.game_version;
    session->log = params->common.log;
    session->unsubscribe = params->unregister_from_event;
    if (!session->stop || params->register_for_event(SCS_TELEMETRY_EVENT_frame_start, frame, nullptr)
        != SCS_RESULT_ok) return SCS_RESULT_generic_error;
    if (!session->sampler.subscribe(*params)) {
        session->sampler.unsubscribe();
        session->unsubscribe(SCS_TELEMETRY_EVENT_frame_start);
        return SCS_RESULT_generic_error;
    }
    // Keep our code mapped until the worker and its resources have finished.
    if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
                           reinterpret_cast<LPCWSTR>(&active), &session->module)) {
        Handle thread(CreateThread(nullptr, 0, worker, context.get(), 0, nullptr));
        if (thread) {
            context.release();
            active = session;
            return SCS_RESULT_ok;
        }
        FreeLibrary(session->module);
    }
    session->sampler.unsubscribe();
    session->unsubscribe(SCS_TELEMETRY_EVENT_frame_start);
    return SCS_RESULT_generic_error;
} catch (...) { return SCS_RESULT_generic_error; }

SCSAPI_VOID scs_telemetry_shutdown() {
    if (!active) return;
    active->sampler.unsubscribe();
    active->unsubscribe(SCS_TELEMETRY_EVENT_frame_start);
    SetEvent(active->stop.value);
    active.reset();
}
