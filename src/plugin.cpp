#include "child.hpp"
#include "files.hpp"
#include "sdk.hpp"
#include "keyboard.hpp"
#include "guard.hpp"
#include "exchange.hpp"
#include "display.hpp"
#include <scssdk_input.h>
#include <eurotrucks2/scssdk_eut2.h>
#include <array>
#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>

namespace {
using namespace dp;
struct Session {
    Sampler sampler;
    Exchange exchange;
    Guard guard;
    Display display;
    std::atomic<bool> showDisplay{};
    bool armed{};
    Id lastInput{};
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
    std::atomic<Id> verifiedEpoch{}, verifiedJob{};
    bool reportedLimited{};
    Id gameSdk{};
    bool probe{};
    scs_log_t log{};
    scs_telemetry_unregister_from_event_t unsubscribe{};
};

std::shared_ptr<Session> active; // Accessed only in SDK calls.
bool initialized{};
bool parkingMode{};
unsigned viewPulse{};
std::optional<bool> binding;
Keyboard keyboard;
TrialPlan trial;
unsigned nextInput{};
Output output{};

Output drive(Keys keys, bool focused) {
    if (!active) return {};
    auto [instance, command] = active->exchange.take();
    auto& guard = active->guard;
    guard.trial = trial.batch ? &trial : nullptr;
    auto& t = active->sampler.forInput();
    guard.saveVerified = !active->limited && t.epoch && active->verifiedEpoch == t.epoch && active->verifiedJob == t.job;
    if (!focused || t.paused) active->armed = false;
    else if (!keys.start) active->armed = true;
    keys.start &= active->armed;
    Id attempt = guard.attempt();
    Status terminal{};
    auto emit = [&](const ControlEvent& event) {
        active->exchange.record(event, t);
        auto name = std::string_view(event.name);
        if (name == "input.applied" || name == "input.feedback" || name == "input.cleared" ||
            name == "input.motion") return;
        bool alarm = name == "takeover.requested";
        if (name == "attempt.requested") attempt = event.attempt;
        if (alarm) terminal.phase = Phase::takeover;
        if (name == "takeover.player") terminal.phase = Phase::player;
        if (name == "attempt.finished") {
            if (terminal.phase == Phase::idle)
                terminal.phase = !event.authorization ? Phase::rejected :
                    std::string_view(event.reason) == "COMPLETED" ? Phase::completed : Phase::incomplete;
            strcpy_s(terminal.reason.data(), terminal.reason.size(), event.reason);
        }
        std::string_view notice = name;
        if (alarm) {
            notice = "TAKE OVER NOW - stop unconfirmed";
#ifndef DOCKPILOT_FAKE_KEYS
            MessageBeep(MB_ICONERROR);
#endif
        }
        if (name == "brake.handover") notice = "Release service brake when ready";
        auto text = std::format("DockPilot {} {} {} {}", parkingMode ? "PARKING" : trial.batch ? "M4" : "TEST",
                                event.attempt, notice, event.reason);
        active->log(alarm ? SCS_LOG_TYPE_warning : SCS_LOG_TYPE_message, text.c_str());
    };
    const auto visibleRound = active->display.visibleCountdown();
    const auto now = monoUs();
    auto result = guard.beginInput(now, t, keys, focused, instance, command, emit, parkingMode,
                                   active->display.ready(), visibleRound);
    active->exchange.publish(instance, guard.requested(), guard.authorization(), parkingMode, guard.releasedBrake(),
                             guard.countdown(), guard.motionStarted());
    if (parkingMode) {
        auto status = guard.attempt() ? guard.status() : terminal;
        viewPulse = active->display.tick(now, attempt, status, keyboard.view(), focused, keyboard.exit, active->limited);
    }
    return result;
}

void resetInput(Keys cause) {
    if (!active) return;
    if (active->guard.attempt()) drive(cause, false);
    active->armed = false;
    output = {};
    viewPulse = 0;
    nextInput = 0;
}

SCSAPI_VOID activation(scs_u8_t enabled, scs_context_t) {
    if (!enabled) resetInput({.inactive = true});
}

// A separate callback keeps the settings check out of the driving path,
// even when the game polls the device before telemetry is initialized.
struct InputCheck {
    unsigned index{};
    scs_log_t firstBatch{};
} inputCheck;

SCSAPI_RESULT neutralEvent(scs_input_event_t* event, scs_u32_t flags, scs_context_t) {
    if (flags & (SCS_INPUT_EVENT_CALLBACK_FLAG_first_after_activation | SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame))
        inputCheck.index = 0;
    if (inputCheck.index >= 6) return SCS_RESULT_not_found;
    event->input_index = inputCheck.index++;
    if (event->input_index < 3) event->value_float.value = 0;
    else event->value_bool.value = 0;
    if (inputCheck.index == 6 && inputCheck.firstBatch) {
        inputCheck.firstBatch(SCS_LOG_TYPE_message, "DockPilot INPUT_CHECK six neutral inputs polled");
        inputCheck.firstBatch = nullptr;
    }
    return SCS_RESULT_ok;
}

SCSAPI_RESULT inputEvent(scs_input_event_t* event, scs_u32_t flags, scs_context_t) {
    if (flags & SCS_INPUT_EVENT_CALLBACK_FLAG_first_after_activation) resetInput({.inactive = true});
    bool first = flags & SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    bool focused{};
    auto keys = keyboard.read(focused);
    if (active) active->lastInput = monoUs();
    // The engine pulls one axis or button per call. A safety transition
    // replaces the entire batch, including any nonzero axes already sent.
    if (first || (active && active->guard.needsCheck(active->lastInput, active->sampler.forInput(),
                                                     keys, focused, active->exchange.instance()))) {
        output = drive(keys, focused);
        nextInput = 0;
    }
    event->input_index = nextInput;
    switch (nextInput) {
    case 0: event->value_float.value = output.steer; break;
    case 1: event->value_float.value = output.throttle; break;
    case 2: event->value_float.value = output.brake; break;
    case 3: event->value_bool.value = output.up; break;
    case 4: event->value_bool.value = output.down; break;
    case 5:
        event->value_bool.value = output.park;
        if (active) {
            auto& t = active->sampler.forInput();
            active->guard.completeInput(output, t, [&](const ControlEvent& e) { active->exchange.record(e, t); });
        }
        break;
    case 6:
    case 7:
        if (!parkingMode) return SCS_RESULT_not_found;
        event->value_bool.value = viewPulse == nextInput - 5 && !keyboard.view() && focused;
        break;
    default: return SCS_RESULT_not_found;
    }
    ++nextInput;
    return SCS_RESULT_ok;
}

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
        session.exchange.connect(0);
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
    session.verifiedEpoch = 0;
    session.exchange.connect(message.instance);
    struct Disconnect {
        Exchange& exchange;
        ~Disconnect() { exchange.connect(0); }
    } reset{session.exchange};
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
    Handle cycle(CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                        TIMER_MODIFY_STATE | SYNCHRONIZE));
    HANDLE signals[]{session.stop.value, core.process.value, cycle.value};
    LARGE_INTEGER due{};
    due.QuadPart = -200000; // Relative 20 ms in units of 100 ns.
    Id lastSent{}, lastBeat = monoUs(), checked{};
    for (;;) {
        // Coarse scheduler ticks can make a nominal 20 ms IPC wait exceed
        // 30 ms. Keep stop and child exit first, and the normal timeout as fallback.
        bool timed = message.attempt && !message.testAuthorization && cycle &&
                     SetWaitableTimer(cycle.value, &due, 0, nullptr, nullptr, FALSE);
        auto signal = WaitForMultipleObjects(timed ? 3 : 2, signals, FALSE, 20);
        if (signal == WAIT_FAILED) return "PIPE_LOST";
        if (signal == WAIT_OBJECT_0 + 1) return disconnect();
        auto sample = session.sampler.latest();
        message.sample = {};
        message.attempt = message.testAuthorization = message.authorization = 0;
        message.released = false;
        message.firstMotion = 0;
        message.countdown = {};
        message.trial = {};
        if (signal == WAIT_OBJECT_0) {
            ++message.seq;
            message.kind = Kind::stop;
            // Allow the last queued lossless images to drain only on orderly recording shutdown.
            if (link.send(message) && enabled(L"DOCKPILOT_RECORD")) core.exitWaitMs = 3000;
            return nullptr;
        }
        session.exchange.request(message);
        if (message.trial.batch && monoUs() - checked >= 200000) {
            checked = monoUs();
            Id ownerRun{}, batch{}, test{}, epoch{}, job{}, instance{};
            std::ifstream ready(dataRoot() / "trial.ready");
            session.verifiedEpoch = (ready >> ownerRun >> batch >> test >> epoch >> job >> instance) &&
                ownerRun == run && instance == message.instance &&
                batch == message.trial.batch && test == message.trial.test && job == sample.job &&
                epoch == sample.epoch ? epoch : 0;
            session.verifiedJob = job;
        }
        bool parking = message.attempt && !message.testAuthorization;
        if (!parking && sample.captured == lastSent && monoUs() - lastBeat < 200000) continue;
        ++message.seq;
        if (parking || sample.captured != lastSent) {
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
        auto command = std::exchange(response.command, {});
        if (response != message) return "INVALID_HEARTBEAT";
        if (command.seq && !session.exchange.offer(message, command)) {
            session.exchange.connect(0);
            log.record("input.rejected", "INVALID_COMMAND", message.attempt, connection, {},
                       ControlData{command.authorization, command.seq, {}, sample});
            return "INVALID_COMMAND";
        }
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
            session.exchange.attach(&log);
            struct Detach {
                Exchange& exchange;
                ~Detach() { exchange.attach(nullptr); }
            } detach{session.exchange};
            log.record("plugin.loaded");
            wchar_t probe[2]{};
            session.probe = GetEnvironmentVariableW(L"DOCKPILOT_PROBE", probe, 2) == 1 && probe[0] == '1';
            std::lock_guard lock(owner);
            std::jthread ui([&](std::stop_token stop) {
                while (!session.showDisplay && !stop.stop_requested())
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                if (!stop.stop_requested()) session.display.run(stop);
            });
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
                    WaitForSingleObject(session.stop.value, INFINITE);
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
    if (active->guard.attempt() && monoUs() - active->lastInput >= 160000)
        resetInput({.inputTimeout = true});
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
    session->showDisplay = parkingMode;
    if (binding) session->exchange.binding(*binding, trial);
    auto context = std::make_unique<std::shared_ptr<Session>>(session);
    session->gameSdk = params->common.game_version;
    session->log = params->common.log;
    session->unsubscribe = params->unregister_from_event;
    if (!session->stop || params->register_for_event(SCS_TELEMETRY_EVENT_frame_start, frame, nullptr)
        != SCS_RESULT_ok) return SCS_RESULT_generic_error;
    if (!session->sampler.subscribe(*params, [] { resetInput({}); })) {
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
    resetInput({.inactive = true});
    active->sampler.unsubscribe();
    active->unsubscribe(SCS_TELEMETRY_EVENT_frame_start);
    SetEvent(active->stop.value);
    active.reset();
}

SCSAPI_RESULT scs_input_init(scs_u32_t version, const scs_input_init_params_t* base) {
    if (version != SCS_INPUT_VERSION_CURRENT) return SCS_RESULT_unsupported;
    if (initialized) return SCS_RESULT_already_registered;
    auto params = static_cast<const scs_input_init_params_v100_t*>(base);
    if (!params || !params->common.game_id || !params->common.log || !params->register_device)
        return SCS_RESULT_invalid_parameter;
    if (std::string_view(params->common.game_id) != SCS_GAME_ID_EUT2) return SCS_RESULT_unsupported;
    const bool exercise = enabled(L"DOCKPILOT_TEST_DRIVE");
    const bool parking = enabled(L"DOCKPILOT_PARKING");
    const bool check = enabled(L"DOCKPILOT_INPUT_CHECK");
    if (check && (exercise || parking)) {
        params->common.log(SCS_LOG_TYPE_error, "DockPilot INPUT_CHECK conflicts with driving mode");
        return SCS_RESULT_invalid_parameter;
    }
    trial = {};
    try {
        const auto path = dataRoot() / "trial.txt";
        if (fs::exists(path)) {
            auto age = fs::file_time_type::clock::now() - fs::last_write_time(path);
            std::ifstream input(path);
            std::string tag, extra;
            auto& p = trial;
            if (check || exercise || parking || age < decltype(age)::zero() || age > std::chrono::minutes(5) ||
                !(input >> tag >> p.batch >> p.test >> p.start >> p.kg >> p.x >> p.z >> p.turns >>
                  p.radius >> p.reserve >> p.speed >> p.steering >> p.articulation >> p.fps >> p.first >> p.review) ||
                tag != "M4" || !p.valid() || input >> extra) {
                trial = {};
                params->common.log(SCS_LOG_TYPE_error, "DockPilot INVALID_TRIAL");
                return SCS_RESULT_invalid_parameter;
            }
        }
    } catch (...) { return SCS_RESULT_invalid_parameter; }
    const bool driving = exercise || parking || trial.batch;
    if (driving) {
        keyboard = {};
        binding = !(exercise && parking) && keyboard.configure(parking);
        if (active) active->exchange.binding(*binding, trial);
        if (!*binding) {
            params->common.log(SCS_LOG_TYPE_error, "DockPilot INVALID_BINDINGS");
            return SCS_RESULT_invalid_parameter;
        }
    }
    if (check || driving) {
        static constexpr scs_input_device_input_t inputs[]{
            {"steering", "Steering", SCS_VALUE_TYPE_float},
            {"throttle", "Throttle", SCS_VALUE_TYPE_float},
            {"brake", "Brake", SCS_VALUE_TYPE_float},
            {"up", "Shift Up", SCS_VALUE_TYPE_bool},
            {"down", "Shift Down", SCS_VALUE_TYPE_bool},
            {"park", "Parking Brake", SCS_VALUE_TYPE_bool},
            {"view1", "Camera 1", SCS_VALUE_TYPE_bool},
            {"view2", "Camera 2", SCS_VALUE_TYPE_bool}
        };
        const scs_input_device_t device{"dockpilot", "DockPilot", SCS_INPUT_DEVICE_TYPE_generic,
            parking ? 8u : 6u, inputs, nullptr, activation, check ? neutralEvent : inputEvent};
        if (check) inputCheck = {0, params->common.log};
        parkingMode = parking;
        auto result = params->register_device(&device);
        if (result != SCS_RESULT_ok) {
            inputCheck = {};
            parkingMode = false;
            return result;
        }
        if (check) params->common.log(SCS_LOG_TYPE_message, "DockPilot INPUT_CHECK registered (neutral only)");
        if (active && parking) active->showDisplay = true;
    }
    initialized = true;
    return SCS_RESULT_ok;
}

SCSAPI_VOID scs_input_shutdown() {
    resetInput({.inactive = true});
    inputCheck = {};
    binding.reset();
    trial = {};
    parkingMode = false;
    initialized = false;
}
