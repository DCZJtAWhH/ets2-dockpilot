#include "decode.hpp"
#include "monitor.hpp"
#include "course.hpp"
#include "trial_session.hpp"
#include <utility>

using namespace dp;

namespace {
// Only inspect the preceding game's closed logs, on the core writer thread.
// The plugin alone owns final outcomes. A missing outcome stays unknown.
void recoverPreviousRun(Source current) {
    auto files = segments();
    Id previous = 0;
    for (auto& file : files) {
        auto name = file.path.parent_path().filename().string();
        if (name.size() > 19) continue;
        Id id = std::stoull(name);
        if (id < current.run) previous = std::max(previous, id);
    }
    if (!previous) return;

    JsonApartment apartment;
    std::set<Id> requests, resolved;
    auto run = std::to_string(previous);
    for (auto& file : files) {
        if (file.path.parent_path().filename().string() != run) continue;
        std::ifstream input(file.path, std::ios::in, _SH_DENYWR);
        if (!input) return;
        std::string line;
        while (std::getline(input, line)) {
            if (line.find("attempt.") == line.npos) continue;
            try {
                auto row = decode(line, run);
                if (!row.attempt) continue;
                if (row.process == "plugin" && row.event == "attempt.requested")
                    requests.insert(row.attempt);
                if ((row.process == "plugin" && row.event == "attempt.finished") ||
                    row.event == "attempt.interrupted") resolved.insert(row.attempt);
            } catch (const winrt::hresult_error&) {
                // A truncated tail is not evidence of a final outcome.
            } catch (const std::invalid_argument&) {}
        }
        if (input.bad()) return;
    }
    for (Id id : resolved) requests.erase(id);
    if (requests.empty()) return;
    Source source{previous, current.instance, "core"};
    Files archive(source);
    Log history(std::ref(archive), source);
    for (Id attempt : requests) history.record("attempt.interrupted", "RECORD_INTERRUPTED", attempt);
}

int respond(Link& link, Id run, Id instance, Log& log, DWORD game) {
    Message expected{Message{}.version, Kind::hello, run};
    Message request;
    if (!link.receive(request)) return 3;
    if (request != expected || !instance) {
        log.record("self_check.failed", "INVALID_HELLO");
        link.send(expected);
        return 3;
    }
    log.record("self_check.passed");
    expected.instance = instance;
    expected.kind = Kind::ready;
    if (!link.send(expected)) return 4;
    Monitor monitor(log, game, run);
    Course course;
    std::optional<TrialSession> trial;
    while (link.receive(request)) {
        ++expected.seq;
        expected.kind = Kind::stop;
        if (request == expected) return 0;
        if (request.kind == Kind::probe && request.attempt) {
            expected.kind = Kind::probe;
            expected.attempt = request.attempt;
            if (request != expected) return 5;
            log.record("attempt.rejected", "M1_DISABLED", request.attempt);
            expected.kind = Kind::rejected;
        } else {
            expected.kind = Kind::ping;
            expected.sample = request.sample;
            if (request.trial.batch) {
                log.recordDetails();
                if (!request.trial.valid() || request.authorization ||
                    request.attempt != request.testAuthorization) return 5;
                expected.trial = request.trial;
                expected.released = request.released;
            }
            if (request.attempt) {
                expected.testAuthorization = request.testAuthorization;
                expected.attempt = request.attempt;
                if (!request.testAuthorization) {
                    expected.authorization = request.authorization;
                    expected.released = request.released;
                    expected.firstMotion = request.firstMotion;
                    expected.countdown = request.countdown;
                }
            }
            if (request != expected) return 5;
            auto command = monitor.update(request);
            if (request.trial.batch && request.testAuthorization) {
                if (!trial) trial.emplace(log, run);
                command = trial->next(request, monitor.failed() || log.degraded());
            } else if (request.testAuthorization)
                command = course.next(instance, request.testAuthorization, request.seq, request.sample);
            if (command.seq) {
                expected.command = command;
                Output target{command.steer, command.throttle, command.brake};
                log.record("control.request", command.status.reason.data(), request.attempt, {}, {},
                           ControlData{command.authorization, command.seq, target, request.sample, command});
            }
            expected.kind = log.degraded() ? Kind::pongLimited : Kind::pong;
            if (expected.seq % 25 == 0) log.record("heartbeat");
        }
        if (!link.send(expected)) break;
        expected.attempt = 0;
        expected.testAuthorization = 0;
        expected.authorization = 0;
        expected.released = false;
        expected.firstMotion = 0;
        expected.countdown = {};
        expected.trial = {};
        expected.command = {};
        expected.sample = {};
    }
    return 6;
}
}

_Use_decl_annotations_
int WINAPI wWinMain(HINSTANCE, HINSTANCE, PWSTR args, int) try {
    wchar_t* end{};
    Id run = wcstoull(args, &end, 10);
    if (!run || *end) return 1;
    Id instance = processStart();
    Source source{run, instance, "core"};
    Files files(source);
    bool scanned = false;
    Log log([&](std::string_view line) {
        if (!files(line)) return false;
        if (!std::exchange(scanned, true)) {
            try {
                recoverPreviousRun(source);
            } catch (...) {
                // Historical logs cannot prevent this run from recording.
            }
        }
        return true;
    }, source);
    log.record("core.started");
    Handle pipe(CreateFileW(pipeName(run).c_str(), GENERIC_READ | GENERIC_WRITE, 0,
                           nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED | SECURITY_SQOS_PRESENT |
                           SECURITY_IDENTIFICATION, nullptr));
    Link link(pipe.value);
    ULONG game{};
    int result = pipe && GetNamedPipeServerProcessId(pipe.value, &game)
        ? respond(link, run, instance, log, game) : 2;
    log.record("core.stopped", result ? "PIPE_LOST" : "");
    return result;
} catch (...) { return 7; }
