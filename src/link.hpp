#pragma once
#include <windows.h>
#include "trial.hpp"
#include <string>

namespace dp {
struct Handle {
    HANDLE value;
    explicit Handle(HANDLE h) : value(h) {}
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    ~Handle() { if (*this) CloseHandle(value); }
    explicit operator bool() const { return value && value != INVALID_HANDLE_VALUE; }
};

inline Id processStart() {
    FILETIME created{}, exit{}, kernel{}, user{};
    GetProcessTimes(GetCurrentProcess(), &created, &exit, &kernel, &user);
    return (Id(created.dwHighDateTime) << 32) | created.dwLowDateTime;
}

inline std::wstring pipeName(Id run) {
    return LR"(\\.\pipe\DockPilot-)" + std::to_wstring(run);
}

enum class Kind : uint32_t { hello, ready, ping, pong, stop, probe, rejected, pongLimited };
struct Message {
    uint32_t version = 10;
    Kind kind = Kind::hello;
    Id run = 0;
    Id instance = 0;
    Id seq = 0;
    Id attempt = 0;
    Telemetry sample{};
    Id testAuthorization{};
    Command command{};
    Id authorization{};
    bool released{};
    Id firstMotion{};
    Countdown countdown{};
    TrialPlan trial{};
    bool operator==(const Message&) const = default;
};

// One outstanding operation per endpoint. Drain cancellation before the buffer
// or OVERLAPPED leaves scope, including during plugin unload.
class Link {
    HANDLE pipe;
    Handle done{CreateEventW(nullptr, TRUE, FALSE, nullptr)};
    enum class Op { connect, read, write };
    bool transfer(Op operation, Message* buffer) {
        if (!done) return false;
        OVERLAPPED io{};
        io.hEvent = done.value;
        BOOL ok;
        if (!buffer) ok = ConnectNamedPipe(pipe, &io);
        else if (operation == Op::write) ok = WriteFile(pipe, buffer, sizeof(Message), nullptr, &io);
        else ok = ReadFile(pipe, buffer, sizeof(Message), nullptr, &io);
        DWORD count = 0;
        if (!ok) {
            auto error = GetLastError();
            if (!buffer && error == ERROR_PIPE_CONNECTED) return true;
            if (error != ERROR_IO_PENDING) return false;
            if (WaitForSingleObject(io.hEvent, 1500) != WAIT_OBJECT_0) {
                timedOut = true;
                CancelIoEx(pipe, &io);
                GetOverlappedResult(pipe, &io, &count, TRUE);
                return false;
            }
        }
        return GetOverlappedResult(pipe, &io, &count, TRUE) && (!buffer || count == sizeof(Message));
    }
public:
    bool timedOut{};
    explicit Link(HANDLE h) : pipe(h) {}
    bool connect() { return transfer(Op::connect, nullptr); }
    bool send(Message message) { return transfer(Op::write, &message); }
    bool receive(Message& message) { return transfer(Op::read, &message); }
};
}
