#pragma once
#include "telemetry.hpp"

namespace dp {
enum class Phase : uint32_t {
    idle, checking, switching, ready, planning, adjusting, reversing,
    waiting, resuming, accepted, incomplete, rejected, completed, takeover, player
};

struct Status {
    Phase phase{};
    std::array<char, 32> reason{};
    unsigned seconds{}, view{}, requestedView{};
    double hard{}, reserve{};
    Id parkedSample{}; // Telemetry aligned with a clear, recognized frame after parking.
    bool operator==(const Status&) const = default;
};

struct Command {
    static constexpr Id lifetimeUs = 160000;
    static constexpr double lifetimeSeconds = double(lifetimeUs) / 1e6;
    Id instance{}, authorization{}, seq{}, issued{}, expires{};
    int direction{}; // +1 drive, -1 reverse
    float steer{}, throttle{}, brake{};
    bool stop{};
    Status status{};
    bool operator==(const Command&) const = default;
};

struct Keys {
    bool start{}, exit{}, driving{};
    unsigned brakes{}; // One bit per physical service brake key.
    bool inputTimeout{};
    const char* action{};
    bool inactive{};
};

struct Output {
    float steer{}, throttle{}, brake{};
    bool up{}, down{}, park{};
    bool operator==(const Output&) const = default;
};

struct ControlEvent {
    const char* name;
    const char* reason;
    Id attempt{}, authorization{}, seq{};
    Output output{};
};
}
