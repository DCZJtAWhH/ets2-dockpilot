#pragma once
#include "telemetry.hpp"
#include <algorithm>

namespace dp {
inline constexpr double speedGain = 1.4; // Pedal demand per m/s of speed error.

enum class Phase : uint32_t {
    idle, checking, switching, ready, planning, adjusting, reversing,
    waiting, resuming, accepted, incomplete, rejected, completed, takeover, player, interpreting
};

struct Countdown {
    static constexpr Id durationUs = 3000000;
    static constexpr Id waitLimitUs = 15000000;
    Id round{}, shown{};
    Id remaining(Id expected, Id now) const {
        if (!expected || round != expected || shown < expected || now < shown) return durationUs;
        return now - shown >= durationUs ? 0 : durationUs - (now - shown);
    }
    bool operator==(const Countdown&) const = default;
};

struct Status {
    Phase phase{};
    std::array<char, 32> reason{};
    unsigned seconds{}, view{}, requestedView{};
    double hard{}, reserve{};
    Id parkedSample{}; // Telemetry aligned with a clear, recognized frame after parking.
    Id firstAcceptance{}; // Aligned telemetry at the first recognized prompt, even if replies are superseded.
    Id resumeRound{}; // First safe telemetry timestamp for this countdown.
    bool operator==(const Status&) const = default;
};

struct Command {
    static constexpr Id parkingLimitUs = 180000000;
    static constexpr Id shiftTimeoutUs = 2000000;
    static constexpr Id unparkTimeoutUs = 2000000;
    static constexpr Id lifetimeUs = 160000;
    static constexpr double lifetimeSeconds = double(lifetimeUs) / 1e6;
    static constexpr Id motionExpiry(Id attempt, Id captured, Id waitUntil = 0) {
        const auto expiry = std::min(captured + lifetimeUs, attempt + parkingLimitUs);
        return waitUntil ? std::min(expiry, waitUntil) : expiry;
    }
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
