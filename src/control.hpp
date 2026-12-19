#pragma once
#include "telemetry.hpp"

namespace dp {
struct Command {
    Id instance{}, authorization{}, seq{}, issued{}, expires{};
    int direction{}; // +1 drive, -1 reverse
    float steer{}, throttle{}, brake{};
    bool stop{};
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
