#pragma once
#include "parking.hpp"

namespace dp {
class Monitor {
    std::mutex mutex;
    std::deque<Telemetry> pending;
    Id lastSample{};
    ParkingSession parking;
    std::jthread worker;
public:
    explicit Monitor(Log& log, DWORD game, Id run);
    Command update(const Message& request);
};
}
