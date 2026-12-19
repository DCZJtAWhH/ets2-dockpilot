#pragma once
#include "log.hpp"

namespace dp {
class Monitor {
    std::mutex mutex;
    std::deque<Telemetry> pending;
    std::jthread worker;
public:
    explicit Monitor(Log& log, DWORD game);
    void push(Telemetry t);
};
}
