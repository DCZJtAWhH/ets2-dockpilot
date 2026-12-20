#pragma once
#include "control.hpp"

namespace dp {
class Course {
    int direction{1};
    Id current{}, started{}, movingSince{};
public:
    Command next(Id instance, Id authorization, Id seq, const Telemetry& sample) {
        Id now = sample.captured;
        if (!authorization || now < authorization || sample.paused) return {};
        if (current != authorization) {
            current = authorization;
            started = now;
            movingSince = 0;
            direction = 1;
        }
        if (now - started >= 12000000) direction = 0;
        if (!movingSince && direction * sample.speedMps > 0.1) movingSince = now;
        if (movingSince && now - movingSince >= 1000000) {
            direction = direction == 1 ? -1 : 0;
            movingSince = 0;
        }
        Command cmd{instance, authorization, seq, now, now + Command::lifetimeUs, direction};
        double speedAlong = direction * sample.speedMps;
        if (!direction) cmd.stop = true;
        else if (direction * sample.engineGear <= 0 || sample.parked || speedAlong < -0.02)
            cmd.brake = 1;
        else {
            cmd.steer = direction * 0.18f;
            if (speedAlong < 0.7) cmd.throttle = 0.2f;
            if (speedAlong > 0.8) cmd.brake = 0.3f;
        }
        return cmd;
    }
};
}
