#pragma once

void exitParking(const fs::path& root, ParkingSignals& signals, bool kill) {
    CHECK(sample("S") == dp::Output{});
    auto out = sample("ZS", {.brake = 1});
    eventually([&] {
        CHECK(out == (dp::Output{.brake = 1}));
        out = sample("ZS", out);
        return messages.find("authorization.granted") != std::string::npos;
    });
    CHECK(messages.find("Release service brake") != std::string::npos);
    int gear = 1;
    eventually([&] {
        CHECK(!out.park && !out.up);
        if (out.down) --gear;
        out = sample("Z", out, gear);
        return out.throttle > 0;
    });
    CHECK(gear == -1 && !out.brake);
    float speed = -.1f;
    trailerX += speed * .02;
    if (!kill) {
        CHECK(sample("ZX", out, gear, speed) == dp::Output{});
        CHECK(messages.find("takeover.player EXIT") != std::string::npos);
        CHECK(messages.find("attempt.finished EXIT") != std::string::npos);
        const auto prefix = std::string("DockPilot PARKING ");
        auto attempt = [&] {
            auto start = messages.find(prefix);
            CHECK(start != std::string::npos);
            return std::stoull(messages.substr(start + prefix.size()));
        };
        auto first = attempt();
        // A held start must not recapture the controls, including after a
        // response from the superseded attempt could have arrived.
        for (int i = 0; i < 5; ++i) {
            Sleep(20);
            CHECK(sample("Z", {}, gear) == dp::Output{});
        }
        messages.clear();
        trailerX = -10; // The player has repositioned the rig and stopped.
        CHECK(sample("") == dp::Output{});
        park(signals);
        CHECK(attempt() > first);
        CHECK(messages.find("authorization.granted") == messages.rfind("authorization.granted"));
        return;
    }

    auto pid = children().at(0);
    HANDLE process = OpenProcess(PROCESS_TERMINATE, FALSE, pid);
    CHECK(process && TerminateProcess(process, 42));
    CloseHandle(process);
    eventually([&] {
        trailerX += speed * .02;
        out = sample("Z", out, gear, speed);
        CHECK(!out.park && !out.up && !out.down);
        return out.brake == 1;
    });
    CHECK(!out.throttle && !out.steer);
    eventually([&] {
        speed = std::min(0.f, speed + .06f * out.brake);
        trailerX += speed * .02;
        out = sample("Z", out, gear, speed);
        CHECK(!out.throttle && out.brake == 1);
        return out.park;
    });
    CHECK(!speed && sample("Z", out, gear, speed, true) == dp::Output{});
    CHECK(messages.find("attempt.finished CORE_LOST") != std::string::npos);
    CHECK(messages.find("safety.parked") != std::string::npos);
    CHECK(messages.find("COMPLETED") == std::string::npos);
    expect("STANDBY");
    CHECK(children().at(0) != pid);
    CHECK(sample("Z", {}, gear, 0, true) == dp::Output{});
    eventually([&] {
        auto logs = readLogs(root, "plugin-");
        CHECK(logs.find("authorization.granted") == logs.rfind("authorization.granted"));
        CHECK(logs.find("attempt.finished") == logs.rfind("attempt.finished"));
        return logs.find("CORE_LOST") != std::string::npos && logs.find("safety.parked") != std::string::npos;
    });
}
