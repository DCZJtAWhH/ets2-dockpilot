#pragma once

// First matching samples at selected stationary observations in 12258056496.
// Positions refer to the trailer SDK origin in the Lyon survey frame.
struct LyonStart {
    unsigned observation;
    Pose sdk;
    double articulation;
};
constexpr std::array lyonStarts{
    LyonStart{195, {-12.293701, 72.045456, -2.071246}, .085192},
    LyonStart{819, {-31.255287, 25.706741, -1.908471}, .005794},
    LyonStart{1165, {-26.915535, 18.145370, -.632520}, .705413},
    LyonStart{1674, {-21.743736, 33.446976, 1.651535}, .075377},
    LyonStart{1902, {-21.338036, 25.873352, 1.592017}, -.116997},
    LyonStart{2022, {-21.418793, 28.585526, 1.603210}, .140133},
    LyonStart{2899, {-16.825447, 5.814377, 3.083477}, -.028094},
    LyonStart{3076, {-22.785675, 7.151077, 2.914291}, -.004025}
};

// Use only poses and static geometry from the recording. The empty lot,
// body envelopes, wheel response, initial wheel angle and braking are synthetic.
void placeLyon(Attempt& a, LyonStart start, double side, bool extended) {
    auto& v = a.scene.vehicle;
    v.wheelbase = 3.824060;
    v.hitch = .460763;
    v.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
    a.t.geometry.config.steerable = 0x30;
    a.t.angles.valid = a.t.angles.subscribed = 0x30;
    if (extended) {
        a.scene.yard = {{0, side * 30, 0}, 45, 62};
        a.t.engineGear = 0;
    }
    const double reference = 5.065781 - v.drawbar;
    a.place(offset({start.sdk.x, side * start.sdk.y, side * start.sdk.angle}, reference),
            side * start.articulation);
    // Parked reference from #4099. The controller gets no recorded waypoints.
    a.scene.target = offset({-.700562, side * .106064, side * 2.808566}, reference);
}

void lyonRun(LyonStart start, double side, bool trace, bool extended = false) {
    Attempt a;
    placeLyon(a, start, side, extended);
    const auto& v = a.scene.vehicle;
    int lastDirection{};
    unsigned changes{};
    bool neutral{};
    for (int i = 0; i < 9000 && a.guard.attempt(); ++i) {
        const auto decision = a.step();
        if (!a.t.engineGear && std::abs(a.t.speedMps) <= .02) neutral = true;
        if (std::abs(a.t.speedMps) > .02) {
            const int direction = a.t.speedMps > 0 ? 1 : -1;
            if (lastDirection && direction != lastDirection) {
                CHECK(neutral);
                ++changes;
            }
            neutral = false;
            lastDirection = direction;
        }
        if (trace) {
            const auto& rig = a.scene.rig;
            const auto sdk = offset(rig.trailer, v.drawbar - 5.065781);
            if (extended) std::cout << std::format("{},{},{},{},{},{},{},", start.observation, a.t.engineGear,
                a.t.serviceBrake, a.t.accelerator, decision.plan, rig.articulation,
                clearance(a.scene, rig) - stoppingDistance(v, a.t.speedMps, a.age));
            std::cout << std::format("{},{},{},{},{},{},{},{},{},{}\n", a.seq, rig.truck.x, rig.truck.y,
                rig.truck.angle, sdk.x, sdk.y, sdk.angle, a.t.speedMps, a.t.steer, int(a.t.parked));
        }
    }
    CHECK(lastDirection == -1 && !a.guard.attempt() && a.t.parked && std::abs(a.t.speedMps) <= .02);
    CHECK(std::ranges::find(a.reasons, "ALIGNED") != a.reasons.end());
    CHECK(atTarget(a.scene.rig, a.scene.target));
    CHECK(a.output == Output{});
    if (start.observation == 3076) CHECK(std::abs(a.scene.rig.articulation) < .1);
    if (start.observation == 195 || start.observation == 1165) CHECK(changes > 0);
}

void lyonBlocked() {
    Attempt a;
    placeLyon(a, lyonStarts.front(), 1., true);
    // The same start and target are separated by an impassable wall.
    a.scene.obstacles.push_back({{0, 35, 0}, 45, .5});
    a.scene.fixedCount = 1;
    for (int i = 0; i < 100 && a.guard.attempt(); ++i) {
        a.step();
        CHECK(!a.output.throttle && !a.output.up && !a.output.down && !a.t.speedMps);
    }
    CHECK(!a.guard.attempt() && a.t.parked && a.output == Output{});
    CHECK(std::ranges::find(a.reasons, "NO_SAFE_PLAN") != a.reasons.end() ||
          std::ranges::find(a.reasons, "PLAN_TIMEOUT") != a.reasons.end());
}

constexpr auto lyonColumns = "step,truck_x_m,truck_y_m,truck_rad,trailer_x_m,trailer_y_m,trailer_rad,"
                             "speed_mps,steering,parked\n";

void lyonApproaches(bool trace) {
    if (trace) std::cout << "observation,gear,brake,throttle,plan,articulation_rad,margin_m," << lyonColumns;
    for (auto start : lyonStarts) {
        if (!trace) std::cout << "Lyon #" << start.observation << '\n';
        lyonRun(start, 1., trace, true);
        if (trace) continue;
        lyonRun(start, -1., false, true);
        if (start.observation == 195 || start.observation == 1165) {
            for (const auto delta : {Pose{.1, 0, 0}, Pose{-.1, 0, 0}, Pose{0, .1, 0}, Pose{0, -.1, 0},
                                     Pose{0, 0, .01}, Pose{0, 0, -.01}}) {
                auto shifted = start;
                shifted.sdk.x += delta.x;
                shifted.sdk.y += delta.y;
                shifted.sdk.angle += delta.angle;
                std::cout << "  shift " << delta.x << ' ' << delta.y << ' ' << delta.angle << '\n';
                lyonRun(shifted, 1., false, true);
            }
        }
    }
    if (!trace) lyonBlocked();
}
