#include "check.hpp"
#include "guard.hpp"
#include <vector>
#include <algorithm>

using namespace dp;
struct Drive {
    Guard guard;
    Telemetry t{};
    Keys keys{true};
    Id instance{23}, now{1000000}, seq{};
    bool focus{true};
    std::vector<std::string_view> events, reasons;
    Id applied{}, feedback{};
    Drive() {
        t.available = (1u << channelCount) - 1;
        t.paused = 0;
        t.engineGear = 1;
    }
    Output tick(Command command = {}, bool fresh = true) {
        if (fresh) t.captured = now;
        auto out = guard.tick(now, t, keys, focus, instance, command,
            [&](const ControlEvent& e) {
                events.push_back(e.name);
                reasons.push_back(e.reason);
                if (events.back() == "input.applied") applied = e.seq;
                if (events.back() == "input.feedback") feedback = e.seq;
            });
        now += 20000;
        return out;
    }
    Command request(int direction = 1) {
        return {instance, guard.authorization(), ++seq, now, now + 160000, direction, .18f, .2f};
    }
};

int main() try {
    Drive d;
    auto output = d.tick();
    CHECK(d.guard.authorization() && d.guard.attempt());
    CHECK(output.brake && !output.throttle);

    Drive rolling;
    rolling.t.speedMps = .1;
    CHECK(rolling.tick() == Output{});
    rolling.t.speedMps = 0;
    CHECK(rolling.tick() == Output{});
    CHECK(!rolling.guard.authorization());
    CHECK(rolling.events.front() == "attempt.requested" && rolling.events.back() == "attempt.finished");

    for (auto unavailable : {speed, gear, steering, throttle, brake, parkingBrake}) {
        Drive missing;
        missing.t.available &= ~(1u << unavailable);
        CHECK(missing.tick() == Output{});
        CHECK(!missing.guard.authorization());
    }

    Drive simultaneous;
    simultaneous.keys.brakes = 1;
    CHECK(simultaneous.tick() == Output{} && !simultaneous.guard.authorization());

    Drive handover;
    handover.keys.brakes = 3;
    handover.keys.start = false;
    handover.tick();
    handover.keys.start = true;
    handover.t.serviceBrake = 1;
    CHECK(handover.tick().brake);
    handover.keys.brakes = 1;
    CHECK(handover.tick(handover.request()) == (Output{.brake = 1}));
    handover.keys.brakes = 0;
    CHECK(handover.tick().brake); // Command from before release cannot start the truck.
    CHECK(handover.tick(handover.request()).throttle == .2f);
    CHECK(handover.tick().steer == .18f);
    auto& gate = handover.guard;
    auto now = handover.now;
    auto t = handover.t;
    CHECK(!gate.needsCheck(now, t, {}, true, 23));
    CHECK(gate.needsCheck(now, t, {.brakes = 1}, true, 23));
    CHECK(gate.needsCheck(now, t, {.exit = true}, true, 23));
    CHECK(gate.needsCheck(now, t, {}, false, 23));
    CHECK(gate.needsCheck(now, t, {}, true, 42));
    CHECK(gate.needsCheck(now + 160000, t, {}, true, 23));

    auto steeringTakeover = handover;
    steeringTakeover.keys = {.driving = true, .action = "STEERING"};
    CHECK(steeringTakeover.tick() == Output{});
    CHECK(steeringTakeover.reasons.back() == "STEERING");

    for (Keys takeover : {Keys{.exit = true}, Keys{.driving = true}, Keys{.brakes = 1}}) {
        auto active = handover;
        auto inFlight = active.request();
        active.keys = takeover;
        CHECK(active.tick(inFlight) == Output{});
        CHECK(!active.guard.authorization());
        CHECK(active.events.back() == "attempt.finished");
        CHECK(std::ranges::count(active.events, "input.rejected") == 1);
        active.keys = {};
        CHECK(active.tick(inFlight) == Output{});
        CHECK(std::ranges::count(active.events, "input.rejected") == 2);
    }
    Drive repress;
    repress.keys.brakes = 3;
    repress.keys.start = false;
    repress.tick();
    repress.keys.start = true;
    repress.tick();
    repress.keys.brakes = 1;
    repress.tick();
    repress.keys.brakes = 3;
    CHECK(repress.tick() == Output{} && !repress.guard.authorization());

    for (int violation = 0; violation != 8; ++violation) {
        auto drive = handover;
        Command old = drive.request();
        switch (violation) {
        case 0: --old.seq; break;
        case 1: --old.instance; break;
        case 2: --old.authorization; break;
        case 3: old.expires = drive.now; break;
        case 4: ++old.issued; break;
        case 5: old.steer = NAN; break;
        case 6: old.direction = 0; break;
        case 7: old.expires += 9000000; break;
        }
        CHECK(drive.tick(old) == (Output{.brake = 1}));
        CHECK(!drive.guard.authorization());
    }

    auto stale = handover;
    stale.now += 160000;
    CHECK(stale.tick() == (Output{.brake = 1}));
    CHECK(!stale.guard.authorization());
    stale.keys.exit = true;
    CHECK(stale.tick() == Output{});

    for (int interruption = 0; interruption < 4; ++interruption) {
        auto drive = handover;
        auto next = drive.request();
        if (interruption == 0) ++drive.t.epoch;
        if (interruption == 1) drive.keys.inactive = true;
        if (interruption == 2) drive.t.paused = 1;
        if (interruption == 3) drive.keys.inputTimeout = true;
        CHECK(drive.tick(next) == Output{});
        CHECK(!drive.guard.authorization());
        CHECK(std::ranges::count(drive.events, "input.rejected") == 1);
        CHECK(std::ranges::count(drive.events, "takeover.requested") == 1);
        drive.keys.inactive = drive.keys.inputTimeout = false;
        drive.focus = true;
        drive.t.paused = 0;
        CHECK(drive.tick(next) == Output{});
        CHECK(std::ranges::count(drive.events, "attempt.finished") == 1);
        CHECK(drive.events.back() == "input.feedback" && drive.reasons.back() == "UNCONFIRMED");
    }

    for (int interruption = 0; interruption < 6; ++interruption) {
        auto drive = handover;
        auto next = drive.request();
        drive.t.speedMps = .5;
        if (interruption == 0) ++drive.instance;
        if (interruption == 1) ++drive.t.job;
        if (interruption == 2) drive.instance = 0;
        if (interruption == 3) drive.t.speedMps = 1.4;
        if (interruption == 4) drive.t.speedMps = -.5;
        if (interruption == 5) drive.focus = false;
        CHECK(drive.tick(next) == (Output{.brake = 1}));
        CHECK(!drive.guard.authorization());
        CHECK(!drive.guard.needsCheck(drive.now, drive.t, {}, drive.focus, drive.instance));
        CHECK(drive.guard.needsCheck(drive.now, drive.t, {.driving = true}, drive.focus, drive.instance));
        drive.instance = 42;
        drive.focus = true;
        drive.t.speedMps = 0;
        CHECK(drive.tick() == (Output{.brake = 1}));
        CHECK(drive.tick().park);
        CHECK(!drive.tick().park);
        drive.t.parked = 1;
        CHECK(drive.tick() == Output{});
        CHECK(drive.events.back() == "attempt.finished");
        CHECK(drive.tick() == Output{}); // A held start cannot resume the attempt.
    }

    auto lost = handover;
    lost.now += 200000;
    CHECK(lost.tick({}, false).brake);
    CHECK(lost.tick({}, false).brake);
    CHECK(std::ranges::count(lost.events, "takeover.requested") == 1);
    lost.keys.driving = true;
    CHECK(lost.tick({}, false) == Output{});
    CHECK(lost.events.back() == "attempt.finished");

    auto turn = handover;
    turn.t.speedMps = .5;
    CHECK(turn.tick(turn.request(-1)) == (Output{.brake = 1}));
    turn.t.speedMps = 0;
    CHECK(!turn.tick(turn.request(-1)).down);
    CHECK(!turn.tick(turn.request(-1), false).down);
    CHECK(turn.tick(turn.request(-1)) == (Output{.brake = 1, .down = true}));
    CHECK(turn.tick(turn.request(-1)) == (Output{.brake = 1}));
    turn.t.engineGear = 0;
    CHECK(turn.tick(turn.request(-1)).down);
    turn.t.engineGear = -1;
    CHECK(turn.tick(turn.request(-1)).throttle == .2f);

    Drive parked;
    parked.t.parked = 1;
    parked.tick();
    parked.t.serviceBrake = 1;
    CHECK(parked.tick(parked.request()) == (Output{.brake = 1, .park = true}));
    auto interrupted = parked;
    interrupted.instance = 0;
    CHECK(interrupted.tick().brake);
    interrupted.t.parked = 0;
    CHECK(interrupted.tick().park);
    interrupted.t.parked = 1;
    CHECK(interrupted.tick() == Output{});
    CHECK(interrupted.events.back() == "attempt.finished");
    CHECK(parked.tick(parked.request()) == (Output{.brake = 1}));
    parked.t.parked = 0;
    CHECK(parked.tick(parked.request()).throttle == .2f);

    auto failed = handover;
    for (int i = 0; i < 110; ++i) {
        CHECK(failed.tick(failed.request(-1)).brake);
    }
    CHECK(!failed.guard.authorization());
    CHECK(std::ranges::find(failed.reasons, "SHIFT_FAILED") != failed.reasons.end());

    auto stop = handover;
    auto done = stop.request();
    done.stop = true;
    CHECK(stop.tick(done) == (Output{.brake = 1}));
    CHECK(!stop.guard.authorization());
    CHECK(stop.tick().park);
    stop.now += 2100000;
    CHECK(stop.tick() == (Output{.brake = 1}));
    auto alert = std::ranges::find(stop.events, "takeover.requested");
    CHECK(alert != stop.events.end());
    CHECK(stop.reasons[alert - stop.events.begin()] == "PARK_FAILED");
    CHECK(handover.applied == 2);
    CHECK(handover.feedback == 2);

    Drive delayed;
    delayed.tick();
    delayed.t.serviceBrake = 1;
    delayed.tick();
    delayed.t.serviceBrake = .06;
    CHECK(delayed.tick(delayed.request()) == (Output{.brake = 1}));

    for (double response : {0., .06}) {
        for (bool parkingHeld : {false, true}) {
            Drive weakBrake;
            weakBrake.t.parked = parkingHeld;
            weakBrake.tick();
            weakBrake.t.serviceBrake = response;
            for (int i = 0; i < 25; ++i) {
                CHECK(weakBrake.tick(weakBrake.request()) == (Output{.brake = 1}));
            }
            CHECK(!weakBrake.guard.authorization());
            CHECK(std::ranges::count(weakBrake.events, "takeover.requested") == 1);
        }
    }

    for (auto failedAxis : {steering, throttle, brake}) {
        auto ignored = handover;
        ignored.t.steer = failedAxis == steering ? -.18 : .18;
        ignored.t.accelerator = failedAxis == throttle ? 0 : .2;
        ignored.t.serviceBrake = failedAxis == brake ? 1 : 0;
        for (int i = 0; i < 26; ++i) ignored.tick(ignored.request());
        CHECK(!ignored.guard.authorization());
        CHECK(std::ranges::count(ignored.events, "takeover.requested") == 1);
    }

    auto runaway = handover;
    runaway.t.steer = .18;
    runaway.t.accelerator = 1;
    runaway.t.serviceBrake = 0;
    for (int i = 0; i < 26; ++i) runaway.tick(runaway.request());
    CHECK(!runaway.guard.authorization());
    CHECK(std::ranges::count(runaway.events, "takeover.requested") == 1);

    auto cleared = handover;
    cleared.keys.exit = true;
    CHECK(cleared.tick() == Output{});
    auto manual = cleared;
    manual.keys.driving = true;
    manual.t.serviceBrake = 0;
    CHECK(manual.tick() == Output{});
    CHECK(manual.events.back() == "input.feedback" && manual.reasons.back() == "UNCONFIRMED");
    cleared.keys = {};
    cleared.t.serviceBrake = 0;
    CHECK(cleared.tick() == Output{});
    CHECK(cleared.events.back() == "input.feedback" && cleared.reasons.back().empty());
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
