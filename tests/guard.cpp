#include "check.hpp"
#include "guard.hpp"
#include "fixed_trailer.hpp"
#include <vector>
#include <algorithm>

using namespace dp;
struct Drive {
    Guard guard;
    Telemetry t{};
    Keys keys{true};
    Id instance{23}, now{1000000}, seq{}, visibleRound{};
    bool focus{true}, parking{};
    std::vector<std::string> events, reasons;
    Id applied{}, feedback{};
    PlanTrace appliedTrace{}, feedbackTrace{};
    Id axleModel{};
    Id rejected{};
    std::string rejectionReason;
    Drive() {
        t.available = (1u << channelCount) - 1;
        t.paused = 0;
        t.engineGear = 1;
        t.geometry.build = {"1.62.0.65535"};
        fixedTrailer(t.geometry);
    }
    Output tick(Command command = {}, bool fresh = true) {
        if (fresh) t.captured = now;
        auto out = guard.tick(now, t, keys, focus, instance, command,
            [&](const ControlEvent& e) {
                events.push_back(e.name);
                reasons.push_back(e.reason);
                if (events.back() == "input.applied") {
                    applied = e.seq;
                    appliedTrace = e.trace;
                    axleModel = e.axleModel;
                }
                if (events.back() == "input.feedback") {
                    feedback = e.seq;
                    feedbackTrace = e.trace;
                }
                if (events.back() == "input.rejected") {
                    rejected = e.seq;
                    rejectionReason = e.reason;
                }
            }, parking, true, visibleRound);
        now += 20000;
        return out;
    }
    void checkRejection(Id command, std::string_view reason) const {
        CHECK(std::ranges::count(events, "input.rejected") == 1);
        CHECK(rejected == command && rejectionReason == reason);
        CHECK(applied != command);
        CHECK(events.back() == "attempt.finished" && reasons.back() == reason);
        CHECK(!guard.authorization() && !guard.attempt());
    }
    Command request(int direction = 1) {
        Command command{instance, guard.authorization(), ++seq, now, now + 160000, direction, .18f, .2f};
        command.status.rearAxle = guard.status().rearAxle;
        command.status.parkingProfile = guard.status().parkingProfile;
        return command;
    }
    Command hold(Phase phase) {
        auto first = guard.status().firstAcceptance;
        Command command{instance, guard.authorization(), ++seq, now, now + 160000, 0, 0, 0, 1,
                phase == Phase::accepted || phase == Phase::incomplete,
                {.phase = phase, .firstAcceptance = phase == Phase::accepted ? (first ? first : now) : 0}};
        command.status.rearAxle = guard.status().rearAxle;
        command.status.parkingProfile = phase == Phase::ready ? ParkingProfile{1, 7} : guard.status().parkingProfile;
        return command;
    }
};

void calibratedSteerableParking() {
    Drive vehicle;
    vehicle.parking = true;
    vehicle.t.job = vehicle.t.connected = vehicle.t.rearKnown = 1;
    vehicle.t.city = {"lyon"};
    vehicle.t.company = {"tradeaux"};
    auto& g = vehicle.t.geometry;
    g.truck = {"vehicle.volvo.fh_2024"};
    g.trailer = {"vehicle.scs.box"};
    g.cargoKg = 5428.5;
    g.wheelbase = 3.824060;
    g.hitch = .460763;
    g.config.steerable = 48;
    constexpr AxleLayout layout{-5.065781, {1.541647, 2.857392, 4.622883}, .82, .01};
    g.config.hook.z = float(layout.hookZ);
    for (unsigned i = 0; i < 6; ++i)
        g.config.wheels[i] = {float(i % 2 ? layout.halfTrack : -layout.halfTrack), 0, float(layout.wheelZ[i / 2])};
    vehicle.t.angles.valid = vehicle.t.angles.subscribed = 48;
    vehicle.t.angles.radians[4] = vehicle.t.angles.radians[5] = .12f;
    CHECK(vehicle.tick() == (Output{.brake = 1}));
    CHECK(!vehicle.guard.authorization() && vehicle.guard.attempt());
    vehicle.t.serviceBrake = 1;
    CHECK(vehicle.tick(vehicle.hold(Phase::interpreting)) == (Output{.brake = 1}));
    const auto checking = vehicle;

    auto ready = vehicle.hold(Phase::ready);
    ready.status.hard = 1.2;
    ready.status.reserve = .15;
    ready.status.rearAxle = {1, layout, .45, .04, g.build, 10000};
    auto wrongProfile = checking;
    auto unlisted = ready;
    unlisted.status.parkingProfile.world = 5;
    CHECK(wrongProfile.tick(unlisted) == Output{});
    wrongProfile.checkRejection(unlisted.seq, "UNSUPPORTED");
    const auto rejectsWiderProfile = [&](auto widen) {
        auto held = checking;
        auto widened = ready;
        widen(widened.status);
        CHECK(held.tick(widened) == Output{});
        held.checkRejection(widened.seq, "INVALID_PROFILE");
        CHECK(!held.guard.authorization());
    };
    rejectsWiderProfile([](Status& s) { s.rearAxle.maxAngle = .46; });
    rejectsWiderProfile([](Status& s) { s.rearAxle.tolerance = .05; });
    rejectsWiderProfile([](Status& s) { s.rearAxle.maxCargoKg = 10001; });
    rejectsWiderProfile([](Status& s) { s.hard = 1.21; });
    rejectsWiderProfile([](Status& s) { s.reserve = .14; });
    CHECK(vehicle.tick(ready) == (Output{.brake = 1}));
    CHECK(vehicle.guard.authorization() == vehicle.guard.attempt() && vehicle.guard.authorization());
    auto movement = vehicle.request();
    movement.status.phase = Phase::adjusting;
    movement.status.trace = {2, 99};
    CHECK(vehicle.tick(movement).throttle == .2f);
    CHECK(vehicle.tick().throttle == .2f);
    CHECK(vehicle.appliedTrace == (PlanTrace{2, 99}) && vehicle.feedbackTrace == vehicle.appliedTrace && vehicle.axleModel == 1);

    for (unsigned fault : {0u, 1u, 2u, 3u}) {
        auto check = vehicle;
        if (fault == 0) check.t.angles.valid = 16;
        if (fault == 1) check.t.geometry.config.wheels[4].z += .25f;
        if (fault == 2) check.t.angles.radians[4] = check.t.angles.radians[5] = .5f;
        if (fault == 3) check.now += 200000;
        auto next = check.request();
        next.status.phase = Phase::adjusting;
        next.status.rearAxle = ready.status.rearAxle;
        next.status.rearAxle.maxAngle = .8;
        CHECK(check.tick(next, fault != 3) == (Output{.brake = 1}));
        CHECK(!check.guard.authorization());
    }
    auto changedProfile = vehicle;
    auto unsafe = changedProfile.request();
    unsafe.status.phase = Phase::adjusting;
    ++unsafe.status.rearAxle.version;
    CHECK(changedProfile.tick(unsafe) == (Output{.brake = 1}));
    CHECK(!changedProfile.guard.authorization() && changedProfile.rejectionReason == "INVALID_PROFILE");

    auto unverified = checking;
    ready.status.rearAxle = {};
    CHECK(unverified.tick(ready) == Output{});
    unverified.checkRejection(ready.seq, "INVALID_PROFILE");
}

int main() try {
    calibratedSteerableParking();
    Drive pending;
    pending.parking = true;
    pending.t.job = pending.t.connected = 1;
    CHECK(pending.tick() == (Output{.brake = 1}));
    CHECK(!pending.guard.authorization());
    pending.t.serviceBrake = 1;
    CHECK(pending.tick(pending.hold(Phase::checking)) == (Output{.brake = 1}));
    auto waiting = pending;
    for (int i = 0; i < 1200; ++i) {
        CHECK(waiting.tick(waiting.hold(Phase::interpreting)) == (Output{.brake=1}));
        CHECK(!waiting.guard.authorization());
    }
    auto lateReply = waiting.hold(Phase::ready);
    lateReply.status.reserve = .2;
    lateReply.status.hard = 1.;
    waiting.keys.driving = true;
    CHECK(waiting.tick() == Output{});
    waiting.keys = {};
    CHECK(waiting.tick(lateReply) == Output{} && !waiting.guard.attempt() && !waiting.guard.authorization());
    auto premature = pending;
    auto adjust = premature.request();
    adjust.status.phase = Phase::adjusting;
    CHECK(premature.tick(adjust) == Output{});
    premature.checkRejection(adjust.seq, "INVALID_COMMAND");

    auto refusal = pending.hold(Phase::rejected);
    strcpy_s(refusal.status.reason.data(), refusal.status.reason.size(), "INVALID_PROFILE");
    auto refused = pending;
    CHECK(refused.tick(refusal) == Output{});
    refused.checkRejection(refusal.seq, "INVALID_PROFILE");
    CHECK(refused.tick() == Output{});
    CHECK(std::ranges::count(refused.events, "authorization.granted") == 0);
    for (int hazard = 0; hazard != 3; ++hazard) {
        auto check = pending;
        if (hazard == 0) check.t.speedMps = .15;
        if (hazard == 1) check.now += 200000;
        if (hazard == 2) check.instance = 0;
        CHECK(check.tick({}, hazard != 1) == (Output{.brake = 1}));
        CHECK(!check.guard.authorization() && !check.guard.requested());
        if (hazard != 2) CHECK(std::ranges::count(check.events, "takeover.requested") == 1);
        check.keys.exit = true;
        CHECK(check.tick() == Output{});
        CHECK(std::ranges::count(check.events, "authorization.granted") == 0);
        CHECK(std::ranges::count(check.events, "takeover.player") == 1);
    }

    auto ready = pending.hold(Phase::ready);
    ready.status.hard = 1.2;
    ready.status.reserve = .15;
    for (bool steerable : {false, true}) {
        auto changed = pending;
        if (steerable) changed.t.geometry.config.steerable = 0x30;
        else changed.t.geometry.config.steerKnown = 0x3e;
        changed.tick(ready);
        CHECK(!changed.guard.authorization());
        CHECK(changed.rejectionReason == (steerable ? "STEERABLE_TRAILER" : "UNKNOWN_TRAILER_AXLES"));
    }
    auto authorized = pending;
    CHECK(authorized.tick(ready) == (Output{.brake = 1}));
    CHECK(authorized.guard.authorization() == authorized.guard.attempt() && authorized.guard.authorization());
    auto driveCommand = authorized.request();
    driveCommand.status.phase = Phase::adjusting;
    CHECK(authorized.tick(driveCommand).throttle == .2f);
    // A backend command issued at 179.990 s can still have most of its 160 ms
    // lifetime left. The plugin must stop it even if the backend fails to.
    auto nearLimit = authorized;
    const Id deadline = nearLimit.guard.attempt() + 180000000;
    while (nearLimit.now < deadline - 20000)
        CHECK(nearLimit.tick(nearLimit.hold(Phase::planning)) == (Output{.brake = 1}));
    nearLimit.now = deadline - 10000;
    auto lastMove = nearLimit.request();
    lastMove.status.phase = Phase::adjusting;
    auto lateDelivery = nearLimit;
    CHECK(nearLimit.tick(lastMove).throttle == .2f);
    nearLimit.now = deadline - 1;
    CHECK(nearLimit.tick().throttle == .2f);
    nearLimit.now = deadline;
    CHECK(nearLimit.guard.needsCheck(deadline, nearLimit.t, {}, true, nearLimit.instance));
    CHECK(nearLimit.tick() == (Output{.brake = 1}));
    CHECK(!nearLimit.guard.authorization());
    CHECK(nearLimit.tick().park);
    nearLimit.t.parked = 1;
    CHECK(nearLimit.tick() == Output{});
    CHECK(nearLimit.events.back() == "attempt.finished" && nearLimit.reasons.back() == "EXPIRED");
    auto simultaneousExit = lateDelivery;
    simultaneousExit.now = deadline;
    simultaneousExit.keys.exit = true;
    CHECK(simultaneousExit.tick(lastMove) == Output{});
    CHECK(simultaneousExit.reasons.back() == "EXIT");
    lateDelivery.now = deadline + 10000;
    CHECK(lateDelivery.tick(lastMove) == (Output{.brake = 1}));
    CHECK(!lateDelivery.guard.authorization());
    CHECK(std::ranges::count(lateDelivery.events, "input.rejected") == 1);
    auto blocked = authorized;
    auto obstruction = blocked.hold(Phase::waiting);
    strcpy_s(obstruction.status.reason.data(), obstruction.status.reason.size(), "BLOCKED");
    CHECK(blocked.tick(obstruction) == (Output{.brake = 1}));
    const auto round = blocked.now;
    for (auto visible : {Id{}, round - 1, round}) {
        auto resume = blocked;
        resume.visibleRound = visible;
        // The first 20 ms callback requests display. The next sees it rendered.
        for (unsigned i = 0; i <= 150; ++i) {
            auto countdown = resume.hold(Phase::resuming);
            countdown.status.resumeRound = round;
            countdown.status.seconds = visible == round && i ? 3 - (i - 1) / 50 : 3;
            CHECK(resume.tick(countdown) == (Output{.brake = 1}));
        }
        auto move = resume.request();
        move.status.phase = Phase::adjusting;
        move.status.resumeRound = round;
        auto result = resume.tick(move);
        if (visible == round) CHECK(result.throttle == .2f);
        else CHECK(result == (Output{.brake = 1}));
    }
    for (double turns : {-.17, .17, .83}) {
        auto folding = authorized;
        folding.t.trailer.turns = turns;
        CHECK(folding.guard.needsCheck(folding.now, folding.t, {}, true, folding.instance));
        auto hazardous = folding.request();
        hazardous.status = {.phase = Phase::adjusting, .hard = 1.55, .reserve = .001};
        CHECK(folding.tick(hazardous) == (Output{.brake = 1}));
        CHECK(!folding.guard.authorization());
        CHECK(std::ranges::find(folding.reasons, "FOLD_LIMIT") != folding.reasons.end());
    }
    auto unknownLimits = pending;
    CHECK(unknownLimits.tick(unknownLimits.hold(Phase::ready)) == Output{});
    unknownLimits.checkRejection(unknownLimits.seq, "INVALID_PROFILE");
    auto folded = pending;
    folded.t.trailer.turns = .17;
    CHECK(folded.tick(ready) == Output{});
    folded.checkRejection(ready.seq, "FOLD_LIMIT");

    auto sameSample = authorized;
    auto noTravel = authorized;
    CHECK(noTravel.tick(noTravel.hold(Phase::accepted)) == (Output{.brake = 1}));
    CHECK(!noTravel.guard.authorization());
    sameSample.t.speedMps = .1;
    CHECK(sameSample.tick(sameSample.hold(Phase::accepted)) == (Output{.brake = 1}));
    CHECK(!sameSample.guard.authorization());
    sameSample.t.speedMps = 0;
    auto laterPrompt = sameSample.hold(Phase::accepted);
    laterPrompt.authorization = authorized.guard.authorization();
    laterPrompt.status.firstAcceptance = sameSample.now;
    CHECK(sameSample.tick(laterPrompt) == (Output{.brake = 1}));
    CHECK(!sameSample.guard.authorization());
    CHECK(sameSample.tick(sameSample.hold(Phase::accepted)).park);
    sameSample.t.parked = 1;
    CHECK(sameSample.tick(sameSample.hold(Phase::accepted)) == Output{});
    CHECK(sameSample.reasons.back() == "UNCONFIRMED");

    auto recognized = authorized;
    recognized.t.speedMps = .1;
    CHECK(recognized.tick().throttle == .2f);

    // A faster callback can be the only one between two vision updates.
    auto surge = recognized;
    surge.now -= 10000;
    surge.t.speedMps = .2;
    auto trimmed = surge.tick();
    CHECK(trimmed.throttle > 0 && trimmed.throttle < driveCommand.throttle);
    CHECK(trimmed == (Output{driveCommand.steer, trimmed.throttle, 0}));
    CHECK(surge.applied == driveCommand.seq);
    CHECK(surge.tick() == trimmed);
    surge.t.speedMps = .35;
    auto slowed = surge.tick();
    CHECK(slowed.brake > 0 && slowed == (Output{driveCommand.steer, 0, slowed.brake}));
    surge.t.speedMps = .18;
    CHECK(surge.tick() == slowed);
    surge.t.speedMps = 0;
    CHECK(surge.tick() == slowed);
    surge.now = driveCommand.expires;
    CHECK(surge.tick() == (Output{.brake = 1}));
    CHECK(!surge.guard.authorization());

    auto reverse = recognized;
    reverse.t.engineGear = -1;
    reverse.t.speedMps = -.2;
    auto backing = reverse.request(-1);
    backing.status.phase = Phase::reversing;
    backing.throttle = 0;
    backing.brake = .1f;
    auto original = reverse.tick(backing);
    CHECK(original == (Output{backing.steer, 0, backing.brake}));
    reverse.t.speedMps = -.3;
    CHECK(reverse.tick({}, false) == original); // Repeated sample.
    --reverse.t.captured;
    CHECK(reverse.tick({}, false) == original); // Late sample.
    auto firmer = reverse.tick();
    CHECK(firmer.brake > original.brake && firmer == (Output{backing.steer, 0, firmer.brake}));
    reverse.t.speedMps = -.5;
    reverse.now -= 10000;
    CHECK(reverse.tick() == firmer); // Only 10 ms since the last correction.
    reverse.now -= 10000;
    CHECK(reverse.tick().brake > firmer.brake);
    auto paused = reverse;
    paused.t.paused = 1;
    CHECK(paused.tick() == Output{} && !paused.guard.authorization());
    auto neutral = reverse;
    neutral.t.engineGear = 0;
    CHECK(neutral.tick() == (Output{.brake = 1}));
    neutral.t.engineGear = -1;
    CHECK(neutral.tick() == (Output{backing.steer, 0, 1}));
    auto fresh = reverse.request(-1);
    fresh.status.phase = Phase::reversing;
    CHECK(reverse.tick(fresh) == (Output{fresh.steer, fresh.throttle, 0}));

    // A later reply cannot turn an old aligned sample into new evidence.
    for (Id sample : {Id{}, recognized.t.captured - 1, recognized.t.captured, recognized.now + 1}) {
        auto delayed = recognized;
        auto stop = delayed.hold(Phase::accepted);
        stop.status.firstAcceptance = sample;
        CHECK(delayed.tick(stop) == (Output{.brake = 1}));
        CHECK(!delayed.guard.authorization());
        CHECK(std::ranges::find(delayed.reasons, "UNCONFIRMED") != delayed.reasons.end());
    }
    CHECK(recognized.tick(recognized.hold(Phase::accepted)) == (Output{.brake = 1}));
    CHECK(recognized.guard.authorization());
    recognized.t.speedMps = 0;
    CHECK(recognized.tick(recognized.hold(Phase::accepted)) == (Output{.brake = 1}));
    CHECK(recognized.tick(recognized.hold(Phase::accepted)).park);
    CHECK(std::ranges::count(recognized.events, "attempt.finished") == 0);
    auto confirmed = recognized;
    confirmed.t.parked = 1;
    CHECK(confirmed.tick(confirmed.hold(Phase::accepted)) == (Output{.brake = 1}));
    CHECK(std::ranges::count(confirmed.events, "attempt.finished") == 0);
    auto proof = confirmed.hold(Phase::accepted);
    proof.status.parkedSample = confirmed.t.captured;
    CHECK(confirmed.tick(proof) == Output{});
    CHECK(confirmed.events.back() == "attempt.finished" && confirmed.reasons.back() == "COMPLETED");
    CHECK(!confirmed.guard.authorization());
    confirmed.keys.start = false;
    confirmed.tick();
    confirmed.keys.start = true;
    CHECK(confirmed.tick() == Output{});
    CHECK(confirmed.reasons.back() == "ALREADY_ACCEPTED");

    auto spoofed = recognized;
    spoofed.t.parked = 1;
    auto fakeSuccess = spoofed.hold(Phase::incomplete);
    strcpy_s(fakeSuccess.status.reason.data(), fakeSuccess.status.reason.size(), "COMPLETED");
    CHECK(spoofed.tick(fakeSuccess) == Output{});
    CHECK(spoofed.reasons.back() == "INVALID_COMMAND");
    for (auto phase : {Phase::idle, Phase::checking, Phase::planning, Phase::resuming,
                       Phase::waiting, Phase::accepted, Phase::completed}) {
        auto unsafe = authorized;
        auto command = unsafe.request();
        command.status.phase = phase;
        CHECK(unsafe.tick(command) == (Output{.brake = 1}));
        CHECK(!unsafe.guard.authorization());
    }
    auto lostCoupling = recognized;
    lostCoupling.t.parked = 1;
    lostCoupling.t.connected = 0;
    CHECK(lostCoupling.tick(lostCoupling.hold(Phase::accepted)) == Output{});
    CHECK(lostCoupling.reasons.back() == "UNCONFIRMED");
    auto intervened = recognized;
    intervened.keys.exit = true;
    intervened.t.parked = 1;
    CHECK(intervened.tick(intervened.hold(Phase::accepted)) == Output{});
    CHECK(intervened.reasons.back() == "EXIT");

    auto parkingFailure = recognized;
    for (int i = 0; i < 105; ++i) {
        auto stop = parkingFailure.hold(Phase::accepted);
        CHECK(parkingFailure.tick(stop) == (Output{.brake = 1}));
    }
    CHECK(parkingFailure.guard.status().phase == Phase::takeover);
    CHECK(!parkingFailure.guard.authorization());
    CHECK(std::ranges::count(parkingFailure.events, "takeover.requested") == 1);
    parkingFailure.keys.driving = true;
    CHECK(parkingFailure.tick() == Output{});
    CHECK(std::ranges::count(parkingFailure.events, "takeover.player") == 1);

    Drive footBrake;
    footBrake.parking = true;
    footBrake.t.job = footBrake.t.connected = 1;
    footBrake.keys = {.brakes = 1};
    footBrake.tick();
    footBrake.keys.start = true;
    CHECK(footBrake.tick().brake);
    auto start = footBrake.hold(Phase::ready);
    start.status = ready.status;
    footBrake.t.serviceBrake = 1;
    CHECK(footBrake.tick(start).brake);
    CHECK(footBrake.tick(footBrake.hold(Phase::planning)).brake);
    CHECK(!footBrake.guard.releasedBrake());
    auto prompt = footBrake.guard.status();
    CHECK(prompt.phase == Phase::ready && std::string_view(prompt.reason.data()) == "BRAKE_HELD");
    footBrake.keys.brakes = 0;
    CHECK(footBrake.tick(footBrake.hold(Phase::planning)).brake);
    CHECK(footBrake.guard.releasedBrake());
    footBrake.keys.brakes = 1;
    CHECK(footBrake.tick() == Output{});
    CHECK(footBrake.reasons.back() == "BRAKE");

    auto noBrake = pending;
    noBrake.t.serviceBrake = 0;
    while (noBrake.now < noBrake.guard.attempt() + 500000) {
        auto response = noBrake.hold(Phase::ready);
        response.status = ready.status;
        CHECK(noBrake.tick(response) == (Output{.brake = 1}));
        CHECK(!noBrake.guard.authorization());
    }
    auto silent = noBrake;
    CHECK(silent.tick() == Output{});
    CHECK(silent.events.back() == "attempt.finished" && silent.reasons.back() == "NO_RESPONSE");
    CHECK(std::ranges::count(silent.events, "input.rejected") == 0);
    auto lateReady = noBrake.hold(Phase::ready);
    lateReady.status = ready.status;
    CHECK(noBrake.tick(lateReady) == Output{});
    CHECK(std::ranges::count(noBrake.events, "takeover.requested") == 1);
    noBrake.checkRejection(lateReady.seq, "NO_RESPONSE");
    CHECK(noBrake.tick() == Output{});
    CHECK(noBrake.events.back() == "input.feedback" && noBrake.feedback == noBrake.applied);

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

    for (int direction : {1, -1}) {
        Drive automatic;
        automatic.t.subscribed = automatic.t.available;
        automatic.t.engineGear = 0;
        automatic.t.dashboardGear = -direction;
        CHECK(automatic.tick().brake);
        automatic.t.serviceBrake = 1;
        CHECK(automatic.tick(automatic.request(direction)).brake);
        auto shift = automatic.tick(automatic.request(direction));
        CHECK(shift.brake && shift.up == (direction > 0) && shift.down == (direction < 0));
        automatic.t.dashboardGear = 0;
        CHECK(automatic.tick(automatic.request(direction)) == (Output{.brake = 1}));
        shift = automatic.tick(automatic.request(direction));
        CHECK(shift.brake && shift.up == (direction > 0) && shift.down == (direction < 0));
        automatic.t.dashboardGear = direction;
        CHECK(automatic.tick(automatic.request(direction)) == (Output{.brake = 1}));
        CHECK(automatic.tick(automatic.request(direction), false) == (Output{.brake = 1}));
        CHECK(automatic.tick(automatic.request(direction)).throttle == .15f);
        automatic.t.steer = .18f;
        automatic.t.accelerator = .15f;
        automatic.t.serviceBrake = 0;
        auto missing = automatic;
        missing.t.available &= ~(1u << displayedGear);
        CHECK(missing.tick(missing.request(direction)).brake && !missing.guard.authorization());
        auto coasting = automatic;
        coasting.t.speedMps = direction * .1;
        CHECK(coasting.tick(coasting.request(direction)) == (Output{.brake = 1}));
        auto conflict = automatic;
        conflict.t.engineGear = -direction;
        CHECK(conflict.tick(conflict.request(direction)) == (Output{.brake = 1}));
        auto stuck = automatic;
        for (int i = 0; i < 105 && stuck.guard.authorization(); ++i)
            stuck.tick(stuck.request(direction));
        CHECK(std::ranges::find(stuck.reasons, "SHIFT_FAILED") != stuck.reasons.end());
        automatic.t.engineGear = direction;
        automatic.t.speedMps = direction * .1;
        CHECK(automatic.tick(automatic.request(direction)).throttle == .2f);
    }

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
