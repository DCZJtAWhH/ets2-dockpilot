#include "check.hpp"
#include "fixed_trailer.hpp"
#include "guard.hpp"
#include "maneuver.hpp"
#include "files.hpp"
#include "maneuver_log.hpp"
#include "parking.hpp"
#include "parking_astra.hpp"
#include "evidence.hpp"
#include <limits>

using namespace dp;

struct Attempt {
    Scene scene;
    Telemetry t;
    Guard guard;
    Maneuver drive{Response{1, {-.6, -.3, 0., .3, .6}, .175}};
    Id seq{};
    Countdown display{};
    bool stuck{}, stuckGear{};
    double age{.02};
    bool weakStop{};
    double overshoot{};
    std::vector<std::string_view> reasons;
    Output output{};
    Log* core{};
    Log* plugin{};
    void preload() {
        std::stringstream file;
        Search offline;
        if (!offline.save(scene, file)) throw std::runtime_error("cannot save calibration");
        Search prepared;
        if (!prepared.load(scene, file)) throw std::runtime_error("cannot load calibration");
        drive = Maneuver{Response{1, {-.6, -.3, 0., .3, .6}, .175}, std::move(prepared)};
    }
    void report(ControlEvent e) {
        if (*e.reason) reasons.push_back(e.reason);
        if (plugin) plugin->record(e.name, e.reason, e.attempt, {}, {}, ControlData{e.authorization, e.seq, e.output, t});
    }
    explicit Attempt(Log* backend = nullptr, Log* inputs = nullptr) : core(backend), plugin(inputs) {
        t.captured = 1000000;
        t.available = (1 << channelCount) - 1;
        t.paused = 0;
        t.connected = 1;
        fixedTrailer(t.geometry);
        t.engineGear = 1;
        t.job = 1;
        scene.version = scene.targetId = 1;
        scene.reason = "clear";
        scene.vehicle = {3.6, .4, 7, .6, .8, .12, .15, .85, 1.15, .1,
            {{false, 3, 0, 2, 1.25}, {false, 0, 0, 2, 1}, {true, 2, 0, 6, 1.25}}, .35, .5};
        scene.rig = {{14.6, 0, 0}, {8, 0, 0}, 0};
        scene.yard = {{}, 45, 32};
        output = guard.tick(t.captured, t, {.start=true}, true, 42, {}, [&](ControlEvent e){ report(e); });
    }
    void place(Pose trailer, double beta) {
        auto& v = scene.vehicle;
        auto pin = offset(trailer, v.drawbar);
        pin.angle += beta;
        scene.rig = {offset(pin, -v.hitch), trailer, beta};
    }
    Decision step(Id intervalUs = 20000) {
        const double dt = double(intervalUs) / 1e6;
        t.captured += intervalUs;
        t.serviceBrake = output.brake;
        t.accelerator = output.throttle;
        t.steer = output.steer;
        if (output.up || output.down) {
            CHECK(std::abs(t.speedMps) <= .02);
            if (!stuckGear) t.engineGear += output.up ? 1 : -1;
        }
        if (output.park) t.parked = !t.parked;
        CHECK(!output.throttle || t.engineGear != 0);
        double deceleration = weakStop && scene.rig.trailer.x < .05 ? .3 : 3.;
        double speedAlong = std::max(0., std::abs(t.speedMps) +
            (2 * t.accelerator - .35 * std::abs(t.speedMps) - deceleration * t.serviceBrake) * dt);
        t.speedMps = stuck ? 0 : t.engineGear * speedAlong;
        CHECK(speedAlong <= 5. / 3.6);
        if (std::hypot(scene.rig.trailer.x - scene.target.x, scene.rig.trailer.y - scene.target.y) < 1. &&
            t.speedMps < 0)
            CHECK(speedAlong <= 1. / 3.6);
        auto& rig = scene.rig;
        auto& v = scene.vehicle;
        const double ds = t.speedMps * dt;
        fixture::advance(rig, v, ds, t.steer);
        if (v.axle) t.angles.radians[4] = t.angles.radians[5] = float(rig.axleAngle);
        if (std::abs(t.speedMps) > .02) CHECK(std::abs(rig.articulation) < v.hard);
        CHECK(clearance(scene, scene.rig) > stoppingDistance(scene.vehicle, t.speedMps, age));
        auto decision = drive.next(42, guard.authorization(), ++seq, t, scene, age, display, 0, t.captured);
        auto round = decision.command.status.resumeRound;
        if (round != display.round) display = {round, t.captured};
        if (decision.tracking) overshoot = std::max(overshoot, decision.tracking->overshoot);
        if (core && decision.command.seq)
            recordManeuver(*core, guard.attempt(), t.captured, decision, t, scene);
        if (*decision.reason) reasons.push_back(decision.reason);
        output = guard.tick(t.captured, t, {}, true, 42, decision.command, [&](ControlEvent e){ report(e); });
        if (std::abs(t.speedMps) > .02 && guard.authorization())
            CHECK(std::abs(output.steer - t.steer) * v.maxSteer <= dt * v.steerRate + 1e-6);
        return decision;
    }
};

#include "placements.hpp"

#include "lyon.hpp"

void refinementFeedback(bool overshoot) {
    Attempt a;
    a.place({.48, 0, 0}, 0);
    auto next = [&] {
        a.t.captured += 20000;
        return a.drive.next(42, a.guard.authorization(), ++a.seq, a.t, a.scene, a.age, {}, 0, a.t.captured);
    };
    auto plan = next();
    a.t.engineGear = -1;
    auto move = next();
    CHECK(move.tracking && move.command.direction == -1);
    a.place({overshoot ? -.2 : .1, 0, 0}, 0);
    if (overshoot) {
        auto hold = next();
        CHECK(std::string_view(hold.reason) == "OVERSHOOT" && hold.retries == 1);
        CHECK(!hold.command.direction && hold.command.brake && !hold.command.stop);
    }
    auto aligned = next();
    CHECK(std::string_view(aligned.reason) == "ALIGNED");
    if (!overshoot) CHECK(aligned.tracking && aligned.tracking->progress > .3);
    CHECK(a.drive.refine(a.scene, a.t, a.t.captured, aligned));
    CHECK(aligned.plan == plan.plan + 1 && aligned.planStart.observation == a.t.captured);
    CHECK(!aligned.tracking && !aligned.saturationUs);
    auto correction = next();
    CHECK(correction.command.direction == (overshoot ? 1 : -1) && correction.retries == aligned.retries);
    CHECK(correction.plan == aligned.plan && correction.tracking && correction.tracking->progress == 0);
}

void compareLocalOnAstraFixture(std::ostream& report, std::optional<LyonStart> recorded = {}) {
    const auto plant = recorded ? fixture::LyonPlant::fromRecordedStart(*recorded) : fixture::LyonPlant{};
    Attempt run;
    run.scene.vehicle = fixture::lyonVehicle;
    run.scene.yard = fixture::lyonSafetyYard(recorded.has_value(), run.age);
    run.scene.target = fixture::bayTarget;
    run.scene.trailerSdkToModel = fixture::sdkToAxle;
    run.scene.rig = plant.rig;
    run.t.engineGear = plant.gear;
    run.t.geometry.config.steerable = run.t.angles.valid = run.t.angles.subscribed = 48;
    const auto start = run.t.captured;
    double minimum = clearance(run.scene, run.scene.rig);
    double distance{};
    int direction{};
    unsigned shifts{};
    for (unsigned step = 0; step < 9000 && run.guard.attempt(); ++step) {
        const auto previous = run.t.captured;
        run.step();
        distance += std::abs(run.t.speedMps) * (run.t.captured - previous) / 1e6;
        minimum = std::min(minimum, clearance(run.scene, run.scene.rig));
        if (std::abs(run.t.speedMps) > .02 && direction != run.t.engineGear) {
            if (direction) ++shifts;
            direction = run.t.engineGear;
        }
    }
    CHECK(!run.guard.attempt() && run.t.parked && std::abs(run.t.speedMps) <= .02 && run.output == Output{});
    CHECK(minimum > 0);
    CHECK(direction == -1 && std::ranges::find(run.reasons, "ALIGNED") != run.reasons.end());
    CHECK(atTarget(run.scene.rig, run.scene.target, run.scene.vehicle.arrival));
    const auto e = poseError(run.scene.rig.trailer, run.scene.target);
    const auto observation = recorded ? std::format(R"(,"start_observation":{})", recorded->observation) : "";
    const auto result = std::format(
        R"({{"source":"local_free_search_virtual_time","elapsed_ms":{},"requests":0,"shifts":{},"minimum_static_clearance_m":{},"distance_m":{},"final_error_m":{},"final_heading_error_rad":{},"terminal":"ALIGNED_AND_PARKED"{}}})",
        (run.t.captured - start) / 1000, shifts, minimum, distance, std::hypot(e.x, e.y),
        std::abs(e.angle), observation);
    report << result << '\n';
    CHECK(report.good());
    std::cout << result << '\n';
}

int main(int argc, char** argv) try {
    if (argc == 2 && std::string_view(argv[1]) == "astra-local-baseline") {
        std::ofstream report("astra-local-baseline.json");
        compareLocalOnAstraFixture(report);
        return 0;
    }
    if (argc == 2 && std::string_view(argv[1]) == "astra-lyon-local") {
        std::ofstream report("astra-lyon-local.jsonl");
        for (const auto& start : lyonStarts) compareLocalOnAstraFixture(report, start);
        return 0;
    }
    if (argc == 2 && (std::string_view(argv[1]) == "lyon-approach" ||
                      std::string_view(argv[1]) == "lyon-regression")) {
        lyonApproaches(std::string_view(argv[1]) == "lyon-approach");
        return 0;
    }
    if (argc == 1) {
        lyonRun(lyonStarts.back(), 1., false);
        lyonRun(lyonStarts.back(), -1., false);
    }
    if (argc == 2 && std::string_view(argv[1]) == "lyon") {
        std::cout << lyonColumns;
        lyonRun(lyonStarts.back(), 1., true);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "superseded") {
        const bool replan = argc > 2 && std::string_view(argv[2]) == "replan";
        const bool drift = argc > 2 && std::string_view(argv[2]) == "recovery";
        Source source{drift ? 20u : replan ? 19u : 18u, 42, "core"};
        Files sink(source);
        std::atomic<bool> observed{};
        Log log([&](std::string_view line) {
            if (line.find(R"("event":"plan")") != line.npos ||
                line.find(R"("event":"recovery")") != line.npos) observed = true;
            return sink(line);
        }, source);
        ParkingSession session(log);
        Attempt a;
        Observation obs{a.t, 0};
        obs.sample.geometry.build = {"1.62.0.65535"};
        obs.view = 1;
        obs.inspected = true;
        obs.reason = "marker";
        obs.profileVersion = 7;
        a.scene.available = 2;
        Response response{1, {-.6, -.3, 0., .3, .6}, .175};
        Message request{.instance = 42, .attempt = monoUs()};
        auto poll = [&] {
            ++request.seq;
            auto c = session.update(request);
            if (replan && c.authorization)
                log.record("control.request", c.status.reason.data(), request.attempt, {}, {},
                           ControlData{c.authorization, c.seq, {c.steer, c.throttle, c.brake}, obs.sample, c});
            return c;
        };
        auto observe = [&](Id id) {
            auto now = obs.sample.captured = monoUs();
            obs.rig = a.scene.rig;
            ObservationData data{evidence(id, obs, Frame{now}, a.scene), 0};
            session.observe(request.attempt, id, obs, Frame{now}, a.scene, response, 1, data, {}, "INVALID_PROFILE");
        };
        CHECK(poll().status.phase == Phase::checking);
        observe(1);
        CHECK(poll().status.phase == Phase::ready);
        request.authorization = request.attempt;
        request.released = true;
        CHECK(poll().status.phase == Phase::planning);
        // A second hold within the sampling interval leaves details for the obstruction to recover.
        if (replan) CHECK(poll().status.phase == Phase::planning);
        observe(2);
        // Withhold the next poll until a fresher pose supersedes the planning hold.
        eventually([&] { return observed.load(); });
        a.place({7.95, 0, 0}, 0);
        if (replan || drift) {
            observed = false;
            if (drift) a.place({7.95, .6, 0}, 0);
            else a.scene.reason = "blocked";
            observe(3);
            if (drift) {
                // Let the worker process the deviation before replacing its hold, without polling.
                eventually([&] { return observed.load(); });
                observed = false;
                a.place({7.95, 0, 0}, 0);
            }
            a.scene.reason = "clear";
            observe(4);
            eventually([&] { return observed.load(); });
            CHECK(poll().status.phase == Phase::planning);
            std::cout << request.seq;
            return 0;
        }
        observe(3);
        eventually([&] {
            auto c = poll();
            CHECK(!c.stop);
            return c.direction == -1;
        });
        std::cout << request.seq;
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "handover") {
        Log log([](std::string_view) { return true; }, {17, 42, "core"});
        ParkingSession session(log);
        Guard guard;
        Observation obs{};
        auto& t = obs.sample;
        t.available = (1u << channelCount) - 1;
        t.job = t.connected = obs.view = 1;
        fixedTrailer(t.geometry);
        t.paused = 0;
        t.geometry.build = {"1.62.0.65535"};
        obs.inspected = true;
        obs.profileVersion = 7;
        Scene scene;
        scene.version = scene.targetId = 1;
        scene.vehicle = {3.6, .4, 7, .6, .8, .12, .15, .85, 1.15, .1, {}, .35, .5};
        Response response{1, {-.6, -.3, 0., .3, .6}, .175};
        Message request{.instance = 42};
        std::string reason;
        auto input = [&](Command c, bool start = false) {
            t.captured = monoUs();
            return guard.tick(t.captured, t, {.start = start}, true, request.instance, c,
                [&](ControlEvent e) { if (std::string_view(e.name) == "authorization.revoked") reason = e.reason; },
                true);
        };
        auto observe = [&](Id id, bool blocked) {
            t.captured = monoUs();
            scene.reason = blocked ? "blocked" : "clear";
            scene.available = blocked ? .2 : 2;
            ObservationData data{};
            session.observe(request.attempt, id, obs, Frame{t.captured}, scene, response, 1, data, {}, "INVALID_PROFILE");
        };
        CHECK(input({}, true) == (Output{.brake = 1}));
        request.attempt = guard.attempt();
        ++request.seq;
        CHECK(session.update(request).status.phase == Phase::checking);
        t.serviceBrake = 1;
        observe(1, false);
        ++request.seq;
        CHECK(input(session.update(request)) == (Output{.brake = 1}));
        request.authorization = guard.authorization();
        CHECK(request.authorization && request.authorization == request.attempt);
        // New obstacle between the ready reply and delivery of the grant.
        observe(2, true);
        ++request.seq;
        CHECK(input(session.update(request)) == (Output{.brake = 1}));
        CHECK(!guard.authorization() && reason == "BLOCKED");
        observe(3, false);
        ++request.seq;
        CHECK(session.update(request).stop);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "saturation") {
        Attempt lost;
        for (int i = 0; i < 80; ++i) lost.step();
        for (int i = 0; i < 40; ++i) {
            lost.place({lost.scene.rig.trailer.x, .4, -.12}, .16);
            lost.step();
            if (lost.output.brake == 1) break;
        }
        CHECK(std::ranges::find(lost.reasons, "SATURATION") != lost.reasons.end());
        CHECK(lost.output.brake == 1 && !lost.output.throttle);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "trace") {
        Source source{17, 42, "core"};
        Files sink(source);
        Log log(std::ref(sink), source);
        Source control{17, 43, "plugin"};
        Files input(control);
        Log plugin(std::ref(input), control);
        Attempt trapped(&log, &plugin);
        trapped.scene.yard = {{11.8, 0, 0}, 8.4, 2};
        for (int i = 0; i < 50 && trapped.guard.attempt(); ++i) {
            trapped.step();
            CHECK(!trapped.output.throttle && !trapped.output.up && !trapped.output.down);
        }
        CHECK(trapped.t.parked && !trapped.guard.attempt());
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "invalid") {
        Attempt nearLimit;
        auto& t = nearLimit.t;
        const auto start = nearLimit.guard.authorization();
        // The scene waited for the worker. No search may start once its age consumes the last budget.
        Attempt late;
        late.t.captured = start + 180000000 - 62507;
        auto exhausted = late.drive.next(42, start, 1, late.t, late.scene, .062507, {});
        CHECK(exhausted.command.stop && std::string_view(exhausted.reason) == "EXPIRED");
        CHECK(!exhausted.remainingUs && !exhausted.plan);
        CHECK(!exhausted.planStart.observation && !exhausted.planStart.captured);
        for (double age : {-1., .21, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
            Attempt invalid;
            auto rejected = invalid.drive.next(42, start, 1, invalid.t, invalid.scene, age, {});
            CHECK(rejected.command.stop && std::string_view(rejected.reason) == "STALE_TELEMETRY");
            CHECK(!rejected.plan);
        }
        t.captured = start + 179800000;
        auto plan = nearLimit.drive.next(42, start, 1, t, nearLimit.scene, .02, {});
        CHECK(!plan.command.stop && !plan.command.direction);
        CHECK(plan.remainingUs == 180000);
        t.captured = start + 179830000;
        auto move = nearLimit.drive.next(42, start, 2, t, nearLimit.scene, .02, {});
        CHECK(move.command.direction == -1);
        CHECK(move.command.expires == start + 179990000);
        t.captured = start + 180000000 - 62505;
        move = nearLimit.drive.next(42, start, 3, t, nearLimit.scene, .062504, {});
        CHECK(move.remainingUs == 1);
        CHECK(move.command.direction == -1);
        CHECK(move.command.expires == start + 180000000);
        t.captured = start + 179990000;
        move = nearLimit.drive.next(42, start, 4, t, nearLimit.scene, .02, {});
        CHECK(move.command.stop && !move.command.direction && !move.remainingUs);
        CHECK(std::string_view(move.reason) == "EXPIRED");
        Attempt stale;
        stale.age = .21;
        stale.step();
        CHECK(!stale.guard.authorization());
        Attempt aligned;
        aligned.scene.rig.truck.x -= 8;
        aligned.scene.rig.trailer.x = 0;
        for (int i = 0; i < 10 && aligned.guard.attempt(); ++i) {
            aligned.step();
            CHECK(!aligned.output.throttle && !aligned.output.down);
        }
        CHECK(std::ranges::find(aligned.reasons, "ALIGNED") != aligned.reasons.end());
        CHECK(aligned.t.parked);
        for (std::string_view failure : {"TARGET_CHANGED", "FOLD_LIMIT", "EXPIRED", "STALE_TELEMETRY"}) {
            Attempt a;
            a.step(); // stationary, fresh scene required before releasing the brake
            if (failure == "TARGET_CHANGED") ++a.scene.targetId;
            if (failure == "FOLD_LIMIT") {
                auto& rig = a.scene.rig;
                rig.articulation = rig.truck.angle = 1.16;
                rig.truck = offset({15, 0, 1.16}, -.4);
            }
            if (failure == "EXPIRED") a.t.captured += 180000000;
            if (failure == "STALE_TELEMETRY") a.t.captured += 300000;
            a.step();
            CHECK(!a.guard.authorization() && a.output.brake == 1);
            CHECK(std::ranges::find(a.reasons, failure) != a.reasons.end());
        }
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "deviation") {
        Attempt folded;
        for (int i = 0; i < 20; ++i) folded.step();
        auto& r = folded.scene.rig;
        r.articulation = .87;
        r.truck = offset({r.trailer.x + 7, 0, .87}, -.4);
        folded.step();
        CHECK(folded.output.brake == 1 && !folded.output.throttle);
        CHECK(std::ranges::find(folded.reasons, "PULL_REQUIRED") != folded.reasons.end());
        for (int i = 0; i < 300 && folded.t.speedMps <= .02; ++i) folded.step();
        CHECK(folded.t.speedMps > .02);
        Attempt drift;
        for (int i = 0; i < 65; ++i) drift.step();
        CHECK(drift.t.speedMps < -.5);
        auto& rig = drift.scene.rig;
        rig.truck.y = rig.trailer.y = .58;
        drift.step();
        CHECK(drift.output.brake == 1 && !drift.output.throttle);
        for (int i = 0; i < 8000 && drift.guard.attempt(); ++i) drift.step();
        CHECK(std::ranges::find(drift.reasons, "DEVIATION") != drift.reasons.end());
        CHECK(std::abs(rig.trailer.x) < .3 && std::abs(rig.trailer.y) < .3);
        CHECK(drift.t.parked && std::abs(rig.trailer.angle) < .06);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "stuck") {
        Attempt interrupted;
        for (int i = 0; i < 3; ++i) {
            interrupted.stuck = true;
            for (int j = 0; j < 175 && interrupted.guard.attempt(); ++j) interrupted.step();
            interrupted.stuck = false;
            for (int j = 0; j < 65 && interrupted.guard.attempt(); ++j) interrupted.step();
            CHECK(interrupted.guard.authorization() && interrupted.t.speedMps < -.2);
        }
        for (int i = 0; i < 1500 && interrupted.guard.attempt(); ++i) interrupted.step();
        CHECK(interrupted.t.parked && std::abs(interrupted.scene.rig.trailer.x) < .3);
        Attempt weak;
        weak.weakStop = true;
        for (int i = 0; i < 2000 && weak.guard.attempt(); ++i) weak.step();
        CHECK(weak.scene.rig.trailer.x < -.01 && weak.overshoot > .01);
        Attempt jammed;
        jammed.stuck = true;
        for (int i = 0; i < 1200 && jammed.guard.attempt(); ++i) jammed.step();
        CHECK(!jammed.guard.attempt() && jammed.t.parked);
        CHECK(std::ranges::find(jammed.reasons, "NO_PROGRESS") != jammed.reasons.end());
        Attempt missing;
        missing.stuckGear = true;
        for (int i = 0; i < 150 && missing.guard.attempt(); ++i) {
            missing.step();
            CHECK(!missing.output.throttle);
        }
        CHECK(!missing.guard.attempt() && missing.t.parked);
        CHECK(std::ranges::find(missing.reasons, "SHIFT_FAILED") != missing.reasons.end());
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "placements") {
        placements();
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "blind") {
        Attempt obsolete;
        ++obsolete.scene.version;
        for (int i = 0; i < 50 && obsolete.guard.attempt(); ++i) {
            obsolete.step();
            CHECK(!obsolete.output.down && !obsolete.output.throttle);
        }
        CHECK(!obsolete.guard.attempt());
        CHECK(std::ranges::find(obsolete.reasons, "INVALID_PROFILE") != obsolete.reasons.end());
        Attempt blind;
        blind.scene.reason = "unconfirmed";
        blind.t.parked = 1;
        for (int i = 0; i < 50 && blind.guard.attempt(); ++i) {
            blind.step();
            CHECK(!blind.output.park && !blind.output.down && !blind.output.throttle);
        }
        CHECK(!blind.guard.attempt() && blind.t.parked);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "obstacle") {
        Attempt late;
        late.step();
        late.scene.reason = "blocked";
        late.step();
        const auto firstBlock = late.t.captured;
        auto replanning = late;
        while (replanning.t.captured < firstBlock + 14960000) replanning.step();
        replanning.scene.reason = "clear";
        replanning.t.captured += 20000;
        // Only 1 us remains for replanning. An exhausted wait cannot start another round.
        auto timeout = replanning.drive.next(42, replanning.guard.authorization(), ++replanning.seq,
                                             replanning.t, replanning.scene, .019999, {});
        CHECK(timeout.command.stop && std::string_view(timeout.reason) == "BLOCKED_TIMEOUT");
        while (late.t.captured < firstBlock + 11940000) late.step();
        late.scene.reason = "clear";
        while (late.t.captured < firstBlock + 14960000) {
            late.step();
            CHECK(late.guard.authorization() && late.output.brake == 1);
        }
        CHECK(late.display.shown == firstBlock + 11980000);
        // A valid recovery request with 1 ms to spare must not survive late delivery.
        auto timely = late;
        timely.t.captured += 20000;
        auto resume = timely.drive.next(42, timely.guard.authorization(), ++timely.seq,
                                        timely.t, timely.scene, .019, timely.display);
        CHECK(resume.command.direction == -1 && !resume.command.stop);
        CHECK(resume.command.expires == firstBlock + 15000000);
        CHECK(resume.planStart.captured > firstBlock && resume.planStart.captured < late.display.shown);
        CHECK(resume.planStart.observation == resume.planStart.captured);
        // The full notice elapsed on this frame, but its 20 ms age uses up the 15 s wait.
        late.step();
        CHECK(!late.guard.authorization() && late.output.brake == 1);
        CHECK(!late.output.down && !late.output.throttle);
        for (int i = 0; i < 10 && late.guard.attempt(); ++i) late.step();
        CHECK(late.t.parked && !late.guard.attempt());

        Attempt neutral;
        for (int i = 0; i < 8 && !neutral.output.down; ++i) neutral.step();
        CHECK(neutral.output.down);
        neutral.scene.reason = "blocked";
        for (int i = 0; i < 125 && neutral.guard.attempt(); ++i) {
            neutral.step();
            CHECK(!neutral.output.down && !neutral.output.throttle);
        }
        CHECK(neutral.guard.authorization() && neutral.t.engineGear == 0);
        neutral.scene.reason = "clear";
        for (int i = 0; i < 1500 && neutral.guard.attempt(); ++i) neutral.step();
        CHECK(neutral.t.parked && std::abs(neutral.scene.rig.trailer.x) < .3);
        Attempt entered;
        entered.t.parked = 1;
        entered.step();
        CHECK(entered.output.brake == 1 && !entered.output.park);
        entered.scene.obstacles.push_back({{3, 0, 0}, .35, 5});
        for (int i = 0; i < 25 && entered.guard.attempt(); ++i) {
            entered.step();
            CHECK(!entered.output.throttle && !entered.output.park);
        }
        CHECK(entered.t.parked && entered.scene.rig.trailer.x == 8);
        Attempt moving;
        for (int i = 0; i < 100 && moving.t.speedMps >= -.8; ++i) moving.step();
        CHECK(moving.t.speedMps < -.8);
        double tail = moving.scene.rig.trailer.x - 4.;
        moving.scene.obstacles.push_back({{tail - 1.05, 0, 0}, .1, 2});
        moving.step();
        CHECK(moving.output.brake == 1 && !moving.output.throttle);
        for (int i = 0; i < 100; ++i) moving.step();
        CHECK(std::abs(moving.t.speedMps) <= .02 && moving.output.brake == 1);
        moving.scene.obstacles.clear();
        for (int i = 0; i < 75; ++i) moving.step();
        CHECK(std::ranges::find(moving.reasons, "RESUMING") != moving.reasons.end());
        moving.scene.obstacles.push_back({{tail - 1.05, 0, 0}, .1, 2});
        moving.step();
        CHECK(moving.output.brake == 1 && !moving.output.throttle);
        moving.scene.obstacles.clear();
        for (int i = 0; i < 150; ++i) {
            moving.step();
            CHECK(!moving.output.throttle);
        }
        for (int i = 0; i < 2500 && moving.guard.attempt(); ++i) moving.step();
        CHECK(moving.t.parked && std::abs(moving.scene.rig.trailer.x) < .3);
        return 0;
    }
    for (double sign : {-1., 1.}) {
        Attempt recovery;
        recovery.place({8, 0, 0}, sign * .75);
        auto& rig = recovery.scene.rig;
        rig.axleAngle = -sign * .44;
        recovery.scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
        recovery.t.engineGear = -1;
        recovery.t.steer = sign * .65;
        TravelSegment leg{-1, {{rig}, {rig, 1.}}};
        Tracking tracking;
        auto correction = tracking.follow(leg, recovery.scene, recovery.t, .16,
                                           Response{1, {-.6, -.3, 0., .3, .6}, .175});
        // With this axle lock, a 0.39 rad tractor angle still increases the fold.
        CHECK(sign * correction.steer * .6 > .40);
    }
    Attempt missingWheel;
    missingWheel.t.geometry.config.steerable = 0x30;
    auto rejected = missingWheel.step();
    CHECK(rejected.command.stop && !rejected.command.direction && !missingWheel.output.throttle);

    Attempt articulated;
    articulated.t.geometry.config.steerable = 0x30;
    articulated.t.angles.valid = articulated.t.angles.subscribed = 0x30;
    articulated.scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
    articulated.place({8, .35, .05}, .1);
    articulated.scene.rig.axleAngle = -.05;
    articulated.drive = Maneuver{Response{1, {-.6, -.3, 0., .3, .6}, .175}, {}, Strategy::pullForward};
    bool forward{}, reverse{};
    for (int i = 0; i < 9000 && articulated.guard.attempt(); ++i) {
        articulated.step();
        forward |= articulated.t.speedMps > .02;
        reverse |= articulated.t.speedMps < -.02;
    }
    CHECK(forward && reverse && articulated.t.parked && atTarget(articulated.scene.rig, articulated.scene.target));

    for (bool forwardBlocked : {false, true}) {
        Attempt advised;
        advised.drive = Maneuver{Response{1, {-.6, -.3, 0., .3, .6}, .175}, {}, Strategy::pullForward};
        if (forwardBlocked) advised.scene.obstacles.push_back({{20.3, 0, 0}, .2, 5});
        bool pulled{}, reversed{};
        for (int i = 0; i < 9000 && advised.guard.attempt(); ++i) {
            advised.step();
            pulled |= advised.t.speedMps > .02;
            reversed |= advised.t.speedMps < -.02;
        }
        CHECK(pulled == !forwardBlocked && reversed);
        CHECK(advised.t.parked && atTarget(advised.scene.rig, advised.scene.target));
    }
    refinementFeedback(false);
    refinementFeedback(true);
    Attempt a;
    a.scene.obstacles = {{{0, 2.6, 0}, 5, .5}, {{0, -2.6, 0}, 5, .5}};
    a.scene.fixedCount = a.scene.obstacles.size();
    a.scene.calibratedYard = a.scene.yard;
    a.preload();
    for (int i = 0; i < 9000 && a.guard.attempt(); ++i) a.step();
    CHECK(std::abs(a.scene.rig.trailer.x) < .3);
    CHECK(std::ranges::find(a.reasons, "ALIGNED") != a.reasons.end());
    CHECK(a.t.parked && std::abs(a.t.speedMps) <= .02);

    for (double side : {-1., 1.}) {
        Attempt b;
        auto& rig = b.scene.rig;
        b.place({12, side * 1.8, .24 * side}, .2 * side);
        if (side > 0) b.age = .08;
        for (int i = 0; i < 9000 && b.guard.attempt(); ++i) b.step(side > 0 ? 80000 : 20000);
        CHECK(std::abs(rig.trailer.x) < .3 && std::abs(rig.trailer.y) < .3);
        CHECK(std::abs(rig.trailer.angle) < .06);
        CHECK(std::ranges::find(b.reasons, "ALIGNED") != b.reasons.end());
        CHECK(b.t.parked && std::abs(b.t.speedMps) <= .02);
    }
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
