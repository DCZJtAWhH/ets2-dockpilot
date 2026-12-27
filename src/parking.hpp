#pragma once
#include "maneuver_log.hpp"
#include "astra.hpp"
#include "files.hpp"
#include <fstream>
#include <utility>

namespace dp {
// A world version binds one exact vehicle, site, view and control calibration.
// Local developer files do not put a combination on the supported list.
inline bool supported(const Telemetry& t, Id world, Id profile) {
    struct Combination { std::string_view build; Id world, profile; };
#ifdef DOCKPILOT_FAKE_CAPTURE
    constexpr std::array<Combination, 2> verified{{{"1.62.0.65535", 1, 7}, {"1.62.0.65535", 5, 7}}};
#else
    constexpr std::array<Combination, 0> verified{};
#endif
    return std::ranges::any_of(verified, [&](auto c) {
        return c.world == world && c.profile == profile && matchesCode(t.geometry.build, c.build);
    });
}

inline std::optional<Response> parkingProfile(const fs::path& folder) {
    std::ifstream file(folder / "parking.txt");
    Id world{};
    std::array<double, 5> wheel{};
    double gain{};
    if (!(file >> world >> wheel[0] >> wheel[1] >> wheel[2] >> wheel[3] >> wheel[4] >> gain) ||
        !(file >> std::ws).eof()) return {};
    return Response(world, wheel, gain);
}

class ParkingSession {
    struct Work {
        Id instance, attempt, observation, captured;
        Telemetry sample;
        Scene scene;
        Response response;
        ObservationData evidence;
        fs::path folder;
    };
    struct Attempt {
        Id id{}, instance{}, grant{}, target{}, world{}, observation{}, captured{}, controlled{};
        Id logged{}, plan{}, segment{};
        Id obstruction{}, waitUntil{}, firstMotion{};
        Countdown countdown{};
        Phase phase{};
        std::string_view lastReason{};
        bool offered{}, released{};
        Status status{};
        std::optional<Work> pending;
        struct Reading {
            Id job, epoch, profile, observation, captured;
            unsigned view;
            Rig rig;
            astra::Target target;
        };
        std::optional<Reading> reading;
        struct ViewChange {
            Id requested, job, epoch, profile;
            Rig rig;
        };
        std::optional<ViewChange> viewChange;
        std::optional<astra::Request> request;
        std::optional<astra::Reply> reply;
        struct Result { Decision decision; Work work; };
        std::optional<Result> result;
        void blocked(Id capturedAt) {
            const auto deadline = capturedAt + Countdown::waitLimitUs;
            if (!waitUntil || deadline < waitUntil) waitUntil = deadline;
        }
    } active;
    astra::Transport transport;
    Log& log;
    std::mutex mutex;
    std::condition_variable_any changed;
    bool offline{};
    std::jthread worker;

    bool failed() const {
        auto phase = active.status.phase;
        return phase == Phase::incomplete || phase == Phase::rejected;
    }
    bool stopping() const { return failed() || active.status.phase == Phase::accepted; }
    void stop(const char* reason) {
        if (failed()) return;
        auto& status = active.status;
        status.phase = active.grant ? Phase::incomplete : Phase::rejected;
        strcpy_s(status.reason.data(), status.reason.size(), reason);
        active.result.reset();
        active.request.reset();
        active.pending.reset();
        if (!active.grant) log.record("attempt.rejected", reason, active.id);
    }
    static bool samePose(Pose a, Pose b) {
        return std::hypot(a.x - b.x, a.y - b.y) <= .02 && std::abs(wrap(a.angle - b.angle)) <= .005;
    }
    static bool stillBraked(const Telemetry& t) {
        return t.has(speed) && t.has(brake) && t.serviceBrake >= .95 && std::abs(t.speedMps) <= .02;
    }
    void changeView(Id frame, const Observation& obs, unsigned requested) {
        active.viewChange.emplace(Attempt::ViewChange{frame, obs.sample.job, obs.sample.epoch,
                                                       obs.profileVersion, *obs.rig});
        active.status.phase = Phase::switching;
        active.status.requestedView = requested;
        active.reply.reset();
    }
    bool currentReading(const astra::Request& request) const {
        return active.id == request.attempt && active.instance == request.instance &&
               active.status.phase == Phase::interpreting && active.reading &&
               active.reading->observation == request.observation;
    }
    void compute(std::stop_token stopToken) {
        std::optional<Maneuver> drive;
        Id attempt{}, aligned{};
        bool adjusted{};
        while (!stopToken.stop_requested()) {
            std::unique_lock lock(mutex);
            if (!changed.wait(lock, stopToken, [&] {
                return active.request || active.pending || (drive && active.grant != attempt);
            })) return;
            if (active.request) {
                auto request = std::move(*active.request);
                active.request.reset();
                lock.unlock();
                auto reply = astra::interpret(request, [&](std::string body) {
                    {
                        std::lock_guard guard(mutex);
                        if (stopToken.stop_requested() || !currentReading(request) ||
                            monoUs() - active.captured >= Command::lifetimeUs)
                            throw std::runtime_error("expired observation");
                    }
                    return transport(std::move(body));
                });
                lock.lock();
                const bool current = currentReading(request);
                if (current) active.reply = reply;
                lock.unlock();
                log.record("astra.review", !current ? "SUPERSEDED" : reply.proposal ? "" : reply.failure,
                           request.attempt, {}, {reply.diagnostics(request), {}});
                continue;
            }
            if (!active.pending) {
                lock.unlock();
                drive.reset();
                attempt = 0;
                continue;
            }
            auto work = std::move(*active.pending);
            auto obstruction = std::exchange(active.obstruction, Id{});
            auto countdown = active.countdown;
            active.pending.reset();
            lock.unlock();
            if (attempt != work.attempt) {
                attempt = work.attempt;
                aligned = 0;
                adjusted = false;
                Search search;
                std::ifstream cache(work.folder / (std::to_string(work.scene.targetId) + ".dps"),
                                    std::ios::binary);
                if (!search.load(work.scene, cache)) search.prepare(work.scene);
                drive.emplace(work.response, std::move(search));
            }
            auto decision = drive->next(work.instance, attempt, 0, work.sample, work.scene,
                                        double(monoUs() - work.captured) / 1e6, countdown, obstruction, work.observation);
            if (std::string_view(decision.reason) == "ALIGNED") {
                if (!aligned) aligned = work.captured;
                decision.command.stop = false;
                if (work.captured - aligned >= 750000) {
                    if (!adjusted && drive->refine(work.scene, work.sample, work.observation, decision)) {
                        decision.reason = "REFINING";
                        adjusted = true;
                    } else {
                        decision.command.stop = true;
                        decision.reason = "NOT_RECOGNIZED";
                    }
                }
            } else aligned = 0;
            // Prepare evidence before taking the pipe lock. No command has been issued.
            ObservationData evidence;
            if (decision.recoveryReason || (decision.plan && decision.planStart.observation == work.observation))
                evidence = maneuverData(work.observation, decision, work.sample, work.scene);
            lock.lock();
            if (active.grant != attempt || active.instance != work.instance || stopping()) continue;
            // A newer frame can supersede this hold before the pipe polls the result.
            if (!evidence.fields.empty()) {
                if (!work.evidence.fields.empty())
                    log.record("observation", "", attempt, {}, std::exchange(work.evidence, {}));
                if (decision.recoveryReason)
                    log.record("recovery", decision.recoveryReason, attempt, {}, std::move(evidence));
                else {
                    log.record("plan", decision.reason, attempt, {}, std::move(evidence));
                }
            }
            if (decision.blockedSince) active.blocked(decision.blockedSince);
            if (decision.command.stop) {
                stop(decision.reason);
            } else if (active.observation != work.observation) {
                // A slow search can only produce a hold. The next cycle must
                // validate its route against the latest live occupancy.
                continue;
            } else {
                auto& status = active.status;
                std::string_view reason = decision.reason;
                status.phase = reason == "BLOCKED" || reason == "ALIGNED" || reason == "UNCONFIRMED" ? Phase::waiting :
                    reason == "RESUMING" ? Phase::resuming :
                    decision.command.direction > 0 ? Phase::adjusting :
                    decision.command.direction < 0 ? Phase::reversing : Phase::planning;
                status.seconds = unsigned((decision.resumeUs + 999999) / 1000000);
                status.resumeRound = decision.command.status.resumeRound;
                strcpy_s(status.reason.data(), status.reason.size(), decision.reason);
            }
            active.result.emplace(decision, std::move(work));
        }
    }
public:
    explicit ParkingSession(Log& journal, astra::Transport send = {}) : transport(std::move(send)), log(journal), worker([this](std::stop_token token) {
        try { compute(token); }
        catch (...) {
            std::lock_guard lock(mutex);
            offline = true;
            if (active.id) stop("OBSERVER_ERROR");
        }
    }) {}

    Id attempt() {
        std::lock_guard lock(mutex);
        return active.id;
    }

    // Only a granted, independently verified target can survive self-occlusion.
    Id lockedTarget(Id id, const Observation& obs) {
        std::lock_guard lock(mutex);
        const auto& t = obs.sample;
        if (!id || active.grant != id || !active.reading || failed() || !active.released ||
            active.firstMotion <= id || active.firstMotion >= t.captured ||
            active.reading->job != t.job || active.reading->epoch != t.epoch ||
            active.reading->view != obs.view || !obs.inspected || t.paused) return 0;
        return active.target;
    }

    // Pipe owner. Never wait on capture, cache reads, or the route search.
    Command update(const Message& request) {
        std::unique_lock lock(mutex);
        auto id = request.testAuthorization ? 0 : request.attempt;
        if (active.id != id || active.instance != request.instance) {
            active = {};
            active.id = id;
            active.instance = request.instance;
            active.status.phase = Phase::checking;
            changed.notify_one();
        }
        if (!id || request.instance != active.instance) return {};
        auto now = monoUs();
        auto& status = active.status;
        if (offline) stop("OBSERVER_ERROR");
        if (now - id >= 4000000 && !active.target) stop("VIEW_LOST");
        if (request.authorization && !active.grant) {
            if (request.authorization != id || !active.offered) return {};
            // A rejection may cross a grant in flight. Return only a stop
            // with the original cause, so Guard can revoke immediately.
            active.grant = id;
            status.phase = failed() ? Phase::incomplete : Phase::planning;
        }
        if (request.authorization != active.grant) return {};
        active.released = request.released;
        active.firstMotion = request.firstMotion;
        active.countdown = request.countdown;
        if (now - id >= Command::parkingLimitUs) stop("EXPIRED");
        // The driver may still be holding the brake, or a search may be running.
        if (active.waitUntil && now >= active.waitUntil) stop("BLOCKED_TIMEOUT");
        if (status.phase == Phase::switching && active.viewChange && now - active.viewChange->requested >= 3000000)
            stop("ASTRA_VIEW_UNAVAILABLE");
        if (status.phase == Phase::accepted) active.waitUntil = 0;
        if (active.captured && now - active.captured >= Command::lifetimeUs) stop("VIEW_LOST");
        Command command{request.instance, active.grant, request.seq, now, now + Command::lifetimeUs, 0, 0, 0, 1};
        command.stop = active.grant && stopping();
        command.status = status;
        if (status.phase == Phase::ready) active.offered = true;
        if (active.result) {
            auto [d, work] = std::move(*active.result);
            active.result.reset();
            command.direction = d.command.direction;
            command.steer = d.command.steer;
            command.throttle = d.command.throttle;
            command.brake = d.command.brake;
            if (command.direction) command.expires = Command::motionExpiry(id, active.captured, active.waitUntil);
            if (active.phase != status.phase || d.plan != active.plan || active.lastReason != d.reason ||
                d.segment != active.segment || now - active.logged >= 500000) {
                active.logged = now;
                active.plan = d.plan;
                active.segment = d.segment;
                active.phase = status.phase;
                active.lastReason = d.reason;
                lock.unlock();
                d.command = command;
                if (!work.evidence.fields.empty())
                    log.record("observation", "", id, {}, std::move(work.evidence));
                recordManeuver(log, id, work.observation, d, work.sample, work.scene);
                lock.lock();
                if (command.direction && (active.observation != work.observation || stopping() ||
                                          command.expires <= monoUs())) return {};
            }
            if (command.direction && !d.blockedSince) active.waitUntil = 0;
        } else if (status.phase == Phase::adjusting || status.phase == Phase::reversing) {
            return {}; // No new observation. Guard still enforces the original expiry.
        }
        return command;
    }

    // Vision owner. Only a new image and its aligned telemetry may release a hold.
    void observe(Id id, Id seq, const Observation& obs, const Frame& image, Scene scene,
                 const std::optional<Response>& response, unsigned view, ObservationData& evidence,
                 const fs::path& folder, const char* failure, bool logNow = false, unsigned alternateView = 0) {
        std::lock_guard lock(mutex);
        if (!id || id != active.id || failed()) return;
        const auto& t = obs.sample;
        const auto frame = image.captured;
        if (t.captured >= id) {
            if (scene.vehicle.axle) {
                if (!scene.vehicle.axle->matches(t, scene.rig.axleAngle)) return stop("STEERABLE_TRAILER");
            } else if (auto reason = t.geometry.trailerFailure()) return stop(reason);
        }
        auto& status = active.status;
        if (active.reading && (active.reading->job != t.job || active.reading->epoch != t.epoch ||
            active.reading->profile != obs.profileVersion || !matchesJob(t, "lyon", "tradeaux") ||
            t.paused || !t.has(coupling) || !t.connected))
            return stop("TARGET_CHANGED");
        if (active.target && active.world != scene.version) return stop("TARGET_CHANGED");
        if (!response) return stop(failure);
        if (t.captured >= id && !supported(t, scene.version, obs.profileVersion)) return stop("UNSUPPORTED");
        if (active.target && !frame) return stop("VIEW_LOST");
        if (frame < id || t.captured < id) return;
        auto captured = std::min(frame, t.captured);
        if (monoUs() - captured >= Command::lifetimeUs) return stop("VIEW_LOST");
        const bool calibrated = obs.view && (obs.view == view || obs.view == alternateView);
        if (status.phase == Phase::switching && active.viewChange) {
            const auto& change = *active.viewChange;
            if (captured <= change.requested || seq <= active.observation) return;
            if (change.job != t.job || change.epoch != t.epoch || change.profile != obs.profileVersion ||
                !obs.rig || !samePose(change.rig.truck, obs.rig->truck) || !samePose(change.rig.trailer, obs.rig->trailer))
                return stop("TARGET_CHANGED");
            if (!stillBraked(t) || t.paused || !t.has(coupling) || !t.connected)
                return stop("NOT_READY");
            active.captured = captured;
            active.observation = seq;
            if (!obs.inspected || status.view == obs.view) return;
            if (!calibrated || obs.view != status.requestedView) return stop("ASTRA_VIEW_UNAVAILABLE");
            active.reading.reset();
            active.reply.reset();
        }
        if (active.reading && active.reading->view != obs.view) return stop("TARGET_CHANGED");
        status.view = obs.view;
        if (!active.grant && !active.target && obs.view && view && !calibrated &&
            obs.inspected && obs.prompt == "none" && scene.reason == "unconfirmed") {
            status.phase = Phase::switching;
            status.requestedView = view;
            return;
        }
        if (status.phase == Phase::switching && obs.reason == "view_changed") return;
        if (!obs.inspected || !calibrated) return stop("VIEW_LOST");
        status.requestedView = 0;
        const bool lyon = matchesJob(t, "lyon", "tradeaux");
        const auto nextView = obs.view == view ? alternateView : view;
        if (!active.grant && lyon && !scene.targetId && scene.reason == "unconfirmed" && obs.reason == "no_marker") {
            if (!transport) return stop("ASTRA_DISABLED");
            if (active.target || active.viewChange || !nextView) return stop("ASTRA_VIEW_UNAVAILABLE");
            if (obs.rig && stillBraked(t) && obs.prompt == "none") changeView(frame, obs, nextView);
            return;
        }
        if (!scene.targetId || (active.target && scene.targetId != active.target))
            return stop("TARGET_CHANGED");
        if (!response->validFor(scene)) return stop("INVALID_PROFILE");
        if (!(scene.available > 0)) return stop("CONTACT_RISK");
        if (active.reading && (scene.unknown || scene.moving || scene.targetOccupied)) return stop("BLOCKED");
        active.captured = captured;
        active.observation = seq;
        active.result.reset();
        if (!active.grant) {
            if (obs.accepted) return stop("ALREADY_ACCEPTED");
            if (obs.prompt == "acceptance") return stop("OLD_PROMPT");
            if (scene.reason == "blocked") return stop("BLOCKED");
            if (scene.reason != "clear" || obs.prompt != "none" || std::abs(t.speedMps) > .02)
                return stop("NOT_READY");
            if (lyon) {
                if (!scene.vehicle.axle) return stop("INVALID_PROFILE");
                if (!transport) return stop("ASTRA_DISABLED");
                const auto local = astra::verify(obs, scene, image.image.size());
                if (!local) return stop("TARGET_CHANGED");
                if (scene.unknown || scene.moving || scene.targetOccupied || !(scene.available > scene.required))
                    return stop("BLOCKED");
                if (!active.reading && t.has(brake) && t.serviceBrake < .95) return;
                if (!stillBraked(t) || t.paused || !t.has(coupling) || !t.connected || !t.rearKnown ||
                    t.captured > frame || !obs.rig || !t.has(truckPose) || !t.has(trailerPose)) return stop("NOT_READY");
                if (!active.reading) {
                    if (!logNow && !evidence.fields.empty())
                        log.record("observation", "", id, {}, std::exchange(evidence, {}));
                    active.reading.emplace(Attempt::Reading{t.job, t.epoch, obs.profileVersion, seq, captured,
                                                            obs.view, scene.rig, *local});
                    active.target = scene.targetId;
                    active.world = scene.version;
                    active.request.emplace(astra::Request{active.instance, id, seq, captured, obs.view, std::move(scene),
                        t.speedMps, image.image, *local, frame, double(id + Command::parkingLimitUs - captured) / 1e6});
                    status.phase = Phase::interpreting;
                    changed.notify_one();
                    return;
                }
                const auto& reading = *active.reading;
                if (!samePose(reading.rig.truck, scene.rig.truck) || !samePose(reading.rig.trailer, scene.rig.trailer) ||
                    !local->matches(reading.target)) return stop("TARGET_CHANGED");
                if (!active.reply || captured <= reading.captured || seq <= reading.observation) return;
                // Planning replies still require local trajectory validation.
                if (!active.reply->proposal) return stop(active.reply->failure);
                if (active.reply->proposal->kind == astra::Kind::hold) return stop("ASTRA_STOP");
                if (active.reply->proposal->kind == astra::Kind::moreViews) {
                    if (!nextView || active.viewChange) return stop("ASTRA_VIEW_UNAVAILABLE");
                    changeView(frame, obs, nextView);
                    return;
                }
                const auto& modelEvidence = active.reply->proposal->evidence;
                if (!modelEvidence.confirms(*local)) return stop("TARGET_CHANGED");
                if (!modelEvidence.hazardsAgreeWith(scene)) return stop("ASTRA_EVIDENCE");
                return stop("ASTRA_UNVERIFIED");
            }
            const auto& v = scene.vehicle;
            const double curvature = std::tan(v.maxSteer) / v.wheelbase;
            constexpr double inputDelay = Command::lifetimeSeconds, telemetryDelay = .15, speedLimit = 5. / 3.6;
            status.reserve = (curvature + v.yawBound(1 + std::abs(v.hitch) * curvature)) *
                             (v.stopMetres + (inputDelay + telemetryDelay + v.lag) * speedLimit);
            status.hard = v.hard;
            status.phase = Phase::ready;
            active.target = scene.targetId;
            active.world = scene.version;
            return;
        }
        if (obs.accepted && scene.reason == "clear") {
            const bool parked = t.has(parkingBrake) && t.parked && std::abs(t.speedMps) <= .02;
            if (parked && !atTarget(scene.rig, scene.target)) return stop("UNCONFIRMED");
            status.phase = Phase::accepted;
            if (!status.firstAcceptance) status.firstAcceptance = t.captured;
            status.parkedSample = parked ? t.captured : 0;
            status.reason = {};
            active.pending.reset();
            return;
        }
        if (status.phase == Phase::accepted || obs.prompt != "none") return stop("UNCONFIRMED");
        if (scene.reason == "blocked") {
            // A clear frame can replace this wait before either the worker or the pipe sees it.
            if (!active.waitUntil && !evidence.fields.empty()) {
                evidence.change = ObservationData::Change::blocked;
                log.record("observation", "BLOCKED", id, {}, std::exchange(evidence, {}));
            }
            active.blocked(t.captured);
            if (!active.obstruction) active.obstruction = t.captured;
            active.pending.reset();
            status.phase = Phase::waiting;
            status.resumeRound = 0;
            strcpy_s(status.reason.data(), status.reason.size(), "BLOCKED");
        }
        if (!active.released || active.controlled >= t.captured) return;
        active.controlled = t.captured;
        active.pending.emplace(Work{active.instance, id, seq, captured, t, std::move(scene),
                                    *response, logNow ? ObservationData{} : std::move(evidence), folder});
        changed.notify_one();
    }
};
}
