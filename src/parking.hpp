#pragma once
#include "maneuver_log.hpp"
#include "plan_validation.hpp"
#include "files.hpp"
#include "compatibility.hpp"
#include <fstream>
#include <utility>

namespace dp {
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
        std::optional<Observation> seen{};
        Id round{}, sourceObservation{};

        astra::PlanSnapshot snapshot() const { return {scene, *seen, instance, attempt, observation, captured, true}; }
    };
    struct Attempt {
        Id id{}, instance{}, grant{}, target{}, world{}, observation{}, captured{}, controlled{};
        Id logged{}, plan{}, segment{};
        Id obstruction{}, waitUntil{}, firstMotion{};
        Id round{};
        Id finalStopRound{};
        Countdown countdown{};
        Phase phase{};
        std::string_view lastReason{};
        bool offered{}, released{};
        Status status{};
        std::optional<Work> pending;
        struct Reading {
            Id observation, captured;
            astra::Target target;
            Scene scene;
            Observation source;
        };
        std::optional<Reading> reading;
        struct ViewChange {
            Id requested, job, epoch, profile;
            Rig rig;
        };
        std::optional<ViewChange> viewChange;
        std::optional<astra::Request> request;
        std::optional<astra::Reply> reply;
        std::optional<astra::PlanBinding> binding;
        struct Validation { Work latest; astra::Proposal proposal; };
        std::optional<Validation> validation;
        std::optional<astra::ValidatedPlan> candidate;
        std::variant<std::monostate, astra::Arrived, astra::Rejected> previous;
        std::optional<Scene> previousScene;
        Id stoppedAt{};
        Rig stoppedPose{};
        unsigned noProgress{};
        bool arming{}, following{};
        struct Result { Decision decision; Work work; };
        std::optional<Result> result;
        void blocked(Id capturedAt) {
            const auto deadline = capturedAt + Countdown::waitLimitUs;
            if (!waitUntil || deadline < waitUntil) waitUntil = deadline;
        }
    } active;
    astra::Transport transport;
    std::function<Id()> time;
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
    void cancelPlanning() {
        active.result.reset();
        active.request.reset();
        active.reply.reset();
        active.validation.reset();
        active.candidate.reset();
        active.pending.reset();
        active.arming = active.following = false;
    }
    void stop(const char* reason) {
        if (failed()) return;
        auto& status = active.status;
        status.phase = active.grant ? Phase::incomplete : Phase::rejected;
        strcpy_s(status.reason.data(), status.reason.size(), reason);
        cancelPlanning();
        if (!active.grant) log.record("attempt.rejected", reason, active.id);
    }
    static bool samePose(Pose a, Pose b) {
        return std::hypot(a.x - b.x, a.y - b.y) <= .02 && std::abs(wrap(a.angle - b.angle)) <= .005;
    }
    static bool stillBraked(const Telemetry& t) {
        return t.has(speed) && t.has(brake) && t.serviceBrake >= .95 && std::abs(t.speedMps) <= .02;
    }
    static auto deadline(Id attempt, Id now) {
        return astra::plan_validation::roomInAttempt(attempt, now, std::chrono::steady_clock::now());
    }
    void ready(const Scene& scene, const Observation& obs) {
        const auto& v = scene.vehicle;
        if (v.axle) {
            if (!scene.rearLayout || !scene.rearLayout->valid()) return stop("INVALID_PROFILE");
            active.status.rearAxle = {v.axle->version, *scene.rearLayout, v.axle->maxAngle, v.axle->angleTolerance,
                                      obs.sample.geometry.build, scene.maxCargoKg};
        }
        active.status.parkingProfile = {scene.version, obs.profileVersion};
        const double curvature = std::tan(v.maxSteer) / v.wheelbase;
        constexpr double inputDelay = Command::lifetimeSeconds, telemetryDelay = .15, speedLimit = 5. / 3.6;
        active.status.reserve = (curvature + v.yawBound(1 + std::abs(v.hitch) * curvature)) *
                                (v.stopMetres + (inputDelay + telemetryDelay + v.lag) * speedLimit);
        active.status.hard = v.hard;
        active.status.phase = Phase::ready;
        active.status.reason = {};
    }
    void replan(const char* reason, std::variant<std::monostate, astra::Arrived, astra::Rejected> feedback,
                bool progress, Id stoppedAt = 0) {
        if (progress) active.noProgress = 0;
        else if (++active.noProgress >= 3) return stop("NO_PROGRESS");
        cancelPlanning();
        active.previous = std::move(feedback);
        active.previousScene.emplace(std::move(active.reading->scene));
        active.reading.reset();
        active.stoppedAt = stoppedAt;
        if (const auto* reached = std::get_if<astra::Arrived>(&active.previous)) active.stoppedPose = reached->actual;
        active.status.phase = active.grant ? Phase::planning : Phase::interpreting;
        strcpy_s(active.status.reason.data(), active.status.reason.size(), reason);
    }
    bool improved(const Scene& scene) const {
        const auto& source = active.reading->scene;
        const auto& v = scene.vehicle;
        auto alignment = [&](const Rig& rig) {
            const auto e = poseError(rig.trailer, scene.target);
            return std::abs(e.y) + v.drawbar * (std::abs(e.angle) + std::abs(rig.articulation));
        };
        return (std::abs(source.rig.articulation) >= v.recoverable && std::abs(scene.rig.articulation) < v.recoverable) ||
            alignment(scene.rig) + v.margin < alignment(source.rig) ||
            clearance(scene, scene.rig) > clearance(source, source.rig) + v.margin;
    }
    static astra::SpaceChange spaceChange(const Scene& before, const Scene& current) {
        auto difference = [&](const Scene& left, const Scene& right, std::string_view kind) {
            size_t changed{};
            for (size_t i = left.fixedCount; i < left.obstacles.size(); ++i) {
                if (left.obstacleKind(i) != kind) continue;
                const auto& box = left.obstacles[i];
                bool found{};
                for (size_t j = right.fixedCount; j < right.obstacles.size() && !found; ++j) {
                    if (right.obstacleKind(j) != kind) continue;
                    const auto& other = right.obstacles[j];
                    const auto distance = std::hypot(box.center.x - other.center.x, box.center.y - other.center.y);
                    found = std::max({distance, std::abs(box.halfLength - other.halfLength),
                                      std::abs(box.halfWidth - other.halfWidth)}) <= current.vehicle.margin;
                }
                if (!found) ++changed;
            }
            return changed;
        };
        return {difference(current, before, "occupied"), difference(before, current, "occupied"),
                difference(current, before, "unknown"), difference(before, current, "unknown")};
    }
    static astra::Rejected failedAction(const astra::PlanRejection& failure, std::span<const ParkingAction> actions) {
        auto feedback = failure.feedback();
        if (failure.action && failure.action <= actions.size()) feedback.failed = actions[failure.action - 1];
        return feedback;
    }
    static std::string roundFields(PlanTrace trace, Id source, Id captured, Id target, std::string_view check) {
        return planTraceFields(trace) + std::format(
            R"(,"request_observation":{},"captured_us":{},"target_id":{},"route_check":"{}")",
            source, captured, target, check);
    }
    static std::string roundFields(const Work& work, std::string_view check) {
        return roundFields({work.round, work.observation}, work.sourceObservation,
                           work.captured, work.scene.targetId, check);
    }
    void recordObservation(Id attempt, ObservationData& evidence) {
        if (!evidence.fields.empty()) log.record("observation", "", attempt, {}, std::exchange(evidence, {}));
    }
    void logRoute(const Work& work, std::string_view check, Id elapsedUs,
                  const astra::PlanValidation& validation) {
        auto fields = roundFields(work, check) + std::format(R"(,"validation_us":{})", elapsedUs);
        const char* reason = "";
        if (const auto* rejected = std::get_if<astra::PlanRejection>(&validation)) {
            reason = rejected->code();
            auto value = [](std::optional<double> v) { return v ? std::format("{}", *v) : "null"; };
            fields += std::format(R"(,"adopted":false,"failed_action":{},"available_m":{},"required_m":{})",
                rejected->action ? std::to_string(rejected->action) : "null",
                value(rejected->available), value(rejected->required));
            if (rejected->conflict) fields += std::format(R"(,"conflict_x_m":{},"conflict_y_m":{})",
                rejected->conflict->x, rejected->conflict->y);
        } else {
            const auto& plan = std::get<astra::ValidatedPlan>(validation);
            fields += std::format(R"(,"adopted":{},"first_direction":{},"action_count":{})",
                check == "release", plan.actions.front().direction, plan.actions.size());
        }
        log.record("astra.route", reason, work.attempt, {}, {std::move(fields), {}});
    }
    void logMeasuredStop(const Work& work, const Decision& decision) {
        const auto& action = *decision.action;
        const auto& rig = work.scene.rig;
        const auto actual = trailerSdkPose(work.scene, rig.trailer);
        const auto error = poseError(actual, action.trailer);
        auto fields = roundFields(work, "stop") + std::format(
            R"(,"action":{},"direction":{},"expected_x_m":{},"expected_y_m":{},"expected_rad":{},"expected_articulation_rad":{})"
            R"(,"actual_x_m":{},"actual_y_m":{},"actual_rad":{},"actual_articulation_rad":{})"
            R"(,"error_x_m":{},"error_y_m":{},"error_rad":{},"error_articulation_rad":{})",
            decision.stoppedAction, action.direction, action.trailer.x, action.trailer.y, action.trailer.angle,
            action.articulation, actual.x, actual.y, actual.angle, rig.articulation,
            error.x, error.y, error.angle, wrap(rig.articulation - action.articulation));
        log.record("astra.route", decision.reason, work.attempt, {}, {std::move(fields), {}});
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
               !stopping() && active.status.phase != Phase::switching && active.reading &&
               active.reading->observation == request.observation;
    }
    void observeAstra(const Observation& obs, const Frame& image, Scene scene, const Response& response,
                      ObservationData& evidence, const fs::path& folder, bool logNow, unsigned nextView) {
        const auto& t = obs.sample;
        auto& status = active.status;
        if (!transport) return stop("ASTRA_DISABLED");
        if (!scene.vehicle.axle) return stop("INVALID_PROFILE");
        const auto seq = active.observation;
        const auto captured = active.captured;
        const astra::PlanSnapshot latest{scene, obs, active.instance, active.id, seq, captured, true};
        if (active.binding && !active.binding->matches(latest)) return stop("TARGET_CHANGED");
        const auto local = astra::verify(obs, scene, image.image.size());
        if (active.following || active.arming || active.candidate) {
            // WorldModel has already enforced the locked-target exception for
            // self-occlusion. A new plan still requires fresh marker evidence.
            if (!local && (!active.following || scene.matches || !active.firstMotion ||
                           obs.reason != "no_marker")) return stop("TARGET_CHANGED");
            if (!active.grant || !active.released || active.controlled >= t.captured) return;
            if (scene.targetOccupied) scene.reason = "blocked";
            if (active.following && scene.reason == "blocked") {
                active.blocked(t.captured);
                if (!active.obstruction) active.obstruction = t.captured;
                status.phase = Phase::waiting;
                status.resumeRound = 0;
                strcpy_s(status.reason.data(), status.reason.size(), "BLOCKED");
            }
            active.controlled = t.captured;
            active.pending.emplace(Work{active.instance, active.id, seq, captured, t, std::move(scene), response,
                                        logNow ? ObservationData{} : std::move(evidence), folder, obs,
                                        active.round, active.reading->observation});
            changed.notify_one();
            return;
        }
        if (scene.unknown || scene.moving || scene.targetOccupied || scene.reason != "clear" ||
            !(scene.available > scene.required)) return stop("BLOCKED");
        if (!local) return stop("TARGET_CHANGED");
        if (!stillBraked(t) || !t.has(coupling) || !t.connected || !t.rearKnown ||
            t.captured > image.captured || !obs.rig || !t.has(truckPose) || !t.has(trailerPose)) {
            if (active.reading) return stop("NOT_READY");
            active.stoppedAt = 0;
            return;
        }
        if (!active.reading) {
            status.phase = active.grant ? Phase::planning : Phase::interpreting;
            if (!active.stoppedAt || !samePose(active.stoppedPose.truck, scene.rig.truck) ||
                !samePose(active.stoppedPose.trailer, scene.rig.trailer)) {
                active.stoppedAt = t.captured;
                active.stoppedPose = scene.rig;
                return;
            }
            if (t.captured <= active.stoppedAt || (active.grant && !active.released)) return;
            if (!logNow) recordObservation(active.id, evidence);
            if (!active.binding) active.binding.emplace(latest);
            active.target = scene.targetId;
            active.world = scene.version;
            active.reading.emplace(Attempt::Reading{seq, captured, *local, scene, obs});
            auto previous = active.previous;
            if (active.previousScene) {
                const auto changes = spaceChange(*active.previousScene, scene);
                if (auto* arrived = std::get_if<astra::Arrived>(&previous)) {
                    arrived->actual = scene.rig;
                    arrived->space = changes;
                }
                if (auto* rejected = std::get_if<astra::Rejected>(&previous)) rejected->space = changes;
            }
            active.request.emplace(astra::Request{active.instance, active.id, seq, captured, obs.view, std::move(scene),
                t.speedMps, image.image, *local, image.captured,
                double(active.id + Command::parkingLimitUs - captured) / 1e6, {}, std::move(previous), ++active.round});
            changed.notify_one();
            return;
        }
        const auto& reading = *active.reading;
        if (!samePose(reading.scene.rig.truck, scene.rig.truck) ||
            !samePose(reading.scene.rig.trailer, scene.rig.trailer) ||
            !local->matches(reading.target)) return stop("TARGET_CHANGED");
        if (!active.reply || captured <= reading.captured || seq <= reading.observation) return;
        auto reply = std::move(*active.reply);
        active.reply.reset();
        if (!reply.proposal) return stop(reply.failure);
        if (reply.proposal->kind == astra::Kind::hold) return stop("ASTRA_STOP");
        if (reply.proposal->kind == astra::Kind::moreViews) {
            if (!nextView || active.viewChange) return stop("ASTRA_VIEW_UNAVAILABLE");
            changeView(image.captured, obs, nextView);
            return;
        }
        const auto& modelEvidence = reply.proposal->evidence;
        const bool targetConfirmed = modelEvidence.confirms(*local);
        const bool spaceConfirmed = targetConfirmed && modelEvidence.hazardsAgreeWith(scene);
        if (!targetConfirmed || !spaceConfirmed) {
            const auto* reason = targetConfirmed ? "ASTRA_EVIDENCE" : "TARGET_CHANGED";
            if (!logNow) recordObservation(active.id, evidence);
            auto fields = roundFields({active.round, seq}, reading.observation, captured, scene.targetId, "evidence");
            fields += std::format(R"(,"model_confirms_target":{})", targetConfirmed);
            if (targetConfirmed) fields += R"(,"model_hazards_confirmed":false)";
            log.record("astra.route", reason, active.id, {}, {std::move(fields), {}});
            return stop(reason);
        }
        active.validation.emplace(Attempt::Validation{
            {active.instance, active.id, seq, captured, t, std::move(scene), response,
             logNow ? ObservationData{} : std::move(evidence), folder, obs,
             active.round, reading.observation},
            std::move(*reply.proposal)});
        changed.notify_one();
    }
    void compute(std::stop_token stopToken) {
        std::optional<Maneuver> drive;
        Search modelSearch;
        Id attempt{}, aligned{};
        bool adjusted{};
        while (!stopToken.stop_requested()) {
            std::unique_lock lock(mutex);
            if (!changed.wait(lock, stopToken, [&] {
                return active.request || active.validation || active.pending || (drive && active.grant != attempt);
            })) return;
            if (active.request) {
                auto request = std::move(*active.request);
                active.request.reset();
                lock.unlock();
                log.record("astra.request", "", request.attempt, {}, {request.diagnostics(), {}});
                auto reply = astra::interpret(request, [&](std::string body) {
                    {
                        std::lock_guard guard(mutex);
                        if (stopToken.stop_requested() || !currentReading(request) ||
                            time() - active.captured >= Command::lifetimeUs)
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
            if (active.validation) {
                auto work = std::move(*active.validation);
                active.validation.reset();
                auto source = *active.reading;
                auto& latest = work.latest;
                lock.unlock();
                const astra::PlanSnapshot requested{source.scene, source.source, latest.instance, latest.attempt,
                                                    source.observation, source.captured, true};
                const auto now = time();
                const auto began = monoUs();
                auto validated = astra::validatePlan(modelSearch, work.proposal, requested, latest.snapshot(),
                                                     latest.response, now, deadline(latest.attempt, now));
                const auto elapsed = monoUs() - began;
                lock.lock();
                if (stopping() || active.id != latest.attempt || active.instance != latest.instance ||
                    !active.reading || active.reading->observation != source.observation) continue;
                recordObservation(latest.attempt, latest.evidence);
                logRoute(latest, "validate", elapsed, validated);
                if (const auto* bad = std::get_if<astra::PlanRejection>(&validated)) {
                    if (bad->reason == astra::RejectPlan::timeout || bad->reason == astra::RejectPlan::identity ||
                        bad->reason == astra::RejectPlan::target || bad->reason == astra::RejectPlan::profile) {
                        stop(bad->code());
                    } else replan(bad->code(), failedAction(*bad, work.proposal.actions), false);
                } else {
                    active.candidate.emplace(std::get<astra::ValidatedPlan>(std::move(validated)));
                    if (!active.grant) ready(latest.scene, *latest.seen);
                }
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
            auto candidate = std::move(active.candidate);
            active.candidate.reset();
            active.arming = candidate.has_value();
            active.pending.reset();
            lock.unlock();
            if (work.seen && !candidate && (attempt != work.attempt || !drive || !drive->followsModel())) continue;
            if (attempt != work.attempt) {
                attempt = work.attempt;
                aligned = 0;
                adjusted = false;
                Search search;
                if (!work.seen) {
                    std::ifstream cache(work.folder / (std::to_string(work.scene.targetId) + ".dps"),
                                        std::ios::binary);
                    if (!search.load(work.scene, cache)) search.prepare(work.scene);
                }
                drive.emplace(work.response, std::move(search));
            }
            if (candidate) {
                const auto now = time();
                const auto began = monoUs();
                auto checked = astra::recheckPlan(*candidate, work.snapshot(), work.response, now, deadline(attempt, now));
                const auto elapsed = monoUs() - began;
                lock.lock();
                if (active.grant != attempt || active.instance != work.instance || stopping()) continue;
                active.arming = false;
                if (!active.released) {
                    active.candidate = std::move(candidate);
                    continue;
                }
                if (active.observation != work.observation) {
                    active.candidate = std::move(candidate);
                    continue;
                }
                recordObservation(work.attempt, work.evidence);
                logRoute(work, "release", elapsed, checked);
                if (const auto* bad = std::get_if<astra::PlanRejection>(&checked)) {
                    if (bad->reason == astra::RejectPlan::timeout || bad->reason == astra::RejectPlan::target ||
                        bad->reason == astra::RejectPlan::identity) stop(bad->code());
                    else replan(bad->code(), failedAction(*bad, candidate->actions), false);
                    continue;
                }
                auto plan = std::get<astra::ValidatedPlan>(std::move(checked));
                drive->useValidatedRoute(attempt, work.sample, work.scene, work.observation, std::move(plan.route),
                                         std::move(plan.actions), plan.kind == astra::Kind::stage);
                active.following = true;
                aligned = 0;
                lock.unlock();
            }
            auto decision = drive->next(work.instance, attempt, 0, work.sample, work.scene,
                                        double(time() - work.captured) / 1e6, countdown, obstruction, work.observation);
            decision.command.status.trace = {work.round, work.observation};
            if (std::string_view(decision.reason) == "ALIGNED") {
                if (!aligned) aligned = work.captured;
                decision.command.stop = false;
                if (work.captured - aligned >= 750000) {
                    if (!work.seen && !adjusted && drive->refine(work.scene, work.sample, work.observation, decision)) {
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
            if (active.grant != attempt || active.instance != work.instance || stopping() || !active.released) continue;
            if (decision.action &&
                (std::string_view(decision.reason) != "ALIGNED" || active.finalStopRound != work.round)) {
                if (std::string_view(decision.reason) == "ALIGNED") active.finalStopRound = work.round;
                recordObservation(work.attempt, work.evidence);
                logMeasuredStop(work, decision);
            }
            if (decision.replan && active.observation == work.observation) {
                const auto& action = *decision.action;
                if (std::string_view(decision.reason) == "STAGE_REACHED") {
                    replan(decision.reason, astra::Arrived{action.trailer, action.articulation, work.scene.rig},
                           improved(work.scene), work.sample.captured);
                } else {
                    astra::Rejected failure{static_cast<unsigned>(decision.segment + 1), decision.reason};
                    failure.failed = action;
                    replan(decision.reason, std::move(failure), improved(work.scene));
                }
                continue;
            }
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
    explicit ParkingSession(Log& journal, astra::Transport send = {}, std::function<Id()> clock = monoUs)
        : transport(std::move(send)), time(std::move(clock)), log(journal), worker([this](std::stop_token token) {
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
        if (!id || active.grant != id || !active.binding || failed() || !active.released ||
            active.firstMotion <= id || active.firstMotion >= t.captured ||
            active.binding->job != t.job || active.binding->epoch != t.epoch ||
            active.binding->view != obs.view || !obs.inspected || t.paused) return 0;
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
        auto now = time();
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
        if (request.authorization != active.grant) {
            if (!request.authorization && active.grant && !stopping()) stop("AUTHORIZATION_REVOKED");
            return {};
        }
        active.released = request.released;
        if (!active.released) active.result.reset();
        active.firstMotion = request.firstMotion;
        active.countdown = request.countdown;
        if (now - id >= Command::parkingLimitUs) stop("EXPIRED");
        // The driver may still be holding the brake, or a search may be running.
        if (active.waitUntil && now >= active.waitUntil) stop("BLOCKED_TIMEOUT");
        if (status.phase == Phase::switching && active.viewChange && now - active.viewChange->requested >= 3000000)
            stop("ASTRA_VIEW_UNAVAILABLE");
        if (active.captured && now - active.captured >= Command::lifetimeUs) stop("VIEW_LOST");
        Command command{request.instance, active.grant, request.seq, now, now + Command::lifetimeUs, 0, 0, 0, 1};
        command.stop = active.grant && stopping();
        command.status = status;
        command.status.trace = {active.round, active.observation};
        if (status.phase == Phase::ready) active.offered = true;
        if (active.result) {
            auto [d, work] = std::move(*active.result);
            active.result.reset();
            command.status.trace = d.command.status.trace;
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
                if (command.direction && (active.id != id || active.instance != request.instance ||
                                          active.grant != command.authorization || !active.released ||
                                          active.observation != work.observation || stopping() ||
                                          command.expires <= time())) return {};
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
        if (active.binding && (active.binding->job != t.job || active.binding->epoch != t.epoch ||
            active.binding->profile != obs.profileVersion || !matchesJob(t, "lyon", "tradeaux") ||
            t.paused || !t.has(coupling) || !t.connected))
            return stop("TARGET_CHANGED");
        if (active.target && active.world != scene.version) return stop("TARGET_CHANGED");
        if (!response) return stop(failure);
        const auto axleModel = scene.vehicle.axle ? scene.vehicle.axle->version : 0;
        if (t.captured >= id && !supportedParking(t, {scene.version, obs.profileVersion}, axleModel))
            return stop("UNSUPPORTED");
        if (active.target && !frame) return stop("VIEW_LOST");
        if (frame < id || t.captured < id) return;
        auto captured = std::min(frame, t.captured);
        if (captured - id >= Command::parkingLimitUs) return stop("EXPIRED");
        if (time() - captured >= Command::lifetimeUs) return stop("VIEW_LOST");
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
            active.stoppedAt = 0;
            if (active.binding) active.binding->view = obs.view;
        }
        if (active.reading && active.reading->source.view != obs.view) return stop("TARGET_CHANGED");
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
        active.captured = captured;
        active.observation = seq;
        active.result.reset();
        if (active.grant && obs.accepted) {
            if (scene.reason != "clear" || active.firstMotion <= id || t.captured <= active.firstMotion)
                return stop("UNCONFIRMED");
            const bool parked = t.has(parkingBrake) && t.parked && std::abs(t.speedMps) <= .02;
            if (parked && !atTarget(scene.rig, scene.target, scene.vehicle.arrival)) return stop("UNCONFIRMED");
            cancelPlanning();
            active.waitUntil = 0;
            status.phase = Phase::accepted;
            if (!status.firstAcceptance) status.firstAcceptance = t.captured;
            status.parkedSample = parked ? t.captured : 0;
            status.reason = {};
            return;
        }
        if (active.grant && (status.phase == Phase::accepted || obs.prompt != "none")) return stop("UNCONFIRMED");
        if (!active.grant && (obs.accepted || obs.prompt == "acceptance"))
            return stop(obs.accepted ? "ALREADY_ACCEPTED" : "OLD_PROMPT");
        if (lyon) return observeAstra(obs, image, std::move(scene), *response, evidence, folder, logNow, nextView);
        if (!active.grant) {
            if (scene.reason == "blocked") return stop("BLOCKED");
            if (scene.reason != "clear" || obs.prompt != "none" || std::abs(t.speedMps) > .02)
                return stop("NOT_READY");
            ready(scene, obs);
            active.target = scene.targetId;
            active.world = scene.version;
            return;
        }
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
