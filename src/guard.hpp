#pragma once
#include "compatibility.hpp"
#include "trial.hpp"
#include <cmath>
#include <numbers>
#include <utility>
#include <string_view>

namespace dp {
class Guard {
    Id attemptId{}, grant{};
    bool parkingMode{};
    double foldLimit{};
    RigGeometry parkingGeometry{};
    ParkingProfile approvedProfile{};
    RearAxleAuthorization rearAxle{};
    Id firstMotion{}, firstAcceptance{}, acceptedJob{};
    bool held{};
    unsigned originalBrakes{};
    Id released{};
    bool brakeVerified{};
    bool awaitingResume{};
    Countdown notice{};
    Id lastRound{};
    Command current{};
    Output last{};
    Id applied{}, sampled{};
    PlanTrace appliedTrace{};
    enum class Batch { idle, pending, interrupted } batch{};
    struct Cleared {
        Id attempt{}, authorization{}, seq{}, at{};
        PlanTrace trace{};
        Id axleModel{};
    } cleared;
    Id mismatch{};
    static bool matches(float request, double value) {
        if (request == 0) return std::abs(value) <= .05;
        return request * value > 0 && std::abs(request - value) <= .10;
    }
    bool responded(Id now, const Telemetry& t) {
        // ETS2 reports effective steering/brake and merged throttle. Allow for axis slew.
        if (matches(last.steer, t.steer) && matches(last.throttle, t.accelerator) &&
            matches(last.brake, t.serviceBrake)) mismatch = 0;
        else if (!mismatch) mismatch = now;
        return !mismatch || now - mismatch < 500000;
    }
    Id peer{}, epoch{}, job{};
    Id braking{}, stationary{};
    Id shifting{}, unparking{};
    int shiftedFrom{};
    Id selectedAt{}, engaging{};
    int selectedDirection{};
    bool pulsed{};
    struct SpeedLimit {
        Id seq{}, captured{}, next{};
        double baseline{};
    } limit;
    Output moving(Id now, const Telemetry& t) {
        const double along = current.direction * t.speedMps;
        if (limit.seq != current.seq) {
            if (along > .02) limit = {current.seq, t.captured, 0, along};
            return {current.steer, current.throttle, current.brake};
        }
        Output out{current.steer, last.throttle, last.brake};
        if (current.seq != applied || t.captured <= limit.captured) return out;
        limit.captured = t.captured;
        if (now < limit.next) return out;
        // Use the first new sample immediately, then skip missed cycles.
        constexpr Id period = 20000;
        limit.next = now >= limit.next + period ? now + period : limit.next + period;
        // Freeze the calibrated feedforward and integral until the next image.
        // Never relax an earlier correction or integrate the same rise twice.
        if (along > limit.baseline) {
            const double demand = current.throttle - current.brake - speedGain * (along - limit.baseline);
            out.throttle = std::min(out.throttle, float(std::max(demand, 0.)));
            out.brake = std::max(out.brake, float(std::clamp(-demand, 0., 1.)));
        }
        return out;
    }
    Output drive(Id now, const Telemetry& t) {
        const int selected = t.selectedGear();
        if (current.direction != selectedDirection || t.parked || current.direction * double(selected) <= 0 ||
            current.direction * double(t.engineGear) > 0) {
            selectedAt = engaging = 0;
            selectedDirection = current.direction;
        }
        if (parkingMode && current.direction && current.brake == 1 &&
            (current.status.phase == Phase::waiting || current.status.phase == Phase::planning))
            return {.steer = current.steer, .brake = 1};
        if (!current.direction) {
            if (selected != shiftedFrom) shifting = 0;
            if (!t.parked) unparking = 0;
            stationary = 0;
            pulsed = false;
            return {.brake = 1};
        }
        if (t.parked) {
            if (unparking || !stopped(t) || !matches(1, t.serviceBrake)) return {.brake = 1};
            unparking = now;
            return {.brake = 1, .park = true};
        }
        unparking = 0;
        if (current.direction * double(selected) > 0) {
            shifting = stationary = 0;
            pulsed = false;
            if (!t.canDrive(current.direction)) {
                selectedAt = 0;
                if (!engaging) engaging = now;
                return {.brake = 1};
            }
            if (!t.engineGear) {
                // Require two separate stopped samples in the requested dashboard gear.
                if (!selectedAt && matches(1, t.serviceBrake)) selectedAt = t.captured;
                if (!selectedAt || t.captured <= selectedAt) return {.brake = 1};
                if (current.throttle > 0 && !engaging) engaging = now;
                return {current.steer, std::min(current.throttle, .15f), current.brake};
            }
            if (!parkingMode || current.brake == 1) return {current.steer, current.throttle, current.brake};
            return moving(now, t);
        }
        Output out{.brake = 1};
        if (!stopped(t)) stationary = 0;
        else if (!stationary) stationary = t.captured;
        else if (t.captured > stationary && !pulsed && (!shifting || selected != shiftedFrom)) {
            shifting = now;
            shiftedFrom = selected;
            out.up = current.direction > 0;
            out.down = !out.up;
        }
        pulsed = out.up || out.down;
        return out;
    }
    Id parking{};
    bool alerted{};
    void alert(const char* reason, auto& report) {
        if (grant) revoke(reason, report);
        if (!std::exchange(alerted, true)) report("takeover.requested", reason);
    }
    const char* abortReason{};
    bool folding(const Telemetry& t) const {
        // Recompute from the plugin's own sample before each output. A later
        // motion command cannot widen the envelope pinned at authorization.
        const double turns = std::remainder(t.truck.turns - t.trailer.turns, 1.);
        return !(std::abs(turns) * 2 * std::numbers::pi < foldLimit);
    }
    static const char* axleSamples(const Telemetry& t) {
        if ((t.angles.subscribed & 48) != 48) return "WHEEL_UNSUBSCRIBED";
        if (!t.angles.measured(4) || !t.angles.measured(5)) return "WHEEL_MISSING";
        return nullptr;
    }
    static const char* parkingCandidate(const Telemetry& t) {
        const auto& g = t.geometry;
        if (g.axleType() != AxleType::steerable) return g.trailerFailure();
        // ADR 0012 defines the only steerable candidate that may wait under
        // brake. The exact supported build and load still require backend READY.
        constexpr AxleLayout lyon{-5.065781, {1.541647, 2.857392, 4.622883}, .82};
        if (!matchesJob(t, "lyon", "tradeaux") || !matchesRig(g, "vehicle.volvo.fh_2024", "vehicle.scs.box") ||
            !t.rearKnown || !g.build.front() || !(g.cargoKg >= 0 && std::isfinite(g.cargoKg)) ||
            !(std::abs(g.wheelbase - 3.824060) < lyon.tolerance && std::abs(g.hitch - .460763) < lyon.tolerance) ||
            !lyon.matches(g)) return "STEERABLE_TRAILER";
        return axleSamples(t);
    }
    static const char* withinRearAxle(const Telemetry& t, const RearAxleAuthorization& profile) {
        if (const auto reason = axleSamples(t)) return reason;
        const double left = t.angles.radians[4];
        const double right = t.angles.radians[5];
        if (std::max(std::abs(left), std::abs(right)) > profile.maxAngle ||
            std::abs(left - right) > 2 * profile.tolerance) return "REAR_AXLE_LIMIT";
        return nullptr;
    }
    static const char* calibratedAxle(const Telemetry& t, const RearAxleAuthorization& profile) {
        if (t.geometry.axleType() != AxleType::steerable)
            return profile.version ? "INVALID_PROFILE" : nullptr;
        if (!profile.version || !profile.layout.valid() || !profile.layout.matches(t.geometry) ||
            !validRearAxleAngleLimits(profile.maxAngle, profile.tolerance) ||
            profile.build != t.geometry.build ||
            !(std::isfinite(profile.maxCargoKg) && t.geometry.cargoKg <= profile.maxCargoKg)) return "INVALID_PROFILE";
        return withinRearAxle(t, profile);
    }
    const char* hazard(Id now, Id instance, const Telemetry& t, bool focused) const {
        if (!focused) return "FOCUS_LOST";
        if (!ready(now, t)) return "STALE_TELEMETRY";
        if (instance != peer) return "CORE_LOST";
        if (parkingMode && now - attemptId >= Command::parkingLimitUs) return "EXPIRED";
        if (current.seq ? now >= current.expires : now - attemptId >= Command::lifetimeUs) return "EXPIRED";
        if (t.job != job) return "JOB_CHANGED";
        if (trial) {
            if (auto reason = trial->check(t, false)) return reason;
            if (!saveVerified) return "SAVE_NOT_VERIFIED";
        }
        if (parkingMode) {
            if (rigFailure(t)) return "UNCONFIRMED";
            if (t.geometry != parkingGeometry) {
                if (auto reason = parkingCandidate(t)) return reason;
                return "WRONG_RIG";
            }
            if (t.geometry.axleType() == AxleType::steerable) {
                if (!matchesJob(t, "lyon", "tradeaux")) return "JOB_CHANGED";
                if (const auto reason = grant ? withinRearAxle(t, rearAxle) : axleSamples(t)) return reason;
            }
            if (grant && folding(t)) return "FOLD_LIMIT";
        }
        if (std::abs(t.speedMps) > 5.0 / 3.6) return "OVERSPEED";
        if (t.engineGear * t.speedMps < 0 && !stopped(t)) return "WRONG_DIRECTION";
        if (engaging && current.direction * double(t.engineGear) <= 0 && now - engaging >= Command::shiftTimeoutUs)
            return "SHIFT_FAILED";
        if (shifting && now - shifting >= Command::shiftTimeoutUs) return "SHIFT_FAILED";
        if (unparking && now - unparking >= Command::unparkTimeoutUs) return "PARK_FAILED";
        return nullptr;
    }
    Output protect(Id now, const Telemetry& t, auto& report) {
        Output out{.brake = 1};
        if (!braking) {
            stationary = 0;
            braking = now;
            report("safety.brake_requested", abortReason ? abortReason : "", out);
            if (abortReason && std::string_view(abortReason) == "NO_RESPONSE") alert(abortReason, report);
        }
        if (!ready(now, t)) {
            stationary = 0;
            alert("STALE_TELEMETRY", report);
            return out;
        }
        if (!t.parked) unparking = 0;
        if (!stopped(t)) stationary = 0;
        else if (!stationary) stationary = t.captured;
        else if (t.captured > stationary && !unparking) {
            if (!parking) report("safety.stopped");
            auto observed = current.status.parkedSample;
            bool confirmed = observed >= stationary && observed >= parking && observed <= t.captured &&
                             now - observed < Command::lifetimeUs;
            if (t.parked && (abortReason || confirmed)) {
                report("safety.parked");
                if (!abortReason) {
                    acceptedJob = job;
                    revoke(firstMotion ? "COMPLETED" : "ALREADY_ACCEPTED", report);
                }
                return finish(now, abortReason, report);
            }
            if (!parking && !t.parked) {
                parking = now;
                out.park = true;
            }
        }
        if (parking && now - parking >= 2000000) alert("PARK_FAILED", report);
        else if (now - braking >= 3000000) alert("UNCONFIRMED", report);
        return out;
    }
    static bool blocked(const Status& state) {
        return state.phase == Phase::waiting && std::string_view(state.reason.data()) == "BLOCKED";
    }
    void updateCountdown(const Status& state) {
        if (state.phase == Phase::resuming) {
            awaitingResume = true;
            if (state.resumeRound != notice.round) {
                lastRound = state.resumeRound;
                notice = {lastRound};
            }
            return;
        }
        notice = {};
        if (blocked(state)) awaitingResume = true;
        if (state.phase == Phase::adjusting || state.phase == Phase::reversing)
            awaitingResume = false;
    }
    bool validPhase(const Command& c) const {
        const auto& reason = c.status.reason;
        if (reason.back()) return false;
        std::string_view code(reason.data());
        if (code == "COMPLETED" || code.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ_0123456789") != code.npos)
            return false;
        const auto phase = c.status.phase;
        const bool hold = !c.direction && !c.steer && c.brake == 1;
        if (!grant) return hold && !c.stop && (phase == Phase::checking || phase == Phase::interpreting || phase == Phase::switching ||
            phase == Phase::ready || (phase == Phase::rejected && !code.empty()));
        if (c.stop) return hold && (phase == Phase::accepted || (phase == Phase::incomplete && !code.empty()));
        if (firstAcceptance) return false;
        if (phase == Phase::switching) return hold && c.status.requestedView != 0;
        if (phase == Phase::resuming) {
            const auto round = c.status.resumeRound;
            return hold && round >= grant && round <= c.issued && (round == notice.round || round > lastRound);
        }
        if (phase == Phase::planning || phase == Phase::waiting) return c.brake == 1;
        if (awaitingResume && notice.remaining(c.status.resumeRound, c.issued)) return false;
        return phase == Phase::adjusting || phase == Phase::reversing;
    }
    const char* invalid(Id now, const Command& c) const {
        if (c.issued > now || c.expires <= now || c.expires - c.issued > Command::lifetimeUs) return "EXPIRED";
        if (c.instance != peer || c.authorization != grant || c.seq <= current.seq ||
            c.issued < current.issued || c.issued < attemptId ||
            !(c.steer >= -1 && c.steer <= 1 && c.brake >= 0 && c.brake <= 1 &&
              c.throttle >= 0 && c.throttle <= 1) || (c.throttle && c.brake) ||
            (!c.stop && c.direction != 1 && c.direction != -1 &&
                !(c.direction == 0 && c.brake == 1 && !c.steer))) return "INVALID_COMMAND";
        if (parkingMode && !validPhase(c)) return "INVALID_COMMAND";
        if (parkingMode && grant && (c.status.rearAxle != rearAxle || c.status.parkingProfile != approvedProfile))
            return "INVALID_PROFILE";
        if (trial && (std::abs(c.steer) > float(trial->steering) || c.throttle > .2f ||
            c.status.reason.back() || (c.stop && (c.throttle || c.steer || c.direction || c.brake != 1))))
            return "INVALID_COMMAND";
        return nullptr;
    }
    void revoke(const char* reason, auto& report) {
        if (abortReason) return;
        abortReason = reason;
        report("authorization.revoked", reason);
    }
    static const char* takeover(Keys keys, unsigned allowed) {
        if (keys.exit) return "EXIT";
        if (keys.driving) return keys.action ? keys.action : "DRIVING";
        if (keys.brakes & ~allowed) return "BRAKE";
        return nullptr;
    }
    const char* interruption(Keys keys, const Telemetry& t) const {
        if (keys.inputTimeout) return "INPUT_TIMEOUT";
        if (keys.inactive) return "INACTIVE";
        if (t.paused) return "PAUSED";
        if (t.epoch != epoch) return "RELOAD";
        return nullptr;
    }
    Output finish(Id now, const char* reason, auto& report) {
        report("input.cleared", reason);
        report("attempt.finished", reason);
        bool down = held;
        Id locked = acceptedJob;
        Cleared pending{attemptId, grant, applied, now, appliedTrace, rearAxle.version};
        *this = {};
        acceptedJob = locked;
        held = down;
        cleared = pending;
        return {};
    }
    static bool stopped(const Telemetry& t) { return std::abs(t.speedMps) <= .02; }
    static const char* rigFailure(const Telemetry& t) {
        if (!t.job) return "NO_JOB";
        if (!t.has(coupling)) return "STALE_TELEMETRY";
        if (!t.connected) return "TRAILER_DISCONNECTED";
        if (!t.has(truckPose) || !t.has(trailerPose)) return "STALE_TELEMETRY";
        return nullptr;
    }
    static bool ready(Id now, const Telemetry& t) {
        return t.captured && now - t.captured <= 150000 && t.has(speed) && t.has(gear) &&
            (!t.dashboardSubscribed() || t.has(displayedGear)) &&
            t.has(steering) && t.has(throttle) && t.has(brake) && t.has(parkingBrake);
    }
public:
    const TrialPlan* trial{};
    bool saveVerified{};
    Id authorization() const { return abortReason ? 0 : grant; }
    Id attempt() const { return attemptId; }
    Id requested() const { return abortReason ? 0 : attemptId; }
    Id motionStarted() const { return firstMotion; }
    bool releasedBrake() const { return brakeVerified; }
    Countdown countdown() const { return notice; }
    Status status() const {
        auto result = current.status;
        if (!current.seq) result.phase = Phase::checking;
        if (originalBrakes && grant && !firstAcceptance) {
            if (!blocked(result)) result.phase = Phase::ready;
            strcpy_s(result.reason.data(), result.reason.size(), "BRAKE_HELD");
        }
        if (abortReason) {
            result.phase = alerted ? Phase::takeover : Phase::waiting;
            strcpy_s(result.reason.data(), result.reason.size(), abortReason);
        }
        return result;
    }

    // The SDK asks for one axis/button at a time. Recheck safety without
    // advancing the gear/parking pulses on every call within the frame.
    bool needsCheck(Id now, const Telemetry& t, Keys keys, bool focused, Id instance) {
        // Only continuously held keys qualify. Commit the release at the next batch.
        originalBrakes &= keys.brakes;
        if (!attemptId) return false;
        if (takeover(keys, originalBrakes) || interruption(keys, t)) return true;
        if (abortReason) return !alerted && !ready(now, t);
        return hazard(now, instance, t, focused) != nullptr;
    }

    // The SDK completes a batch on its last driving input. A protective
    // correction must not acknowledge the interrupted command it replaced.
    void completeInput(Output output, const Telemetry& t, auto emit) {
        const Id seq = batch == Batch::interrupted ? 0 : current.seq;
        if (batch == Batch::pending) batch = Batch::idle;
        if (!attemptId || (output == last && seq == applied)) return;
        last = output;
        applied = seq;
        appliedTrace = seq ? current.status.trace : PlanTrace{};
        sampled = t.captured;
        emit(ControlEvent{"input.applied", "", attemptId, grant, applied, last, appliedTrace, rearAxle.version});
    }

    // Simulations consume all driving inputs at once.
    Output tick(Id now, const Telemetry& t, Keys keys, bool focused, Id instance, const Command& command,
                auto emit, bool parkingRequested = false, bool displayReady = true, Id visibleRound = 0) {
        auto out = beginInput(now, t, keys, focused, instance, command, emit,
                              parkingRequested, displayReady, visibleRound);
        completeInput(out, t, emit);
        return out;
    }

    Output beginInput(Id now, const Telemetry& t, Keys keys, bool focused, Id instance, const Command& command,
                      auto emit, bool parkingRequested, bool displayReady, Id visibleRound) {
        bool pressed = !std::exchange(held, keys.start) && keys.start;
        auto reject = [&](const char* reason) {
            if (command.seq) emit(ControlEvent{"input.rejected", reason, attemptId, command.authorization,
                                               command.seq, {}, command.status.trace, rearAxle.version});
        };
        if (!attemptId) reject("INVALID_COMMAND");
        if (cleared.at && t.captured >= cleared.at && ready(now, t)) {
            auto reason = !keys.driving && !keys.brakes && std::abs(t.steer) <= .05 &&
                std::abs(t.accelerator) <= .05 && std::abs(t.serviceBrake) <= .05 ? "" : "UNCONFIRMED";
            emit(ControlEvent{"input.feedback", reason, cleared.attempt, cleared.authorization, cleared.seq,
                              {}, cleared.trace, cleared.axleModel});
            cleared = {};
        }
        auto report = [&](const char* event, const char* reason = "", Output out = {}) {
            emit(ControlEvent{event, reason, attemptId, grant, current.seq, out, current.status.trace, rearAxle.version});
        };
        if (attemptId && batch == Batch::pending) {
            batch = Batch::interrupted;
            if (current.seq != applied) report("input.rejected", "UNCONFIRMED");
        }
        if (batch == Batch::idle) batch = Batch::pending;
        if (attemptId) {
            if (sampled && t.captured > sampled) {
                emit(ControlEvent{"input.feedback", "", attemptId, grant, applied, last, appliedTrace, rearAxle.version});
                sampled = 0;
            }
            if (auto reason = takeover(keys, originalBrakes)) {
                if (grant) revoke(reason, report);
                reject(reason);
                report("takeover.player", reason);
                return finish(now, reason, report);
            }
            if (auto reason = interruption(keys, t)) {
                if (grant) revoke(reason, report);
                reject(reason);
                alert(reason, report);
                return finish(now, reason, report);
            }
            originalBrakes = keys.brakes;
            if (!originalBrakes && !released) {
                released = now;
                report("brake.released");
            }
            if (!grant) {
                // The plugin already holds the service brake during checks.
                // A lost link or rolling rig must not silently release it.
                if (!abortReason) abortReason = hazard(now, instance, t, focused);
                if (!abortReason && (batch == Batch::interrupted || !stopped(t))) abortReason = "UNCONFIRMED";
                if (!abortReason && !displayReady) abortReason = "DISPLAY_UNAVAILABLE";
                if (abortReason) {
                    reject(abortReason);
                    if (!ready(now, t) || !stopped(t) || !displayReady) alert(abortReason, report);
                    return protect(now, t, report);
                }
                auto refuse = [&](const char* reason) {
                    reject(reason);
                    return finish(now, reason, report);
                };
                const bool heldBrake = t.captured >= attemptId && matches(1, t.serviceBrake);
                if (!heldBrake && now - attemptId >= 500000) {
                    alert("NO_RESPONSE", report);
                    return refuse("NO_RESPONSE");
                }
                if (command.seq) {
                    if (auto reason = invalid(now, command)) return refuse(reason);
                    current = command;
                    if (current.status.phase == Phase::rejected) return refuse(current.status.reason.data());
                    if (current.status.phase == Phase::ready && heldBrake) {
                        const auto& status = current.status;
                        if (!(status.reserve > 0 && status.reserve < status.hard && status.hard < 1.57))
                            return refuse("INVALID_PROFILE");
                        if (auto reason = calibratedAxle(t, status.rearAxle)) return refuse(reason);
                        const auto* approved = approvedParking(t, status.parkingProfile, status.rearAxle.version);
                        if (!approved) return refuse("UNSUPPORTED");
                        if (!approved->permits(status)) return refuse("INVALID_PROFILE");
                        foldLimit = status.hard - status.reserve;
                        if (folding(t)) return refuse("FOLD_LIMIT");
                        rearAxle = status.rearAxle;
                        approvedProfile = status.parkingProfile;
                        grant = attemptId;
                        report("authorization.granted");
                        brakeVerified = !originalBrakes && t.captured >= released && current.issued >= released;
                    }
                }
                return {.brake = 1};
            }
            if (auto reason = hazard(now, instance, t, focused)) revoke(reason, report);
            if (parkingMode && !displayReady) revoke("DISPLAY_UNAVAILABLE", report);
            if (batch == Batch::interrupted) revoke("UNCONFIRMED", report);
            // Only count time after the UI has actually rendered this round.
            if (notice.round && visibleRound == notice.round) {
                if (!notice.shown) notice.shown = now;
            } else notice.shown = 0;
            if (parkingMode && !firstMotion && !abortReason && brakeVerified && applied && current.seq == applied &&
                !last.brake && !t.parked &&
                current.direction * t.speedMps > .02 && current.direction * t.engineGear > 0) {
                firstMotion = t.captured;
                report("input.motion", "", last);
            }
            if (!responded(now, t)) {
                revoke("NO_RESPONSE", report);
                alert("NO_RESPONSE", report);
            }
            if (command.seq) {
                if (auto reason = abortReason ? abortReason : invalid(now, command)) {
                    reject(reason);
                    revoke(reason, report);
                } else {
                    current = command;
                    if (parkingMode) updateCountdown(current.status);
                }
            }
            if (current.stop && !abortReason) {
                if (trial) revoke(current.status.reason.data(), report);
                else if (!parkingMode) revoke("TEST_STOP", report);
                else if (current.status.phase == Phase::accepted) {
                    const auto sample = current.status.firstAcceptance;
                    if (!firstMotion || sample <= firstMotion || sample > current.issued || sample > t.captured ||
                        (firstAcceptance && sample != firstAcceptance)) revoke("UNCONFIRMED", report);
                    else firstAcceptance = sample;
                } else revoke(current.status.reason.data(), report);
            }
            if (!brakeVerified && !originalBrakes) {
                if (!stopped(t)) revoke("UNCONFIRMED", report);
                if (current.issued >= released && t.captured >= released && matches(1, t.serviceBrake))
                    brakeVerified = true;
                else if (now - released >= 500000) revoke("NO_RESPONSE", report);
            }
            if (abortReason || firstAcceptance) return protect(now, t, report);
            if (!brakeVerified) return {.brake = 1};
            return drive(now, t);
        }
        if (!pressed) {
            originalBrakes = focused && !t.paused ? keys.brakes : 0;
            return {};
        }
        attemptId = now;
        report("attempt.requested");
        if (parkingRequested && t.job && acceptedJob == t.job)
            return finish(now, "ALREADY_ACCEPTED", report);
        if (parkingRequested && !displayReady) return finish(now, "DISPLAY_UNAVAILABLE", report);
        const char* refusal = nullptr;
        if (!ready(now, t)) refusal = "STALE_TELEMETRY";
        else if (!stopped(t)) refusal = "MOVING";
        else if (!instance) refusal = "CORE_LOST";
        else if (!focused || t.paused || keys.inactive || keys.inputTimeout || takeover(keys, originalBrakes))
            refusal = "NOT_READY";
        else if (trial) {
            refusal = trial->check(t, true);
            if (!refusal && !saveVerified) refusal = "SAVE_NOT_VERIFIED";
        }
        else if (parkingRequested) {
            refusal = rigFailure(t);
            if (!refusal) refusal = parkingCandidate(t);
        }
        if (refusal) {
            report("attempt.finished", parkingRequested || trial ? refusal : "NOT_READY");
            attemptId = 0;
            return {};
        }
        parkingMode = parkingRequested;
        if (parkingMode) parkingGeometry = t.geometry;
        peer = instance;
        epoch = t.epoch;
        job = t.job;
        if (!parkingMode) {
            grant = now;
            report("authorization.granted");
        }
        originalBrakes = keys.brakes;
        released = originalBrakes ? 0 : now;
        if (originalBrakes) report("brake.handover");
        return {.brake = 1};
    }
};
}
