#pragma once
#include "control.hpp"
#include <cmath>
#include <utility>
#include <string_view>

namespace dp {
class Guard {
    Id attemptId{}, grant{};
    bool held{};
    unsigned originalBrakes{};
    Id released{};
    bool brakeVerified{};
    Command current{};
    Output last{};
    Id applied{}, sampled{};
    struct Cleared {
        Id attempt{}, authorization{}, seq{}, at{};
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
    Output submit(Output output, const Telemetry& t, auto& report) {
        if (grant && (output != last || current.seq != applied)) {
            last = output;
            applied = current.seq;
            sampled = t.captured;
            report("input.applied", "", output);
        }
        return output;
    }
    Id peer{}, epoch{}, job{};
    Id braking{}, stationary{};
    Id shifting{}, unparking{};
    int shiftedFrom{};
    bool pulsed{};
    Output drive(Id now, const Telemetry& t) {
        if (!current.direction) {
            if (t.engineGear != shiftedFrom) shifting = 0;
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
        if (current.direction * double(t.engineGear) > 0) {
            shifting = stationary = 0;
            pulsed = false;
            return {current.steer, current.throttle, current.brake};
        }
        Output out{.brake = 1};
        if (!stopped(t)) stationary = 0;
        else if (!stationary) stationary = t.captured;
        else if (t.captured > stationary && !pulsed && (!shifting || t.engineGear != shiftedFrom)) {
            shifting = now;
            shiftedFrom = t.engineGear;
            out.up = current.direction > 0;
            out.down = !out.up;
        }
        pulsed = out.up || out.down;
        return out;
    }
    Id parking{};
    bool alerted{};
    void alert(const char* reason, auto& report) {
        if (!std::exchange(alerted, true)) report("takeover.requested", reason);
    }
    const char* abortReason{};
    const char* hazard(Id now, Id instance, const Telemetry& t, bool focused) const {
        if (!focused) return "FOCUS_LOST";
        if (!ready(now, t)) return "STALE_TELEMETRY";
        if (instance != peer) return "CORE_LOST";
        if (current.seq ? now >= current.expires : now - grant >= 160000) return "EXPIRED";
        if (t.job != job) return "JOB_CHANGED";
        if (std::abs(t.speedMps) > 5.0 / 3.6) return "OVERSPEED";
        if (t.engineGear * t.speedMps < 0 && !stopped(t)) return "WRONG_DIRECTION";
        if (shifting && now - shifting >= 2000000) return "SHIFT_FAILED";
        if (unparking && now - unparking >= 2000000) return "PARK_FAILED";
        return nullptr;
    }
    Output protect(Id now, const Telemetry& t, auto& report) {
        Output out{.brake = 1};
        if (!braking) {
            stationary = 0;
            braking = now;
            report("safety.brake_requested", abortReason, out);
            if (std::string_view(abortReason) == "NO_RESPONSE") alert(abortReason, report);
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
            if (t.parked) {
                report("safety.parked");
                return finish(now, abortReason, report);
            }
            if (!parking) {
                parking = now;
                out.park = true;
            }
        }
        if (parking && now - parking >= 2000000) alert("PARK_FAILED", report);
        else if (now - braking >= 3000000) alert("UNCONFIRMED", report);
        return out;
    }
    const char* invalid(Id now, const Command& c) const {
        if (c.issued > now || c.expires <= now || c.expires - c.issued > 160000) return "EXPIRED";
        if (c.instance != peer || c.authorization != grant || c.seq <= current.seq ||
            c.issued < current.issued || c.issued < grant ||
            !(c.steer >= -1 && c.steer <= 1 && c.brake >= 0 && c.brake <= 1 &&
              c.throttle >= 0 && c.throttle <= 1) || (c.throttle && c.brake) ||
            (!c.stop && c.direction != 1 && c.direction != -1 &&
                !(c.direction == 0 && c.brake == 1 && !c.steer))) return "INVALID_COMMAND";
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
        Cleared pending{attemptId, grant, current.seq, now};
        *this = {};
        held = down;
        cleared = pending;
        return {};
    }
    static bool stopped(const Telemetry& t) { return std::abs(t.speedMps) <= .02; }
    static bool ready(Id now, const Telemetry& t) {
        return t.captured && now - t.captured <= 150000 && t.has(speed) && t.has(gear) &&
            t.has(steering) && t.has(throttle) && t.has(brake) && t.has(parkingBrake);
    }
public:
    Id authorization() const { return abortReason ? 0 : grant; }
    Id attempt() const { return attemptId; }

    // The SDK asks for one axis/button at a time. Recheck safety without
    // advancing the gear/parking pulses on every call within the frame.
    bool needsCheck(Id now, const Telemetry& t, Keys keys, bool focused, Id instance) const {
        if (!grant) return false;
        if (takeover(keys, originalBrakes) || interruption(keys, t)) return true;
        if (abortReason) return !alerted && !ready(now, t);
        return hazard(now, instance, t, focused) != nullptr;
    }

    template<class Emit>
    Output tick(Id now, const Telemetry& t, Keys keys, bool focused, Id instance, const Command& command, Emit emit) {
        bool pressed = !std::exchange(held, keys.start) && keys.start;
        auto reject = [&](const char* reason) {
            if (command.seq) emit(ControlEvent{"input.rejected", reason, attemptId, command.authorization, command.seq});
        };
        if (!grant) reject("INVALID_COMMAND");
        if (cleared.at && t.captured >= cleared.at && ready(now, t)) {
            auto reason = !keys.driving && !keys.brakes && std::abs(t.steer) <= .05 &&
                std::abs(t.accelerator) <= .05 && std::abs(t.serviceBrake) <= .05 ? "" : "UNCONFIRMED";
            emit(ControlEvent{"input.feedback", reason, cleared.attempt, cleared.authorization, cleared.seq});
            cleared = {};
        }
        auto report = [&](const char* event, const char* reason = "", Output out = {}) {
            emit(ControlEvent{event, reason, attemptId, grant, current.seq, out});
        };
        if (grant) {
            if (sampled && t.captured > sampled) {
                report("input.feedback", "", last);
                sampled = 0;
            }
            if (auto reason = takeover(keys, originalBrakes)) {
                revoke(reason, report);
                reject(reason);
                report("takeover.player", reason);
                return finish(now, reason, report);
            }
            if (auto reason = interruption(keys, t)) {
                revoke(reason, report);
                reject(reason);
                alert(reason, report);
                return finish(now, reason, report);
            }
            if (std::exchange(originalBrakes, keys.brakes) && !keys.brakes) {
                released = now;
                report("brake.released");
            }
            if (auto reason = hazard(now, instance, t, focused)) revoke(reason, report);
            if (!responded(now, t)) {
                revoke("NO_RESPONSE", report);
                alert("NO_RESPONSE", report);
            }
            if (command.seq) {
                if (auto reason = abortReason ? abortReason : invalid(now, command)) {
                    reject(reason);
                    revoke(reason, report);
                } else current = command;
            }
            if (current.stop) revoke("TEST_STOP", report);
            if (!brakeVerified && !originalBrakes) {
                if (!stopped(t)) revoke("UNCONFIRMED", report);
                if (current.issued >= released && t.captured >= released && matches(1, t.serviceBrake))
                    brakeVerified = true;
                else if (now - released >= 500000) revoke("NO_RESPONSE", report);
            }
            if (abortReason) return submit(protect(now, t, report), t, report);
            if (!brakeVerified) return submit({.brake = 1}, t, report);
            return submit(drive(now, t), t, report);
        }
        if (!pressed) {
            originalBrakes = focused && !t.paused ? keys.brakes : 0;
            return {};
        }
        attemptId = now;
        report("attempt.requested");
        if (!ready(now, t) || !stopped(t) || !focused || !instance || t.paused ||
            keys.inactive || keys.inputTimeout || takeover(keys, originalBrakes)) {
            report("attempt.finished", "NOT_READY");
            attemptId = 0;
            return {};
        }
        grant = now;
        peer = instance;
        epoch = t.epoch;
        job = t.job;
        report("authorization.granted");
        originalBrakes = keys.brakes;
        released = now;
        if (originalBrakes) report("brake.handover");
        return submit({.brake = 1}, t, report);
    }
};
}
