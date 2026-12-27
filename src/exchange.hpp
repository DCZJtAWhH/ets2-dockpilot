#pragma once
#include "log.hpp"
#include <utility>

namespace dp {
// Only copy the latest request and command under the lock. Pipe I/O is always outside.
class Exchange {
    mutable std::mutex mutex;
    Id peer{}, attempt{}, grant{};
    bool parking{}, released{};
    Id firstMotion{};
    Countdown countdown{};
    Id sampledPeer{}, authorizedPeer{};
    Command pending{};
    TrialPlan plan{};
    Log* journal{};
    std::optional<bool> bindings;
    ControlData lastInput{}, lastFeedback{};
    void logBindings() {
        if (journal && bindings) {
            if (plan.batch) journal->recordDetails();
            journal->record("bindings.checked", *bindings ? "" : "INVALID_BINDINGS", 0, {}, {}, ControlData{});
            bindings.reset();
        }
    }
    void reject(const Command& command, Id id, const char* reason) {
        if (journal && command.seq) {
            ControlData evidence{command.authorization, command.seq};
            evidence.trace = command.status.trace;
            journal->record("input.rejected", reason, id, {command.instance, command.seq}, {},
                            evidence);
        }
    }
public:
    void attach(Log* log) {
        std::lock_guard lock(mutex);
        journal = log;
        logBindings();
    }
    void binding(bool valid, TrialPlan trial = {}) {
        std::lock_guard lock(mutex);
        plan = valid ? trial : TrialPlan{};
        bindings = valid;
        logBindings();
    }
    Id instance() const {
        std::lock_guard lock(mutex);
        return peer;
    }
    void record(const ControlEvent& e, const Telemetry& t) {
        std::lock_guard lock(mutex);
        std::string_view name = e.name;
        if (name == "authorization.granted") {
            authorizedPeer = sampledPeer;
            lastInput = lastFeedback = {};
        }
        if (!journal) return;
        auto save = [&](const char* event, const ControlData& evidence) {
            journal->record(event, e.reason, e.attempt,
                {e.authorization ? authorizedPeer : sampledPeer, evidence.command}, {}, evidence);
        };
        ControlData evidence{e.authorization, e.seq, e.output, t};
        evidence.trace = e.trace;
        evidence.axleModel = e.axleModel;
        if (name == "input.applied") lastInput = evidence;
        if (name == "input.feedback") lastFeedback = evidence;
        if (name == "authorization.revoked") {
            if (lastInput.authorization) save("safety.last_input", lastInput);
            if (lastFeedback.authorization) save("safety.last_feedback", lastFeedback);
        }
        save(e.name, evidence);
    }
    void connect(Id instance) {
        std::lock_guard lock(mutex);
        reject(pending, attempt, "CORE_LOST");
        peer = instance;
        attempt = grant = 0;
        parking = released = false;
        firstMotion = 0;
        countdown = {};
        pending = {};
    }
    void request(Message& message) {
        std::lock_guard lock(mutex);
        message.attempt = attempt;
        message.testAuthorization = parking ? 0 : grant;
        message.authorization = parking ? grant : 0;
        message.trial = plan;
        message.released = (parking || plan.batch) && grant && released;
        message.countdown = countdown;
        message.firstMotion = firstMotion;
    }
    bool offer(const Message& request, const Command& command) {
        std::lock_guard lock(mutex);
        if (peer != request.instance || !attempt || request.attempt != attempt ||
            grant != (parking ? request.authorization : request.testAuthorization)) {
            reject(command, request.attempt, "REVOKED");
            return true;
        }
        reject(pending, attempt, "SUPERSEDED");
        if (request.seq != command.seq) {
            pending = {};
            return false;
        }
        pending = command;
        return true;
    }
    std::pair<Id, Command> take() {
        std::lock_guard lock(mutex);
        sampledPeer = peer;
        return {peer, std::exchange(pending, {})};
    }
    void publish(Id instance, Id id, Id authorization, bool formal = false, bool brakeVerified = false,
                 Countdown visible = {}, Id motion = 0) {
        std::lock_guard lock(mutex);
        if (instance != peer) id = authorization = 0;
        if (grant != authorization || id != attempt) {
            reject(pending, attempt, "REVOKED");
            pending = {};
        }
        grant = authorization;
        attempt = id;
        parking = formal;
        released = brakeVerified;
        firstMotion = formal && authorization && brakeVerified ? motion : 0;
        countdown = formal && authorization ? visible : Countdown{};
    }
};
}
