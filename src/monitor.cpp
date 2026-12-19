#include "monitor.hpp"
#include "recording.hpp"
#ifdef DOCKPILOT_FAKE_CAPTURE
#include "parking_capture.hpp"
#else
#include "capture.hpp"
#endif
#include "decode.hpp"

namespace dp {
Command Monitor::update(const Message& request) {
    if (request.sample.captured > lastSample) {
        std::lock_guard lock(mutex);
        lastSample = request.sample.captured;
        if (pending.size() >= 64) pending.pop_front();
        pending.push_back(request.sample);
    }
    return parking.update(request);
}

Monitor::Monitor(Log& log, DWORD game) : parking(log), worker([this, &log, game](std::stop_token stop) {
    try {
        JsonApartment apartment;
        GameCapture capture(game);
        Calibration calibration;
        try { calibration = loadCalibration(); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        Observer observer(calibration.origin, std::move(calibration.profile));
        WorldModel world;
        try { world = loadWorld(calibration.origin); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        std::optional<Response> response;
        try { response = parkingProfile(); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        std::optional<Recording> recording;
        Id recordingId{};
        if (enabled(L"DOCKPILOT_RECORD")) {
            try {
                Id id = monoUs();
                recording.emplace(id, calibration.origin);
                recordingId = id;
            } catch (...) { log.record("recording.failed", "WRITE_FAILED"); }
        }
        const bool observeWindow = recording.has_value() || enabled(L"DOCKPILOT_OBSERVE");
        Id seq{}, lastLog{};
        Observation previous{};
        std::string_view lastReason;
        Id lastTarget{};
        size_t lastMoving{}, lastUnknown{}, lastCount{};
        Telemetry latest;
        while (!stop.stop_requested()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(34));
            std::deque<Telemetry> batch;
            {
                std::lock_guard lock(mutex);
                batch.swap(pending);
            }
            if (!batch.empty()) latest = batch.back();
            auto attempt = parking.attempt();
            auto frame = capture.poll((observeWindow || (attempt && response)) && latest.job &&
                                      !latest.paused && monoUs() - latest.captured < 200000);
            if (batch.empty() && !frame.captured) continue;
            for (const auto& t : batch) observer.push(t);
            auto now = monoUs();
            auto obs = observer.observe(frame, now);
            auto scene = world.observe(obs, frame);
            ++seq;
            bool changed = seq == 1 || obs.reason != previous.reason || obs.accepted != previous.accepted ||
                (attempt && obs.sample.parked != previous.sample.parked) ||
                scene.reason != lastReason || scene.targetId != lastTarget ||
                scene.moving != lastMoving || scene.unknown != lastUnknown || scene.obstacles.size() != lastCount ||
                obs.prompt != previous.prompt || obs.view != previous.view || obs.candidates != previous.candidates ||
                obs.sample.job != previous.sample.job || obs.sample.epoch != previous.sample.epoch ||
                obs.sample.available != previous.sample.available || now - lastLog >= 1000000;
            ObservationData data{};
            if (attempt || changed) {
                auto sim = obs.sample.captured ? std::optional(obs.sample.sim) : std::nullopt;
                data = {evidence(seq, obs, frame, scene), sim, recordingId};
            }
            if (changed) {
                lastReason = scene.reason;
                lastTarget = scene.targetId;
                lastMoving = scene.moving;
                lastUnknown = scene.unknown;
                lastCount = scene.obstacles.size();
                lastLog = now;
                previous = obs;
            }
            if (attempt) parking.observe(attempt, seq, obs, frame.captured, std::move(scene),
                                         response, world.calibratedView(), changed ? ObservationData{} : std::move(data));
            if (changed) log.record("observation", "", attempt, {}, std::move(data));
            if (recording) {
                try { recording->append(batch, now, frame, obs); }
                catch (...) {
                    recording.reset();
                    log.record("recording.failed", "WRITE_FAILED");
                }
            }
        }
    } catch (...) {
        log.record("observation.failed", "OBSERVER_ERROR");
    }
}) {}
}
