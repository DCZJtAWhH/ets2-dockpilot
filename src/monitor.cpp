#include "monitor.hpp"
#include "catalog.hpp"
#ifdef DOCKPILOT_FAKE_CAPTURE
#include "parking_capture.hpp"
#else
#include "capture.hpp"
#endif
#include "decode.hpp"

namespace dp {
// A slow frame can queue several physics steps together. Check every gap
// within the current attempt, including the time since the newest sample.
static bool lowRate(Id attempt, Id previous, const std::deque<Telemetry>& batch) {
    constexpr Id maxGapUs = 66667;
    previous = std::max(previous, attempt);
    for (const auto& sample : batch) {
        if (sample.captured < attempt) continue;
        if (sample.captured - previous > maxGapUs) return true;
        previous = sample.captured;
    }
    return monoUs() - previous > maxGapUs;
}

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
        std::optional<Catalog> catalog;
        try { catalog.emplace(); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        const Site* selected{};
        const Site* released{};
        Survey survey;
        std::optional<Recording> recording;
        Id recordingId{};
        bool record = enabled(L"DOCKPILOT_RECORD");
        const bool observe = enabled(L"DOCKPILOT_OBSERVE");
        Id suspended{};
        Id seq{}, lastLog{}, lastAttempt{};
        Observation previous{};
        std::string_view lastReason;
        Id lastTarget{};
        size_t lastMoving{}, lastUnknown{}, lastCount{};
        Telemetry latest;
        while (!stop.stop_requested()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(lastAttempt || observe || record ? 34 : 100));
            std::deque<Telemetry> batch;
            {
                std::lock_guard lock(mutex);
                batch.swap(pending);
            }
            auto attempt = parking.attempt();
            if (record && attempt && attempt != suspended && lowRate(attempt, latest.captured, batch)) {
                suspended = attempt;
                recording.reset();
                recordingId = 0;
                log.record("recording.suspended", "LOW_RATE", attempt);
            }
            if (!batch.empty()) latest = batch.back();
            const bool recordingEnabled = record && (!attempt || attempt != suspended);
            const bool observeWindow = observe || recordingEnabled;
            auto [site, failure] = catalog && latest.captured ? catalog->match(latest) : Catalog::Selection{};
            if (site && !site->world && !attempt && !observeWindow) site = nullptr;
            if (attempt || site != released) released = nullptr;
            if (!attempt && lastAttempt && !observeWindow) released = selected;
            if (site == released) site = nullptr;
            if (site != selected) {
                survey = {};
                if (selected && selected->world) log.record("profile.released", "", lastAttempt);
                selected = site;
                recording.reset();
                recordingId = 0;
                if (site) {
                    try {
                        survey = Survey(*site, latest);
                        if (site->world) log.record("profile.loaded", "", attempt);
                    }
                    catch (...) { log.record("profile.invalid", "INVALID_PROFILE", attempt); }
                }
            }
            if (recordingEnabled && !recording && latest.captured) {
                try {
                    auto id = monoUs();
                    recording.emplace(id, survey.origin, selected ? selected->world : 0, seq);
                    recordingId = id;
                } catch (...) {
                    record = false;
                    log.record("recording.failed", "WRITE_FAILED");
                }
            }
            auto& [origin, observer, world, response] = survey;
            auto frame = capture.poll((observeWindow || (attempt && response)) && latest.job &&
                                      !latest.paused && monoUs() - latest.captured < 200000);
            if (batch.empty() && !frame.captured && attempt == lastAttempt) continue;
            for (const auto& t : batch) observer.push(t);
            auto now = monoUs();
            auto obs = observer.observe(frame, now);
            const Id commandWindowUs = attempt ? Command::lifetimeUs : 0;
            auto scene = world.observe(obs, frame, double(commandWindowUs) / 1e6);
            obs.mask.release();
            auto vision = monoUs() - now;
            ++seq;
            bool changed = seq == 1 || attempt != lastAttempt ||
                obs.reason != previous.reason || obs.accepted != previous.accepted ||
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
                if (site && site->world)
                    data.fields += std::format(R"(,"depot_id":{},"rig_id":{})", site->depot, site->rig);
                if (frame.captured) data.fields += std::format(R"(,"vision_us":{})", vision);
            }
            if (changed) {
                lastAttempt = attempt;
                lastReason = scene.reason;
                lastTarget = scene.targetId;
                lastMoving = scene.moving;
                lastUnknown = scene.unknown;
                lastCount = scene.obstacles.size();
                lastLog = now;
                previous = obs;
            }
            if (attempt) parking.observe(attempt, seq, obs, frame.captured, std::move(scene),
                                         response, world.calibratedView(), changed ? ObservationData{} : std::move(data),
                                         site ? site->folder : fs::path{}, failure);
            if (changed) log.record("observation", "", attempt, {}, std::move(data));
            if (recording) {
                try { recording->append(batch, now, frame, obs, commandWindowUs); }
                catch (...) {
                    recording.reset();
                    record = false;
                    log.record("recording.failed", "WRITE_FAILED");
                }
            }
        }
    } catch (...) {
        log.record("observation.failed", "OBSERVER_ERROR");
    }
}) {}
}
