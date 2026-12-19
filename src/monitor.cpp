#include "monitor.hpp"
#include "recording.hpp"
#include "capture.hpp"
#include "decode.hpp"

namespace dp {
namespace {
bool enabled(const wchar_t* name) {
    wchar_t flag[2]{};
    return GetEnvironmentVariableW(name, flag, 2) == 1 && flag[0] == '1';
}

}

void Monitor::push(Telemetry t) {
    std::lock_guard lock(mutex);
    if (pending.size() >= 64) pending.pop_front();
    pending.push_back(t);
}

Monitor::Monitor(Log& log, DWORD game) : worker([this, &log, game](std::stop_token stop) {
    try {
        JsonApartment apartment;
        GameCapture capture(game);
        Calibration calibration;
        try { calibration = loadCalibration(); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        Observer observer(calibration.origin, std::move(calibration.profile));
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
        Telemetry latest;
        while (!stop.stop_requested()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            std::deque<Telemetry> batch;
            {
                std::lock_guard lock(mutex);
                batch.swap(pending);
            }
            if (!batch.empty()) latest = batch.back();
            auto frame = capture.poll(observeWindow && latest.job && !latest.paused && monoUs() - latest.captured < 200000);
            if (batch.empty() && !frame.captured) continue;
            for (const auto& t : batch) observer.push(t);
            auto now = monoUs();
            auto obs = observer.observe(frame, now);
            if (recording) {
                try { recording->append(batch, now, frame, obs); }
                catch (...) {
                    recording.reset();
                    log.record("recording.failed", "WRITE_FAILED");
                }
            }
            ++seq;
            if (seq == 1 || obs.reason != previous.reason || obs.accepted != previous.accepted ||
                obs.prompt != previous.prompt || obs.view != previous.view || obs.candidates != previous.candidates ||
                obs.sample.job != previous.sample.job || obs.sample.epoch != previous.sample.epoch ||
                obs.sample.available != previous.sample.available || now - lastLog >= 1000000) {
                auto sim = obs.sample.captured ? std::optional(obs.sample.sim) : std::nullopt;
                log.record("observation", "", 0, {}, {evidence(seq, obs, frame), sim, recordingId});
                lastLog = now;
                previous = obs;
            }
        }
    } catch (...) {
        log.record("observation.failed", "OBSERVER_ERROR");
    }
}) {}
}
