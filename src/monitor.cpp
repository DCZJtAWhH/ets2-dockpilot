#include "monitor.hpp"
#include "catalog.hpp"
#ifdef DOCKPILOT_FAKE_CAPTURE
#include "parking_capture.hpp"
#else
#include "capture.hpp"
#endif
#include "decode.hpp"

namespace dp {
// Only the writer opens, encodes, flushes and closes recordings. End a segment
// on the first dropped frame: replay infers observation IDs from file order.
class Recorder {
public:
    struct Sample {
        Id attempt, seq, now;
        Origin origin;
        Id world;
        std::deque<Telemetry> batch;
        Frame frame;
        Observation observation;
        Id recording{};
    };
private:
    Log& log;
    Id run;
    std::mutex mutex;
    std::condition_variable_any changed;
    std::deque<Sample> pending;
    Id active{};
    bool failed{};
    std::jthread writer;

    void report(const Sample& sample, const char* reason) {
        log.record("recording.failed", reason, sample.attempt, {},
                   {std::format(R"(,"observation_id":{})", sample.seq), {}, sample.recording});
    }

    void drain(std::stop_token stop) {
        std::optional<Recording> output;
        Id current{};
        for (;;) {
            std::unique_lock lock(mutex);
            if (!changed.wait(lock, stop, [&] { return !pending.empty() || (current && !active); })) return;
            if (pending.empty()) {
                lock.unlock();
                output.reset();
                current = 0;
                continue;
            }
            auto sample = std::move(pending.front());
            pending.pop_front();
            lock.unlock();
            try {
                if (sample.recording != current) {
                    current = sample.recording;
                    output.emplace(current, sample.origin, sample.world, sample.seq - 1,
                                   RecordingAttempt{run, sample.attempt});
                }
                output->append(sample.batch, sample.now, sample.frame, sample.observation,
                               sample.attempt ? Command::lifetimeUs : 0);
            } catch (...) {
                lock.lock();
                failed = true;
                pending.clear();
                lock.unlock();
                report(sample, "WRITE_FAILED");
                return;
            }
        }
    }
public:
    Recorder(Log& journal, Id gameRun)
        : log(journal), run(gameRun), writer([this](std::stop_token stop) { drain(stop); }) {}

    void finish() {
        std::lock_guard lock(mutex);
        active = 0;
        changed.notify_one();
    }

    Id submit(Sample sample) {
        std::unique_lock lock(mutex);
        if (failed) return 0;
        if (!active) active = monoUs();
        sample.recording = active;
        if (pending.size() >= 4) {
            active = 0;
            failed = true;
            lock.unlock();
            report(sample, "RECORDING_BACKLOG");
            return 0;
        }
        pending.push_back(std::move(sample));
        changed.notify_one();
        return active;
    }
};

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

Monitor::Monitor(Log& log, DWORD game, Id run) : parking(log), worker([this, &log, game, run](std::stop_token stop) {
    try {
        JsonApartment apartment;
        GameCapture capture(game);
        std::optional<Catalog> catalog;
        try { catalog.emplace(); }
        catch (...) { log.record("profile.invalid", "INVALID_PROFILE"); }
        const Site* selected{};
        const Site* released{};
        Survey survey;
        std::optional<Recorder> recorder;
        bool record = enabled(L"DOCKPILOT_RECORD");
        if (record) recorder.emplace(log, run);
        const bool observe = enabled(L"DOCKPILOT_OBSERVE");
        Id suspended{}, recordingSince{};
        Id seq{}, lastLog{}, lastAttempt{};
        Observation previous{};
        std::string_view lastReason;
        Id lastTarget{};
        size_t lastMoving{}, lastUnknown{}, lastCount{};
        Telemetry latest;
        Handle cycle(CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                            TIMER_MODIFY_STATE | SYNCHRONIZE));
        auto started = monoUs();
        while (!stop.stop_requested()) {
            if (lastAttempt || observe || record) {
                // Charge capture and processing to this cycle. Never replay missed ticks.
                constexpr Id periodUs = 34000;
                auto elapsed = monoUs() - started;
                auto waitUs = elapsed < periodUs ? periodUs - elapsed : 1000;
                LARGE_INTEGER due{};
                due.QuadPart = -static_cast<LONGLONG>(waitUs * 10);
                if (!cycle || !SetWaitableTimer(cycle.value, &due, 0, nullptr, nullptr, FALSE) ||
                    WaitForSingleObject(cycle.value, periodUs / 1000) == WAIT_FAILED)
                    std::this_thread::sleep_for(std::chrono::microseconds(waitUs));
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            started = monoUs();
            std::deque<Telemetry> batch;
            {
                std::lock_guard lock(mutex);
                batch.swap(pending);
            }
            auto attempt = parking.attempt();
            if (record && attempt != lastAttempt) {
                recorder->finish();
                recordingSince = attempt ? attempt : (batch.empty() ? started : batch.back().captured);
            }
            if (record && attempt && attempt != suspended && lowRate(attempt, latest.captured, batch)) {
                suspended = attempt;
                recorder->finish();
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
                if (record) recorder->finish();
                if (site) {
                    try {
                        survey = Survey(*site, latest);
                        if (site->world) log.record("profile.loaded", "", attempt);
                    }
                    catch (...) { log.record("profile.invalid", "INVALID_PROFILE", attempt); }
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
            Id recordingId{};
            if (recordingEnabled && latest.captured) {
                // A queued image can predate this attempt or arrive after takeover.
                // Keep the sequence slot but omit that image and its recognition.
                while (!batch.empty() && batch.front().captured < recordingSince) batch.pop_front();
                bool stale = frame.captured && (frame.captured < recordingSince || parking.attempt() != attempt);
                recordingId = recorder->submit({attempt, seq, now, origin, selected ? selected->world : 0,
                                                std::move(batch), stale ? Frame{} : frame, stale ? Observation{} : obs});
                if (!recordingId) record = false;
            }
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
                if (attempt) {
                    using Change = ObservationData::Change;
                    const bool same = lastAttempt == attempt;
                    if (obs.accepted && obs.sample.has(parkingBrake) && obs.sample.parked) data.change = Change::parked;
                    else if (obs.accepted) data.change = Change::acceptance;
                    else if (same && previous.accepted) data.change = Change::lost;
                    else if (scene.targetId && (!same || scene.targetId != lastTarget)) data.change = Change::target;
                }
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
        }
    } catch (...) {
        log.record("observation.failed", "OBSERVER_ERROR");
    }
}) {}
}
