#include "monitor.hpp"
#include "recorder.hpp"
#include "catalog.hpp"
#ifdef DOCKPILOT_FAKE_CAPTURE
#include "parking_capture.hpp"
#include "parking_astra_transport.hpp"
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
        plan = request.trial;
        if (pending.size() >= 64) pending.pop_front();
        pending.push_back(request.sample);
    }
    return parking.update(request);
}

Monitor::Monitor(Log& log, DWORD game, Id run)
#ifdef DOCKPILOT_FAKE_CAPTURE
    : parking(log, fixture::astraTransport(game)),
#else
    : parking(log, astra::openAI()),
#endif
      worker([this, &log, game, run](std::stop_token stop) {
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
        const bool debug = enabled(L"DOCKPILOT_RECORD");
        bool record = debug, manual{}, prepared{};
        Id checked{};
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
            if (!checked || started - checked >= 1000000) {
                checked = started;
                Id owner{};
                std::ifstream(dataRoot() / "trial.capture") >> owner;
                manual = run && run == owner;
                prepared = fs::exists(dataRoot() / "trial.txt");
            }
            std::deque<Telemetry> batch;
            TrialPlan trial;
            Id attempt{};
            {
                std::lock_guard lock(mutex);
                // A newly published parking attempt must not be evaluated
                // against a batch taken before its first telemetry arrived.
                batch.swap(pending);
                attempt = parking.attempt();
                if (prepared) trial = plan;
            }
            const bool requested = debug || manual || trial.batch;
            if (record != requested && (!requested || !recordingFailed)) {
                record = requested;
                if (record) recorder.emplace(log, run);
                else recorder->finish();
            }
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
            const auto locked = parking.lockedTarget(attempt, obs);
            auto scene = world.observe(obs, frame, double(commandWindowUs) / 1e6, locked);
            // The same task had a prompt-free baseline before the grant. Only a new
            // calibrated game prompt can confirm docking when the outline is occluded.
            if (locked && scene.targetId == locked && obs.reason == "no_marker" && obs.prompt == "acceptance")
                obs.accepted = true;
            obs.mask.release();
            auto vision = monoUs() - now;
            ++seq;
            Id recordingId{};
            if (recordingEnabled && latest.captured) {
                // A queued image can predate this attempt or arrive after takeover.
                // Keep the sequence slot but omit that image and its recognition.
                while (!batch.empty() && batch.front().captured < recordingSince) batch.pop_front();
                bool stale = frame.captured && (frame.captured < recordingSince || parking.attempt() != attempt);
                auto result = recorder->submit({attempt, seq, now, origin, selected ? selected->world : 0,
                                                std::move(batch), stale ? Frame{} : frame, stale ? Observation{} : obs,
                                                world.calibratedView() != 0});
                recordingId = result.value_or(0);
                if (!recordingId) recordingFailed = true;
                if (!result) record = false;
            }
            bool changed = seq == 1 || attempt != lastAttempt ||
                obs.reason != previous.reason || obs.accepted != previous.accepted ||
                (attempt && obs.sample.parked != previous.sample.parked) ||
                scene.reason != lastReason || scene.targetId != lastTarget ||
                scene.moving != lastMoving || scene.unknown != lastUnknown || scene.obstacles.size() != lastCount ||
                obs.prompt != previous.prompt || obs.view != previous.view || obs.candidates != previous.candidates ||
                (obs.arcs && (!previous.arcs || obs.arcs->verdict().reason != previous.arcs->verdict().reason ||
                    obs.arcs->side != previous.arcs->side || obs.arcs->corners.size() != previous.arcs->corners.size())) ||
                obs.sample.job != previous.sample.job || obs.sample.epoch != previous.sample.epoch ||
                obs.sample.geometry != previous.sample.geometry ||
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
            if (attempt) parking.observe(attempt, seq, obs, frame, std::move(scene),
                                         response, world.calibratedView(), data,
                                         site ? site->folder : fs::path{}, failure, changed, world.additionalView());
            if (changed) {
                if ((trial.batch || manual) && latest.captured) {
                    auto reason = now - latest.captured > 150000 || latest.paused ? "STALE_TELEMETRY" :
                        trial.batch ? trial.check(latest, true) : TrialPlan::rig(latest);
                    log.record("trial.preflight", reason ? reason : "", 0, {}, {{}, latest.sim, recordingId},
                               ControlData{0, 0, {}, latest});
                }
                if (!data.fields.empty()) log.record("observation", "", attempt, {}, std::move(data));
            }
        }
    } catch (...) {
        recordingFailed = true;
        log.record("observation.failed", "OBSERVER_ERROR");
    }
}) {}
}
