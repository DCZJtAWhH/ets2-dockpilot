#pragma once
#include "recorder.hpp"

namespace dp {
// Each authorization owns one lossless telemetry file. Camera capture stays
// on the monitor thread, so a slow PNG cannot delay control or acknowledgments.
class TrialSession {
    Log& log;
    Recorder recorder;
    Id grant{}, recording{}, observation{}, last{}, started{}, moving{}, stopped{}, finalStop{};
    double distance{};
    unsigned step{};
    const char* terminal{};
    static constexpr int turns[]{0, 1, 0, -1, 0};
    static constexpr unsigned legs = std::size(turns);
    void begin(Id id) {
        recorder.finish();
        grant = id;
        recording = observation = last = moving = stopped = finalStop = 0;
        started = grant;
        step = 0;
        distance = 0;
        terminal = nullptr;
    }

    bool save(const Message& r) {
        const auto& t = r.sample;
        auto id = recorder.submit({grant, ++observation, monoUs(), {}, 0, {t}, {}, {}});
        if (!id || !*id || (recording && recording != *id)) return false;
        if (!recording) {
            recording = *id;
            const auto& p = r.trial;
            log.record("trial.recording", "", grant, {}, {std::format(
                R"(,"batch_id":{},"test_id":{},"start_id":{},"review":{},"cargo_kg":{},"target_mps":{},"fps":{},"first":{})",
                p.batch, p.test, p.start, p.review, p.kg, p.speed, p.fps, p.first), {}, recording});
        }
        return true;
    }
public:
    TrialSession(Log& journal, Id run) : log(journal), recorder(journal, run) {}

    Command next(const Message& r, bool recordingFailed) {
        const auto& t = r.sample;
        const auto& p = r.trial;
        const auto now = t.captured;
        if (grant != r.testAuthorization) begin(r.testAuthorization);
        if (!grant || now < grant || now == last) return {};
        Command c{r.instance, grant, r.seq, now, now + Command::lifetimeUs};
        c.brake = 1;
        auto end = [&](const char* reason) {
            terminal = reason;
            c.stop = true;
            strcpy_s(c.status.reason.data(), c.status.reason.size(), reason);
            return c;
        };
        if (terminal) return end(terminal);
        if (recordingFailed || (!finalStop && !save(r))) return end("RECORDING_FAILED");
        if (auto reason = p.check(t, false)) return end(reason);
        if (last && now - last > 150000) return end("SAMPLE_GAP");
        const double speed = std::abs(t.speedMps);
        if (last) distance += speed * double(now - last) / 1e6;
        last = now;
        const auto written = recorder.flushed(recording);
        if (now - (written ? written : grant) >= 150000) return end("RECORDING_STALE");
        if (finalStop) {
            if (speed > .02 || t.serviceBrake < .9) return end("UNCONFIRMED");
            return written >= finalStop ? end("TRIAL_COMPLETE") : c;
        }
        if (now - started > 6000000 || distance > 1.) return end("LEG_LIMIT");
        if (!written || !r.released) return c;
        const unsigned leg = step % (legs + 1);
        const int sign = step <= legs ? p.first : -p.first;
        if (leg == legs) {
            if (speed > .02 && t.accelerator > 0 && !t.serviceBrake) {
                if (now - started > 300000) return end("NO_RESPONSE");
                c.direction = sign;
                c.brake = 0;
                return c;
            }
            // Service brake alone. Confirm a second, distinct stopped frame
            // before even requesting the other gear from the plugin.
            if (speed > .02 || t.serviceBrake < .9) stopped = 0;
            else if (!stopped) stopped = now;
            else if (now > stopped) {
                if (++step == 2 * (legs + 1)) finalStop = now;
                started = now;
                stopped = 0;
                distance = 0;
            }
            return c;
        }
        c.direction = sign;
        if (t.parked || sign * t.engineGear <= 0 || sign * t.speedMps < -.02) return c;
        c.steer = float(turns[leg] * p.steering);
        c.brake = speed > p.speed + .05 ? .25f : 0.f;
        if (speed < p.speed) c.throttle = .15f;
        if (speed < p.speed * .6 || std::abs(t.steer - c.steer) > .05) moving = 0;
        else if (!moving) moving = now;
        else if (now - moving >= (leg ? 400000 : 800000)) {
            ++step;
            started = now;
            moving = 0;
            distance = 0;
        }
        return c;
    }
};
}
