#pragma once
#include "recording.hpp"

namespace dp {
// Only the writer opens, encodes, flushes and closes recordings. Replay infers
// observation IDs from file order, so a skipped image must keep its sample slot.
class Recorder {
public:
    struct Sample {
        Id attempt, seq, now;
        Origin origin;
        Id world;
        std::deque<Telemetry> batch;
        Frame frame;
        Observation observation;
        bool calibrated{};
        Id recording{};

        // Pixel differences from lossy encoding can change measured clearance.
        bool compact() const { return !attempt && !calibrated; }
    };
private:
    Log& log;
    Id run;
    std::mutex mutex;
    std::condition_variable_any changed;
    std::deque<Sample> pending;
    Id active{}, lastSampled{}, nextImage{};
    bool failed{};
    Id written{}, writtenAt{};
    std::jthread writer;

    void report(const Sample& sample, const char* event, const char* reason = "") {
        log.record(event, reason, sample.attempt, {},
                   {std::format(R"(,"observation_id":{})", sample.seq), {}, sample.recording});
    }

    // Sample the recording copy only. Keep all telemetry and live recognition
    // results. Driving attempts need the original images for decision review.
    void sampleImage(Sample& sample) {
        if (!sample.compact() || sample.frame.image.empty()) return;
        constexpr Id interval = 200000;
        const auto captured = sample.frame.captured;
        if (captured < nextImage) {
            sample.frame = {};
            return;
        }
        // Carry sub-frame timing error forward, but never catch up after a pause.
        if (!nextImage || captured - nextImage >= interval) nextImage = captured;
        nextImage += interval;
    }

    // Bound full-resolution memory independently of the much smaller telemetry.
    // Keep the next image due for encoding and the latest incoming image.
    void makeImageRoom() {
        bool found = false;
        for (auto& older : pending) {
            if (older.frame.image.empty()) continue;
            if (!found) {
                found = true;
                continue;
            }
            older.frame = {};
            if (lastSampled != older.recording) {
                lastSampled = older.recording;
                report(older, "recording.sampled");
            }
            break;
        }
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
                                   RecordingAttempt{run, sample.attempt},
                                   sample.compact() ? Recording::Images::compact : Recording::Images::lossless);
                }
                output->append(sample.batch, sample.now, sample.frame, sample.observation,
                               sample.attempt ? Command::lifetimeUs : 0);
                if (sample.attempt && !sample.batch.empty()) {
                    lock.lock();
                    written = current;
                    writtenAt = sample.batch.back().captured;
                }
            } catch (...) {
                lock.lock();
                failed = true;
                pending.clear();
                lock.unlock();
                report(sample, "recording.failed", "WRITE_FAILED");
                return;
            }
        }
    }
public:
    Recorder(Log& journal, Id gameRun)
        : log(journal), run(gameRun), writer([this](std::stop_token stop) { drain(stop); }) {}

    Id flushed(Id recording) {
        std::lock_guard lock(mutex);
        return !failed && recording == written ? writtenAt : 0;
    }

    void finish() {
        std::lock_guard lock(mutex);
        active = 0;
        changed.notify_one();
    }

    // nullopt is a permanent I/O error. Zero is a temporary gap with no file.
    std::optional<Id> submit(Sample sample) {
        std::unique_lock lock(mutex);
        if (failed) return std::nullopt;
        if (pending.size() >= 256) {
            if (!active) return 0;
            sample.recording = active;
            active = 0;
            lock.unlock();
            report(sample, "recording.failed", "RECORDING_BACKLOG");
            return 0;
        }
        if (!active) {
            active = monoUs();
            nextImage = 0;
        }
        sample.recording = active;
        sampleImage(sample);
        if (!sample.frame.image.empty()) makeImageRoom();
        pending.push_back(std::move(sample));
        changed.notify_one();
        return active;
    }
};
}
