#pragma once
#include "observation.hpp"

namespace dp::survey {
using parking_arcs::detect;
using parking_arcs::normalized;
using parking_arcs::pixels;

inline double correlation(const cv::Mat& image, const Patch& patch) {
    cv::Mat score;
    cv::matchTemplate(image(cv::Rect(patch.at, patch.image.size())), patch.image, score, cv::TM_CCOEFF_NORMED);
    return score.at<float>(0);
}

struct Templates {
    Patch unload, engine, shutdown, skip, cab;

    std::string_view prompt(const cv::Mat& image) const {
        if (correlation(image, skip) >= 0.80) return "skip";
        if (correlation(image, engine) >= 0.90) return "engine_off";
        if (correlation(image, shutdown) >= 0.90) return "shutting_down";
        if (correlation(image, unload) >= 0.92) return "unload";
        return "unknown";
    }
};

// A sparse manual recording can change view between engine shutdown and
// unloading. Correlate those observations offline, never feed them to Observer.
class Sequence {
    Id epoch{}, job{}, last{}, green{}, pending{};
    Pose stopped{};
    bool shutdown{};
public:
    Id update(const Observation& obs, Id time, std::string_view side, std::string_view prompt) {
        const auto& t = obs.sample;
        if (!obs.rig || !t.job || t.paused || !t.has(speed) || obs.age > 200000 || obs.frameAge > 200000 ||
            !t.captured || (time && time < t.captured) || !(std::abs(t.speedMps) < 0.05)) {
            *this = {};
            return 0;
        }
        auto p = obs.rig->trailer;
        if (t.job != job || t.epoch != epoch || (time && (time <= last || time - last > 350000)) ||
            !(std::hypot(p.x - stopped.x, p.y - stopped.y) <= 0.10) ||
            !(std::abs(wrap(p.angle - stopped.angle)) <= 0.02)) *this = {};
        if (!time) return 0; // Telemetry-only rows can invalidate an in-progress sequence.
        if (!last) stopped = p;
        epoch = t.epoch;
        job = t.job;
        last = time;
        if (side == "green" && (prompt == "engine_off" || prompt == "shutting_down")) green = time;
        if (!green || time - green > 1500000 || side == "white" || side == "ambiguous") {
            *this = {};
        } else if (prompt == "shutting_down" && !pending) {
            shutdown = true;
        } else if (prompt == "unload" && shutdown) {
            if (pending) {
                Id onset = pending;
                *this = {};
                return onset;
            }
            pending = time;
        } else if (prompt != "engine_off" || shutdown) {
            *this = {};
        }
        return 0;
    }
};
}
