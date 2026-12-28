#pragma once
#include "telemetry.hpp"
#include "parking_arcs.hpp"
#include <deque>
#include <optional>
#include <string_view>
#include <numbers>
#include <cmath>

namespace dp {
struct Origin { double x, z; };
struct Pose { double x, y, angle; };
struct Rig { Pose truck, trailer; double articulation; double axleAngle{}; };
inline double wrap(double radians) {
    constexpr double pi = std::numbers::pi;
    return radians - 2 * pi * std::floor((radians + pi) / (2 * pi));
}

inline Pose local(Placement p, Origin o, double back = 0) {
    const double angle = wrap(std::numbers::pi * (0.5 + 2 * p.turns));
    return {p.x - o.x - back * std::cos(angle), o.z - p.z - back * std::sin(angle), angle};
}

inline constexpr double markerThreshold = 0.65, patchThreshold = 12;
struct Observation {
    Telemetry sample;
    Id age;
    std::optional<Rig> rig{};
    std::string_view reason = "no_frame";
    Id frameAge{}, profileVersion{};
    unsigned view{}, candidates{};
    double score{};
    std::optional<Marker> marker{};
    std::array<cv::Point2f, 4> outline{}; // Front pair first. Not part of the recording layout.
    std::string_view prompt = "none";
    bool inspected{}, accepted{};
    std::optional<parking_arcs::Detection> arcs{}; // Normalized 1920 x 1080 evidence.
    cv::Mat mask{}; // Used by occupancy only for this observation.
};
struct Frame {
    Id captured{};
    cv::Mat image{};
};
struct Patch { cv::Point at; cv::Mat image; };
struct Profile {
    Id version{};
    cv::Size resolution;
    Patch views[2];
    Patch acceptance, detach, skip;
};
inline cv::Mat markerMask(const cv::Mat& image) {
    cv::Mat white, green, mask;
    cv::inRange(image, cv::Scalar(195, 195, 195), cv::Scalar::all(255), white);
    cv::inRange(image, cv::Scalar(0, 170, 0), cv::Scalar(135, 255, 135), green);
    cv::bitwise_or(white, green, mask);
    return mask;
}

// Rectify each outline. Only an asymmetric end marking resolves the 180 degree ambiguity.
inline std::string_view locate(const cv::Mat& image, Observation& result) {
    result.mask = markerMask(image);
    const auto& mask = result.mask;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (auto& contour : contours) {
        if (cv::contourArea(contour) < 600) continue;
        std::vector<cv::Point> corners;
        cv::approxPolyDP(contour, corners, cv::arcLength(contour, true) * 0.025, true);
        if (corners.size() != 4 || !cv::isContourConvex(corners)) continue;
        cv::Point2f p[4];
        std::copy(corners.begin(), corners.end(), p);
        if (cv::norm(p[0] - p[1]) > cv::norm(p[1] - p[2])) std::rotate(p, p + 1, p + 4);
        auto a = (p[0] + p[1]) * 0.5f, b = (p[2] + p[3]) * 0.5f;
        double aspect = 2 * cv::norm(a - b) / (cv::norm(p[0] - p[1]) + cv::norm(p[2] - p[3]));
        if (aspect < 1.8 || aspect > 6) continue;

        const cv::Point2f box[]{{0, 0}, {31, 0}, {31, 95}, {0, 95}};
        cv::Mat flat;
        cv::warpPerspective(mask, flat, cv::getPerspectiveTransform(p, box), {32, 96});
        auto fill = [&](cv::Rect r) { return cv::mean(flat(r))[0] / 255; };
        double score = std::min({fill({0, 0, 2, 96}), fill({30, 0, 2, 96}),
                                 fill({0, 0, 32, 2}), fill({0, 94, 32, 2})});
        if (score < markerThreshold || fill({8, 25, 16, 46}) > 0.2) continue;
        ++result.candidates;
        result.score = score;
        double contrast = fill({7, 6, 18, 12}) - fill({7, 78, 18, 12});
        if (std::abs(contrast) < 0.4) continue;
        if (contrast < 0) {
            std::swap(a, b);
            std::rotate(p, p + 2, p + 4);
        }
        std::copy_n(p, 4, result.outline.begin());
        auto center = (a + b) * 0.5f;
        result.marker = Marker{center.x, center.y, std::atan2(b.y - a.y, a.x - b.x)};
    }
    if (result.candidates > 1) {
        result.marker.reset();
        return "ambiguous";
    }
    if (!result.candidates) return "no_marker";
    return result.marker ? "marker" : "direction_unknown";
}

class Observer {
    static constexpr Id maxAgeUs = 200000;
    Origin origin;
    std::deque<Telemetry> history;
    Profile profile;
    Id lastFrame{}, changed{};
    std::optional<unsigned> previousView;
    std::array<cv::Mat, 2> groundMasks;
    cv::Mat previous;

    std::optional<Marker> armed;

    static bool matches(const cv::Mat& image, const Patch& patch) {
        cv::Rect area(patch.at, patch.image.size());
        if (area.empty() || (area & cv::Rect({}, image.size())) != area) return false;
        return cv::norm(image(area), patch.image, cv::NORM_L1) / (3.0 * area.area()) < patchThreshold;
    }

    unsigned identify(const cv::Mat& image) const {
        if (!profile.resolution.empty() && image.size() != profile.resolution) return 0;
        unsigned found = 0;
        for (unsigned i = 0; i < 2; ++i) {
            if (matches(image, profile.views[i])) {
                if (found) return 0;
                found = i + 1;
            }
        }
        return found;
    }

    std::string_view inspect(const Frame& f, Observation& result, Id now) {
        if (!f.captured) return "no_frame";
        if (f.captured > now || result.frameAge > maxAgeUs || f.captured <= lastFrame) return "old_frame";
        if (f.captured - lastFrame > maxAgeUs) armed.reset();
        lastFrame = f.captured;
        if (!result.sample.captured) return "no_sample";
        if (result.age > maxAgeUs) return "old_sample";
        if (result.sample.paused) return "paused";
        if (f.image.empty()) return "no_frame";
        auto oldView = previousView;
        result.view = identify(f.image);
        previousView = result.view;
        if (!result.view) return "unknown_view";
        if (previous.size() != f.image.size() || cv::norm(previous, f.image, cv::NORM_INF) != 0) {
            changed = f.captured;
            previous = f.image.clone();
        }
        if (oldView && *oldView != result.view) return "view_changed";
        if (f.captured - changed >= 500000) return "frozen";
        result.inspected = true;
        if (matches(f.image, profile.skip)) result.prompt = "skip";
        else if (matches(f.image, profile.detach)) result.prompt = "detach";
        else if (matches(f.image, profile.acceptance)) result.prompt = "acceptance";
        const bool lyon = matchesJob(result.sample, "lyon", "tradeaux");
        const auto& ground = groundMasks[result.view - 1];
        cv::Mat masked;
        if (lyon && ground.size() == f.image.size()) f.image.copyTo(masked, ground);
        const auto& pixels = masked.empty() ? f.image : masked;
        auto image = parking_arcs::normalized(pixels);
        if (!image.empty()) result.arcs = parking_arcs::detect(image, result.view == 2 && masked.empty());
        auto reason = locate(pixels, result);
        if (!result.arcs || !lyon) return reason;
        // A single complete set of arcs supplies the outline for projection.
        // Never infer the missing end from the map or a different view.
        if (result.arcs->verdict().status != "complete" || result.candidates) {
            result.marker.reset();
            return result.candidates ? "ambiguous" : "no_marker";
        }
        const auto& outline = result.arcs->outline;
        const double scale = f.image.cols / 1920.;
        auto marker = outline.marker();
        result.marker = Marker{marker.x * scale, marker.y * scale, marker.angle};
        result.candidates = 1;
        result.outline = {outline.front.left * scale, outline.front.right * scale,
                          outline.rear.right * scale, outline.rear.left * scale};
        return "marker";
    }
public:
    explicit Observer(Origin o, Profile p = {}, std::array<cv::Mat, 2> masks = {})
        : origin(o), profile(std::move(p)), groundMasks(std::move(masks)) {}
    const std::deque<Telemetry>& recentSamples() const { return history; }
    void push(Telemetry t) {
        if (!history.empty()) {
            const auto& last = history.back();
            if (t.captured <= last.captured) return;
            if (t.epoch != last.epoch || t.job != last.job || t.sim < last.sim || t.paused != last.paused ||
                t.has(coupling) != last.has(coupling) || t.connected != last.connected) {
                history.clear();
                armed.reset();
                previous.release();
                previousView.reset();
            }
        }
        history.push_back(t);
        if (history.size() > 64) history.pop_front();
    }
    Observation observe(const Frame& f, Id now) {
        auto cutoff = f.captured ? std::min(f.captured, now) : now;
        auto it = std::find_if(history.rbegin(), history.rend(), [&](auto& t) { return t.captured <= cutoff; });
        auto latest = it == history.rend() ? Telemetry{} : *it;
        Observation result{latest, latest.captured ? now - latest.captured : 0};
        if (f.captured && f.captured <= now) result.frameAge = now - f.captured;
        result.profileVersion = profile.version;
        result.reason = inspect(f, result, now);
        if (latest.has(truckPose) && latest.has(trailerPose) && latest.has(coupling) && latest.connected) {
            auto truck = local(latest.truck, origin, latest.rearKnown ? latest.rearZ : 0);
            auto trailer = local(latest.trailer, origin);
            result.rig = Rig{truck, trailer, wrap(truck.angle - trailer.angle)};
        }
        // Require a clear baseline for this job, view and marker before accepting a prompt.
        if (!result.marker || !result.rig || !latest.job || result.prompt == "detach" || result.prompt == "skip") {
            armed.reset();
        } else if (result.prompt == "none") {
            armed = result.marker;
        } else if (armed && std::hypot(armed->x - result.marker->x, armed->y - result.marker->y) < 20 &&
                   std::abs(wrap(armed->angle - result.marker->angle)) < 0.25) {
            result.accepted = true;
        } else {
            result.reason = "old_prompt";
            armed.reset();
        }
        return result;
    }
};
}
