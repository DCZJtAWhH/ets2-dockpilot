#pragma once
#include "observation.hpp"
#include <format>

namespace dp::survey {
// Stored 1080p pixels. This view shows two pairs on the trailer outline and a
// separate pair beyond the front. Never complete a missing pair from the map.
struct Pair {
    cv::Point2d left, right;
    int leftWidth{}, rightWidth{};
    double span() const { return right.x - left.x; }
    cv::Point2d center() const { return (left + right) * 0.5; }
};

struct Outline {
    Pair rear, middle, front;
    bool consistent() const {
        // The nearer arcs should grow, not shrink behind another trailer.
        if (front.leftWidth < middle.leftWidth || front.rightWidth < middle.rightWidth) return false;
        const cv::Point2f src[]{rear.left, rear.right, front.left, front.right};
        const cv::Point2f dst[]{{0, 0}, {1, 0}, {0, 1}, {1, 1}};
        std::vector<cv::Point2d> points{middle.left, middle.right};
        cv::perspectiveTransform(points, points, cv::getPerspectiveTransform(src, dst));
        // Join between trailer and tractor in the manually labelled reference.
        return cv::norm(points[0] - cv::Point2d(0, 0.74)) < 0.04 &&
               cv::norm(points[1] - cv::Point2d(1, 0.74)) < 0.04;
    }
    Marker marker() const {
        auto a = front.right - rear.left, b = front.left - rear.right;
        auto center = rear.left + a * ((rear.right - rear.left).cross(b) / a.cross(b));
        auto direction = front.center() - rear.center();
        return {center.x, center.y, std::atan2(-direction.y, direction.x)};
    }
};

struct Detection {
    unsigned count{};
    Outline outline{};
    std::string_view side = "none";
    cv::Point2d corner{};
};

struct Arc {
    cv::Rect box;
    cv::Point2d center;
    double slope;
};

inline std::vector<Arc> arcs(const cv::Mat& mask, cv::Point offset, bool close) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<Arc> result;
    for (const auto& contour : contours) {
        auto box = cv::boundingRect(contour);
        int w = box.width, h = box.height;
        if (close ? (w < 55 || w > 175 || h < 25 || h > w) :
                    (w < 12 || w > 55 || h < 3 || h > 20 || w < 2 * h || w > 8 * h)) continue;
        auto m = cv::moments(mask(box), true);
        double density = m.m00 / box.area();
        if (density < 0.21 || density > 0.76 || m.mu20 <= 0 || m.mu02 <= 0) continue;
        double slope = m.mu11 / std::sqrt(m.mu20 * m.mu02);
        if (std::abs(slope) < 0.42 || std::abs(slope) > 0.96) continue;
        box += offset;
        result.push_back({box, {box.x + m.m10 / m.m00, box.y + m.m01 / m.m00}, slope});
    }
    return result;
}

inline Detection detect(const cv::Mat& image, bool sideView) {
    Detection result;
    if (image.size() != cv::Size(1920, 1080)) return result;
    // Exclude the mirrors and route adviser. A side view has only one visible
    // corner near the cab, which is colour evidence, never a full outline.
    cv::Rect area = sideView ? cv::Rect(600, 440, 240, 470) : cv::Rect(280, 0, 1230, 510);
    auto mask = [&](bool green) {
        cv::Mat pixels;
        if (green) cv::inRange(image(area), cv::Scalar(30, 180, 30), cv::Scalar(170, 255, 170), pixels);
        else cv::inRange(image(area), cv::Scalar::all(185), cv::Scalar::all(255), pixels);
        return arcs(pixels, area.tl(), sideView);
    };
    if (sideView) {
        for (bool green : {false, true}) {
            for (const auto& arc : mask(green)) {
                if (arc.slope > -0.68 || arc.box.width > 2.5 * arc.box.height) continue;
                result.side = result.side == "none" ? (green ? "green" : "white") : "ambiguous";
                result.corner = arc.center;
            }
        }
        return result;
    }

    auto white = mask(false);
    if (white.size() > 100) return result;
    std::vector<Pair> back, forward;
    for (auto& a : white) for (auto& b : white) {
        Pair row{a.center, b.center, a.box.width, b.box.width};
        double width = row.span();
        if (width < 65 || width > 250 || std::abs(a.center.y - b.center.y) > width * 0.09 ||
            a.slope * b.slope >= 0 || std::abs(a.box.height - b.box.height) > 4) continue;
        double scale = (a.box.width + b.box.width) / (2 * width);
        if (scale < 0.15 || scale > 0.26) continue;
        (a.slope < 0 ? back : forward).push_back(row);
    }
    if (back.size() > 64 || forward.size() > 64) return result;
    for (auto& r : back) for (auto& m : forward) {
        auto delta = m.center() - r.center();
        if (delta.y < 0.45 * r.span() || delta.y > 1.6 * r.span() ||
            std::abs(delta.x) > delta.y || m.span() < 1.12 * r.span() || m.span() > 1.8 * r.span()) continue;
        for (auto& f : forward) {
            auto end = f.center() - m.center();
            double ratio = end.y / delta.y;
            if (ratio < 0.36 || ratio > 0.74 || f.span() < m.span() || f.span() > 1.35 * m.span()) continue;
            if (!Outline{r, m, f}.consistent()) continue;
            ++result.count;
            result.outline = {r, m, f};
        }
    }
    return result;
}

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

inline std::string pixels(const Detection& d) {
    auto point = [](cv::Point2d p) { return std::format("[{:.2f},{:.2f}]", p.x, p.y); };
    if (d.side == "green" || d.side == "white")
        return std::format(R"(,"corner_px":{})", point(d.corner));
    if (d.count != 1) return {};
    const auto& [r, m, f] = d.outline;
    auto marker = d.outline.marker();
    return std::format(R"(,"arcs_px":[{},{},{},{},{},{}],"center_px":{},"front_rad":{:.5f})",
        point(r.left), point(r.right), point(m.left), point(m.right), point(f.left), point(f.right),
        point({marker.x, marker.y}), marker.angle);
}
}
