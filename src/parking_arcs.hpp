#pragma once
#include <opencv2/imgproc.hpp>
#include <format>
#include <optional>
#include <cmath>

namespace dp {
struct Marker { double x, y, angle; };
}

namespace dp::parking_arcs {
inline constexpr double nearScoreMin = 0.68, farScoreMin = 0.42, scoreMax = 0.96;

inline cv::Mat normalized(const cv::Mat& input) {
    if (input.size() == cv::Size(1920, 1080)) return input;
    if (input.size() != cv::Size(3840, 2160)) return {};
    cv::Mat image;
    cv::resize(input, image, {1920, 1080}, 0, 0, cv::INTER_AREA);
    return image;
}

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

struct Corner {
    cv::Point2d center;
    std::string_view color;
    double score;
};

struct Detection {
    unsigned count{};
    Outline outline{};
    std::string_view side = "none";
    std::vector<Corner> corners;

    std::optional<size_t> whiteComponents;
    bool limited{};

    struct Verdict { std::string_view status, reason; };
    Verdict verdict() const {
        if (limited) return {"ambiguous", "candidate_limit"};
        if (count > 1) return {"ambiguous", "multiple_outlines"};
        if (side == "ambiguous" || (count && side != "none")) return {"ambiguous", "conflicting_arcs"};
        if (count == 1) return {"complete", "unique_outline"};
        if (corners.empty()) return {"none", "no_arc"};
        return {"partial", "incomplete_geometry"};
    }
};

struct Arc {
    cv::Rect box;
    cv::Point2d center;
    double slope;
    bool paired{};
};

inline std::vector<Arc> arcs(const cv::Mat& mask, cv::Point offset, bool close) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<Arc> result;
    for (const auto& contour : contours) {
        auto box = cv::boundingRect(contour);
        int w = box.width, h = box.height;
        if (close ? (w < 48 || w > 175 || h < 18 || h > w) :
                    (w < 12 || w > 55 || h < 3 || h > 20 || w < 2 * h || w > 8 * h)) continue;
        auto m = cv::moments(mask(box), true);
        double density = m.m00 / box.area();
        if (density < 0.21 || density > 0.76 || m.mu20 <= 0 || m.mu02 <= 0) continue;
        double slope = m.mu11 / std::sqrt(m.mu20 * m.mu02);
        if (std::abs(slope) < farScoreMin || std::abs(slope) > scoreMax) continue;
        box += offset;
        result.push_back({box, {box.x + m.m10 / m.m00, box.y + m.m01 / m.m00}, slope});
    }
    return result;
}

inline bool frontSpacing(double end, double along) {
    return end >= 0.36 * along && end <= 0.74 * along;
}

// Two paired rows can support an isolated bend on their projected edge.
// This test never supplies the missing opposite corner to the pose solver.
inline bool onVisibleEdge(const Arc& single, const std::vector<Arc>& white) {
    for (const auto& a : white) for (const auto& b : white) {
        if (!a.paired || !b.paired || a.center.y >= b.center.y) continue;
        const Arc* row[]{&a, &b, &single};
        if (row[2]->center.y < row[1]->center.y) std::swap(row[1], row[2]);
        if (row[1]->center.y < row[0]->center.y) std::swap(row[0], row[1]);
        const auto& [rear, middle, front] = row;
        if (rear->slope * middle->slope >= 0 || middle->slope * front->slope <= 0) continue;
        auto along = middle->center - rear->center;
        auto end = front->center - middle->center;
        if (along.y < 2 * rear->box.width || std::abs(along.x) > along.y ||
            !frontSpacing(end.y, along.y)) continue;
        if (std::abs(along.cross(end)) < 0.25 * middle->box.width * along.y) return true;
    }
    return false;
}

inline std::vector<Arc> candidates(const cv::Mat& image, cv::Rect area, bool green, bool close) {
    cv::Mat pixels;
    if (green) cv::inRange(image(area), cv::Scalar(30, 190, 30), cv::Scalar(170, 255, 170), pixels);
    else cv::inRange(image(area), cv::Scalar::all(185), cv::Scalar::all(255), pixels);
    return arcs(pixels, area.tl(), close);
}

// A cab template mismatch does not rule out a near corner on the ground.
inline void nearCorners(const cv::Mat& image, bool sideView, Detection& result) {
    for (bool green : {false, true}) {
        if (!green && !sideView) continue;
        auto area = green ? cv::Rect(280, 440, 1230, 470) : cv::Rect(600, 440, 240, 470);
        for (const auto& arc : candidates(image, area, green, true)) {
            if (arc.slope > -nearScoreMin || arc.box.width > 3 * arc.box.height) continue;
            // A painted bend carries more mass towards the outside of the
            // diagonal. A thick straight stripe is centred on it.
            auto p = arc.center - cv::Point2d(arc.box.tl());
            if ((p.x + 0.5) / arc.box.width + (p.y + 0.5) / arc.box.height < 1.06) continue;
            std::string_view color = green ? "green" : "white";
            result.corners.push_back({arc.center, color, -arc.slope});
        }
    }
    if (!result.corners.empty()) {
        const auto& first = result.corners.front();
        const auto& last = result.corners.back();
        auto delta = last.center - first.center;
        // At most two near bends can follow the same visible edge.
        bool sameEdge = result.corners.size() == 2 && first.color == last.color &&
                        std::abs(delta.x) < 0.5 * std::abs(delta.y);
        result.side = result.corners.size() == 1 || sameEdge ? first.color : "ambiguous";
    }
}

inline Detection detect(const cv::Mat& image, bool sideView) {
    Detection result;
    if (image.size() != cv::Size(1920, 1080)) return result;
    nearCorners(image, sideView, result);
    if (sideView) return result;

    auto white = candidates(image, {280, 0, 1230, 510}, false, false);
    result.whiteComponents = white.size();
    if (white.size() > 100) {
        result.limited = true;
        return result;
    }
    std::vector<Pair> back, forward;
    for (auto& a : white) for (auto& b : white) {
        Pair row{a.center, b.center, a.box.width, b.box.width};
        double width = row.span();
        if (width < 65 || width > 250 || std::abs(a.center.y - b.center.y) > width * 0.09 ||
            a.slope * b.slope >= 0 || std::abs(a.box.height - b.box.height) > 4) continue;
        double scale = (a.box.width + b.box.width) / (2 * width);
        if (scale < 0.15 || scale > 0.26) continue;
        a.paired = b.paired = true;
        (a.slope < 0 ? back : forward).push_back(row);
    }
    result.limited = back.size() > 64 || forward.size() > 64;
    for (const auto& arc : white) {
        if (arc.paired || (!result.limited && onVisibleEdge(arc, white)))
            result.corners.push_back({arc.center, "white", std::abs(arc.slope)});
    }
    if (result.limited) return result;
    for (auto& r : back) for (auto& m : forward) {
        auto delta = m.center() - r.center();
        if (delta.y < 0.45 * r.span() || delta.y > 1.6 * r.span() ||
            std::abs(delta.x) > delta.y || m.span() < 1.12 * r.span() || m.span() > 1.8 * r.span()) continue;
        for (auto& f : forward) {
            auto end = f.center() - m.center();
            if (!frontSpacing(end.y, delta.y) || f.span() < m.span() || f.span() > 1.35 * m.span()) continue;
            if (!Outline{r, m, f}.consistent()) continue;
            ++result.count;
            result.outline = {r, m, f};
        }
    }
    return result;
}

inline std::string pixels(const Detection& d, double scale = 1) {
    auto point = [scale](cv::Point2d p) {
        return std::format("[{:.2f},{:.2f}]", p.x * scale, p.y * scale);
    };
    auto [status, reason] = d.verdict();
    auto fields = std::format(
        R"(,"arc_status":"{}","arc_reason":"{}","white_components":{},"arc_candidates":{})"
        R"(,"near_score_min":{},"far_score_min":{},"arc_score_max":{},"visible_arcs":[)",
        status, reason, d.whiteComponents ? std::to_string(*d.whiteComponents) : "null",
        d.corners.size(), nearScoreMin, farScoreMin, scoreMax);
    for (const auto& c : d.corners) {
        if (fields.back() != '[') fields += ',';
        fields += std::format(R"({{"px":{},"color":"{}","score":{:.3f}}})", point(c.center), c.color, c.score);
    }
    fields += ']';
    if (d.corners.size() == 1) fields += std::format(R"(,"corner_px":{})", point(d.corners.front().center));
    if (status != "complete") return fields;
    const auto& [r, m, f] = d.outline;
    auto marker = d.outline.marker();
    return fields + std::format(R"(,"arcs_px":[{},{},{},{},{},{}],"center_px":{},"front_rad":{:.5f})",
        point(r.left), point(r.right), point(m.left), point(m.right), point(f.left), point(f.right),
        point({marker.x, marker.y}), marker.angle);
}
}
