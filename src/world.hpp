#pragma once
#include "observation.hpp"
#include <istream>
#include <string>

namespace dp {
// Metres in the axle frame. Both tractor and trailer origins are axle centres.
struct Body {
    bool trailer;
    double forward, left, halfLength, halfWidth;
};
struct Box {
    Pose center;
    double halfLength, halfWidth;
};
struct AxleResponse {
    Id version{};
    double forwardGain{}, reverseGain{}, relaxationMetres{}, maxAngle{}, effectiveRatio{};
    double angleTolerance{}, sweepError{};
    bool operator==(const AxleResponse&) const = default;

    bool valid() const {
        return version && maxAngle > 0 && maxAngle < 1.57 && effectiveRatio > 0 && effectiveRatio <= 1 &&
               relaxationMetres > 0 && angleTolerance > 0 && sweepError > 0 &&
               std::isfinite(forwardGain) && std::isfinite(reverseGain);
    }
    bool matches(const Telemetry& t, double measured) const {
        const auto& g = t.geometry;
        if (!version || g.trailerWheels != 6 || g.config.positions != 63 || g.config.steerKnown != 63 ||
            g.config.steerable != 48 || g.additionalTrailer || !g.config.hookKnown ||
            (t.angles.valid & 48) != 48 || (t.angles.subscribed & 48) != 48) return false;
        if (!valid()) return false;
        for (auto index : {4, 5})
            if (!(std::abs(t.angles.radians[index]) <= maxAngle &&
                  std::abs(t.angles.radians[index] - measured) <= angleTolerance)) return false;
        return std::abs(measured) <= maxAngle;
    }
};
struct Vehicle {
    double wheelbase{}, hitch{}, drawbar{}, maxSteer{}, steerRate{}, lag{}, creep{}, recoverable{}, hard{}, margin{};
    std::vector<Body> bodies;
    double stopMetres{}, stopSeconds{};
    double commandWindowSeconds{};
    std::optional<AxleResponse> axle{};

    // Motion expires relative to capture, so processing time is already
    // inside the command window. Offline observations have no pending input.
    double yawBound(double pinRate) const {
        return pinRate / (drawbar * (axle ? std::cos(axle->effectiveRatio * axle->maxAngle) : 1.));
    }
    double reactionDelay(double ageSeconds) const {
        return lag + std::max(ageSeconds, commandWindowSeconds);
    }
};
struct Scene {
    Rig rig{};
    Pose target{};
    Vehicle vehicle{};
    Box yard{};
    Box calibratedYard{};
    std::vector<Box> obstacles;
    Id targetId{}, version{};
    std::string_view reason{"uncalibrated"};
    double available{}, required{};
    size_t moving{}, unknown{}, fixedCount{}, occupiedCount{};
    double intrusionMetres{};
    static constexpr double positionLimit = 0.5, headingLimit = 0.15;
    std::optional<unsigned> matches{};
    double positionError{}, headingError{};
    cv::Mat groundMask{};

    std::string_view obstacleKind(size_t index) const {
        if (index < fixedCount) return "fixed";
        return index < fixedCount + occupiedCount ? "occupied" : "unknown";
    }
};

inline Pose offset(Pose p, double forward, double left = 0) {
    double c = std::cos(p.angle), s = std::sin(p.angle);
    return {p.x + c * forward - s * left, p.y + s * forward + c * left, p.angle};
}

// Orthogonal projections give a lower bound on true separation. Nonpositive means contact.
inline double extent(const Box& b, double axis) {
    double d = axis - b.center.angle;
    return std::abs(std::cos(d)) * b.halfLength + std::abs(std::sin(d)) * b.halfWidth;
}

inline double separation(const Box& a, const Box& b) {
    constexpr double halfPi = std::numbers::pi / 2;
    double gap = -INFINITY;
    for (auto axis : {a.center.angle, b.center.angle, a.center.angle + halfPi, b.center.angle + halfPi}) {
        double d = (a.center.x - b.center.x) * std::cos(axis) + (a.center.y - b.center.y) * std::sin(axis);
        gap = std::max(gap, std::abs(d) - extent(a, axis) - extent(b, axis));
    }
    return gap;
}

inline double clearance(const Scene& scene, const Rig& rig) {
    double gap = INFINITY;
    const auto& yard = scene.yard;
    for (const auto& part : scene.vehicle.bodies) {
        Box body{offset(part.trailer ? rig.trailer : rig.truck, part.forward, part.left),
                 part.halfLength, part.halfWidth};
        gap = std::min({gap, yard.halfLength - std::abs(body.center.x - yard.center.x) - extent(body, 0),
                       yard.halfWidth - std::abs(body.center.y - yard.center.y) - extent(body, std::numbers::pi / 2)});
        for (const auto& obstacle : scene.obstacles) gap = std::min(gap, separation(body, obstacle));
    }
    return scene.vehicle.bodies.empty() ? 0 : gap;
}

// Worst measured stop in the applicable load bucket, including low-speed creep.
inline double stoppingDistance(const Vehicle& v, double speed, double ageSeconds) {
    return v.margin + (v.axle ? v.axle->sweepError : 0.) + std::max(v.creep, std::abs(speed)) * v.reactionDelay(ageSeconds) + v.stopMetres;
}

inline bool matchesRig(const RigGeometry& g, const std::string& truck, const std::string& trailer) {
    return !g.additionalTrailer && matchesCode(g.truck, truck) && matchesCode(g.trailer, trailer);
}

struct AxleLayout {
    double hookZ{}, wheelZ[3]{}, halfTrack{}, tolerance{.02};

    bool valid() const {
        return hookZ < wheelZ[0] && wheelZ[0] < wheelZ[1] && wheelZ[1] < wheelZ[2] &&
               halfTrack > 0 && tolerance > 0 && tolerance <= .02;
    }
    bool matches(const RigGeometry& g) const {
        const auto& c = g.config;
        auto within = [&](double a, double b) { return std::abs(a - b) < tolerance; };
        if (g.trailerWheels != 6 || g.additionalTrailer ||
            (c.source != TrailerConfig::Source::trailer && c.source != TrailerConfig::Source::trailer0) ||
            c.empty || !c.countKnown || !c.hookKnown || !within(c.hook.z, hookZ) ||
            !within(c.hook.x, 0) || c.positions != 63 || c.steerKnown != 63 || c.steerable != 48) return false;
        for (unsigned i = 0; i < 6; ++i) {
            if (!within(c.wheels[i].z, wheelZ[i / 2]) ||
                !within(c.wheels[i].x, i % 2 ? halfTrack : -halfTrack)) return false;
        }
        return true;
    }
};

class WorldModel {
    struct Stop { double kg, metres, seconds; };
    struct Bay { Id id; Pose marker; double setback, halfLength, halfWidth, stroke, end; };
    Id version{}, profile{};
    std::string build, city, company, truck, trailer;
    Vehicle vehicle;
    double correction{};
    unsigned wheels{}, view{};
    std::vector<Stop> stops;
    Box yard{};
    std::vector<Box> fixed;
    std::vector<Bay> bays;
    cv::Size size;
    cv::Mat projection;
    cv::Scalar ground;
    double threshold{}, intrusion{};
    cv::Mat visible;
    Box surveyed{};
    std::vector<Box> previous;
    Id lastFrame{}, lastJob{}, lastEpoch{};

    Box projectBox(cv::Rect r) const {
        std::vector<cv::Point2d> corners{
            {double(r.x), double(r.y)}, {double(r.br().x), double(r.y)},
            {double(r.br().x), double(r.br().y)}, {double(r.x), double(r.br().y)}};
        cv::perspectiveTransform(corners, corners, projection);
        auto [x1, x2] = std::ranges::minmax(corners, {}, &cv::Point2d::x);
        auto [y1, y2] = std::ranges::minmax(corners, {}, &cv::Point2d::y);
        return {{(x1.x + x2.x) / 2, (y1.y + y2.y) / 2, 0}, (x2.x - x1.x) / 2, (y2.y - y1.y) / 2};
    }

    void removeOutline(cv::Mat& road, const cv::Mat& mask, const Bay& bay) const {
        std::vector<cv::Point> pixels;
        cv::findNonZero(mask & visible, pixels);
        std::vector<cv::Point2d> points(pixels.begin(), pixels.end());
        if (points.empty()) return;
        cv::perspectiveTransform(points, points, projection);
        double c = std::cos(bay.marker.angle), s = std::sin(bay.marker.angle);
        for (size_t i = 0; i < pixels.size(); ++i) {
            auto dx = points[i].x - bay.marker.x, dy = points[i].y - bay.marker.y;
            auto x = c * dx + s * dy, y = std::abs(c * dy - s * dx);
            auto edge = std::max(std::abs(x) - bay.halfLength, y - bay.halfWidth);
            if (edge <= bay.stroke && (edge >= -bay.stroke || x >= bay.halfLength - bay.end))
                road.at<uchar>(pixels[i]) = 255;
        }
    }

    void occupancy(Scene& scene, const Observation& obs, const Frame& frame, double age, const Bay& bay) {
        const auto& t = obs.sample;
        if (t.job != lastJob || t.epoch != lastEpoch || frame.captured - lastFrame > 200000)
            previous.clear();
        lastJob = t.job;
        lastEpoch = t.epoch;
        lastFrame = frame.captured;
        const auto& image = frame.image;
        cv::Mat road, dark;
        auto tolerance = cv::Scalar::all(threshold);
        cv::inRange(image, ground - tolerance, ground + tolerance, road);
        cv::inRange(image, cv::Scalar::all(0), cv::Scalar::all(8), dark);
        if (obs.marker) removeOutline(road, obs.mask, bay);
        // No extrapolation beyond the four surveyed ground points.
        if (yard.halfLength > surveyed.halfLength || yard.halfWidth > surveyed.halfWidth ||
            yard.center.x != surveyed.center.x || yard.center.y != surveyed.center.y) ++scene.unknown;
        scene.yard = surveyed;
        const auto span = intrusion * (scene.vehicle.reactionDelay(age) + scene.vehicle.stopSeconds);
        scene.intrusionMetres = span;
        scene.yard.halfLength = std::max(0., scene.yard.halfLength - span);
        scene.yard.halfWidth = std::max(0., scene.yard.halfWidth - span);
        std::vector<Box> current;
        auto collect = [&](cv::Mat mask, bool unknown) {
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mask & visible, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            for (const auto& contour : contours) {
                auto area = cv::boundingRect(contour);
                Box box = projectBox(area);
                if (unknown) ++scene.unknown;
                else {
                    current.push_back(box);
                    double distance = INFINITY;
                    for (const auto& old : previous)
                        distance = std::min(distance, std::hypot(old.center.x - box.center.x, old.center.y - box.center.y));
                    if (distance > 0.1 && distance < 2) ++scene.moving;
                }
                box.halfLength += span;
                box.halfWidth += span;
                scene.obstacles.push_back(box);
            }
        };
        collect(~(road | dark), false);
        scene.occupiedCount = current.size();
        collect(dark, true);
        previous = std::move(current);
    }

    AxleLayout layout;

    bool compatible(const RigGeometry& g) const {
        auto withinTolerance = [&](double a, double b) { return std::abs(a - b) < layout.tolerance; };
        if (!matchesRig(g, truck, trailer) || g.trailerWheels != wheels ||
            !withinTolerance(g.wheelbase, vehicle.wheelbase) || !withinTolerance(g.hitch, vehicle.hitch)) return false;
        if (!vehicle.axle) return !g.trailerFailure() && withinTolerance(g.drawbar, vehicle.drawbar);
        return layout.matches(g);
    }

    static Pose markerPose(const std::vector<cv::Point2d>& points) {
        auto nose = (points[0] + points[1]) / 2;
        auto tail = (points[2] + points[3]) / 2;
        auto center = (nose + tail) / 2;
        return {center.x, center.y, std::atan2(nose.y - tail.y, nose.x - tail.x)};
    }

    bool fitsOutline(const Bay& bay, Pose marker, const std::vector<cv::Point2d>& corners) const {
        const double c = std::cos(marker.angle), s = std::sin(marker.angle);
        const double tolerance = bay.stroke + vehicle.margin;
        for (auto p : corners) {
            const double dx = p.x - marker.x, dy = p.y - marker.y;
            const double longitudinal = std::abs(c * dx + s * dy);
            const double lateral = std::abs(c * dy - s * dx);
            if (std::abs(longitudinal - bay.halfLength) > tolerance ||
                std::abs(lateral - bay.halfWidth) > tolerance) return false;
        }
        return true;
    }

public:
    unsigned calibratedView() const { return view; }
    Id worldVersion() const { return version; }

    // Calibration can compare recorded motion without a visible parking marker.
    const Vehicle* axleModelFor(const Telemetry& t, double angle) const {
        const auto& g = t.geometry;
        if (!vehicle.axle || !matchesCode(g.build, build) || !matchesJob(t, city, company) ||
            !compatible(g) || !(g.cargoKg >= 0 && g.cargoKg <= stops.back().kg) ||
            !vehicle.axle->matches(t, angle)) return nullptr;
        return &vehicle;
    }
    bool matchesCatalog(Id worldId, const Profile& image, const Telemetry& t) const {
        return version == worldId && image.version == profile && image.resolution == size &&
               matchesCode(t.geometry.build, build) && matchesJob(t, city, company) &&
               compatible(t.geometry);
    }
    WorldModel() = default;
    WorldModel(std::istream& input, Origin origin) {
        auto require = [&](bool valid) {
            if (!input || !valid) throw std::invalid_argument("invalid world calibration");
        };
        auto read = [&](auto&... v) { (input >> ... >> v); require(true); };
        auto list = [&](auto& items, size_t minimum) {
            unsigned count{};
            read(count);
            require(count >= minimum && count <= 256);
            items.resize(count);
        };
        Origin stored{};
        read(version, profile, build, city, company, truck, trailer, stored.x, stored.z);
        require(version && profile && stored.x == origin.x && stored.z == origin.z);
        auto& v = vehicle;
        read(v.wheelbase, v.hitch, v.drawbar, wheels, correction);
        read(v.maxSteer, v.steerRate, v.lag, v.creep, v.recoverable, v.hard, v.margin);
        require(v.wheelbase > 0 && v.drawbar > 0 && v.drawbar + correction > 0 && wheels >= 2 &&
                wheels <= 12 && !(wheels % 2) && std::abs(v.hitch) < v.wheelbase);
        require(v.maxSteer > 0 && v.maxSteer < 1.57 && v.steerRate > 0 && v.lag > 0 && v.creep > 0 &&
                v.recoverable > 0 && v.recoverable < v.hard && v.hard < 1.57 && v.margin > 0);
        list(stops, 1);
        Stop last{-1, 0, 0};
        for (auto& s : stops) {
            read(s.kg, s.metres, s.seconds);
            require(s.kg > last.kg && s.metres > 0 && s.seconds > 0 &&
                    s.metres >= last.metres && s.seconds >= last.seconds);
            last = s;
        }
        list(v.bodies, 2);
        for (auto& b : v.bodies) {
            read(b.trailer, b.forward, b.left, b.halfLength, b.halfWidth);
            require(b.halfLength > 0 && b.halfWidth > 0);
        }
        require(std::ranges::any_of(v.bodies, &Body::trailer) && !std::ranges::all_of(v.bodies, &Body::trailer));
        read(yard.center.x, yard.center.y, yard.halfLength, yard.halfWidth);
        list(fixed, 0);
        for (auto& b : fixed) {
            read(b.center.x, b.center.y, b.center.angle, b.halfLength, b.halfWidth);
            require(b.halfLength > 0 && b.halfWidth > 0);
        }
        list(bays, 1);
        for (auto& bay : bays) {
            read(bay.id, bay.marker.x, bay.marker.y, bay.marker.angle, bay.setback,
                 bay.halfLength, bay.halfWidth, bay.stroke, bay.end);
            require(bay.halfLength > bay.halfWidth && bay.halfWidth > 2 * bay.stroke &&
                    bay.stroke > 0 && bay.end > 0 && bay.end < bay.halfLength / 2);
            require(bay.id && std::ranges::count(bays, bay.id, &Bay::id) == 1);
        }
        read(view, size.width, size.height);
        require(view && view <= 2 && size.width > 0 && size.width <= 7680 && size.height > 0 && size.height <= 4320);
        cv::Point2f pixel[4], localPoint[4];
        for (int i = 0; i < 4; ++i) {
            read(pixel[i].x, pixel[i].y, localPoint[i].x, localPoint[i].y);
            require(pixel[i].x >= 0 && pixel[i].y >= 0 && pixel[i].x < size.width && pixel[i].y < size.height);
        }
        projection = cv::getPerspectiveTransform(pixel, localPoint);
        std::vector<cv::Point> polygon(pixel, pixel + 4);
        require(cv::isContourConvex(polygon));
        visible = cv::Mat::zeros(size, CV_8U);
        cv::fillConvexPoly(visible, polygon, cv::Scalar(255));
        require(localPoint[0].x == localPoint[3].x && localPoint[1].x == localPoint[2].x &&
                localPoint[0].y == localPoint[1].y && localPoint[2].y == localPoint[3].y);
        auto left = std::max<double>(localPoint[0].x, yard.center.x - yard.halfLength);
        auto right = std::min<double>(localPoint[1].x, yard.center.x + yard.halfLength);
        auto north = std::min<double>(localPoint[0].y, yard.center.y + yard.halfWidth);
        auto south = std::max<double>(localPoint[2].y, yard.center.y - yard.halfWidth);
        require(left < right && south < north);
        surveyed = {{(left + right) / 2, (north + south) / 2, 0}, (right - left) / 2, (north - south) / 2};
        read(ground[0], ground[1], ground[2], threshold, intrusion);
        require(threshold > 0 && threshold < 64 && intrusion > 0);
        if (!(input >> std::ws).eof()) {
            std::string tag;
            auto& a = v.axle.emplace();
            read(tag, a.version, a.forwardGain, a.reverseGain, a.relaxationMetres, a.maxAngle, a.effectiveRatio,
                 a.angleTolerance, a.sweepError, layout.hookZ, layout.wheelZ[0], layout.wheelZ[1], layout.wheelZ[2],
                 layout.halfTrack, layout.tolerance);
            require(tag == "AXLE1" && wheels == 6 && correction == 0 && a.valid() &&
                    layout.valid() && (input >> std::ws).eof());
        }
        for (int c = 0; c < 3; ++c) require(ground[c] > threshold + 8 && ground[c] + threshold < 195);
    }

    Scene observe(const Observation& obs, const Frame& frame, double commandWindowSeconds = 0, Id lockedTarget = 0) {
        Scene result;
        const auto& t = obs.sample;
        auto reject = [&](std::string_view reason) {
            previous.clear();
            Scene failed;
            failed.version = version;
            failed.vehicle.axle = result.vehicle.axle;
            failed.rig.axleAngle = result.rig.axleAngle;
            failed.matches = result.matches;
            failed.reason = reason;
            return failed;
        };
        const auto& g = t.geometry;
        result.version = version;
        if (!version || !matchesCode(g.build, build) || obs.profileVersion != profile) return reject("uncalibrated");
        if (!matchesJob(t, city, company)) return reject("wrong_job");
        if (!obs.rig || !t.rearKnown || !compatible(g) || g.cargoKg < 0) return reject("wrong_rig");
        result.rig = *obs.rig;
        if (vehicle.axle) {
            result.rig.axleAngle = .5 * (t.angles.radians[4] + t.angles.radians[5]);
            if (!vehicle.axle->matches(t, result.rig.axleAngle)) return reject("wrong_rig");
            result.rig.trailer = offset(result.rig.trailer, -g.config.hook.z - vehicle.drawbar);
        } else result.rig.trailer = offset(result.rig.trailer, -g.axleZ - correction);
        result.vehicle = vehicle;
        const bool obscured = lockedTarget && vehicle.axle && !obs.marker && !obs.candidates &&
            obs.reason == "no_marker" && (!obs.arcs || obs.arcs->verdict().status != "ambiguous");
        if (!obs.inspected || (!obscured && (!obs.marker || obs.candidates != 1)) || frame.image.size() != size ||
            view != obs.view || !t.has(speed) || obs.age > 200000 || obs.frameAge > 200000)
            return reject("unconfirmed");
        result.vehicle.commandWindowSeconds = commandWindowSeconds;
        result.vehicle.drawbar += correction;
        const auto& rear = result.rig.truck;
        const auto& axle = result.rig.trailer;
        auto pin = offset(rear, vehicle.hitch);
        auto hook = offset(axle, result.vehicle.drawbar);
        if (std::hypot(pin.x - hook.x, pin.y - hook.y) > vehicle.margin ||
            std::abs(rear.x - yard.center.x) >= yard.halfLength || std::abs(rear.y - yard.center.y) >= yard.halfWidth)
            return reject("misaligned");
        auto stop = std::ranges::find_if(stops, [&](auto& s) { return s.kg >= g.cargoKg; });
        if (stop == stops.end()) return reject("overload");
        result.vehicle.stopMetres = stop->metres;
        result.vehicle.stopSeconds = stop->seconds;
        result.yard = yard;
        result.calibratedYard = yard;
        result.groundMask = visible;
        result.obstacles = fixed;
        result.fixedCount = fixed.size();
        if (obscured) {
            auto bay = std::ranges::find(bays, lockedTarget, &Bay::id);
            if (bay == bays.end()) return reject("no_target");
            const Box outline{bay->marker, bay->halfLength, bay->halfWidth};
            const auto coversMarker = [&](const Body& part) {
                const auto pose = offset(part.trailer ? axle : rear, part.forward, part.left);
                return separation({pose, part.halfLength, part.halfWidth}, outline) < -vehicle.margin;
            };
            if (!std::ranges::any_of(vehicle.bodies, coversMarker)) return reject("unconfirmed");
            result.targetId = bay->id;
            result.target = offset(bay->marker, -bay->setback);
            return checkOccupancy(std::move(result), obs, frame, *bay);
        }
        std::vector<cv::Point2d> corners(obs.outline.begin(), obs.outline.end());
        cv::perspectiveTransform(corners, corners, projection);
        for (auto p : corners) {
            if (!(std::abs(p.x - surveyed.center.x) < surveyed.halfLength &&
                  std::abs(p.y - surveyed.center.y) < surveyed.halfWidth)) return reject("unconfirmed");
        }
        auto marker = markerPose(corners);
        const Bay* selected{};
        result.matches = 0;
        for (auto& bay : bays) {
            double position = std::hypot(bay.marker.x - marker.x, bay.marker.y - marker.y);
            double heading = std::abs(wrap(bay.marker.angle - marker.angle));
            if (position > Scene::positionLimit || heading > Scene::headingLimit) continue;
            ++*result.matches;
            result.positionError = position;
            result.headingError = heading;
            result.targetId = bay.id;
            selected = &bay;
            result.target = offset(bay.marker, -bay.setback);
        }
        if (!selected) return reject("no_target");
        if (*result.matches != 1 || (lockedTarget && lockedTarget != result.targetId))
            return reject("ambiguous_target");
        if (!fitsOutline(*selected, marker, corners)) return reject("unconfirmed");
        return checkOccupancy(std::move(result), obs, frame, *selected);
    }
private:
    Scene checkOccupancy(Scene result, const Observation& obs, const Frame& frame, const Bay& selected) {
        auto age = double(std::max(obs.frameAge, obs.age)) / 1000000;
        occupancy(result, obs, frame, age, selected);
        result.available = clearance(result, result.rig);
        result.required = stoppingDistance(result.vehicle, obs.sample.speedMps, age);
        result.reason = result.available > result.required ? "clear" : "blocked";
        return result;
    }
};
}
