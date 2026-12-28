#pragma once
#include "observation.hpp"
#include <istream>
#include <string>

namespace dp {
// Metres in the axle frame. Both tractor and trailer origins are axle centres.
struct Body {
    bool trailer;
    double forward, left, halfLength, halfWidth;
    bool operator==(const Body&) const = default;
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
        return version && validRearAxleAngleLimits(maxAngle, angleTolerance) &&
               effectiveRatio > 0 && effectiveRatio <= 1 && relaxationMetres > 0 && sweepError > 0 &&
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
struct Arrival {
    static constexpr double longitudinal = .23, lateral = .22, heading = .045, articulation = .48;
    static constexpr double actionArticulationError = .06;

    double longitudinalMetres{longitudinal}, lateralMetres{lateral}, headingRadians{heading};
    double finalArticulationRadians{articulation}, actionArticulationRadians{actionArticulationError};

    bool operator==(const Arrival&) const = default;

    bool valid() const {
        return longitudinalMetres > 0 && longitudinalMetres <= longitudinal &&
               lateralMetres > 0 && lateralMetres <= lateral &&
               headingRadians > 0 && headingRadians <= heading &&
               finalArticulationRadians > 0 && finalArticulationRadians <= articulation &&
               actionArticulationRadians > 0 && actionArticulationRadians <= actionArticulationError;
    }
};
struct Vehicle {
    double wheelbase{}, hitch{}, drawbar{}, maxSteer{}, steerRate{}, lag{}, creep{}, recoverable{}, hard{}, margin{};
    std::vector<Body> bodies;
    double stopMetres{}, stopSeconds{};
    double commandWindowSeconds{};
    std::optional<AxleResponse> axle{};
    Arrival arrival{};
    bool operator==(const Vehicle&) const = default;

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
    cv::Mat groundMask{}, occupiedPixels{}, unknownPixels{};
    bool targetOccupied{};
    double trailerSdkToModel{}; // Signed longitudinal offset from the SDK origin.
    std::optional<AxleLayout> rearLayout{};
    double maxCargoKg{};

    std::string_view obstacleKind(size_t index) const {
        if (index < fixedCount) return "fixed";
        return index < fixedCount + occupiedCount ? "occupied" : "unknown";
    }
};

inline Pose offset(Pose p, double forward, double left = 0) {
    double c = std::cos(p.angle), s = std::sin(p.angle);
    return {p.x + c * forward - s * left, p.y + s * forward + c * left, p.angle};
}

inline Pose trailerModelPose(const Scene& scene, Pose sdk) {
    sdk.angle = wrap(sdk.angle);
    return offset(sdk, scene.trailerSdkToModel);
}

inline Pose trailerSdkPose(const Scene& scene, Pose model) {
    model.angle = wrap(model.angle);
    return offset(model, -scene.trailerSdkToModel);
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

inline double clearance(const Scene& scene, const Rig& rig, std::optional<cv::Point2d>* limitingObstacle = nullptr) {
    double gap = INFINITY;
    const Box* limitingBox{};
    const auto& yard = scene.yard;
    for (const auto& part : scene.vehicle.bodies) {
        Box body{offset(part.trailer ? rig.trailer : rig.truck, part.forward, part.left),
                 part.halfLength, part.halfWidth};
        const auto yardGap = std::min(yard.halfLength - std::abs(body.center.x - yard.center.x) - extent(body, 0),
                                      yard.halfWidth - std::abs(body.center.y - yard.center.y) - extent(body, std::numbers::pi / 2));
        if (yardGap <= gap) {
            gap = yardGap;
            limitingBox = nullptr;
        }
        for (const auto& obstacle : scene.obstacles) {
            const auto obstacleGap = separation(body, obstacle);
            if (obstacleGap < gap) {
                gap = obstacleGap;
                limitingBox = &obstacle;
            }
        }
    }
    if (limitingObstacle) {
        limitingObstacle->reset();
        if (limitingBox) limitingObstacle->emplace(limitingBox->center.x, limitingBox->center.y);
    }
    return scene.vehicle.bodies.empty() ? 0 : gap;
}

// Worst measured stop in the applicable load bucket, including low-speed creep.
inline double stoppingDistance(const Vehicle& v, double speed, double ageSeconds) {
    return v.margin + (v.axle ? v.axle->sweepError : 0.) + std::max(v.creep, std::abs(speed)) * v.reactionDelay(ageSeconds) + v.stopMetres;
}

class WorldModel {
    struct Stop { double kg, metres, seconds; };
    struct Bay { Id id; Pose marker; double setback, halfLength, halfWidth, stroke, end; };
    Id version{}, profile{};
    std::string build, city, company, truck, trailer;
    Vehicle vehicle;
    double correction{};
    unsigned wheels{};
    std::vector<Stop> stops;
    Box yard{};
    std::vector<Box> fixed;
    std::vector<Bay> bays;
    struct GroundView {
        unsigned id{};
        cv::Mat projection, visible;
        cv::Scalar ground;
        double threshold{}, intrusion{};
        Box surveyed{};
    };
    cv::Size size;
    GroundView primary, additional;
    std::vector<Box> previous;
    Id lastFrame{}, lastJob{}, lastEpoch{};
    unsigned lastView{};

    Box projectBox(cv::Rect r, const GroundView& camera) const {
        std::vector<cv::Point2d> corners{
            {double(r.x), double(r.y)}, {double(r.br().x), double(r.y)},
            {double(r.br().x), double(r.br().y)}, {double(r.x), double(r.br().y)}};
        cv::perspectiveTransform(corners, corners, camera.projection);
        auto [x1, x2] = std::ranges::minmax(corners, {}, &cv::Point2d::x);
        auto [y1, y2] = std::ranges::minmax(corners, {}, &cv::Point2d::y);
        return {{(x1.x + x2.x) / 2, (y1.y + y2.y) / 2, 0}, (x2.x - x1.x) / 2, (y2.y - y1.y) / 2};
    }

    void removeOutline(cv::Mat& road, const cv::Mat& mask, const Bay& bay, const GroundView& camera) const {
        std::vector<cv::Point> pixels;
        cv::findNonZero(mask & camera.visible, pixels);
        std::vector<cv::Point2d> points(pixels.begin(), pixels.end());
        if (points.empty()) return;
        cv::perspectiveTransform(points, points, camera.projection);
        double c = std::cos(bay.marker.angle), s = std::sin(bay.marker.angle);
        for (size_t i = 0; i < pixels.size(); ++i) {
            auto dx = points[i].x - bay.marker.x, dy = points[i].y - bay.marker.y;
            auto x = c * dx + s * dy, y = std::abs(c * dy - s * dx);
            auto edge = std::max(std::abs(x) - bay.halfLength, y - bay.halfWidth);
            if (edge <= bay.stroke && (edge >= -bay.stroke || x >= bay.halfLength - bay.end))
                road.at<uchar>(pixels[i]) = 255;
        }
    }

    void occupancy(Scene& scene, const Observation& obs, const Frame& frame, double age, const Bay& bay,
                   const GroundView& camera) {
        const auto& t = obs.sample;
        if (t.job != lastJob || t.epoch != lastEpoch || lastView != obs.view || frame.captured - lastFrame > 200000)
            previous.clear();
        lastView = obs.view;
        lastJob = t.job;
        lastEpoch = t.epoch;
        lastFrame = frame.captured;
        const auto& image = frame.image;
        cv::Mat road, dark;
        auto tolerance = cv::Scalar::all(camera.threshold);
        cv::inRange(image, camera.ground - tolerance, camera.ground + tolerance, road);
        cv::inRange(image, cv::Scalar::all(0), cv::Scalar::all(8), dark);
        if (obs.marker) removeOutline(road, obs.mask, bay, camera);
        // No extrapolation beyond the four surveyed ground points.
        const auto& surveyed = camera.surveyed;
        if (yard.halfLength > surveyed.halfLength || yard.halfWidth > surveyed.halfWidth ||
            yard.center.x != surveyed.center.x || yard.center.y != surveyed.center.y) ++scene.unknown;
        scene.yard = surveyed;
        const auto span = camera.intrusion * (scene.vehicle.reactionDelay(age) + scene.vehicle.stopSeconds);
        scene.intrusionMetres = span;
        scene.yard.halfLength = std::max(0., scene.yard.halfLength - span);
        scene.yard.halfWidth = std::max(0., scene.yard.halfWidth - span);
        scene.occupiedPixels = ~(road | dark) & camera.visible;
        scene.unknownPixels = dark & camera.visible;
        std::vector<Box> current;
        auto collect = [&](const cv::Mat& pixels, bool unknown) {
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(pixels, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            for (const auto& contour : contours) {
                auto area = cv::boundingRect(contour);
                Box box = projectBox(area, camera);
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
        collect(scene.occupiedPixels, false);
        scene.occupiedCount = current.size();
        collect(scene.unknownPixels, true);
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
    unsigned calibratedView() const { return primary.id; }
    unsigned additionalView() const { return additional.id; }
    std::array<cv::Mat, 2> groundMasks() const {
        std::array<cv::Mat, 2> masks;
        if (primary.id) masks[primary.id - 1] = primary.visible;
        if (additional.id) masks[additional.id - 1] = additional.visible;
        return masks;
    }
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
        auto readView = [&](GroundView& camera, cv::Size& resolution) {
            read(camera.id, resolution.width, resolution.height);
            require(camera.id && camera.id <= 2 && resolution.width > 0 && resolution.width <= 7680 &&
                    resolution.height > 0 && resolution.height <= 4320);
            cv::Point2f pixel[4], localPoint[4];
            for (int i = 0; i < 4; ++i) {
                read(pixel[i].x, pixel[i].y, localPoint[i].x, localPoint[i].y);
                require(pixel[i].x >= 0 && pixel[i].y >= 0 && pixel[i].x < resolution.width &&
                        pixel[i].y < resolution.height);
            }
            camera.projection = cv::getPerspectiveTransform(pixel, localPoint);
            std::vector<cv::Point> polygon(pixel, pixel + 4);
            require(cv::isContourConvex(polygon));
            camera.visible = cv::Mat::zeros(resolution, CV_8U);
            cv::fillConvexPoly(camera.visible, polygon, cv::Scalar(255));
            require(localPoint[0].x == localPoint[3].x && localPoint[1].x == localPoint[2].x &&
                    localPoint[0].y == localPoint[1].y && localPoint[2].y == localPoint[3].y);
            auto left = std::max<double>(localPoint[0].x, yard.center.x - yard.halfLength);
            auto right = std::min<double>(localPoint[1].x, yard.center.x + yard.halfLength);
            auto north = std::min<double>(localPoint[0].y, yard.center.y + yard.halfWidth);
            auto south = std::max<double>(localPoint[2].y, yard.center.y - yard.halfWidth);
            require(left < right && south < north);
            camera.surveyed = {{(left + right) / 2, (north + south) / 2, 0}, (right - left) / 2, (north - south) / 2};
            read(camera.ground[0], camera.ground[1], camera.ground[2], camera.threshold, camera.intrusion);
            require(camera.threshold > 0 && camera.threshold < 64 && camera.intrusion > 0);
            for (int c = 0; c < 3; ++c)
                require(camera.ground[c] > camera.threshold + 8 && camera.ground[c] + camera.threshold < 195);
        };
        readView(primary, size);
        std::string tag;
        if (input >> tag && tag == "AXLE1") {
            auto& a = v.axle.emplace();
            read(a.version, a.forwardGain, a.reverseGain, a.relaxationMetres, a.maxAngle, a.effectiveRatio,
                 a.angleTolerance, a.sweepError, layout.hookZ, layout.wheelZ[0], layout.wheelZ[1], layout.wheelZ[2],
                 layout.halfTrack, layout.tolerance);
            require(wheels == 6 && correction == 0 && a.valid() && layout.valid());
            tag.clear();
            input >> tag;
        }
        if (tag == "VIEW2") {
            cv::Size resolution;
            readView(additional, resolution);
            require(additional.id != primary.id && resolution == size);
            tag.clear();
            input >> tag;
        }
        if (!tag.empty()) {
            require(tag == "ARRIVAL1");
            auto& a = v.arrival;
            read(a.longitudinalMetres, a.lateralMetres, a.headingRadians, a.finalArticulationRadians,
                 a.actionArticulationRadians);
            require(a.valid());
            if (input >> tag || !input.eof()) throw std::invalid_argument("invalid world calibration");
        }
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
            result.trailerSdkToModel = -g.config.hook.z - vehicle.drawbar;
            result.rearLayout = layout;
        } else result.trailerSdkToModel = -g.axleZ - correction;
        result.rig.trailer = trailerModelPose(result, result.rig.trailer);
        result.vehicle = vehicle;
        const bool obscured = lockedTarget && vehicle.axle && !obs.marker && !obs.candidates &&
            obs.reason == "no_marker" && (!obs.arcs || obs.arcs->verdict().status != "ambiguous");
        if (!obs.inspected || (!obscured && (!obs.marker || obs.candidates != 1)) || frame.image.size() != size ||
            !obs.view || (obs.view != primary.id && obs.view != additional.id) || !t.has(speed) || obs.age > 200000 || obs.frameAge > 200000)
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
        result.maxCargoKg = stop->kg;
        result.vehicle.stopMetres = stop->metres;
        result.vehicle.stopSeconds = stop->seconds;
        result.yard = yard;
        result.calibratedYard = yard;
        const auto& camera = obs.view == primary.id ? primary : additional;
        result.groundMask = camera.visible;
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
            return checkOccupancy(std::move(result), obs, frame, *bay, camera);
        }
        std::vector<cv::Point2d> corners(obs.outline.begin(), obs.outline.end());
        cv::perspectiveTransform(corners, corners, camera.projection);
        for (auto p : corners) {
            const auto& surveyed = camera.surveyed;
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
        return checkOccupancy(std::move(result), obs, frame, *selected, camera);
    }
private:
    Scene checkOccupancy(Scene result, const Observation& obs, const Frame& frame, const Bay& selected, const GroundView& camera) {
        auto age = double(std::max(obs.frameAge, obs.age)) / 1000000;
        occupancy(result, obs, frame, age, selected, camera);
        const Box bay{selected.marker, selected.halfLength, selected.halfWidth};
        result.targetOccupied = std::ranges::any_of(result.obstacles, [&](const Box& obstacle) {
            return separation(bay, obstacle) < 0;
        });
        result.available = clearance(result, result.rig);
        result.required = stoppingDistance(result.vehicle, obs.sample.speedMps, age);
        result.reason = result.available > result.required ? "clear" : "blocked";
        return result;
    }
};
}
