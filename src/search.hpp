#pragma once
#include "tracking.hpp"
#include <sstream>
#include <tuple>
#include <algorithm>
#include <chrono>
#include <functional>
#include <map>
#include <queue>
#include <span>

namespace dp {
enum class PlanFailure { none, invalidScene, targetChanged, invalidAction, reverseUnrecoverable, noSolution, nodeLimit, timeout };

struct ActionPlan {
    Route route;
    size_t action{}; // One-based failed action, zero for plan-level failures.
    PlanFailure failure{};
    std::optional<SweepClearance> conflict{};
};

class Search {
    using Clock = std::chrono::steady_clock;
    static constexpr double step = .2;
    static constexpr unsigned steps = 10;

    // Cached by calibration version and bay. The field is an ordering hint
    // only; live occupancy and every vehicle body still go through sweep().
    std::string calibration;
    static constexpr int width = 65;
    std::vector<double> field;
    std::array<Pose, 4> approaches{};
    using Ramp = std::array<double, steps>;
    struct Action {
        double steer;
        double curvature;
        std::array<Ramp, 5> ramps;
    };
    std::array<Action, 5> actions{};

    struct Node {
        Rig rig;
        int direction;
        double steer, cost, minimum;
        size_t parent;
        unsigned shifts, count;
    };

    static auto key(const Node& n) {
        auto bin = [](double value, double scale) { return std::round(value / scale); };
        return std::array<double, 8>{
            bin(n.rig.truck.x, .25), bin(n.rig.truck.y, .25),
            bin(n.rig.truck.angle, .04), bin(n.rig.trailer.angle, .025),
            double(n.direction), bin(n.steer, .05), double(n.shifts), bin(n.rig.axleAngle, .01)};
    }

    double estimate(const Scene& scene, const Node& node) const {
        const auto& rig = node.rig;
        auto e = poseError(rig.trailer, scene.target);
        const double distance = std::hypot(e.x, e.y);
        if (node.direction > 0) {
            double approach = INFINITY;
            for (auto p : approaches) {
                auto delta = poseError(rig.trailer, p);
                approach = std::min(approach, std::hypot(delta.x, delta.y) +
                    std::hypot(p.x - scene.target.x, p.y - scene.target.y));
            }
            return approach + 8 * std::abs(e.angle) + 3 * std::abs(e.y) + 6 * std::abs(rig.articulation);
        }
        // Curvature of a cubic through both trailer positions and tangents
        // supplies a soft hitch-angle target. Fade it out near the dock.
        const double x = std::max(3., e.x);
        const double beta = std::atan(scene.vehicle.drawbar * (4 * e.angle - 6 * e.y / x) / x);
        const double heading = std::atan2(e.y, x);
        // Near the dock restore the same straightening weight as on a forward pull.
        const double blend = std::min(1., distance / 5);
        return distance + 4 * std::abs(e.y) + 10 * std::abs(e.angle - heading) +
            2 * blend * std::abs(rig.articulation - beta) + 6 * (1 - blend) * std::abs(rig.articulation);
    }

    double fieldPenalty(Pose truck, Pose target) const {
        auto x = std::round(truck.x - target.x) + width / 2;
        auto y = std::round(truck.y - target.y) + width / 2;
        if (x < 0 || x >= width || y < 0 || y >= width) return 0;
        return std::max(0., 3 - field[size_t(y) * width + size_t(x)]);
    }

    // Bounded spatial slew also leaves tracking authority for feedback.
    static double steerAt(const Vehicle& v, double start, double finish, unsigned index) {
        double limit = index * step * std::min(.45, v.steerRate / std::max(v.creep, 1.));
        return start + std::clamp(finish - start, -limit, limit);
    }

    Ramp ramp(const Vehicle& v, double initial, const Action& action) const {
        for (size_t i = 0; i < actions.size(); ++i)
            if (std::abs(actions[i].steer - initial) < 1e-12) return action.ramps[i];

        // A measured starting angle or an interrupted primitive can fall
        // between samples. Ramp from that angle instead of snapping to a bin.
        Ramp result{};
        for (unsigned i = 0; i < steps; ++i)
            result[i] = steerAt(v, initial, action.steer, i + 1);
        return result;
    }

    static Route trace(const Scene& scene, const std::vector<Node>& nodes,
                       size_t goal, SearchStats stats, bool preserveSteer) {
        std::vector<size_t> path;
        for (size_t i = goal; i; i = nodes[i].parent) path.push_back(i);
        Route result{};
        result.changes = nodes[goal].shifts;
        stats.minimum = nodes[goal].minimum;
        for (auto it = path.rbegin(); it != path.rend(); ++it) {
            const auto& n = nodes[*it];
            const auto& from = nodes[n.parent];
            const double initial = !preserveSteer && n.direction != from.direction ? n.steer : from.steer;
            if (n.direction != from.direction)
                result.segments.push_back({n.direction, {{from.rig, 0., initial, 0.}}});
            auto& knots = result.segments.back().knots;
            for (unsigned j = 1; j <= n.count; ++j) {
                auto steer = steerAt(scene.vehicle, initial, n.steer, j);
                const auto& k = knots.back();
                Rig rig = advanceRig(scene.vehicle, k.rig, n.direction * step, (k.steer + steer) / 2);
                knots.push_back({rig, k.s + step, steer, 0.});
                stats.length += step;
            }
        }
        result.stats = stats;
        return result;
    }

    struct Stage {
        const Scene& scene;
        double age;
        SearchStats& stats;
        bool pullFirst;
        Clock::time_point deadline;
        const ParkingAction* action{};
        bool dock{};
        std::optional<SweepClearance>* conflict{};

        bool allowed(const Node& n, int direction) const {
            if (action) return direction == action->direction;
            if (!n.direction) {
                if (stats.stage == 1) return direction < 0;
                if (stats.stage == 2 || pullFirst) return direction > 0;
                return true;
            }
            if (direction == n.direction) return true;
            if (stats.stage == 1) return false;
            if (stats.stage == 2) return n.direction > 0;
            return n.shifts < (stats.stage == 3 ? 3u : 5u);
        }

        bool inRange(Pose p) const {
            if (action) return true;
            if (stats.stage == 4) return true;
            auto a = poseError(scene.rig.trailer, scene.target);
            auto b = poseError(p, scene.target);
            if (stats.stage == 1 && b.x < -.25) return false;
            const auto span = stats.stage == 1 ? 2. : 14.;
            return std::abs(b.x) <= std::abs(a.x) + span && std::abs(b.y) <= std::abs(a.y) + span;
        }

        bool atGoal(const Rig& rig, int direction) const {
            if (!action) return direction < 0 && atTarget(rig, scene.target, scene.vehicle.arrival);
            return atActionStop(scene, rig, *action) && (!dock || atTarget(rig, scene.target, scene.vehicle.arrival));
        }

        double actionEstimate(const Rig& rig) const {
            const auto e = poseError(trailerSdkPose(scene, rig.trailer), action->trailer);
            const double beta = std::abs(wrap(rig.articulation - action->articulation));
            return std::hypot(e.x, e.y) + 3 * std::abs(e.y) + 8 * std::abs(e.angle) + 3 * beta;
        }

        bool move(Node& n, const Ramp& ramp) const {
            const auto& v = scene.vehicle;
            double best = INFINITY;
            Node goal{};
            for (unsigned i = 1; i <= steps; ++i) {
                const double steer = ramp[i - 1];
                const double mid = (n.steer + steer) / 2;
                const double ds = n.direction * step;
                Rig next = advanceRig(v, n.rig, ds, mid);
                const auto limit = n.direction < 0 ? v.recoverable : v.hard;
                if (std::abs(next.articulation) >= limit) {
                    ++stats.fold;
                    break;
                }
                std::optional<SweepClearance> blocked;
                if (!sweep(scene, n.rig, ds, mid, v.creep, age, n.minimum, false, conflict ? &blocked : nullptr)) {
                    if (blocked) {
                        auto error = [&](const SweepClearance& gap) {
                            return std::hypot(gap.trailer.x - action->trailer.x, gap.trailer.y - action->trailer.y);
                        };
                        const auto& prior = *conflict;
                        const bool located = blocked->limitingObstacle.has_value();
                        if (!prior || (located != prior->limitingObstacle.has_value() ? located : error(*blocked) < error(*prior)))
                            *conflict = blocked;
                    }
                    ++stats.collision;
                    break;
                }
                n.rig = next;
                n.count = i;
                n.steer = steer;
                if (atGoal(next, n.direction)) {
                    double error;
                    if (action) error = actionEstimate(next);
                    else {
                        const auto e = poseError(next.trailer, scene.target);
                        error = std::hypot(e.x, e.y) + 2 * std::abs(e.angle);
                    }
                    if (error < best) {
                        best = error;
                        goal = n;
                    }
                }
            }
            if (goal.count) n = goal;
            return n.count >= 4 || goal.count;
        }
    };

    // Prefer clearance until a full extra error margin is available.
    // Then use travel time, planned shifts, and total steering variation.
    static auto rank(const Route& route, const Stage& stage, double steer) {
        const auto& v = stage.scene.vehicle;
        double seconds = 0, variation = 0, reserve = v.margin;
        for (const auto& segment : route.segments) {
            const auto& knots = segment.knots;
            seconds += v.stopSeconds + std::abs(knots.front().steer - steer) / v.steerRate;
            variation += std::abs(knots.front().steer - steer);
            for (size_t i = 1; i < knots.size(); ++i) {
                const auto& a = knots[i - 1];
                const auto& b = knots[i];
                seconds += 2 * (b.s - a.s) / (a.speed + b.speed);
                variation += std::abs(b.steer - a.steer);
                auto speedMps = std::max(a.speed, b.speed);
                double gap = INFINITY;
                if (!sweep(stage.scene, a.rig, segment.direction * (b.s - a.s),
                           (a.steer + b.steer) / 2, speedMps, stage.age, gap)) reserve = 0;
                reserve = std::min(reserve, gap - stoppingDistance(v, speedMps, stage.age));
            }
            steer = knots.back().steer;
        }
        return std::tuple{-reserve, seconds, route.segments.size(), variation};
    }

    // In the wide search, point the tractor across the yard first. Within
    // two drawbar lengths of the bay axis, look ahead along that axis so
    // the trailer can straighten before the next reversal.
    static double pullEstimate(const Scene& scene, const Rig& rig, double lateralWeight) {
        const auto cab = poseError(rig.truck, scene.target);
        const auto trailer = poseError(rig.trailer, scene.target);
        const double length = scene.vehicle.drawbar;
        const double dx = 3 * length - cab.x;
        const double along = std::atan2(-cab.y, std::max(2 * length, dx));
        const double across = std::atan2(-cab.y, -length - cab.x);
        const double blend = std::clamp(std::abs(cab.y) / length - 2., 0., 1.);
        const double heading = std::lerp(along, across, blend);
        return 2 * std::max(0., cab.x - length) + lateralWeight * std::hypot(std::max(0., dx), cab.y) +
            length * (5 * std::abs(wrap(cab.angle - heading)) + 2 * std::abs(trailer.angle) +
                      std::abs(rig.articulation));
    }

    Route expand(Stage stage, double initialSteer, unsigned maxNodes, bool* nodeLimit = nullptr) const {
        const auto& scene = stage.scene;
        auto& stats = stage.stats;
        const bool widePull = !stage.action && stats.stage == 4 && scene.vehicle.axle.has_value();
        // Far off the centreline, prioritize crossing the yard over closing
        // the remaining longitudinal distance. Keep stages 1-3 unchanged.
        const double lateralWeight = widePull ? std::lerp(7., 10., std::clamp(
            std::abs(poseError(scene.rig.trailer, scene.target).y) / scene.vehicle.drawbar - 2., 0., 1.)) : 0.;
        std::vector<Node> nodes{{scene.rig, 0, initialSteer, 0., clearance(scene, scene.rig), 0, 0, 0}};
        std::map<decltype(key(nodes.front())), double> costs;
        using Entry = std::pair<double, size_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
        open.emplace(0., 0);
        Route best{};
        decltype(rank(best, stage, initialSteer)) bestRank{};
        unsigned candidates = 0;
        auto stale = [&](const Node& node) { return node.direction && costs.at(key(node)) < node.cost; };
        while (!open.empty() && maxNodes && candidates < 8 && Clock::now() < stage.deadline) {
            --maxNodes;
            auto parent = open.top().second;
            open.pop();
            const Node from = nodes[parent];
            if (stale(from)) continue;
            ++stats.nodes;
            for (int direction : {-1, 1}) {
                if (!stage.allowed(from, direction)) continue;
                const bool shift = from.direction && from.direction != direction;
                for (const auto& action : actions) {
                    if (stage.action && Clock::now() >= stage.deadline) return {};
                    // At a stop, tracking can slew to the next segment's
                    // first angle under brake before requesting throttle.
                    const double steer = !stage.action && direction != from.direction ? action.steer : from.steer;
                    Node n{from.rig, direction, steer, from.cost, from.minimum,
                           parent, from.shifts + shift, 0};
                    if (!stage.move(n, ramp(scene.vehicle, n.steer, action))) continue;
                    if (stage.atGoal(n.rig, direction)) {
                        nodes.push_back(n);
                        auto route = trace(scene, nodes, nodes.size() - 1, stats, stage.action != nullptr);
                        if (stage.action) return route;
                        if (!profile(route, scene, stage.age)) {
                            ++stats.collision;
                            continue;
                        }
                        auto quality = rank(route, stage, initialSteer);
                        if (!(std::get<0>(quality) < 0)) {
                            ++stats.collision;
                            continue;
                        }
                        if (!candidates || quality < bestRank) {
                            best = std::move(route);
                            bestRank = quality;
                        }
                        ++candidates;
                        maxNodes = std::min(maxNodes, 64u);
                        continue;
                    }
                    if (!stage.inRange(n.rig.trailer)) {
                        ++stats.pruned;
                        continue;
                    }
                    n.cost += n.count * step + 2.5 * shift + .5 * std::abs(n.steer - from.steer) +
                        .1 * std::abs(action.curvature);
                    if (widePull && direction > 0) {
                        // Leave room for wheel response error on a long pull. A folded
                        // start must still be able to unwind towards the model range.
                        const auto& axle = *scene.vehicle.axle;
                        const double demand = std::abs(axle.forwardGain * n.rig.articulation);
                        if (demand + axle.angleTolerance > axle.maxAngle &&
                            std::abs(n.rig.articulation) >= std::abs(from.rig.articulation)) {
                            ++stats.pruned;
                            continue;
                        }
                    }
                    auto [it, added] = costs.try_emplace(key(n), n.cost);
                    if (!added && it->second <= n.cost) {
                        ++stats.pruned;
                        continue;
                    }
                    it->second = n.cost;
                    const double remaining = stage.action ? 2 * stage.actionEstimate(n.rig)
                        : widePull && direction > 0 ? pullEstimate(scene, n.rig, lateralWeight) : 2 * estimate(scene, n);
                    auto score = n.cost + remaining + fieldPenalty(n.rig.truck, scene.target);
                    // After the first two stages have failed, favour branches
                    // with a cusp over retrying the same single direction.
                    if (stats.stage >= 3 && n.shifts) score -= scene.vehicle.drawbar;
                    open.emplace(score, nodes.size());
                    nodes.push_back(n);
                }
            }
        }
        if (nodeLimit && !maxNodes) {
            while (!open.empty() && stale(nodes[open.top().second])) open.pop();
            *nodeLimit = !open.empty();
        }
        stats.length = best.stats.length;
        stats.minimum = best.stats.minimum;
        best.stats = stats;
        return best;
    }
    // Exact static inputs only. A changing view, load bucket, or actual
    // occupancy must never be persisted as a static map.
    static std::string identity(const Scene& scene) {
        const auto& v = scene.vehicle;
        if (!scene.version || !scene.targetId || !v.arrival.valid() || scene.fixedCount > scene.obstacles.size())
            return {};
        std::ostringstream buffer;
        buffer << "DockPilot.Search.3";
        auto put = [&](const auto& x) { buffer.write(reinterpret_cast<const char*>(&x), sizeof(x)); };
        put(scene.version);
        put(scene.targetId);
        put(scene.target);
        put(scene.trailerSdkToModel);
        put(scene.calibratedYard);
        for (double x : {v.wheelbase, v.hitch, v.drawbar, v.maxSteer, v.steerRate, v.lag, v.creep,
                         v.recoverable, v.hard, v.margin}) put(x);
        const auto& arrival = v.arrival;
        for (double x : {arrival.longitudinalMetres, arrival.lateralMetres, arrival.headingRadians,
                         arrival.finalArticulationRadians, arrival.actionArticulationRadians}) put(x);
        if (v.axle) {
            const auto& a = *v.axle;
            put(a.version);
            for (double x : {a.forwardGain, a.reverseGain, a.relaxationMetres, a.maxAngle,
                             a.effectiveRatio, a.angleTolerance, a.sweepError}) put(x);
        }
        put(v.bodies.size());
        for (auto b : v.bodies) {
            put(b.trailer);
            put(b.forward);
            put(b.left);
            put(b.halfLength);
            put(b.halfWidth);
        }
        put(scene.fixedCount);
        for (size_t i = 0; i < scene.fixedCount; ++i) put(scene.obstacles[i]);
        return buffer.str();
    }

    void prepareActions(const Scene& scene) {
        const auto& v = scene.vehicle;
        constexpr double bins[] = {0, -.45, .45, -.9, .9};
        for (size_t i = 0; i < actions.size(); ++i) {
            auto& action = actions[i];
            action.steer = bins[i] * v.maxSteer;
            action.curvature = std::tan(action.steer) / v.wheelbase;
            for (size_t j = 0; j < actions.size(); ++j)
                for (unsigned k = 0; k < steps; ++k)
                    action.ramps[j][k] = steerAt(v, bins[j] * v.maxSteer, action.steer, k + 1);
        }
        for (size_t i = 0; i < approaches.size(); ++i)
            approaches[i] = offset(scene.target, .5 * double(i + 1) * v.drawbar);
    }

    // The field only affects ordering within 3 m. Reject corrupt or
    // truncated files before publishing any cached data.
    static Id checksum(const std::vector<double>& values) {
        Id sum = 14695981039346656037ull;
        auto bytes = reinterpret_cast<const unsigned char*>(values.data());
        for (size_t i = 0; i < values.size() * sizeof(double); ++i)
            sum = (sum ^ bytes[i]) * 1099511628211ull;
        return sum;
    }

    std::string header() const {
        std::ostringstream out;
        out << calibration;
        out.write(reinterpret_cast<const char*>(&actions), sizeof(actions));
        out.write(reinterpret_cast<const char*>(&approaches), sizeof(approaches));
        return out.str();
    }
public:
    // Geometric candidates only. Each model action has its own stop, and a
    // failure returns no segments, including any earlier reachable actions.
    ActionPlan planActions(const Scene& scene, std::span<const ParkingAction> stops, Id target, bool full,
                           double ageSeconds, double initialSteer, Clock::time_point deadline) {
        if (!target || target != scene.targetId) return {{}, 0, PlanFailure::targetChanged};
        const auto finitePose = [](Pose p) {
            return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.angle);
        };
        if (scene.reason != "clear" || !finitePose(scene.rig.truck) || !finitePose(scene.rig.trailer) ||
            !std::isfinite(scene.trailerSdkToModel) || !(std::abs(initialSteer) <= scene.vehicle.maxSteer) ||
            !(std::abs(scene.rig.articulation) < scene.vehicle.hard) || !std::isfinite(scene.rig.axleAngle) ||
            !std::isfinite(ageSeconds) || ageSeconds < 0)
            return {{}, 0, PlanFailure::invalidScene};
        if (stops.empty()) return {{}, 0, PlanFailure::invalidAction};
        if (Clock::now() >= deadline) return {{}, 1, PlanFailure::timeout};
        prepare(scene, deadline);
        if (Clock::now() >= deadline) return {{}, 1, PlanFailure::timeout};
        if (calibration.empty()) return {{}, 0, PlanFailure::invalidScene};

        Scene from = scene;
        Route result;
        result.stats.minimum = INFINITY;
        auto steer = initialSteer;
        for (size_t i = 0; i < stops.size(); ++i) {
            if (Clock::now() >= deadline) return {{}, i + 1, PlanFailure::timeout};
            const auto& stop = stops[i];
            const bool dock = full && i + 1 == stops.size();
            if ((stop.direction != 1 && stop.direction != -1) || !finitePose(stop.trailer) ||
                !(std::abs(stop.articulation) < scene.vehicle.hard) ||
                (dock && !atTarget(Rig{{}, trailerModelPose(scene, stop.trailer), stop.articulation},
                                   scene.target, scene.vehicle.arrival)))
                return {{}, i + 1, PlanFailure::invalidAction};
            if (stop.direction < 0 && std::abs(from.rig.articulation) >= scene.vehicle.recoverable)
                return {{}, i + 1, PlanFailure::reverseUnrecoverable};
            SearchStats stats{};
            std::optional<SweepClearance> conflict;
            bool nodeLimit{};
            auto leg = expand({from, ageSeconds, stats, false, deadline, &stop, dock, &conflict}, steer, 8000, &nodeLimit);
            if (Clock::now() >= deadline) return {{}, i + 1, PlanFailure::timeout};
            if (leg.segments.empty()) return {{}, i + 1, nodeLimit ? PlanFailure::nodeLimit : PlanFailure::noSolution, conflict};
            auto& segment = leg.segments.front();
            from.rig = segment.knots.back().rig;
            steer = segment.knots.back().steer;
            if (!result.segments.empty() && result.segments.back().direction != segment.direction)
                ++result.changes;
            result.segments.push_back(std::move(segment));
            result.stats.nodes += leg.stats.nodes;
            result.stats.collision += leg.stats.collision;
            result.stats.fold += leg.stats.fold;
            result.stats.pruned += leg.stats.pruned;
            result.stats.length += leg.stats.length;
            result.stats.minimum = std::min(result.stats.minimum, leg.stats.minimum);
        }
        return {std::move(result)};
    }

    bool save(const Scene& scene, std::ostream& output) {
        prepare(scene);
        if (calibration.empty()) return false;
        output << header();
        output.write(reinterpret_cast<const char*>(field.data()), width * width * sizeof(double));
        Id sum = checksum(field);
        output.write(reinterpret_cast<const char*>(&sum), sizeof(sum));
        return bool(output);
    }

    bool load(const Scene& scene, std::istream& input) {
        *this = {};
        Search cache;
        cache.calibration = identity(scene);
        if (cache.calibration.empty()) return false;
        cache.prepareActions(scene);
        auto expected = cache.header();
        std::string actual(expected.size(), '\0');
        input.read(actual.data(), std::streamsize(actual.size()));
        if (!input || actual != expected) return false;
        cache.field.resize(width * width);
        input.read(reinterpret_cast<char*>(cache.field.data()), width * width * sizeof(double));
        Id sum{};
        input.read(reinterpret_cast<char*>(&sum), sizeof(sum));
        if (!input || sum != checksum(cache.field) || input.peek() != EOF) return false;
        for (auto value : cache.field) if (!(value >= 0 && value <= 3)) return false;
        *this = std::move(cache);
        return true;
    }

    void prepare(const Scene& scene, Clock::time_point deadline = Clock::time_point::max()) {
        auto id = identity(scene);
        if (id.empty() || id == calibration) {
            if (id.empty()) calibration.clear();
            return;
        }
        std::vector<double> computed(width * width, 3.);
        for (int y = 0; y < width; ++y) {
            if (Clock::now() >= deadline) return;
            for (int x = 0; x < width; ++x) {
                auto& value = computed[size_t(y) * width + x];
                Pose p{scene.target.x + x - width / 2, scene.target.y + y - width / 2, 0.};
                for (size_t i = 0; i < scene.fixedCount; ++i) {
                    const auto& b = scene.obstacles[i];
                    auto e = poseError(p, b.center);
                    value = std::min(value, std::hypot(std::max(0., std::abs(e.x) - b.halfLength),
                                                       std::max(0., std::abs(e.y) - b.halfWidth)));
                }
            }
        }
        calibration = std::move(id);
        prepareActions(scene);
        field = std::move(computed);
    }

    Route plan(const Scene& scene, double ageSeconds, double initialSteer,
               Clock::time_point deadline, bool pullFirst, bool preferPull = false) {
        const auto start = Clock::now();
        if (scene.reason != "clear" || deadline <= start) return {};
        prepare(scene);
        if (calibration.empty()) return {};
        SearchStats stats{};
        constexpr unsigned caps[] = {2500, 4500, 6000, 8000};
        for (unsigned slot = pullFirst ? 2u : 1u; slot <= 4 && Clock::now() < deadline; ++slot) {
            // A suggestion may reorder the first two stages. Recovery can forbid reversing.
            const auto stage = preferPull && !pullFirst && slot <= 2 ? 3u - slot : slot;
            stats.stage = stage;
            auto end = start + (deadline - start) * slot / 4;
            auto route = expand({scene, ageSeconds, stats, pullFirst, end}, initialSteer, caps[stage - 1]);
            if (Clock::now() >= deadline) break;
            if (!route.segments.empty()) return route;
        }
        return {{}, stats};
    }
};
}
