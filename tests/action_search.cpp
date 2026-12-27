#include "check.hpp"
#include "search.hpp"

using namespace dp;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

Scene openYard() {
    Scene scene;
    scene.version = 7;
    scene.targetId = 42;
    scene.reason = "clear";
    scene.target = {0, 0, 0};
    scene.vehicle = {3.8, .45, 7, .6, .8, .12, .15, .85, 1.15, .1,
        {{false, 2, 0, 3, 1.25}, {true, 2, 0, 6, 1.25}}, .35, .5};
    scene.rig = {{14.55, 0, 0}, {8, 0, 0}, 0, 0};
    scene.calibratedYard = scene.yard = {{}, 40, 30};
    return scene;
}

void setTrailer(Scene& scene, Pose trailer, double articulation, double axleAngle) {
    auto hook = offset(trailer, scene.vehicle.drawbar);
    hook.angle = wrap(hook.angle + articulation);
    scene.rig = {offset(hook, -scene.vehicle.hitch), trailer, articulation, axleAngle};
}

void straightReverse() {
    Search search;
    auto scene = openYard();
    const std::array actions{ParkingAction{-1, {0, 0, 0}, 0}};
    auto found = search.planActions(scene, actions, scene.targetId, true, .02, 0, Clock::now() + 2s);
    CHECK(found.failure == PlanFailure::none && found.route.segments.size() == 1);
    const auto& reverse = found.route.segments.front();
    CHECK(reverse.direction == -1 && reverse.knots.size() > 2);
    CHECK(std::hypot(reverse.knots.back().rig.trailer.x, reverse.knots.back().rig.trailer.y) < .22);
    CHECK(scene.targetId == 42 && scene.target.x == 0 && scene.rig.trailer.x == 8);
}

void sdkReference() {
    auto scene = openYard();
    scene.trailerSdkToModel = -2;
    constexpr auto halfPi = std::numbers::pi / 2;
    auto model = trailerModelPose(scene, {10, 4, 5 * halfPi});
    CHECK(std::abs(model.x - 10) < 1e-9 && std::abs(model.y - 2) < 1e-9 && model.angle == halfPi);
    auto sdk = trailerSdkPose(scene, model);
    CHECK(std::abs(sdk.x - 10) < 1e-9 && std::abs(sdk.y - 4) < 1e-9 && sdk.angle == halfPi);

    // The target model origin is at 0. The corresponding SDK stop is at 2 m.
    const std::array actions{ParkingAction{-1, {2, 0, 0}, 0}};
    auto found = Search{}.planActions(scene, actions, scene.targetId, true, .02, 0, Clock::now() + 2s);
    CHECK(found.failure == PlanFailure::none && found.route.segments.size() == 1);
    CHECK(std::abs(found.route.segments.back().knots.back().rig.trailer.x) <= Arrival::longitudinal);
}

void orderedActions() {
    auto scene = openYard();
    scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
    scene.rig.axleAngle = .09;
    constexpr double initialSteer = .07;
    Search search;
    const std::array pullThenReverse{ParkingAction{1, {10, 0, 0}, 0}, ParkingAction{-1, {}, 0}};
    const std::array twoReversals{ParkingAction{-1, {5, 0, 0}, 0}, ParkingAction{1, {7, 0, 0}, 0},
                                  ParkingAction{-1, {}, 0}};
    const std::array consecutiveReverse{ParkingAction{-1, {4, 0, 0}, 0}, ParkingAction{-1, {}, 0}};
    for (const std::span<const ParkingAction> sequence : {std::span<const ParkingAction>{pullThenReverse},
                                                         std::span<const ParkingAction>{twoReversals},
                                                         std::span<const ParkingAction>{consecutiveReverse}}) {
        auto found = search.planActions(scene, sequence, scene.targetId, true, .02, initialSteer, Clock::now() + 2s);
        CHECK(found.failure == PlanFailure::none && found.route.segments.size() == sequence.size());
        CHECK(found.route.segments.front().knots.front().steer == initialSteer);
        CHECK(found.route.segments.front().knots.front().rig.axleAngle == .09);
        for (size_t i = 0; i < sequence.size(); ++i) {
            const auto& segment = found.route.segments[i];
            CHECK(segment.direction == sequence[i].direction && segment.knots.size() > 2);
            CHECK(std::abs(segment.knots.back().rig.trailer.x - sequence[i].trailer.x) <= Arrival::longitudinal);
            if (i) {
                const auto& previous = found.route.segments[i - 1].knots.back();
                const auto& next = segment.knots.front();
                CHECK(previous.steer == next.steer && previous.rig.axleAngle == next.rig.axleAngle);
                CHECK(previous.rig.truck.x == next.rig.truck.x && previous.rig.truck.y == next.rig.truck.y &&
                      previous.rig.truck.angle == next.rig.truck.angle);
                CHECK(previous.rig.trailer.x == next.rig.trailer.x && previous.rig.trailer.y == next.rig.trailer.y &&
                      previous.rig.trailer.angle == next.rig.trailer.angle &&
                      previous.rig.articulation == next.rig.articulation);
            }
        }
    }
}

void angledReverseAndForwardStage() {
    for (const double side : {-1., 1.}) {
        auto scene = openYard();
        scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
        Search search;
        setTrailer(scene, {11, side * .6, side * .10}, side * .04, 0);
        const std::array reverse{ParkingAction{-1, {}, 0}};
        auto parked = search.planActions(scene, reverse, scene.targetId, true, .02, side * .03, Clock::now() + 2s);
        CHECK(parked.failure == PlanFailure::none && parked.route.segments.size() == 1);
        const auto& segment = parked.route.segments.front();
        CHECK(segment.direction == -1 && atTarget(segment.knots.back().rig, scene.target));

        setTrailer(scene, {8, 0, side * .02}, side * .34, side * .10);
        // Independently integrated constant .05 rad steering over 4 m with 1 mm steps.
        const std::array stage{ParkingAction{1, {11.832, side * .286, side * .199}, side * .214}};
        auto pulled = search.planActions(scene, stage, scene.targetId, false, .02, side * .05, Clock::now() + 2s);
        CHECK(pulled.failure == PlanFailure::none && pulled.route.segments.size() == 1);
        CHECK(pulled.route.segments.front().direction == 1);
        const auto& end = pulled.route.segments.front().knots.back().rig;
        CHECK(std::abs(end.trailer.x - 11.832) < .24 && std::abs(end.trailer.y - side * .286) < .24);
        CHECK(std::abs(end.trailer.angle - side * .199) <= Arrival::heading);
        CHECK(std::abs(end.articulation - side * .214) <= .06 && !atTarget(end, scene.target));
        auto conflict = search.planActions(scene, stage, scene.targetId, true, .02, side * .05, Clock::now() + 2s);
        CHECK(conflict.failure == PlanFailure::invalidAction && conflict.action == 1 && conflict.route.segments.empty());
    }
}

void rejectedActionsNeverYieldAPrefix() {
    auto scene = openYard();
    Search search;
    const std::array actions{ParkingAction{1, {10, 0, 0}, 0}, ParkingAction{-1, {}, 0}};
    auto deny = [&](std::span<const ParkingAction> requested, PlanFailure reason, size_t action) {
        auto result = search.planActions(scene, requested, scene.targetId, true, .02, 0, Clock::now() + 2s);
        CHECK(result.failure == reason && result.action == action && result.route.segments.empty());
    };
    // The free search can reverse into the bay. The commanded pull has no clearance.
    scene.obstacles = {{{20.24, 0, 0}, .2, 30}};
    auto free = search.plan(scene, .02, 0, Clock::now() + 2s, false);
    CHECK(!free.segments.empty() && free.segments.front().direction == -1);
    deny(actions, PlanFailure::noSolution, 1);

    scene.obstacles.clear();
    // The first motion can finish but the second stops past the available pavement.
    scene.yard = {{10, 0, 0}, 13, 2};
    const std::array pull{actions[0]};
    auto reachable = search.planActions(scene, pull, scene.targetId, false, .02, 0, Clock::now() + 2s);
    CHECK(reachable.failure == PlanFailure::none);
    deny(actions, PlanFailure::noSolution, 2);

    scene.yard = scene.calibratedYard;
    setTrailer(scene, {8, 0, 0}, .91, 0);
    const std::array reverse{actions[1]};
    deny(reverse, PlanFailure::reverseUnrecoverable, 1);
    auto expired = search.planActions(scene, actions, scene.targetId, true, .02, 0, Clock::now());
    CHECK(expired.failure == PlanFailure::timeout && expired.action == 1 && expired.route.segments.empty());
    auto otherBay = search.planActions(scene, actions, scene.targetId + 1, true, .02, 0, Clock::now() + 2s);
    CHECK(otherBay.failure == PlanFailure::targetChanged && !otherBay.action && otherBay.route.segments.empty());
}

void distinguishesNodeLimitFromAnExhaustedFrontier() {
    auto scene = openYard();
    scene.calibratedYard = scene.yard = {{}, 140, 110};
    scene.obstacles = {{{80, 0, 0}, .25, 110}};
    scene.fixedCount = 1;
    const std::array beyondWall{ParkingAction{1, {90, 0, 0}, 0}};
    auto limited = Search{}.planActions(scene, beyondWall, scene.targetId, false, .02, 0, Clock::now() + 10s);
    CHECK(limited.failure == PlanFailure::nodeLimit && limited.action == 1 && limited.route.segments.empty());
}

void pullOutOfUnrecoverableReverse() {
    auto scene = openYard();
    scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
    setTrailer(scene, {2, .4, -.30}, .92, 0);
    // Straight steering over 6 m, integrated independently with 1 mm steps.
    const std::array stage{ParkingAction{1, {6.797, .052, .255}, .365}};
    auto result = Search{}.planActions(scene, stage, scene.targetId, false, .02, 0, Clock::now() + 2s);
    CHECK(result.failure == PlanFailure::none && result.route.segments.size() == 1);
    const auto& forward = result.route.segments.front();
    CHECK(forward.direction == 1 && forward.knots.front().rig.articulation == .92);
    CHECK(forward.knots.back().rig.articulation < scene.vehicle.recoverable);
}

void cacheIdentity() {
    auto scene = openYard();
    scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
    Search search;
    std::ostringstream output;
    CHECK(search.save(scene, output));
    auto load = [&](const Scene& selected) {
        std::istringstream input(output.str());
        return search.load(selected, input);
    };
    CHECK(load(scene));
    auto changed = scene;
    ++changed.version;
    CHECK(!load(changed));
    changed = scene;
    ++changed.targetId;
    CHECK(!load(changed));
    changed = scene;
    changed.target.y = .2;
    CHECK(!load(changed));
    changed = scene;
    changed.trailerSdkToModel = -2;
    CHECK(!load(changed));
    changed = scene;
    changed.vehicle.axle->effectiveRatio = .4;
    CHECK(!load(changed));
    changed = scene;
    changed.vehicle.arrival.actionArticulationRadians = .03;
    CHECK(!load(changed));
}

int main() try {
    straightReverse();
    sdkReference();
    orderedActions();
    angledReverseAndForwardStage();
    rejectedActionsNeverYieldAPrefix();
    distinguishesNodeLimitFromAnExhaustedFrontier();
    pullOutOfUnrecoverableReverse();
    cacheIdentity();
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
