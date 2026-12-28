#include "check.hpp"
#include "plan_validation.hpp"

using namespace dp;
using namespace dp::astra;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Trial {
    Scene source, latest;
    Observation earlier{}, current{};
    Response response{7, {-.6, -.3, 0, .3, .6}, .175};
    Id attempt = 1000000, now = 2000000;
    Search search;
    Proposal proposal{};

    Trial() {
        source.version = 7;
        source.targetId = 42;
        source.matches = 1;
        source.reason = "clear";
        source.vehicle = {3.8, .45, 7, .6, .8, .12, .15, .85, 1.15, .1,
            {{false, 2, 0, 3, 1.25}, {true, 2, 0, 6, 1.25}}, .35, .5, Command::lifetimeSeconds,
            AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08}};
        source.rig = {{14.55, 0, 0}, {8, 0, 0}, 0, 0};
        source.calibratedYard = source.yard = {{}, 40, 30};
        latest = source;
        earlier.inspected = true;
        earlier.view = 1;
        earlier.profileVersion = 3;
        auto& t = earlier.sample;
        t.captured = now - 70000;
        t.available = (1u << channelCount) - 1;
        t.job = t.epoch = t.connected = t.rearKnown = 1;
        t.paused = 0;
        t.serviceBrake = 1;
        t.engineGear = -1;
        t.geometry = {{"truck"}, {"trailer"}, {"build"}, 3.8, .45, 0, 0, 10000, 6};
        auto& config = t.geometry.config;
        config.source = TrailerConfig::Source::trailer;
        config.countKnown = config.hookKnown = 1;
        config.positions = config.steerKnown = 63;
        config.steerable = t.angles.subscribed = t.angles.valid = 48;
        current = earlier;
        current.sample.captured = now - 20000;
        proposal.kind = Kind::full;
        proposal.targetId = source.targetId;
        proposal.actions = {{1, {10, 0, 0}, 0}, {-1, {}, 0}};
    }

    PlanSnapshot previous() const { return {source, earlier, 1, attempt, 10, earlier.sample.captured, true}; }
    PlanSnapshot newest() const { return {latest, current, 1, attempt, 11, current.sample.captured, true}; }
    auto verify() {
        return validatePlan(search, proposal, previous(), newest(), response, now, Clock::now() + 60s);
    }
};

void rejectsBlockedSecondActionAndRevalidatesCorrection() {
    Trial trial;
    trial.latest.obstacles.push_back({{-1, 0, 0}, .5, 3});
    trial.latest.occupiedCount = 1;
    const auto blocked = trial.verify();
    const auto* rejection = std::get_if<PlanRejection>(&blocked);
    CHECK(rejection && rejection->action == 2);
    const auto feedback = rejection->feedback();
    CHECK(feedback.conflict == cv::Point2d(-1, 0) && feedback.available && feedback.required && feedback.shortfall);
    CHECK(*feedback.available < *feedback.required && *feedback.shortfall > 0);

    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {10, 0, 0}, 0}};
    auto accepted = trial.verify();
    auto* plan = std::get_if<ValidatedPlan>(&accepted);
    CHECK(plan && plan->route.segments.size() == 1);
    CHECK(plan->route.segments.front().direction == 1 && plan->route.segments.front().knots.back().speed == 0);
    CHECK(plan->route.segments.front().knots.front().speed > 0);
}

void rechecksNewUnknownRegionBeforeRelease() {
    Trial trial;
    trial.source.rig.trailer.x = trial.latest.rig.trailer.x = 22;
    trial.source.rig.truck.x = trial.latest.rig.truck.x = 28.55;
    trial.proposal.actions = {{-1, {}, 0}};
    auto original = trial.verify();
    CHECK(std::holds_alternative<ValidatedPlan>(original));

    trial.now += 20000;
    trial.current.sample.captured += 20000;
    trial.latest.obstacles.push_back({{15, 0, 0}, .3, 3});
    trial.latest.unknown = 1;
    auto fresh = trial.newest();
    ++fresh.number;
    auto checked = recheckPlan(std::get<ValidatedPlan>(std::move(original)), fresh, trial.response,
                               trial.now, Clock::now() + 60s);
    const auto* rejection = std::get_if<PlanRejection>(&checked);
    CHECK(rejection && rejection->reason == RejectPlan::unsafe && rejection->action == 1);
    CHECK(rejection->conflict == cv::Point2d(15, 0) && rejection->required && rejection->available);
    CHECK(*rejection->required >= *rejection->available);
}

void rejectsOccupiedBayEvenWhenStageAvoidsIt() {
    Trial trial;
    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {10, 0, 0}, 0}};
    auto original = trial.verify();
    CHECK(std::holds_alternative<ValidatedPlan>(original));

    trial.latest.targetOccupied = true;
    auto blocked = trial.verify();
    const auto* rejection = std::get_if<PlanRejection>(&blocked);
    CHECK(rejection && rejection->reason == RejectPlan::unsafe && rejection->action == 0);

    auto fresh = trial.newest();
    auto checked = recheckPlan(std::get<ValidatedPlan>(std::move(original)), fresh, trial.response,
                               trial.now, Clock::now() + 60s);
    rejection = std::get_if<PlanRejection>(&checked);
    CHECK(rejection && rejection->reason == RejectPlan::unsafe && rejection->action == 0);
}

void reservesTimeToReleaseParkingBrake() {
    Trial trial;
    trial.current.sample.engineGear = 1;
    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {8.4, 0, 0}, 0}};
    auto withinBudget = [&] {
        return validatePlan(trial.search, trial.proposal, trial.previous(), trial.newest(),
                            trial.response, trial.now, Clock::now() + 3500ms);
    };
    auto original = withinBudget();
    CHECK(std::holds_alternative<ValidatedPlan>(original));

    trial.current.sample.parked = 1;
    const auto blocked = withinBudget();
    const auto* rejection = std::get_if<PlanRejection>(&blocked);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    const auto checked = recheckPlan(std::get<ValidatedPlan>(std::move(original)), trial.newest(), trial.response,
                                     trial.now, Clock::now() + 3500ms);
    rejection = std::get_if<PlanRejection>(&checked);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    CHECK(std::holds_alternative<ValidatedPlan>(trial.verify()));
}

void budgetsDashboardShiftAndEngineEngagement() {
    Trial trial;
    auto& sample = trial.current.sample;
    sample.subscribed |= 1u << displayedGear;
    sample.engineGear = 0;
    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {8.4, 0, 0}, 0}};
    auto withinBudget = [&](auto remaining) {
        return validatePlan(trial.search, trial.proposal, trial.previous(), trial.newest(),
                            trial.response, trial.now, Clock::now() + remaining);
    };

    constexpr auto oneTimeoutBudget = 6s;
    constexpr auto twoTimeoutBudget = 8s;
    const auto neutral = withinBudget(oneTimeoutBudget);
    const auto* rejection = std::get_if<PlanRejection>(&neutral);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    // Neutral to drive needs one selection and then engine engagement.
    auto original = withinBudget(twoTimeoutBudget);
    CHECK(std::holds_alternative<ValidatedPlan>(original));

    // The engine can disengage while the dashboard still needs to select drive.
    sample.engineGear = 1;
    const auto pendingSelection = withinBudget(oneTimeoutBudget);
    rejection = std::get_if<PlanRejection>(&pendingSelection);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(twoTimeoutBudget)));
    sample.engineGear = 0;

    // Reverse to drive still needs another selection through neutral.
    sample.dashboardGear = -1;
    const auto blocked = withinBudget(twoTimeoutBudget);
    rejection = std::get_if<PlanRejection>(&blocked);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    const auto checked = recheckPlan(std::get<ValidatedPlan>(std::move(original)), trial.newest(), trial.response,
                                     trial.now, Clock::now() + twoTimeoutBudget);
    rejection = std::get_if<PlanRejection>(&checked);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(10s)));

    sample.dashboardGear = 1;
    const auto disengaged = withinBudget(3500ms);
    rejection = std::get_if<PlanRejection>(&disengaged);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(oneTimeoutBudget)));
    sample.engineGear = 1;
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(3500ms)));

    // Older recordings do not have the dashboard channel. Use the engine's gear in that case.
    sample.subscribed &= ~(1u << displayedGear);
    sample.engineGear = 0;
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(oneTimeoutBudget)));
    sample.engineGear = -1;
    const auto legacy = withinBudget(oneTimeoutBudget);
    rejection = std::get_if<PlanRejection>(&legacy);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 1);
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(twoTimeoutBudget)));
}

void budgetsEngineEngagementAfterAReversal() {
    Trial trial;
    auto& sample = trial.current.sample;
    sample.dashboardGear = sample.engineGear = 1;
    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {8.4, 0, 0}, 0}, {-1, {8, 0, 0}, 0}};
    auto withinBudget = [&](auto remaining) {
        return validatePlan(trial.search, trial.proposal, trial.previous(), trial.newest(),
                            trial.response, trial.now, Clock::now() + remaining);
    };

    // Both legs fit when only the two selections at the reversal are charged.
    constexpr auto selectionOnlyBudget = 11500ms;
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(selectionOnlyBudget)));
    sample.subscribed |= 1u << displayedGear;
    const auto blocked = withinBudget(selectionOnlyBudget);
    const auto* rejection = std::get_if<PlanRejection>(&blocked);
    CHECK(rejection && rejection->reason == RejectPlan::timeout && rejection->action == 2);
    CHECK(std::holds_alternative<ValidatedPlan>(withinBudget(13500ms)));
}

void releasesOnlyACompleteRefreshedRoute() {
    Trial trial;
    auto result = trial.verify();
    CHECK(std::holds_alternative<ValidatedPlan>(result));
    auto plan = std::get<ValidatedPlan>(std::move(result));
    CHECK(plan.route.segments.size() == 2 && plan.observation == 11);
    CHECK(plan.route.segments.front().direction == 1 && plan.route.segments.back().direction == -1);

    trial.now += 20000;
    trial.current.sample.captured += 20000;
    trial.latest.rig.truck.x += .01;
    trial.latest.rig.trailer.x += .01;
    auto fresh = trial.newest();
    ++fresh.number;
    auto checked = recheckPlan(std::move(plan), fresh, trial.response, trial.now, Clock::now() + 60s);
    const auto* verified = std::get_if<ValidatedPlan>(&checked);
    CHECK(verified && verified->observation == 12 && verified->captured == fresh.captured);
    CHECK(verified->route.segments.front().knots.front().rig.truck.x == trial.latest.rig.truck.x);
    CHECK(atTarget(verified->route.segments.back().knots.back().rig, trial.latest.target));
    for (const auto& leg : verified->route.segments) CHECK(leg.knots.back().speed == 0);
}

void enforcesCalibratedArrivalAndInvalidatesARefreshedPlan() {
    Trial trial;
    trial.proposal.actions = {{-1, {.15, 0, 0}, 0}};
    auto original = trial.verify();
    CHECK(std::holds_alternative<ValidatedPlan>(original));

    trial.latest.vehicle.arrival.longitudinalMetres = .1;
    auto refreshed = recheckPlan(std::get<ValidatedPlan>(std::move(original)), trial.newest(), trial.response,
                                 trial.now, Clock::now() + 60s);
    CHECK(std::get<PlanRejection>(refreshed).reason == RejectPlan::identity);

    trial.source.vehicle.arrival = trial.latest.vehicle.arrival;
    auto strict = trial.verify();
    const auto* refusal = std::get_if<PlanRejection>(&strict);
    CHECK(refusal && refusal->reason == RejectPlan::action && refusal->action == 1);

    trial.proposal.actions.front().trailer.x = 0;
    trial.source.vehicle.arrival.longitudinalMetres = trial.latest.vehicle.arrival.longitudinalMetres = .01;
    auto valid = trial.verify();
    CHECK(std::holds_alternative<ValidatedPlan>(valid));

    // Still the same stopped pose for freshness, but outside the tighter endpoint allowance.
    trial.latest.rig.truck.x += .015;
    trial.latest.rig.trailer.x += .015;
    trial.now += 20000;
    trial.current.sample.captured += 20000;
    auto fresh = trial.newest();
    ++fresh.number;
    auto shifted = recheckPlan(std::get<ValidatedPlan>(std::move(valid)), fresh, trial.response,
                               trial.now, Clock::now() + 60s);
    const auto* shiftedRefusal = std::get_if<PlanRejection>(&shifted);
    CHECK(shiftedRefusal && shiftedRefusal->reason == RejectPlan::action && shiftedRefusal->action == 1);
}

void refusesMissingChangedOrExpiredEvidence() {
    Trial trial;
    trial.current.sample.angles.valid = 16;
    auto noWheels = std::get<PlanRejection>(trial.verify()).feedback();
    CHECK(noWheels.missing == std::vector<std::string>{"rear_axle_angles"});
    CHECK(!noWheels.conflict && !noWheels.available && !noWheels.required && !noWheels.shortfall);
    trial.current.sample.angles.valid = 48;

    ++trial.current.sample.job;
    CHECK(std::get<PlanRejection>(trial.verify()).reason == RejectPlan::identity);
    trial.current = trial.earlier;
    trial.current.sample.captured = trial.now - 20000;
    auto model = *trial.latest.vehicle.axle;
    ++trial.latest.vehicle.axle->version;
    CHECK(std::get<PlanRejection>(trial.verify()).reason == RejectPlan::identity);
    trial.latest.vehicle.axle = model;
    ++trial.proposal.targetId;
    CHECK(std::get<PlanRejection>(trial.verify()).reason == RejectPlan::target);
    --trial.proposal.targetId;
    trial.latest.rig.articulation = 1.2;
    CHECK(std::get<PlanRejection>(trial.verify()).reason == RejectPlan::fold);
    trial.latest.rig.articulation = 0;

    auto insufficient = validatePlan(trial.search, trial.proposal, trial.previous(), trial.newest(),
                                     trial.response, trial.now, Clock::now() + 500ms);
    CHECK(std::get<PlanRejection>(insufficient).reason == RejectPlan::timeout);
    trial.now += Command::lifetimeUs;
    CHECK(std::get<PlanRejection>(trial.verify()).reason == RejectPlan::observation);
}

void refusesBlindCorridorAndInsufficientStoppingDistance() {
    Trial trial;
    trial.source.rig.trailer.x = trial.latest.rig.trailer.x = 22;
    trial.source.rig.truck.x = trial.latest.rig.truck.x = 28.55;
    trial.latest.yard.halfWidth = 3;
    trial.latest.obstacles.push_back({{15, 0, 0}, .3, 3});
    trial.latest.unknown = 1;
    trial.proposal.actions = {{-1, {}, 0}};
    auto blind = std::get<PlanRejection>(trial.verify());
    CHECK(blind.reason == RejectPlan::noRoute && blind.action == 1);
    CHECK(blind.conflict == cv::Point2d(15, 0));
    CHECK(blind.available && blind.required && *blind.available <= *blind.required);

    trial.latest = trial.source;
    trial.latest.unknown = 1;
    CHECK(std::get<PlanRejection>(trial.verify()).missing == std::vector<std::string>{"unknown_space"});
    trial.latest.unknown = 0;
    trial.latest.obstacles.push_back({{34.2, 0, 0}, .2, 3});
    trial.latest.occupiedCount = 1;
    auto cannotStop = std::get<PlanRejection>(trial.verify());
    CHECK(cannotStop.reason == RejectPlan::unsafe && cannotStop.action == 0);
    CHECK(cannotStop.conflict == cv::Point2d(34.2, 0) && cannotStop.available && cannotStop.required &&
          *cannotStop.available < *cannotStop.required);

    trial.latest.obstacles.clear();
    trial.latest.occupiedCount = 0;
    trial.latest.yard.halfWidth = 1.5;
    const auto yardLimit = std::get<PlanRejection>(trial.verify()).feedback();
    CHECK(!yardLimit.conflict && yardLimit.available && yardLimit.required && *yardLimit.available < *yardLimit.required);
}

void rejectsStageThatLeavesNoAdjustmentSpace() {
    Trial trial;
    trial.latest.yard = {{11.95, 0, 0}, 8.65, 2};
    trial.proposal.kind = Kind::stage;
    trial.proposal.actions = {{1, {8.4, 0, 0}, 0}};
    auto geometric = trial.search.planActions(trial.latest, trial.proposal.actions, trial.proposal.targetId,
                                              false, .02, 0, Clock::now() + 2s);
    CHECK(geometric.failure == PlanFailure::none);
    const auto noSpace = std::get<PlanRejection>(trial.verify());
    CHECK(noSpace.reason == RejectPlan::stageSpace && noSpace.action == 1);
    CHECK(!noSpace.conflict && !noSpace.required && !noSpace.available);
}

int main() try {
    rejectsBlockedSecondActionAndRevalidatesCorrection();
    rechecksNewUnknownRegionBeforeRelease();
    rejectsOccupiedBayEvenWhenStageAvoidsIt();
    reservesTimeToReleaseParkingBrake();
    budgetsDashboardShiftAndEngineEngagement();
    budgetsEngineEngagementAfterAReversal();
    releasesOnlyACompleteRefreshedRoute();
    enforcesCalibratedArrivalAndInvalidatesARefreshedPlan();
    refusesMissingChangedOrExpiredEvidence();
    refusesBlindCorridorAndInsufficientStoppingDistance();
    rejectsStageThatLeavesNoAdjustmentSpace();
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
