#pragma once
#include "control.hpp"
#include <numbers>

namespace dp {
// The surveyed radius is for the truck SDK reference point. The operator
// must already have subtracted the entire swept body envelope from the yard.
struct TrialPlan {
    Id batch{}, test{}, start{};
    double kg{}, x{}, z{}, turns{}, radius{}, reserve{}, speed{}, steering{}, articulation{};
    unsigned fps{};
    int first{};
    bool review{};
    bool operator==(const TrialPlan&) const = default;

    bool valid() const {
        return batch && test && start && kg > 0 && kg < 100000 && std::isfinite(x) && std::isfinite(z) &&
               std::abs(turns) <= 1 && radius <= 20 && reserve > 0 && radius > reserve + .5 &&
               speed >= .1 && speed <= .6 && steering > .05 && steering <= .25 &&
               articulation > 0 && articulation <= .35 && fps >= 15 && fps <= 240 &&
               (first == 1 || first == -1);
    }
    static const char* rig(const Telemetry& t) {
        constexpr AxleLayout layout{-5.065781, {1.541647, 2.857392, 4.622883}, .82, .00001};
        const auto& g = t.geometry;
        if (!matchesCode(g.build, "1.62.4.2")) return "WRONG_BUILD";
        if (!matchesJob(t, "lyon", "tradeaux")) return "WRONG_JOB";
        if (!t.has(coupling) || !t.connected || !t.rearKnown || !t.has(truckPose) || !t.has(trailerPose) ||
            !matchesRig(g, "vehicle.volvo.fh_2024", "vehicle.scs.box") || !layout.matches(g) ||
            !(std::abs(g.wheelbase - 3.824060) < layout.tolerance && std::abs(g.hitch - .460763) < layout.tolerance))
            return "WRONG_RIG";
        if (!(g.cargoKg > 0)) return "WRONG_LOAD";
        if ((t.angles.subscribed & 48) != 48) return "WHEEL_UNSUBSCRIBED";
        if (!t.angles.measured(4) || !t.angles.measured(5)) return "WHEEL_MISSING";
        if (t.angles.radians[4] * t.angles.radians[5] < -.0001f) return "WHEEL_SIGN";
        return nullptr;
    }
    const char* check(const Telemetry& t, bool starting) const {
        if (!valid()) return "NO_CLEARANCE";
        if (const auto reason = rig(t)) return reason;
        if (t.geometry.cargoKg != kg) return "WRONG_LOAD";
        if (!t.has(dp::steering) || !(std::abs(t.steer) <= (starting ? .05 : double(float(steering)))))
            return "STEER_LIMIT";
        const auto distance = std::hypot(t.truck.x - x, t.truck.z - z);
        if (!(distance < radius - reserve)) return "NO_CLEARANCE";
        if (starting && (distance > .1 || !(std::abs(std::remainder(t.truck.turns - turns, 1.)) < .002)))
            return "WRONG_START";
        if (!(std::abs(std::remainder(t.truck.turns - t.trailer.turns, 1.)) * 2 * std::numbers::pi < articulation))
            return "FOLD_LIMIT";
        if (!(std::abs(t.speedMps) <= speed + .15)) return "OVERSPEED";
        return nullptr;
    }
};
}
