#pragma once
#include "control.hpp"

namespace dp {
// Build and calibration identity must be accepted by both processes.
inline bool supportedParking(const Telemetry& t, ParkingProfile selected, Id axleModel) {
    struct Combination {
        std::string_view build;
        ParkingProfile profile;
        Id axleModel;
    };
#if defined(DOCKPILOT_FAKE_CAPTURE) || defined(DOCKPILOT_FAKE_KEYS)
    constexpr std::array approved{
        Combination{"1.62.0.65535", {1, 7}, 0},
        Combination{"1.62.0.65535", {5, 7}, 0},
        Combination{"1.62.0.65535", {1, 7}, 1}
    };
#else
    constexpr std::array<Combination, 0> approved{};
#endif
    return std::ranges::any_of(approved, [&](const Combination& entry) {
        return entry.profile == selected && entry.axleModel == axleModel && matchesCode(t.geometry.build, entry.build);
    });
}
}
