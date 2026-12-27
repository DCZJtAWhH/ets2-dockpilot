#pragma once
#include "control.hpp"

namespace dp {
struct ParkingCompatibility {
    std::string_view build;
    ParkingProfile profile;
    Id axleModel;
    double maxAxleAngle, maxAxleTolerance, maxCargoKg, maxFold;

    bool permits(const Status& status) const {
        const auto& axle = status.rearAxle;
        return axle.maxAngle <= maxAxleAngle && axle.tolerance <= maxAxleTolerance &&
            axle.maxCargoKg <= maxCargoKg && status.hard - status.reserve <= maxFold;
    }
};

// Both processes recognize the same calibration identities. Only the fake
// builds currently approve any values for independent READY validation.
#if defined(DOCKPILOT_FAKE_CAPTURE) || defined(DOCKPILOT_FAKE_KEYS)
inline constexpr std::array approvedParkingProfiles{
    ParkingCompatibility{"1.62.0.65535", {1, 7}, 0, 0, 0, 0, 1.2 - .15},
    ParkingCompatibility{"1.62.0.65535", {5, 7}, 0, 0, 0, 0, 1.2 - .15},
    ParkingCompatibility{"1.62.0.65535", {1, 7}, 1, .45, .04, 10000, 1.2 - .15}
};
#else
inline constexpr std::array<ParkingCompatibility, 0> approvedParkingProfiles{};
#endif

inline const ParkingCompatibility* approvedParking(const Telemetry& t, ParkingProfile selected, Id axleModel) {
    auto match = std::ranges::find_if(approvedParkingProfiles, [&](const auto& entry) {
        return entry.profile == selected && entry.axleModel == axleModel && matchesCode(t.geometry.build, entry.build);
    });
    return match == approvedParkingProfiles.end() ? nullptr : &*match;
}
}
