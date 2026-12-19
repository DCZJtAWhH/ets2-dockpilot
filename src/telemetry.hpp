#pragma once
#include <array>
#include <cstdint>
#include <type_traits>

namespace dp {
using Id = uint64_t;
struct Placement {
    double x{}, height{}, z{}, turns{};
    bool operator==(const Placement&) const = default;
};

enum Channel : unsigned {
    truckPose, trailerPose, coupling, speed, steering, gear, brake, parkingBrake, throttle, channelCount
};

struct Telemetry {
    Id captured{}, sim{}, epoch{}, job{};
    std::array<char, 64> city{}, company{};
    Placement truck{}, trailer{};
    double rearZ{};
    uint32_t rearKnown{}, subscribed{};
    double speedMps{}, steer{}, serviceBrake{}, accelerator{};
    int32_t engineGear{};
    uint32_t available{}, connected{}, parked{}, paused{1};
    bool has(Channel c) const { return (available & (1u << c)) != 0; }
    bool operator==(const Telemetry&) const = default;
};
static_assert(std::is_trivially_copyable_v<Telemetry>);
}
