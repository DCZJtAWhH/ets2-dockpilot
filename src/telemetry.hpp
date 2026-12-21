#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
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

struct TrailerConfig {
    enum class Source : uint32_t { none, trailer, trailer0, detached, legacy };
    struct Point {
        float x{}, y{}, z{};
        bool operator==(const Point&) const = default;
    };
    Source source{};
    uint32_t empty{}, countKnown{}, hookKnown{};
    uint32_t positions{}, steerKnown{}, steerable{};
    Point hook{};
    std::array<Point, 12> wheels{};
    bool operator==(const TrailerConfig&) const = default;
};

enum class AxleType { unknown, fixed, steerable };

struct RigGeometry {
    std::array<char, 64> truck{}, trailer{};
    std::array<char, 32> build{};
    double wheelbase{}, hitch{}, axleZ{}, drawbar{}, cargoKg{-1};
    uint32_t trailerWheels{}, additionalTrailer{};
    TrailerConfig config{};

    uint32_t wheelMask() const {
        if (!config.countKnown || trailerWheels > config.wheels.size()) return 0;
        return (1u << trailerWheels) - 1;
    }
    AxleType axleType() const {
        const auto mask = wheelMask();
        if (config.steerable & config.steerKnown) return AxleType::steerable;
        if (!mask || (config.steerKnown & mask) != mask) return AxleType::unknown;
        return AxleType::fixed;
    }
    std::optional<double> meanZ() const {
        const auto mask = wheelMask();
        if (!mask || (config.positions & mask) != mask) return {};
        double sum{};
        for (uint32_t i = 0; i < trailerWheels; ++i) sum += config.wheels[i].z;
        return sum / trailerWheels;
    }
    // Only an explicitly fixed, complete configuration may supply the control model.
    std::optional<double> fixedAxleZ() const {
        if ((config.source != TrailerConfig::Source::trailer && config.source != TrailerConfig::Source::trailer0) ||
            config.empty || trailerWheels % 2 || axleType() != AxleType::fixed || !config.hookKnown) return {};
        const auto mean = meanZ();
        if (!mean || !(*mean > config.hook.z)) return {};
        return mean;
    }
    void updateTrailerModel() {
        const auto axle = fixedAxleZ();
        axleZ = axle.value_or(0);
        drawbar = axle ? *axle - config.hook.z : 0;
    }
    const char* trailerFailure() const {
        const auto type = axleType();
        if (type == AxleType::steerable) return "STEERABLE_TRAILER";
        if (type == AxleType::unknown) return "UNKNOWN_TRAILER_AXLES";
        if (!fixedAxleZ() || !(drawbar > 0)) return "INVALID_TRAILER_GEOMETRY";
        return nullptr;
    }
    std::string_view trailerReason() const {
        using Source = TrailerConfig::Source;
        if (config.source == Source::legacy) return "legacy";
        if (config.source == Source::detached) return "detached";
        if (config.source == Source::none) return "no_config";
        if (config.empty) return "empty";
        if (!config.countKnown) return "missing_count";
        if (!wheelMask() || trailerWheels % 2) return "unsupported_count";
        if (axleType() == AxleType::steerable) return "steerable";
        if (axleType() == AxleType::unknown) return "missing_steer";
        const auto mean = meanZ();
        if (!mean) return "missing_position";
        if (!config.hookKnown) return "missing_hook";
        return *mean > config.hook.z ? "ok" : "nonpositive_length";
    }
    bool operator==(const RigGeometry&) const = default;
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
    RigGeometry geometry{};
    struct WheelAngles {
        uint32_t subscribed{}, valid{};
        std::array<float, 12> radians{};
        bool operator==(const WheelAngles&) const = default;
    } angles{};
    bool has(Channel c) const { return (available & (1u << c)) != 0; }
    bool operator==(const Telemetry&) const = default;
};
inline bool matchesCode(const auto& code, std::string_view expected) {
    return expected.size() < code.size() && !code[expected.size()] &&
        std::equal(expected.begin(), expected.end(), code.begin());
}

inline bool matchesJob(const Telemetry& t, std::string_view city, std::string_view company) {
    return t.job && matchesCode(t.city, city) && matchesCode(t.company, company);
}

static_assert(std::is_trivially_copyable_v<Telemetry>);
static_assert(offsetof(Telemetry, geometry) == 296);
static_assert(offsetof(Telemetry, angles) == 688);
static_assert(offsetof(Telemetry, geometry) + offsetof(RigGeometry, config) == 504);
}
