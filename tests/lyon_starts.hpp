#pragma once
#include "observation.hpp"
#include <charconv>

// First matching samples at selected stationary observations in 12258056496.
// Positions refer to the trailer SDK origin in the Lyon survey frame.
struct LyonStart {
    unsigned observation;
    dp::Pose sdk;
    double articulation;
};
inline constexpr std::array lyonStarts{
    LyonStart{195, {-12.293701, 72.045456, -2.071246}, .085192},
    LyonStart{819, {-31.255287, 25.706741, -1.908471}, .005794},
    LyonStart{1165, {-26.915535, 18.145370, -.632520}, .705413},
    LyonStart{1674, {-21.743736, 33.446976, 1.651535}, .075377},
    LyonStart{1902, {-21.338036, 25.873352, 1.592017}, -.116997},
    LyonStart{2022, {-21.418793, 28.585526, 1.603210}, .140133},
    LyonStart{2899, {-16.825447, 5.814377, 3.083477}, -.028094},
    LyonStart{3076, {-22.785675, 7.151077, 2.914291}, -.004025}
};

namespace fixture {
struct LyonProbe {
    LyonStart start;
    bool staged;
};

inline std::optional<LyonProbe> lyonProbe(std::string_view scenario) {
    constexpr std::string_view prefix = "parking_astra_lyon_";
    if (!scenario.starts_with(prefix)) return {};
    scenario.remove_prefix(prefix.size());
    const bool staged = scenario.starts_with("stage_");
    const std::string_view strategy = staged ? "stage_" : "full_";
    if (!scenario.starts_with(strategy)) throw std::invalid_argument("unknown Lyon probe strategy");
    scenario.remove_prefix(strategy.size());
    unsigned observation{};
    const auto end = scenario.data() + scenario.size();
    const auto [parsed, error] = std::from_chars(scenario.data(), end, observation);
    const auto start = std::ranges::find(lyonStarts, observation, &LyonStart::observation);
    if (error != std::errc{} || parsed != end || start == lyonStarts.end())
        throw std::invalid_argument("unknown Lyon observation");
    return LyonProbe{*start, staged};
}
}
