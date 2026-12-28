#pragma once
#include "observation.hpp"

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
