#pragma once
#include "telemetry.hpp"

// Six non-steering wheels in three pairs, matching the SDK probe fixture.
inline void fixedTrailer(dp::RigGeometry& g) {
    g.trailerWheels = 6;
    g.config = {.source = dp::TrailerConfig::Source::trailer, .countKnown = 1, .hookKnown = 1,
                .positions = 0x3f, .steerKnown = 0x3f, .hook = {0, 0, -3}};
    for (unsigned i = 0; i < g.trailerWheels; ++i) g.config.wheels[i].z = 4.f + static_cast<float>(i / 2);
    g.updateTrailerModel();
}
