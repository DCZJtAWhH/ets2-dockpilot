#pragma once
#include "world.hpp"

namespace fixture {
// Independent Euler plant with synthetic wheel response. Runtime planning
// integrates and bounds the same geometry separately.
inline void advance(dp::Rig& rig, const dp::Vehicle& v, double ds, double steering) {
    auto pin = dp::offset(rig.truck, v.hitch);
    rig.truck = dp::offset(rig.truck, ds);
    rig.truck.angle = dp::wrap(rig.truck.angle + ds * std::tan(steering * v.maxSteer) / v.wheelbase);
    auto next = dp::offset(rig.truck, v.hitch);
    double slip = (next.y - pin.y) * std::cos(rig.trailer.angle) -
                  (next.x - pin.x) * std::sin(rig.trailer.angle);
    if (v.axle) {
        const double along = (next.x - pin.x) * std::cos(rig.trailer.angle) +
                             (next.y - pin.y) * std::sin(rig.trailer.angle);
        slip -= along * std::tan(.35 * rig.axleAngle);
        const auto demand = rig.articulation * (ds > 0 ? -.5 : -.2);
        rig.axleAngle += (demand - rig.axleAngle) * std::abs(ds) / .4;
    }
    next.angle = dp::wrap(rig.trailer.angle + slip / v.drawbar);
    rig.trailer = dp::offset(next, -v.drawbar);
    rig.articulation = dp::wrap(rig.truck.angle - rig.trailer.angle);
}
}
