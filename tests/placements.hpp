#pragma once

void placements() {
    Attempt pull;
    auto& rig = pull.scene.rig;
    pull.place({2, .4, -.3}, .92);

    bool forward = false, reversed = false;
    for (int i = 0; i < 9000 && pull.guard.attempt(); ++i) {
        pull.step();
        if (pull.t.speedMps > .02) forward = true;
        if (pull.t.speedMps < -.02) {
            CHECK(forward && std::abs(rig.articulation) < pull.scene.vehicle.recoverable);
            reversed = true;
        }
    }
    CHECK(forward && reversed);
    CHECK(std::abs(rig.trailer.x) < .3 && std::abs(rig.trailer.y) < .3);
    CHECK(std::abs(rig.trailer.angle) < .06);
    CHECK(pull.t.parked && std::abs(pull.t.speedMps) <= .02);

    // The cab starts just short of the front wall. The trailer is offset
    // from the dock centreline, with little room behind the target.
    Attempt tight;
    tight.scene.yard = {{6.9, 0, 0}, 13.45, 7};
    auto& offsetRig = tight.scene.rig;
    offsetRig.truck.y = offsetRig.trailer.y = .95;
    int previous = 0, changes = 0;
    Id segment = 0;
    for (int i = 0; i < 9000 && tight.guard.attempt(); ++i) {
        auto d = tight.step();
        if (d.segment > segment) {
            CHECK(!d.command.direction && d.command.brake == 1);
            CHECK(!d.tracking && !d.saturationUs);
            if (!segment) {
                auto drift = tight;
                drift.scene.rig.truck.y += .6;
                drift.scene.rig.trailer.y += .6;
                auto recovery = drift.step();
                CHECK(std::string_view(recovery.reason) == "DEVIATION" && recovery.retries == 1);
                CHECK(recovery.plan == d.plan && recovery.segment == d.segment);
                CHECK(d.changes >= 2 && recovery.changes == d.changes);
            }
            segment = d.segment;
        }
        if (std::abs(tight.t.speedMps) <= .02) continue;
        int direction = tight.t.speedMps > 0 ? 1 : -1;
        if (previous && direction != previous) ++changes;
        previous = direction;
    }
    CHECK(changes >= 2);
    CHECK(segment >= 2);
    CHECK(std::abs(offsetRig.trailer.x) < .3 && std::abs(offsetRig.trailer.y) < .3);
    CHECK(std::abs(offsetRig.trailer.angle) < .06);
    CHECK(tight.t.parked && std::abs(tight.t.speedMps) <= .02);
}
