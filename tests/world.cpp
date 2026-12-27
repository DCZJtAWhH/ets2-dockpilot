#include "check.hpp"
#include "world.hpp"
#include "fixed_trailer.hpp"
#include "recording.hpp"
#include <sstream>
using namespace dp;

namespace {
// Synthetic overhead reference. Right is east, down is south, 10 px/m.
const char* survey = R"(1 7 1.62.4.2 city yard truck trailer 100 200
3.5 0.5 8 6 0
0.5 0.8 0.25 0.15 0.6 1.0 0.1
2
10000 0.5 1
20000 1 2
3
0 3 0 1 1
0 0.5 0 1.5 1
1 3 0 5 1
0 0 20 15
1
14 8 0 1 1
2
1 -8 0 0 3 5 1.5 0.23 1.65
2 -8 4 0 3 5 1.5 0.23 1.65
1 400 300
20 20 -18 13
380 20 18 13
380 280 18 -13
20 280 -18 -13
80 80 80 8 2
)";

Telemetry telemetry(Id time) {
    Telemetry t;
    t.captured = t.sim = time;
    t.available = (1u << channelCount) - 1;
    t.job = t.connected = t.rearKnown = 1;
    t.paused = 0;
    strcpy_s(t.city.data(), t.city.size(), "city");
    strcpy_s(t.company.data(), t.company.size(), "yard");
    t.truck = {105.5, 0, 200, -0.25};
    t.rearZ = 1.5;
    t.trailer = {101.5, 0, 200, -0.25};
    t.geometry = {{"truck"}, {"trailer"}, {"1.62.4.2"}, 3.5, 0.5, 0, 0, 15000};
    fixedTrailer(t.geometry);
    return t;
}

Frame picture(Id time) {
    Frame f{time, cv::Mat(300, 400, CV_8UC3, cv::Scalar::all(80))};
    cv::rectangle(f.image, {70, 135}, {170, 165}, cv::Scalar::all(255), 3);
    cv::rectangle(f.image, {154, 138}, {169, 162}, cv::Scalar::all(255), cv::FILLED);
    return f;
}

Profile camera() {
    Profile profile;
    profile.version = 7;
    profile.views[0] = {{0, 0}, cv::Mat(8, 8, CV_8UC3, cv::Scalar::all(80))};
    profile.views[1] = {{0, 0}, cv::Mat(8, 8, CV_8UC3, cv::Scalar::all(100))};
    return profile;
}

struct Attempt {
    Observer observer{{100, 200}, camera()};
    WorldModel world;
    explicit Attempt(const std::string& calibration = survey) {
        std::istringstream input(calibration);
        world = WorldModel(input, {100, 200});
    }
    Scene next(Telemetry t, const Frame& frame, Id delay = 0) {
        observer.push(t);
        return world.observe(observer.observe(frame, frame.captured + delay), frame);
    }
};
}

int main() try {
    // The local world calibration can specify tighter arrival tolerances.
    Attempt calibrated(std::string(survey) + "ARRIVAL1 .12 .09 .03 .24 .02");
    const auto tuned = calibrated.next(telemetry(10000), picture(10000));
    CHECK((tuned.targetId == 1 && tuned.vehicle.arrival == Arrival{.12, .09, .03, .24, .02}));
    for (auto tail : {"ARRIVAL1 0 .09 .03 .24 .02", "ARRIVAL1 .24 .09 .03 .24 .02",
                      "ARRIVAL1 .12 .09 .03 .49 .02", "ARRIVAL1 .12 .09 .03 .24 .07",
                      "ARRIVAL1 .12 .09 nan .24 .02", "ARRIVAL1 .12 .09 .03 .24",
                      "ARRIVAL1 .12 .09 .03 .24 .02 ARRIVAL1 .12 .09 .03 .24 .02"}) {
        bool refused{};
        try { Attempt bad(std::string(survey) + tail); }
        catch (const std::invalid_argument&) { refused = true; }
        CHECK(refused);
    }
    // An offline axle calibration must use the pin and measured wheel angles,
    // even when the static fixed-axle helper cannot supply a drawbar.
    auto steerable = telemetry(10000);
    auto& geometry = steerable.geometry;
    geometry.config.steerable = 48;
    for (unsigned i = 0; i < 6; ++i) geometry.config.wheels[i].x = i % 2 ? 1.f : -1.f;
    geometry.updateTrailerModel();
    steerable.angles.subscribed = steerable.angles.valid = 48;
    steerable.angles.radians[4] = .08f;
    steerable.angles.radians[5] = .1f;
    std::string axleProfile = std::string(survey) + "AXLE1 17 -.5 -.2 .4 .45 .35 .04 .08 -3 4 5 6 1 .001\n";
    Attempt measured(axleProfile);
    auto measuredScene = measured.next(steerable, picture(10000));
    CHECK(measuredScene.targetId && measuredScene.vehicle.axle && measuredScene.vehicle.axle->version == 17);
    CHECK(std::abs(measuredScene.rig.axleAngle - .09) < 1e-6 && measuredScene.rig.trailer.x == -3.5);
    CHECK(trailerSdkPose(measuredScene, measuredScene.rig.trailer).x == 1.5);
    auto anotherView = picture(10001);
    anotherView.image.setTo(cv::Scalar::all(10));
    auto switching = Attempt(axleProfile).next(steerable, anotherView);
    CHECK(!switching.targetId && switching.reason == "unconfirmed" && switching.vehicle.axle);
    auto hidden = picture(10002);
    hidden.image.setTo(cv::Scalar::all(80));
    auto lost = measured.observer.observe(hidden, 10002);
    CHECK(!lost.marker && !measured.world.observe(lost, hidden).targetId);
    for (double distance : {8., 2.5, 2.49}) {
        // Separated, touching, or a nominal overlap smaller than the pose margin.
        auto distant = lost;
        distant.rig->truck.x += distance;
        distant.rig->trailer.x += distance;
        CHECK(!measured.world.observe(distant, hidden, .16, measuredScene.targetId).targetId);
    }
    auto retained = measured.world.observe(lost, hidden, .16, measuredScene.targetId);
    CHECK(retained.targetId == 1 && retained.reason == "clear" && !retained.matches);
    // A bright obstruction over the mapped front marking is still occupancy when no outline is visible.
    auto bright = picture(10003);
    bright.image.setTo(cv::Scalar::all(80));
    cv::rectangle(bright.image, {156, 144}, {168, 156}, cv::Scalar::all(255), cv::FILLED);
    auto obscured = measured.observer.observe(bright, 10003);
    CHECK(!obscured.marker && measured.world.observe(obscured, bright, .16, 1).reason == "blocked");
    cv::rectangle(hidden.image, {231, 120}, {251, 132}, cv::Scalar::all(0), cv::FILLED);
    CHECK(measured.world.observe(lost, hidden, .16, 1).reason == "blocked");
    lost.reason = "ambiguous";
    CHECK(!measured.world.observe(lost, hidden, .16, 1).targetId);
    auto adjacent = picture(10004);
    adjacent.image.setTo(cv::Scalar::all(80));
    picture(10004).image(cv::Rect(60, 130, 120, 40)).copyTo(adjacent.image(cv::Rect(60, 90, 120, 40)));
    auto moved = measured.observer.observe(adjacent, 10004);
    CHECK(measured.world.observe(moved, adjacent).targetId == 2);
    auto conflict = measured.world.observe(moved, adjacent, .16, 1);
    CHECK(!conflict.targetId && conflict.reason == "ambiguous_target" && conflict.matches == 1);
    steerable.angles.valid = 16;
    CHECK(!Attempt(axleProfile).next(steerable, picture(10000)).targetId);
    steerable.angles.valid = 48;
    geometry.config.wheels[4].z += .25f;
    CHECK(!Attempt(axleProfile).next(steerable, picture(10000)).targetId);

    Attempt attempt;
    auto scene = attempt.next(telemetry(10000), picture(10000));
    CHECK(scene.targetId == 1);
    CHECK(scene.target.x == -11 && scene.target.y == 0);
    CHECK(scene.rig.truck.x == 4 && scene.rig.trailer.x == -3.5);
    CHECK(trailerSdkPose(scene, scene.rig.trailer).x == 1.5);
    CHECK(scene.vehicle.drawbar == 8);
    // The centre is surveyed, but the rear corners lie west of the calibrated ground.
    std::string partial(survey);
    partial.replace(partial.find("20 20 -18"), 9, "80 20 -12");
    partial.replace(partial.find("20 280 -18"), 10, "80 280 -12");
    auto unseen = Attempt(partial).next(telemetry(10000), picture(10000));
    CHECK(!unseen.targetId && unseen.reason == "unconfirmed");
    for (auto dimensions : {"7 1.5", "5 2.5"}) {
        std::string mismatch(survey);
        mismatch.replace(mismatch.find("5 1.5 0.23"), 5, dimensions);
        auto wrongSize = Attempt(mismatch).next(telemetry(10000), picture(10000));
        CHECK(!wrongSize.targetId && wrongSize.reason == "unconfirmed" && wrongSize.matches == 1);
    }
    // Size alone cannot disambiguate two bays with the same position and direction.
    std::string overlap(survey);
    overlap.replace(overlap.find("2 -8 4 0 3 5"), 12, "2 -8 0 0 3 7");
    auto ambiguous = Attempt(overlap).next(telemetry(10000), picture(10000));
    CHECK(!ambiguous.targetId && ambiguous.reason == "ambiguous_target" && ambiguous.matches == 2);
    for (int i = 0; i < 9; ++i) {
        auto t = telemetry(20000 + i);
        if (!i) t.geometry.wheelbase = 3.7;
        if (i == 1) t.geometry.build[0] = '2';
        if (i == 2) t.geometry.additionalTrailer = 1;
        if (i == 3) t.city[0] = 'b';
        if (i == 4) t.geometry.cargoKg = 25000;
        if (i == 5) t.rearKnown = 0;
        if (i == 6) t.truck.x = 200;
        if (i == 7) t.geometry.config.steerable = 0x30;
        if (i == 8) t.geometry.config.steerKnown = 0x3e;
        CHECK(!attempt.next(t, picture(t.captured)).targetId);
    }
    auto reversed = picture(30000);
    cv::flip(reversed.image, reversed.image, 1);
    CHECK(!attempt.next(telemetry(30000), reversed).targetId);
    auto occluded = picture(40000);
    occluded.image.setTo(cv::Scalar::all(80));
    CHECK(!attempt.next(telemetry(40000), occluded).targetId);
    CHECK(scene.reason == "clear" && !scene.targetOccupied);
    auto taken = picture(45000);
    cv::rectangle(taken.image, {94, 145}, {110, 154}, cv::Scalar(30, 180, 220), cv::FILLED);
    auto occupiedBay = Attempt().next(telemetry(45000), taken);
    CHECK(occupiedBay.targetId == scene.targetId && occupiedBay.targetOccupied);
    auto moving = telemetry(50000);
    moving.speedMps = -1.0;
    auto occupied = picture(50000);
    cv::rectangle(occupied.image, {231, 120}, {251, 132}, cv::Scalar(30, 180, 220), cv::FILLED);
    auto stopped = attempt.next(moving, occupied, 150000);
    CHECK(stopped.reason == "blocked");
    CHECK(stopped.available < 1 && stopped.required > 1.4);
    CHECK(stopped.occupiedPixels.at<uchar>(125, 240) && !stopped.unknownPixels.at<uchar>(125, 240));
    CHECK(!stopped.occupiedPixels.at<uchar>(125, 230)); // Outside the raw footprint.
    auto another = telemetry(100000);
    auto intrusion = picture(100000);
    cv::rectangle(intrusion.image, {231, 124}, {251, 136}, cv::Scalar(30, 180, 220), cv::FILLED);
    CHECK(attempt.next(another, intrusion).moving == 1);
    auto unknown = picture(150000);
    cv::rectangle(unknown.image, {231, 135}, {251, 140}, cv::Scalar::all(0), cv::FILLED);
    auto blind = attempt.next(telemetry(150000), unknown);
    CHECK(blind.unknown && blind.reason == "blocked");
    CHECK(blind.unknownPixels.at<uchar>(137, 240) && !blind.occupiedPixels.at<uchar>(137, 240));
    CHECK(!blind.occupiedPixels.at<uchar>(125, 240)); // Old occupancy does not survive a fresh frame.
    auto shadow = picture(155000);
    cv::rectangle(shadow.image, {231, 90}, {251, 114}, cv::Scalar::all(0), cv::FILLED);
    CHECK(attempt.next(telemetry(155000), shadow).reason == "blocked");
    auto trailer = picture(160000);
    cv::rectangle(trailer.image, {106, 146}, {132, 154}, cv::Scalar(30, 180, 220), cv::FILLED);
    auto parked = attempt.next(telemetry(160000), trailer);
    CHECK(parked.obstacles.size() > scene.obstacles.size());
    CHECK(parked.unknown > 0); // The yard exceeds the observed quadrilateral.
    for (int n = 1; n <= 3; ++n) {
        auto next = telemetry(160000 + n);
        next.truck.x += n;
        next.trailer.x += n;
        auto clear = attempt.next(next, picture(next.captured));
        CHECK(clear.reason == "clear");
        CHECK(clear.rig.truck.x == 4 + n);
    }
    for (const auto& [before, after] : {
            std::pair{"20000 1 2", "20000 -1 2"}, {"3.5 0.5 8", "3.5 0.5 -8"},
            {"1 400 300", "1 0 300"}, {"1 3 0 5 1", "0 3 0 5 1"},
            {"0.6 1.0 0.1", "1.2 1.0 0.1"}, {"80 80 80 8", "80 80 80 255"}}) {
        std::string invalid(survey);
        invalid.replace(invalid.find(before), strlen(before), after);
        std::istringstream input(invalid);
        bool refused{};
        try { WorldModel model(input, {100, 200}); }
        catch (const std::invalid_argument&) { refused = true; }
        CHECK(refused);
    }
    auto white = picture(170000);
    cv::rectangle(white.image, {105, 136}, {130, 143}, cv::Scalar::all(255), cv::FILLED);
    auto intrusionOnFrame = attempt.next(telemetry(170000), white);
    CHECK(intrusionOnFrame.reason != "clear");
    CHECK(scene.required > 1 && scene.required < 1.2);
    auto root = fs::absolute("yard-test-" + std::to_string(monoUs()));
    CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
    auto folder = dataRoot() / "profile";
    fs::create_directories(folder);
    std::ofstream(folder / "profile.txt") << "100 200 400 300\n0 0\n-1 -1\n0 0\n0 0\n0 0\n7\n";
    std::ofstream(folder / "world.txt") << survey;
    CHECK(cv::imwrite((folder / "view1.png").string(), camera().views[0].image));
    for (auto name : {"acceptance.png", "detach.png", "skip.png"})
        CHECK(cv::imwrite((folder / name).string(), cv::Mat(8, 8, CV_8UC3, cv::Scalar::all(20))));
    {
        Recording recording(33, {100, 200});
        recording.append({telemetry(10000)}, 10000, picture(10000), Observation{});
        recording.append({moving}, 200000, occupied, Observation{});
    }
    std::stringstream rows;
    replay("33", rows);
    std::string line;
    CHECK(std::getline(rows, line) && line.find("\"target_id\":1") != line.npos);
    CHECK(line.find("\"world_reason\":\"clear\"") != line.npos);
    CHECK(line.find("\"map_candidates\":1") != line.npos);
    CHECK(line.find("\"position_limit_m\":0.5") != line.npos);
    CHECK(line.find("\"trailer_model\":\"trailer\"") != line.npos);
    CHECK(std::getline(rows, line) && line.find("\"world_reason\":\"blocked\"") != line.npos);
    CHECK(line.find("\"required_m\":1.5") != line.npos);
    std::string slope(survey);
    auto start = slope.find("380 20");
    slope.replace(start, slope.find("20 280", start) - start, "380 100 18 13\n380 200 18 -13\n");
    Attempt angled(slope);
    cv::Point2f top[]{{20,20}, {380,20}, {380,280}, {20,280}};
    cv::Point2f oblique[]{{20,20}, {380,100}, {380,200}, {20,280}};
    Frame view{10000};
    cv::warpPerspective(picture(10000).image, view.image, cv::getPerspectiveTransform(top, oblique),
                        {400,300}, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar::all(80));
    CHECK(angled.next(telemetry(10000), view).targetId == 1);
    // View 2's ground projection differs. It resolves the same target from
    // different pixels, and view 1's projection may not be used on that frame.
    view.image(cv::Rect(0, 0, 8, 8)).setTo(cv::Scalar::all(100));
    CHECK(Attempt().next(telemetry(10000), view).targetId == 0);
    const auto twoViewCalibration = std::string(survey) + R"(VIEW2 2 400 300
20 20 -18 13
380 100 18 13
380 200 18 -13
20 280 -18 -13
80 80 80 8 2
)";
    Attempt twoViews(twoViewCalibration);
    CHECK(twoViews.next(telemetry(10000), view).targetId == scene.targetId);
    const auto tunedView = Attempt(twoViewCalibration + "ARRIVAL1 .12 .09 .03 .24 .02").next(telemetry(10000), view);
    CHECK(tunedView.targetId == scene.targetId && tunedView.vehicle.arrival == tuned.vehicle.arrival);
    CHECK(twoViews.next(telemetry(10001), picture(10001)).targetId == 0); // View change
    CHECK(twoViews.next(telemetry(10002), picture(10002)).targetId == scene.targetId);
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
