#include "arc_fixture.hpp"
#include "check.hpp"
#include "survey.hpp"

using namespace dp;

void externalCorner() {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    cv::ellipse(image, {1100, 710}, {80, 34}, 0, 0, 90, cv::Scalar(120, 225, 135), 11);
    auto d = survey::detect(image, false);
    CHECK(d.side == "green" && !d.count);
    CHECK(d.corners.size() == 1);
    auto p = d.corners.front().center;
    CHECK(p.x > 1130 && p.x < 1160 && p.y > 725 && p.y < 742);
    CHECK(survey::pixels(d).find("center_px") == std::string::npos);
    cv::ellipse(image, {1150, 540}, {54, 18}, 0, 0, 90, cv::Scalar(115, 220, 125), 6);
    auto pair = survey::detect(image, false);
    auto fields = survey::pixels(pair);
    CHECK(pair.side == "green" && !pair.count);
    CHECK(fields.find(R"("arc_candidates":2)") != fields.npos);
    CHECK(fields.find(R"("near_score_min":0.68)") != fields.npos);
    CHECK(fields.find(R"("far_score_min":0.42)") != fields.npos);
    CHECK(fields.find(R"("arc_score_max":0.96)") != fields.npos);
    CHECK(fields.find(R"("arc_status":"partial")") != fields.npos);
    CHECK(fields.find("front_rad") == fields.npos);
    cv::ellipse(image, {640, 710}, {80, 34}, 0, 0, 90, cv::Scalar(120, 225, 135), 11);
    auto competing = survey::detect(image, false);
    CHECK(competing.verdict().status == "ambiguous" && competing.side == "ambiguous");
    CHECK(survey::pixels(competing).find("center_px") == fields.npos);
}

void greenClutter() {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    const cv::Scalar green(110, 225, 130);
    cv::rectangle(image, {640, 570, 80, 40}, green, cv::FILLED);
    cv::line(image, {900, 650}, {980, 610}, green, 13);
    cv::ellipse(image, {1100, 710}, {80, 34}, 0, 0, 90, cv::Scalar(168, 181, 168), 11);
    auto d = survey::detect(image, false);
    CHECK(d.verdict().status == "none" && d.side == "none");
}

void markers() {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    paintOutline(image, 800);
    auto one = survey::detect(image, false);
    CHECK(one.count == 1);
    CHECK(one.verdict().status == "complete" && one.corners.size() == 6);
    Profile profile;
    profile.version = 7;
    profile.resolution = image.size();
    profile.views[0] = {{0,0}, image(cv::Rect(0,0,8,8)).clone()};
    Observer observer({}, profile);
    Telemetry t{.captured=10000, .job=1, .city={"lyon"}, .company={"tradeaux"}, .paused=0};
    observer.push(t);
    auto observed = observer.observe({10000, image}, 10000);
    CHECK(observed.inspected && observed.marker && !observed.accepted && observed.candidates == 1);
    CHECK(std::abs(observed.outline[0].y - 183) < 1 && std::abs(observed.outline[2].y - 60) < 1);
    auto marker = one.outline.marker();
    CHECK(std::abs(marker.x - 800) < 1 && std::abs(marker.y - 109) < 1);
    CHECK(std::abs(marker.angle + std::numbers::pi / 2) < 0.01);
    auto mixed = image.clone();
    cv::ellipse(mixed, {1100, 710}, {80, 34}, 0, 0, 90, cv::Scalar(120, 225, 135), 11);
    auto conflict = survey::detect(mixed, false);
    CHECK(conflict.verdict().reason == "conflicting_arcs");
    CHECK(survey::pixels(conflict).find("front_rad") == std::string::npos);
    auto occluded = image.clone();
    occluded(cv::Rect(705, 170, 190, 30)).setTo(cv::Scalar::all(80));
    auto rows = survey::detect(occluded, false);
    CHECK(rows.verdict().status == "partial" && rows.corners.size() == 4);
    CHECK(rows.corners.front().color == "white" && !rows.count);
    for (auto missing : {cv::Point(845, 60), cv::Point(860, 140), cv::Point(868, 183)}) {
        auto covered = image.clone();
        covered(cv::Rect(missing.x - 20, missing.y - 10, 40, 20)).setTo(cv::Scalar::all(80));
        auto five = survey::detect(covered, false);
        CHECK(five.verdict().status == "partial" && five.corners.size() == 5);
        CHECK(survey::pixels(five).find("center_px") == std::string::npos);
    }
    paintOutline(image, 1150);
    CHECK(!observer.observe({20000, image}, 20000).marker);
    auto two = survey::detect(image, false);
    CHECK(two.verdict().status == "ambiguous" && two.count == 2);
    CHECK(survey::pixels(two).find("center_px") == std::string::npos);
    image(cv::Rect(860, 170, 450, 30)).setTo(cv::Scalar::all(80));
    CHECK(!survey::detect(image, false).count);
    cv::ellipse(image, {645, 660}, {100, 65}, 0, 0, 90, cv::Scalar(90, 225, 90), 15);
    auto partial = survey::detect(image, true);
    CHECK(partial.side == "green" && !partial.count);
    CHECK(survey::pixels(partial).find(R"("white_components":null)") != std::string::npos);
    CHECK(!survey::detect({}, true).count);
}

void crowdedScene() {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    for (int y = 20; y <= 440; y += 40) {
        for (int x = 320; x <= 1320; x += 100)
            cv::line(image, {x, y}, {x + 16, y + 4}, cv::Scalar::all(230), 2);
    }
    auto d = survey::detect(image, false);
    CHECK(d.verdict().status == "ambiguous" && d.verdict().reason == "candidate_limit");
    CHECK(survey::pixels(d).find(R"("white_components":121)") != std::string::npos);
}

void prompts() {
    cv::Mat image(60, 80, CV_8UC3);
    cv::randu(image, 0, 255);
    auto patch = [&](int y) { return Patch{{0, y}, image(cv::Rect(0, y, 80, 15)).clone()}; };
    survey::Templates templates{patch(0), patch(15), patch(30), patch(45), {}};
    CHECK(templates.prompt(image) == "skip");
    image.rowRange(45, 60).setTo(0);
    CHECK(templates.prompt(image) == "engine_off");
    image.rowRange(15, 30).setTo(0);
    CHECK(templates.prompt(image) == "shutting_down");
    image.rowRange(30, 45).setTo(0);
    CHECK(templates.prompt(image) == "unload");
    image.setTo(0);
    CHECK(templates.prompt(image) == "unknown");
}

void recognition() {
    Observation obs{{}, 0};
    obs.rig = Rig{};
    auto& t = obs.sample;
    t.available = 1u << speed;
    t.connected = 1;
    t.job = 1;
    t.paused = 0;
    t.captured = 10000;
    survey::Sequence seq;
    CHECK(!seq.update(obs, 10000, "green", "skip"));
    CHECK(!seq.update(obs, 210000, "green", "unload"));
    CHECK(!seq.update(obs, 410000, "none", "unload"));
    CHECK(!seq.update(obs, 610000, "green", "engine_off"));
    CHECK(!seq.update(obs, 810000, "green", "shutting_down"));
    CHECK(!seq.update(obs, 1010000, "none", "shutting_down"));
    CHECK(!seq.update(obs, 1210000, "none", "unload"));
    CHECK(seq.update(obs, 1410000, "none", "unload") == 1210000);
    CHECK(!seq.update(obs, 1610000, "none", "unload"));
    for (int reason = 0; reason < 8; ++reason) {
        survey::Sequence interrupted;
        CHECK(!interrupted.update(obs, 10000, "green", "shutting_down"));
        auto invalid = obs;
        if (reason == 0) ++invalid.sample.job;
        if (reason == 1) ++invalid.sample.epoch;
        if (reason == 2) invalid.rig.reset();
        if (reason == 3) invalid.sample.paused = 1;
        if (reason == 4) invalid.sample.speedMps = -1;
        if (reason == 5) invalid.rig->trailer.x += 1;
        if (reason == 6) invalid.age = 200001;
        if (reason != 7) CHECK(!interrupted.update(invalid, 0, {}, {}));
        CHECK(!interrupted.update(obs, reason == 7 ? 390000 : 210000, "none", "unload"));
        CHECK(!interrupted.update(obs, 410000, "none", "unload"));
    }
}

int main() try {
    externalCorner();
    greenClutter();
    crowdedScene();
    markers();
    prompts();
    recognition();
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
