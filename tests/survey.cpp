#include "check.hpp"
#include "survey.hpp"

using namespace dp;

void markers() {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    auto row = [&](int x, int y, int span, int width, int bend) {
        for (int sign : {-1, 1}) {
            cv::Point p{x + sign * span / 2, y};
            cv::line(image, p + cv::Point(-width / 2, sign * bend),
                     p + cv::Point(width / 2, -sign * bend), cv::Scalar::all(230), 2);
        }
    };
    auto paint = [&](int x) {
        row(x, 60, 90, 16, -2);
        row(x, 140, 120, 22, 3);
        row(x, 183, 136, 26, 4);
    };
    paint(800);
    auto one = survey::detect(image, false);
    CHECK(one.count == 1);
    auto marker = one.outline.marker();
    CHECK(std::abs(marker.x - 800) < 1 && std::abs(marker.y - 109) < 1);
    CHECK(std::abs(marker.angle + std::numbers::pi / 2) < 0.01);
    paint(1150);
    auto two = survey::detect(image, false);
    CHECK(two.count == 2 && survey::pixels(two).empty());
    image(cv::Rect(860, 170, 450, 30)).setTo(cv::Scalar::all(80));
    CHECK(!survey::detect(image, false).count);
    cv::ellipse(image, {645, 660}, {100, 65}, 0, 0, 90, cv::Scalar(90, 225, 90), 15);
    auto partial = survey::detect(image, true);
    CHECK(partial.side == "green" && !partial.count);
    CHECK(!survey::detect({}, true).count);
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
    markers();
    prompts();
    recognition();
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
