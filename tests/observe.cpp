#include "check.hpp"
#include "arc_fixture.hpp"
#include "recording.hpp"
#include <sstream>
#include <cmath>
using namespace dp;

Telemetry sample(Id time) {
    Telemetry s;
    s.captured = time;
    s.sim = time;
    s.available = (1u << channelCount) - 1;
    s.job = s.connected = 1;
    s.paused = 0;
    s.truck = {110, 2, 190, 0.25};
    s.trailer = {118, 3, 190, 0.125};
    s.rearZ = 2;
    s.rearKnown = 1;
    return s;
}

Profile calibration() {
    Profile profile;
    profile.views[0] = {{0, 0}, cv::Mat(8, 8, CV_8UC3, cv::Scalar(240, 20, 30))};
    profile.views[1] = {{0, 0}, cv::Mat(8, 8, CV_8UC3, cv::Scalar(20, 240, 30))};
    auto prompt = [](cv::Scalar color) {
        return Patch{{185, 15}, cv::Mat(10, 30, CV_8UC3, color)};
    };
    profile.acceptance = prompt({212, 13, 182});
    profile.detach = prompt({100, 80, 211});
    profile.skip = prompt({10, 130, 202});
    return profile;
}
Frame picture(Id time, int view = 0) {
    Frame f{time, cv::Mat(160, 240, CV_8UC3, cv::Scalar(20, 20, 20))};
    calibration().views[view].image.copyTo(f.image(cv::Rect(0, 0, 8, 8)));
    return f;
}

void alignment() {
    Observer observer({100, 200}, calibration());
    observer.push(sample(10000));
    observer.push(sample(40000));
    auto first = observer.observe(picture(30000), 45000);
    CHECK(first.sample.captured == 10000 && first.age == 35000 && first.frameAge == 15000);
    CHECK(first.view == 1);
    CHECK(observer.observe(picture(20000), 48000).reason == "old_frame");
    CHECK(observer.observe(picture(50000, 1), 52000).reason == "view_changed");
    CHECK(observer.observe(picture(55000), 300000).reason == "old_frame");
    observer.push(sample(600000));
    CHECK(observer.observe(picture(610000, 1), 615000).reason == "frozen");
    auto reset = sample(620000);
    reset.epoch = 2;
    reset.sim = 1000;
    observer.push(reset);
    CHECK(observer.observe(picture(615000), 625000).reason == "no_sample");
    CHECK(observer.observe(picture(635000), 640000).reason != "frozen");
    CHECK(observer.observe(picture(900000), 910000).reason == "old_sample");
    reset.captured = 920000;
    reset.paused = 1;
    observer.push(reset);
    CHECK(observer.observe(picture(930000), 940000).reason == "paused");
}

void paint(Frame& f, int x, bool head = true, cv::Scalar color = {255, 255, 255}) {
    cv::rectangle(f.image, {x - 15, 28}, {x + 15, 128}, color, 3);
    if (head) cv::rectangle(f.image, {x - 12, 29}, {x + 12, 45}, color, cv::FILLED);
}

void markers() {
    Observer observer({100, 200}, calibration());
    observer.push(sample(10000));
    auto f = picture(20000);
    paint(f, 60);
    auto only = observer.observe(f, 21000);
    CHECK(only.candidates == 1 && only.marker && only.score > 0.8);
    CHECK(std::abs(only.marker->x - 60) < 2 && std::abs(only.marker->y - 78) < 2);
    CHECK(std::abs(only.marker->angle - 1.570796) < 0.05);
    f.captured += 10000;
    paint(f, 125);
    auto adjacent = observer.observe(f, 31000);
    CHECK(!adjacent.marker && adjacent.candidates == 2 && adjacent.reason == "ambiguous");
    f = picture(40000);
    paint(f, 100, false);
    CHECK(observer.observe(f, 41000).reason == "direction_unknown");
    f.captured += 10000;
    cv::rectangle(f.image, {50, 60}, {150, 110}, {}, cv::FILLED);
    CHECK(!observer.observe(f, 51000).marker);
}

void recognition() {
    auto profile = calibration();
    Observer observer({100, 200}, profile);
    auto t = sample(10000);
    observer.push(t);
    auto next = [&](Patch patch, int x = 60) {
        t.captured += 10000;
        observer.push(t);
        auto f = picture(t.captured + 1000);
        paint(f, x, true, {10, 220, 10});
        if (!patch.image.empty()) patch.image.copyTo(f.image(cv::Rect(patch.at, patch.image.size())));
        return observer.observe(f, t.captured + 2000);
    };
    CHECK(!next(profile.acceptance).accepted);
    CHECK(next(profile.detach).prompt == "detach");
    CHECK(next(profile.skip).prompt == "skip");
    CHECK(!next({}).accepted);
    auto current = next(profile.acceptance);
    CHECK(current.accepted && current.prompt == "acceptance");
    CHECK(!next({}).accepted);
    CHECK(!next(profile.acceptance, 135).accepted);
    ++t.job;
    CHECK(!next(profile.acceptance).accepted);
    CHECK(!next(profile.acceptance).accepted);
    next({});
    CHECK(next(profile.acceptance).accepted);
    t.captured += 300000;
    auto afterGap = next(profile.acceptance);
    CHECK(!afterGap.accepted && afterGap.reason == "old_prompt");
    CHECK(!next({}).accepted);
    CHECK(next(profile.acceptance).accepted);
    t.connected = 0;
    t.captured += 2000;
    observer.push(t);
    t.connected = 1;
    CHECK(!next(profile.acceptance).accepted);
    t.connected = 0;
    CHECK(!next(profile.acceptance).accepted);
}

void calibratedArcs() {
    auto p = calibration();
    p.resolution = {3840, 2160};
    Observer observer({}, p);
    observer.push(sample(10000));
    Frame f{20000, cv::Mat(p.resolution, CV_8UC3, cv::Scalar::all(80))};
    paintGreenCorner(f.image);
    auto see = [&](const Patch& view) {
        f.captured += 10000;
        view.image.copyTo(f.image(cv::Rect(view.at, view.image.size())));
        auto o = observer.observe(f, f.captured);
        CHECK(!o.accepted && !o.marker);
        return evidence(1, o, f, {});
    };
    auto visible = see(p.views[0]);
    CHECK(visible.find(R"("arc_status":"partial")") != visible.npos);
    CHECK(visible.find(R"("color":"green")") != visible.npos);
    checkWindowCorner(visible);
    auto switched = see(p.views[1]);
    CHECK(switched.find("view_changed") != switched.npos && switched.find("visible_arcs") == switched.npos);
    CHECK(see(p.views[1]).find("visible_arcs") != visible.npos);
    auto unknown = see({{0, 0}, cv::Mat::zeros(8, 8, CV_8UC3)});
    CHECK(unknown.find("unknown_view") != unknown.npos && unknown.find("visible_arcs") == unknown.npos);
    auto restored = see(p.views[0]);
    CHECK(restored.find("view_changed") != restored.npos && restored.find("visible_arcs") == restored.npos);
    CHECK(see(p.views[0]).find("visible_arcs") != visible.npos);
}

void replayImages() {
    auto root = fs::absolute("image-test-" + std::to_string(monoUs()));
    CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
    auto p = calibration();
    {
        Recording recording(42, {100, 200});
        Observer live({100, 200}, p);
        auto append = [&](const std::deque<Telemetry>& batch, Id now, const Frame& frame) {
            for (const auto& t : batch) live.push(t);
            recording.append(batch, now, frame, live.observe(frame, now));
        };
        auto f = picture(12000);
        paint(f, 60);
        append({sample(10000)}, 14000, f);
        f.captured = 32000;
        p.acceptance.image.copyTo(f.image(cv::Rect(p.acceptance.at, p.acceptance.image.size())));
        append({sample(29000), sample(33000)}, 34000, f);
        f = picture(42000);
        paint(f, 60);
        paint(f, 140);
        append({}, 44000, f);
        auto missing = sample(50000);
        missing.available = missing.rearKnown = 0;
        append({missing}, 51000, {});
        ++missing.job;
        missing.captured = 60000;
        append({missing}, 62000, picture(59000));
        auto task = sample(70000);
        task.job = 3;
        f = picture(71000);
        paint(f, 60);
        p.acceptance.image.copyTo(f.image(cv::Rect(p.acceptance.at, p.acceptance.image.size())));
        append({task}, 72000, f);
        f = picture(81000);
        paint(f, 60);
        append({}, 82000, f);
        f.captured = 91000;
        cv::rectangle(f.image, {0, 55}, {100, 110}, {}, cv::FILLED);
        append({}, 92000, f);
    }
    auto folder = root / "DockPilot" / "profile";
    fs::create_directories(folder);
    std::ofstream(folder / "profile.txt") << "100 200 240 160\n0 0\n-1 -1\n185 15\n185 15\n185 15\n";
    CHECK(cv::imwrite((folder / "view1.png").string(), p.views[0].image));
    CHECK(cv::imwrite((folder / "acceptance.png").string(), p.acceptance.image));
    CHECK(cv::imwrite((folder / "detach.png").string(), p.detach.image));
    CHECK(cv::imwrite((folder / "skip.png").string(), p.skip.image));
    std::cout << root.filename().string() << "\n";
    std::stringstream stream;
    replay("42", stream);
    std::string line;
    CHECK(std::getline(stream, line) && line.find("\"accepted\":false") != line.npos);
    CHECK(std::getline(stream, line) && line.find("\"accepted\":true") != line.npos);
    CHECK(line.find("\"frame_us\":32000") != line.npos && line.find("\"captured_us\":29000") != line.npos);
    CHECK(std::getline(stream, line) && line.find("\"visual_reason\":\"ambiguous\"") != line.npos);
    CHECK(std::getline(stream, line) && line.find("\"truck_sdk\":null") != line.npos);
    CHECK(line.find("\"trailer_sdk\":null") != line.npos && line.find("\"rear_z\":null") != line.npos);
    CHECK(std::getline(stream, line) && line.find("\"sim_time\":null") != line.npos);
    CHECK(line.find("\"paused\":null") != line.npos && line.find("\"candidates\":null") != line.npos);
}

int main() try {
    calibratedArcs();
    replayImages();
    recognition();
    markers();
    alignment();
    Observer observer({100, 200});
    observer.push(sample(10000));
    auto state = observer.observe({}, 11000);
    CHECK(state.rig);
    CHECK(state.rig->truck.x == 12 && std::abs(state.rig->truck.y - 10) < 1e-6);
    CHECK(state.rig->trailer.x == 18 && state.rig->trailer.y == 10);
    CHECK(std::abs(state.rig->truck.angle + 3.14159265) < 1e-6);
    CHECK(std::abs(state.rig->articulation - 0.78539816) < 1e-6);
    CHECK(state.sample.truck.height == 2 && state.sample.trailer.height == 3);
    CHECK(state.sample.captured == 10000 && state.age == 1000);
    auto missing = sample(12000);
    missing.available &= ~(1u << trailerPose);
    observer.push(missing);
    CHECK(!observer.observe({}, 13000).rig);
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
