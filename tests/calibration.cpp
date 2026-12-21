#include "recording.hpp"
#include "arc_fixture.hpp"

using namespace dp;

static Frame yardFrame(Id captured) {
    Frame f{captured, cv::Mat(300, 400, CV_8UC3, cv::Scalar::all(80))};
    cv::rectangle(f.image, {70, 135}, {170, 165}, cv::Scalar::all(255), 3);
    cv::rectangle(f.image, {154, 138}, {169, 162}, cv::Scalar::all(255), cv::FILLED);
    return f;
}

static void recordArticulationLimit(Telemetry t, Frame f) {
    Recording limit(150, {});
    limit.append({t}, f.captured, f, {});
    t.captured += 100000;
    t.sim = t.captured;
    t.truck.x -= .1;
    t.trailer.x -= .1;
    t.trailer.turns -= .002 / (2 * std::numbers::pi);
    t.trailer.z -= 5.065781 * std::sin(.002);
    f.captured = t.captured;
    limit.append({t}, f.captured, f, {});
}

int main() {
    Telemetry t;
    t.available = (1u << channelCount) - 1;
    t.job = t.connected = t.rearKnown = 1;
    t.paused = 0;
    t.city = {"lyon"};
    t.company = {"tradeaux"};
    t.geometry = {{"vehicle.volvo.fh_2024"}, {"vehicle.scs.box"}, {"1.62.4.2"},
                  3.824060, .460763, 0, 0, 5428.5, 6};
    auto& c = t.geometry.config;
    c = {.source = TrailerConfig::Source::trailer0, .countKnown = 1, .hookKnown = 1,
         .positions = 63, .steerKnown = 63, .steerable = 48, .hook = {0, 1, -5.065781f}};
    constexpr float z[]{1.541647f, 2.857392f, 4.622883f};
    for (unsigned i = 0; i < 6; ++i) c.wheels[i] = {i % 2 ? .82f : -.82f, .512f, z[i / 2]};
    t.rearZ = 2.031592;
    t.truck = {-22408 + t.rearZ, 0, 25932, -.25};
    t.trailer = {-22408 + t.geometry.hitch + c.hook.z, 0, 25932, -.25};
    std::deque<Telemetry> samples;
    auto add = [&] {
        t.captured += 100000;
        t.sim = t.captured;
        samples.push_back(t);
    };
    add();
    t.angles.subscribed = t.angles.valid = 48;
    t.angles.radians[4] = .08f;
    t.angles.radians[5] = .1f;
    add();
    samples.push_back(t);
    c.wheels[4].x += .1f;
    add();
    c.steerKnown = 47;
    add();
    Recording(101, {}).append(samples, t.captured, {}, {});
    c.wheels[4].x = -.82f;
    c.steerKnown = 63;
    const auto base = t;
    for (int sign : {-1, 1}) {
        samples.clear();
        t.geometry.cargoKg = sign < 0 ? 5428.5 : 10000;
        t.engineGear = sign;
        t.speedMps = sign * 2.;
        t.serviceBrake = 0;
        add();
        t.serviceBrake = .8;
        add();
        add();
        t.speedMps = sign;
        add();
        samples.push_back(t);
        t.speedMps = 0;
        add();
        add();
        Recording(sign < 0 ? 102 : 103, {}).append(samples, t.captured, {}, {});
    }
    for (int fault = 0; fault < 13; ++fault) {
        auto broken = samples;
        auto& middle = broken[3];
        if (fault == 0) middle.parked = 1;
        if (fault == 1) middle.epoch++;
        if (fault == 2) middle.job++;
        if (fault == 3) middle.paused = 1;
        if (fault == 4) middle.accelerator = .1;
        if (fault == 5) middle.geometry.cargoKg = 0;
        if (fault == 6) middle.available &= ~(1u << parkingBrake);
        if (fault == 7) middle.speedMps = -1;
        if (fault == 8) middle.serviceBrake = 0;
        if (fault == 9) broken.pop_front();
        if (fault == 10) broken.pop_back();
        if (fault == 11) for (auto& row : broken) row.captured *= 3;
        if (fault == 12) broken.front().speedMps = -1;
        Recording(110 + fault, {}).append(broken, broken.back().captured, {}, {});
    }
    samples.clear();
    t = base;
    auto drive = [&](int gear, double speedMps, double yaw) {
        t.engineGear = gear;
        t.speedMps = speedMps;
        // A 10 m radius left turn, then a stop and return along the same arc.
        t.truck.x = -22408 + 10 * std::sin(yaw) + t.rearZ * std::cos(yaw);
        t.truck.z = 25932 - 10 * (1 - std::cos(yaw)) - t.rearZ * std::sin(yaw);
        t.truck.turns = -.25 + yaw / (2 * std::numbers::pi);
        add();
    };
    drive(1, 1, 0);
    drive(1, 1, .01);
    drive(1, 0, .015);
    drive(-1, 0, .015);
    drive(-1, -1, .01);
    drive(-1, -1, 0);
    Recording(130, {}).append(samples, t.captured, {}, {});
    t = base;
    t.engineGear = 1;
    t.speedMps = 1;
    t.angles.radians = {};
    samples.clear();
    add();
    auto forward = [&] {
        t.truck.x += .1;
        t.trailer.x += .1;
        add();
    };
    forward();
    t.trailer.z -= .04;
    forward();
    t.angles.valid = 16;
    forward();
    t.angles.valid = 48;
    forward();
    Recording(131, {}).append(samples, t.captured, {}, {});
    Recording(132, {}, 3).append(samples, t.captured, {}, {});

    auto profile = dataRoot() / "candidate";
    fs::create_directories(profile);
    {
        Recording lyon(160, {});
        t = base;
        cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
        paintOutline(image, 800);
        lyon.append({t}, t.captured, {t.captured, image}, {});
        image(cv::Rect(705, 170, 190, 30)).setTo(cv::Scalar::all(80));
        t.captured += 100000;
        t.sim = t.captured;
        lyon.append({t}, t.captured, {t.captured, image}, {});
    }
    std::ofstream(profile / "profile.txt") << "-22408 25932 400 300\n0 0\n-1 -1\n0 0\n0 0\n0 0\n7\n";
    for (auto name : {"view1.png", "acceptance.png", "detach.png", "skip.png"})
        cv::imwrite((profile / name).string(), cv::Mat(8, 8, CV_8UC3, cv::Scalar::all(name[0] == 'v' ? 80 : 20)));
    for (int start : {0, 2}) {
        t = base;
        t.city = {"test"};
        t.engineGear = -1;
        t.speedMps = -1;
        t.angles.radians = {};
        t.truck.x += start;
        t.trailer.x += start;
        Recording run(140 + start, {});
        for (int y : {0, 100, 104, 104, 120, 0, 0}) {
            t.truck.x -= .1;
            t.trailer.x -= .1;
            t.captured += 100000;
            t.sim = t.captured;
            auto f = yardFrame(t.captured);
            if (y) cv::rectangle(f.image, {231, y}, {251, y + 12},
                                 y == 120 ? cv::Scalar::all(0) : cv::Scalar(30, 180, 220), cv::FILLED);
            run.append({t}, t.captured + 100000, f, {});
            if (y == 120) t.epoch++;
        }
        for (int i = 0; i < (start ? 5 : 2); ++i) {
            t.truck.x -= .15;
            t.trailer.x -= .15;
            t.captured += 150000;
            t.sim = t.captured;
            auto f = yardFrame(t.captured + (!start && i ? 100000 : 0));
            f.image.at<cv::Vec3b>(10, 10)[0] = static_cast<uchar>(81 + i);
            if (!start) {
                run.append({t}, f.captured, f, {});
                if (!i) recordArticulationLimit(t, f);
                continue;
            }
            auto mid = t;
            mid.captured -= 75000;
            mid.sim = mid.captured;
            mid.truck.x += .075;
            mid.trailer.x += .075;
            if (i == 1) mid.angles.valid = 16;
            if (i == 2) mid.speedMps = 1;
            if (i == 3) mid.paused = 1;
            if (i == 4) mid.trailer.z += .04;
            run.append({mid, t}, f.captured, f, {});
        }
    }
}
