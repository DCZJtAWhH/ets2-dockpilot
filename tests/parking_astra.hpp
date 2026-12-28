#pragma once
#include "arc_fixture.hpp"
#include "plant.hpp"
#include "lyon_starts.hpp"
#include "control.hpp"
#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>

namespace fixture {
inline constexpr double heading = -std::numbers::pi / 2;
inline constexpr dp::Pose bayTarget{0, 0, heading};
inline constexpr double sdkToAxle = 5.065781 - 7.;
inline const dp::Vehicle lyonVehicle{3.824060, .460763, 7, .6, .8, .12, .15, .85, 1.15, .1,
    {{false, 3, 0, 2, 1.25}, {false, 0, 0, 2, 1}, {true, 2, 0, 6, 1.25}}, .35, .5, dp::Command::lifetimeSeconds,
    dp::AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08}};

inline constexpr dp::Box lyonYard{{0, -15, 0}, 21, 25};
inline constexpr dp::Box lyonProbeYard{{0, -22, 0}, 72, 33};
inline constexpr double lyonIntrusion = .15;

inline dp::Box lyonSafetyYard(bool wide, double age = .02) {
    auto yard = wide ? lyonProbeYard : lyonYard;
    const auto reserve = lyonIntrusion * (lyonVehicle.reactionDelay(age) + lyonVehicle.stopSeconds);
    yard.halfLength -= reserve;
    yard.halfWidth -= reserve;
    return yard;
}

inline void lyonCalibration(const std::filesystem::path& root, std::string_view scenario, bool wide) {
    auto folder = root / "calibration" / "1";
    std::filesystem::create_directories(folder);
    std::ofstream(folder.parent_path() / "catalog.txt")
        << "DP1\n1 7 101 21 1.62.0.65535 lyon tradeaux vehicle.volvo.fh_2024 vehicle.scs.box keyboard 1920 1080 1 0 0 100\n";
    std::ofstream(folder / "profile.txt") << "0 0 1920 1080 0 0 -1 -1 20 0 30 0 40 0 7";
    for (auto name : {"view1.png", "acceptance.png", "detach.png", "skip.png"}) {
        const cv::Mat patch(8, 8, CV_8UC3, cv::Scalar::all(std::string_view(name) == "view1.png" ? 80 : 140));
        CHECK(cv::imwrite((folder / name).string(), patch));
    }
    // Independent synthetic ground landmarks. Longitudinally, y_px=121.5
    // maps to the bay centre and successive pixels span 0.12 metres.
    const auto yard = wide ? lyonProbeYard : lyonYard;
    std::ofstream(folder / "world.txt") << R"(1 7 1.62.0.65535 lyon tradeaux vehicle.volvo.fh_2024 vehicle.scs.box 0 0
3.824060 .460763 7 6 0
.6 .8 .12 .15 .85 1.15 .1
1 10000 .35 .5
3 0 3 0 2 1.25  0 0 0 2 1  1 2 0 6 1.25
)" << std::format("{} {} {} {}\n", yard.center.x, yard.center.y, yard.halfLength, yard.halfWidth)
   << (scenario == "parking_astra_reject" ? "1 0 -20 0 21 .2\n" :
       scenario == "parking_astra_narrow" ? "2 -2.5 -24 0 .2 15 2.5 -24 0 .2 15\n" : "0\n")
   // The wider synthetic projection preserves the painted frame's centre and
   // heading while keeping every unmodified recorded start inside surveyed ground.
   << (wide ? R"(1 1 0 0 -1.5707963267948966 0 9.225 7.91 3.70 2.1
1 1920 1080
280 20 -72.8 15.225
1510 20 99.4 15.225
1510 560 99.4 -65.775
280 560 -72.8 -65.775
)" : R"(1 1 0 0 -1.5707963267948966 0 7.38 2.55 1.20 1.65
1 1920 1080
310 20 -22.05 12.18
1290 20 22.05 12.18
1290 560 22.05 -52.62
310 560 -22.05 -52.62
)") << "80 80 80 8 " << lyonIntrusion
   << "\nAXLE1 1 -.5 -.2 .4 .45 .35 .04 .08 -5.065781 1.541647 2.857392 4.622883 .82 .00001\n";
    std::ofstream(folder / "parking.txt") << "1 -.6 -.3 0 .3 .6 .175";
}

inline cv::Mat lyonFrame(unsigned char sequence, bool accepted, bool adjacent, bool unknown) {
    cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(80));
    paintOutline(image, 800);
    if (adjacent) paintOutline(image, 1110);
    if (unknown) image(cv::Rect(780, 112, 40, 8)).setTo(0);
    image.at<cv::Vec3b>(0, 200)[0] = sequence;
    if (accepted) image(cv::Rect(20, 0, 8, 8)).setTo(cv::Scalar::all(140));
    return image;
}

struct LyonPlant {
    dp::Rig rig;
    int gear = -1;
    bool parked{};
    float speed{};
    double distance{};

    explicit LyonPlant(double start = 5, double lateral = 0, double angle = 0, double beta = 0) {
        rig.trailer = dp::offset(bayTarget, start, lateral);
        rig.trailer.angle = dp::wrap(rig.trailer.angle + angle);
        auto pin = dp::offset(rig.trailer, lyonVehicle.drawbar);
        pin.angle = dp::wrap(pin.angle + beta);
        rig.truck = dp::offset(pin, -lyonVehicle.hitch);
        rig.articulation = beta;
    }

    // Transform only the selected measured start into the synthetic yard.
    // The mapped and painted parking frame still supplies the current target.
    static LyonPlant fromRecordedStart(LyonStart start) {
        constexpr double surveyAxis = 2.8;
        const auto forward = start.sdk.x * std::cos(surveyAxis) + start.sdk.y * std::sin(surveyAxis);
        const auto lateral = start.sdk.y * std::cos(surveyAxis) - start.sdk.x * std::sin(surveyAxis);
        const auto angle = dp::wrap(start.sdk.angle - surveyAxis);
        return LyonPlant{forward + sdkToAxle * (std::cos(angle) - 1), lateral + sdkToAxle * std::sin(angle),
                angle, start.articulation};
    }

    void apply(dp::Output out, double dt) {
        if (out.up || out.down || out.park) CHECK(std::abs(speed) <= .02);
        if (out.up) ++gear;
        if (out.down) --gear;
        if (out.park) parked = !parked;
        CHECK(gear >= -1 && gear <= 1 && (!out.throttle || (gear && !parked)));
        const double along = std::max(0., std::abs(speed) +
            dt * (2 * out.throttle - .35 * std::abs(speed) - 3 * out.brake));
        speed = parked ? 0.f : static_cast<float>(gear * along);
        CHECK(std::abs(speed) <= 5. / 3.6);
        const double ds = speed * dt;
        distance += std::abs(ds);
        advance(rig, lyonVehicle, ds, out.steer);
    }

    bool inBay() const {
        return std::abs(rig.trailer.y) <= .22 && std::abs(rig.trailer.x) <= .20 &&
            std::abs(dp::wrap(rig.trailer.angle - heading)) < .04 && std::abs(rig.articulation) < .35;
    }
};
}
