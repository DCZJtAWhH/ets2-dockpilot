#pragma once
#include "observation.hpp"
#include "files.hpp"

namespace dp {
// Only linked into parking-core, never the installed background process.
class GameCapture {
    unsigned char counter{};
    Id last{};
    bool flashed{};
public:
    explicit GameCapture(DWORD) {}
    Frame poll(bool enabled) {
        if (!enabled) return {};
        if (fs::exists(dataRoot() / "blind")) return {};
        Frame f{monoUs(), cv::Mat(300, 400, CV_8UC3, cv::Scalar::all(80))};
        cv::rectangle(f.image, {70, 135}, {170, 165}, cv::Scalar::all(255), 3);
        cv::rectangle(f.image, {154, 138}, {169, 162}, cv::Scalar::all(255), cv::FILLED);
        f.image.at<cv::Vec3b>(0, 200)[0] = ++counter;
        if (fs::exists(dataRoot() / "camera") && !fs::exists(dataRoot() / "switched"))
            f.image(cv::Rect(0, 0, 8, 8)).setTo(cv::Scalar::all(140));
        if (fs::exists(dataRoot() / "allowed"))
            f.image(cv::Rect(20, 0, 8, 8)).setTo(cv::Scalar::all(140));
        // A fresh image taken before the next physics step.
        bool flash = !flashed && fs::exists(dataRoot() / "brief");
        if (fs::exists(dataRoot() / "paced")) f.captured -= 30000;
        if (flash) {
            f.captured = last + 1;
            flashed = true;
        }
        last = f.captured;
        if (flash || fs::exists(dataRoot() / "blocked"))
            f.image(cv::Rect(95, 110, 10, 12)).setTo(cv::Scalar::all(150));
        if (fs::exists(dataRoot() / "contact"))
            f.image(cv::Rect(95, 145, 8, 8)).setTo(cv::Scalar::all(150));
        return f;
    }
};
}
