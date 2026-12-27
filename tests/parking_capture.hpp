#pragma once
#include "observation.hpp"
#include "parking_signals.hpp"
#include "parking_astra.hpp"

namespace dp {
// Only linked into parking-core, never the installed background process.
class GameCapture {
    ParkingSignals signals;
    unsigned char counter{};
    Id last{};
    bool flashed{};
public:
    explicit GameCapture(DWORD game) : signals{game} {}
    Frame poll(bool enabled) {
        if (!enabled) return {};
        if (signals.slowFrame.visible()) {
            signals.slowFrame.set(false);
            Sleep(150);
        }
        if (signals.blind.visible()) return {};
        if (signals.lyon.visible())
            return {monoUs(), fixture::lyonFrame(++counter, signals.allowed.visible(),
                                                signals.alternateView.visible(), signals.blocked.visible())};
        Frame f{monoUs(), cv::Mat(300, 400, CV_8UC3, cv::Scalar::all(80))};
        cv::rectangle(f.image, {70, 135}, {170, 165}, cv::Scalar::all(255), 3);
        cv::rectangle(f.image, {154, 138}, {169, 162}, cv::Scalar::all(255), cv::FILLED);
        f.image.at<cv::Vec3b>(0, 200)[0] = ++counter;
        if (signals.alternateView.visible())
            f.image(cv::Rect(0, 0, 8, 8)).setTo(cv::Scalar::all(140));
        if (signals.allowed.visible())
            f.image(cv::Rect(20, 0, 8, 8)).setTo(cv::Scalar::all(140));
        // A fresh image taken before the next physics step.
        bool flash = !flashed && signals.brief.visible();
        if (signals.paced.visible()) f.captured -= 30000;
        if (signals.delayed.visible()) f.captured -= 120000;
        if (flash) {
            f.captured = last + 1;
            flashed = true;
        }
        last = f.captured;
        if (flash || signals.blocked.visible())
            f.image(cv::Rect(95, 110, 10, 12)).setTo(cv::Scalar::all(150));
        // 2 m from the trailer side. At 2 m/s this leaves 0.44 m at full stop.
        if (signals.intrusion.visible())
            f.image(cv::Rect(95, 108, 10, 12)).setTo(cv::Scalar::all(150));
        if (signals.contact.visible())
            f.image(cv::Rect(95, 145, 8, 8)).setTo(cv::Scalar::all(150));
        return f;
    }
};
}
