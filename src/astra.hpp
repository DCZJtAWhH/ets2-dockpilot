#pragma once
#include "maneuver.hpp"
#include <functional>

namespace dp::astra {
using Transport = std::function<std::string(std::string)>;
Transport openAI();
struct Target {
    std::array<cv::Point2d, 6> corners;
    double front{};
    bool matches(const Target&) const;
};
std::optional<Target> verify(const Observation&, const Scene&, cv::Size);
struct Request {
    Id instance, attempt, observation, captured;
    unsigned view;
    Rig rig;
    double speedMps;
    cv::Mat image, mask;
    Target target;
};
struct Reply {
    Id elapsed{};
    std::optional<Id> input, output;
    bool modelVerified{};
    std::optional<int> suggestion;
    std::string diagnostics(const Request&) const;
    std::optional<Strategy> strategy;
    Target target{};
    const char* failure{"ASTRA_INVALID"};
};
Reply interpret(const Request&, const Transport&);
}
