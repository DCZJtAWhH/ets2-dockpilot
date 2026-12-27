#pragma once
#include "maneuver.hpp"
#include <functional>
#include <variant>

namespace dp::astra {
using Transport = std::function<std::string(std::string)>;
Transport openAI();
struct Target {
    std::array<cv::Point2d, 6> corners;
    double front{};
    bool matches(const Target&) const;
};
std::optional<Target> verify(const Observation&, const Scene&, cv::Size);
struct Arrived {
    Pose expected;
    double articulation;
    Rig actual;
};
struct Rejected {
    unsigned action;
    std::string reason;
    cv::Point2d conflict;
    double shortfall;
};
struct Request {
    Id instance, attempt, observation, captured;
    unsigned view;
    Scene scene;
    double speedMps;
    cv::Mat image;
    Target target;
    Id frame;
    double remainingSeconds;
    std::vector<std::string> missing{};
    std::variant<std::monostate, Arrived, Rejected> previous{};

    // The extended input is only for local experiments. Not part of the HTTP allowlist.
    std::string planningInput() const;
};
enum class Kind { full, stage, moreViews, hold };
struct Action {
    int direction;
    Pose trailer; // SDK reference point, converted back to yard coordinates.
    double articulation;
};
struct Evidence {
    std::string status;
    std::vector<cv::Point2d> corners;
    std::optional<double> front;
    bool conflict{};
    std::vector<cv::Rect2d> obstacles, unknown;
};
struct Proposal {
    Kind kind;
    Id targetId;
    std::string reason;
    Evidence evidence;
    std::vector<Action> actions;
    std::string improvement;
    std::vector<std::string> recheck;
};
struct Reply {
    Id elapsed{};
    std::optional<Id> input, output;
    bool modelVerified{};
    std::optional<Proposal> proposal;
    std::string diagnostics(const Request&) const;
    const char* failure{"ASTRA_INVALID"};
};
Reply interpret(const Request&, const Transport&);
}
