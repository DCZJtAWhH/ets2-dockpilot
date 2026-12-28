#pragma once
#include "maneuver.hpp"
#include <functional>
#include <utility>
#include <variant>

namespace dp::astra {
using Transport = std::function<std::string(std::string)>;
inline constexpr std::wstring_view planningFields =
    L"masked_image,version,units,frame,reference,target_id,target,view,frame_delay_us,marker,"
    L"truck,trailer,articulation_rad,speed_mps,axle_rad,yard,obstacles,unknown,limits,arrival,error,missing,remaining_s,previous,"
    L"marker.corners,marker.front_rad,limits.wheelbase_m,limits.hitch_m,limits.drawbar_m,limits.max_steer_rad,"
    L"limits.steer_rate_rad_s,limits.recoverable_rad,limits.hard_rad,limits.margin_m,limits.stop_m,limits.bodies,"
    L"arrival.longitudinal_m,arrival.lateral_m,arrival.heading_rad,arrival.articulation_rad,error.position_m,error.heading_rad,"
    L"previous.result,previous.actual,previous.expected,previous.action,previous.reason,previous.conflict_m,"
    L"previous.shortfall_m,previous.required_m,previous.available_m,previous.missing,previous.failed_action,"
    L"previous.space_change,previous.space_change.occupied_added,previous.space_change.occupied_removed,"
    L"previous.space_change.unknown_added,previous.space_change.unknown_removed,previous.stop_error";
Transport openAI();
struct Target {
    std::array<cv::Point2d, 6> corners;
    double front{};
    bool matches(const Target&) const;
};
std::optional<Target> verify(const Observation&, const Scene&, cv::Size);
struct SpaceChange {
    size_t occupiedAdded{}, occupiedRemoved{}, unknownAdded{}, unknownRemoved{};
};
struct MeasuredStop {
    Pose expected; // SDK reference in yard coordinates, as in Action.
    double articulation;
    Rig actual; // Axle references in yard coordinates.

    double actualArticulation() const { return wrap(actual.truck.angle - actual.trailer.angle); }
    std::pair<Pose, double> error(Pose actualSdk) const {
        return {poseError(actualSdk, expected), wrap(actualArticulation() - articulation)};
    }
};
struct Arrived {
    MeasuredStop stop;
    std::optional<SpaceChange> space{};
};
struct Rejected {
    unsigned action;
    std::string reason;
    std::optional<cv::Point2d> conflict{};
    std::optional<double> shortfall{}, required{}, available{};
    std::vector<std::string> missing{};
    std::optional<ParkingAction> failed{};
    std::optional<SpaceChange> space{};
    std::optional<MeasuredStop> stop{};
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
    Id round{};
    bool recognitionRecovery{};

    // Build the allowlisted planning input used by the offline tool and HTTP client.
    std::string planningInput() const;
    std::string diagnostics() const;
};
enum class Kind { full, stage, moreViews, hold };
using Action = ParkingAction;
struct Evidence {
    std::string status;
    std::vector<cv::Point2d> corners;
    std::optional<double> front;
    bool conflict{};
    std::vector<cv::Rect2d> obstacles, unknown;
    bool confirms(const Target&) const;
    bool hazardsAgreeWith(const Scene&) const;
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
