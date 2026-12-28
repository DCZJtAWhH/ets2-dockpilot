#include "check.hpp"
#include "astra.hpp"
#include "decode.hpp"

using namespace dp;

int main() try {
    JsonApartment apartment;
    astra::Request request{};
    request.view = 1;
    request.target = {{{{755,60},{845,60},{740,140},{860,140},{732,183},{868,183}}}, -1.57};
    request.image = cv::Mat::zeros(1080, 1920, CV_8UC3);
    request.scene.groundMask = cv::Mat(1080, 1920, CV_8U, cv::Scalar(255));
    auto& scene = request.scene;
    scene.targetId = 7;
    scene.target = {100, 30, std::numbers::pi / 2};
    scene.yard = {scene.target, 45, 32};
    scene.vehicle = {3.6, .4, 7, .6, .8, .12, .15, .85, 1.15, .1,
                     {{false, 3, 0, 2, 1.25}, {true, 2, 0, 6, 1.25}}, .35, .5};
    scene.positionError = .05;
    scene.headingError = .01;
    auto angle = scene.target.angle;
    scene.rig = {{99, 44, angle + .25}, {100, 38, angle}, 0, .1};
    scene.obstacles = {{{95, 33, angle}, 2, 1}, {{109, 37, angle}, 1, 1}};
    scene.fixedCount = 1;
    request.instance = 42;
    request.captured = 123456;
    request.frame = 133456;
    request.remainingSeconds = 120;
    request.missing = {"rear_view"};
    std::string line;
    while (std::getline(std::cin, line)) {
        auto row = JsonObject::Parse(winrt::to_hstring(line));
        if (row.HasKey(L"mask")) {
            auto invalid = request;
            const auto mode = row.GetNamedString(L"mask");
            if (mode == L"missing") invalid.scene.groundMask.release();
            if (mode == L"size") invalid.scene.groundMask = cv::Mat::ones(1080, 1919, CV_8U);
            if (mode == L"channels") invalid.scene.groundMask = cv::Mat::ones(1080, 1920, CV_8UC3);
            if (mode == L"image") {
                invalid.image = cv::Mat::zeros(720, 1280, CV_8UC3);
                invalid.scene.groundMask = cv::Mat::ones(720, 1280, CV_8U);
            }
            bool sent{};
            auto reply = astra::interpret(invalid, [&](std::string) {
                sent = true;
                return "";
            });
            std::cout << (sent ? "sent" : reply.failure) << std::endl;
            continue;
        }
        if (row.HasKey(L"hazards")) {
            const auto mode = row.GetNamedString(L"hazards");
            Scene observed;
            observed.groundMask = request.scene.groundMask;
            observed.obstacles = {{{705,205,0}, 10,10}, {{806,189,0}, 20,20}, {{1008,208,0}, 15,15}};
            observed.fixedCount = observed.occupiedCount = 1;
            observed.occupiedPixels = cv::Mat::zeros(1080, 1920, CV_8U);
            observed.unknownPixels = cv::Mat::zeros(1080, 1920, CV_8U);
            observed.occupiedPixels(cv::Rect(800, 180, 12, 18)).setTo(255);
            observed.unknownPixels(cv::Rect(1000, 200, 16, 16)).setTo(255);
            astra::Evidence evidence;
            if (mode == L"matching") {
                evidence.obstacles = {{801,181,3,4}};
                evidence.unknown = {{1001,201,3,4}};
            } else if (mode == L"swapped") {
                evidence.obstacles = {{1001,201,3,4}};
                evidence.unknown = {{801,181,3,4}};
            } else if (mode == L"fixed") evidence.obstacles = {{701,201,3,4}};
            else if (mode == L"intrusion") evidence.obstacles = {{820,181,3,4}};
            else if (mode == L"hole") {
                evidence.obstacles = {{801,181,3,4}};
                observed.occupiedPixels.at<uchar>(182, 802) = 0;
            }
            std::cout << (evidence.hazardsAgreeWith(observed) ? "corroborated" : "unverified") << std::endl;
            continue;
        }
        const bool sdkOffset = row.GetNamedBoolean(L"sdk_offset", false);
        scene.vehicle.arrival = row.GetNamedBoolean(L"strict_arrival", false)
            ? Arrival{.12, .09, .03, .24, .02} : Arrival{};
        scene.trailerSdkToModel = sdkOffset ? -5 : 0;
        scene.rig.trailer.angle = angle + (sdkOffset ? std::atan2(.6, .8) : 0);
        if (row.HasKey(L"request")) {
            auto mode = row.GetNamedString(L"request");
            request.previous = {};
            if (mode == L"arrived") request.previous = astra::Arrived{{{99, 38, angle}, .2, scene.rig}};
            if (mode == L"rejected") request.previous = astra::Rejected{2, "BLOCKED", cv::Point2d{95, 33}, .4};
            if (mode == L"unknown") request.previous = astra::Rejected{0, "PLAN_OBSERVATION", {}, {}, .8, {},
                                                                      {"rear_axle_angles"}};
            if (mode == L"changed") {
                astra::Rejected prior{2, "BLOCKED"};
                prior.failed = astra::Action{-1, {99, 38, angle}, .2};
                prior.space = astra::SpaceChange{2, 1, 0, 3};
                request.previous = std::move(prior);
            }
            std::cout << request.planningInput() << std::endl;
            continue;
        }
        auto stream = winrt::to_string(row.GetNamedString(L"stream"));
        auto reply = astra::interpret(request, [&](std::string) { return stream; });
        if (reply.proposal) {
            auto& p = *reply.proposal;
            using enum astra::Kind;
            CHECK(p.targetId == 7 && !p.reason.empty());
            if (sdkOffset) {
                CHECK(p.actions.size() == 1 && (p.kind == full || p.kind == stage));
                const auto& action = p.actions.front();
                std::cout << std::format(R"({{"kind":"{}","pose":[{},{},{},{}]}})", p.kind == full ? "full" : "stage",
                                         action.trailer.x, action.trailer.y, action.trailer.angle, action.articulation)
                          << std::endl;
                continue;
            }
            if (p.kind == stage) {
                CHECK(p.improvement == "Increase lateral clearance" && p.recheck.size() == 2);
                CHECK(p.actions.size() == 1 && p.actions[0].direction == 1);
                auto& stop = p.actions[0];
                CHECK(stop.trailer.x == 99 && stop.trailer.y == 41 && stop.articulation == -.2);
                CHECK(std::abs(stop.trailer.angle - (angle + .1)) < 1e-9);
            } else if (p.kind == full) {
                std::vector<int> directions;
                for (auto& action : p.actions) directions.push_back(action.direction);
                if (p.actions.size() == 4) CHECK((directions == std::vector<int>{1, -1, 1, -1}));
                else if (p.actions.size() == 2) CHECK((directions == std::vector<int>{1, -1}));
                else CHECK((directions == std::vector<int>{-1}));
                CHECK(p.evidence.corners.size() == 6 && p.evidence.front == -1.57);
            } else {
                CHECK(p.actions.empty());
                if (p.kind == moreViews) CHECK(p.evidence.unknown.size() == 1);
                if (p.kind == hold) CHECK(p.evidence.obstacles.size() == 1);
            }
            std::cout << (p.kind == full ? "full" : p.kind == stage ? "stage" :
                          p.kind == moreViews ? "more_views" : "hold") << std::endl;
        } else std::cout << reply.failure << std::endl;
    }
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
