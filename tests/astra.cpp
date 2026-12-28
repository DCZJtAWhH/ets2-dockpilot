#include "check.hpp"
#include "fixed_trailer.hpp"
#include "arc_fixture.hpp"
#include "parking.hpp"
#include "decode.hpp"
#include "evidence.hpp"
#include <set>

using namespace dp;

struct Lyon {
    Observation obs{};
    Scene scene{};
    cv::Mat image{cv::Size(1920, 1080), CV_8UC3, cv::Scalar(50, 80, 100)};
    Message request{.instance = 42, .attempt = monoUs()};
    Id observation{};
    std::atomic<Id> simulatedTime{};
    Source source{18, 42, "core"};
    std::set<Id> observationLog;
    std::atomic<bool> recorded{}, chosen{}, leaked{}, unknownUsage{}, sourceSaved{}, rejectedRound{}, stoppedRound{};
    std::atomic<Id> blockedObservation{};
    std::atomic<Id> measuredFirstStop{}, failedActionObservation{};
    std::atomic<bool> supersededRecovery{}, limitedRecoveryLogged{};
    std::atomic<unsigned> recognitionLimitLogs{};
    std::atomic<double> measuredStopY{};
    std::atomic<bool> releaseObstructionObserved{};
    std::atomic<unsigned> releaseObstructionLogs{};
    std::atomic<bool> holdLogWrite{}, logHeld{}, resumeLog{};
    Log log{[this](std::string_view line) {
        if (holdLogWrite.exchange(false)) {
            logHeld = true;
            eventually([&] { return resumeLog.load(); });
        }
        if (line.find("private explanation") != line.npos || line.find("base64") != line.npos) leaked = true;
        if (line.find(R"("event":"observation")") != line.npos) {
            if (line.find(R"("axle_model":1)") != line.npos) sourceSaved = true;
            JsonApartment apartment;
            const auto row = JsonObject::Parse(winrt::to_hstring(line));
            const auto data = row.GetNamedObject(L"data");
            if (data.HasKey(L"observation_id")) {
                const auto id = number(data, L"observation_id");
                observationLog.insert(id);
                if (row.GetNamedString(L"reason_code") == L"BLOCKED") blockedObservation = id;
            }
        }
        if (line.find("astra.review") != line.npos || line.find("astra.route") != line.npos) {
            JsonApartment apartment;
            auto row = decode(line, "18");
            auto& fields = row.observation.fields;
            if (row.event == "astra.review" && row.reason == "SUPERSEDED" &&
                fields.find(R"("astra_round":2)") != fields.npos) supersededRecovery = true;
            if (row.event == "astra.route" && row.reason == "RECOGNITION_LIMIT") {
                if (fields.find(R"("required_m":)") != fields.npos && fields.find(R"("available_m":)") != fields.npos)
                    limitedRecoveryLogged = true;
                ++recognitionLimitLogs;
            }
            if (row.reason == "ASTRA_UNAVAILABLE" &&
                fields.find(R"("input_tokens":null)") != fields.npos &&
                fields.find(R"("output_tokens":null)") != fields.npos &&
                fields.find(R"("suggestion":null)") != fields.npos) unknownUsage = true;
            if (row.attempt == request.attempt && row.event == "astra.review" &&
                fields.find(R"("input_tokens":803)") != fields.npos && fields.find("gpt-6.3-astra") != fields.npos)
                recorded = true;
            if (row.event == "astra.route" && fields.find(R"("first_direction":1)") != fields.npos &&
                fields.find(R"("adopted":true)") != fields.npos) chosen = true;
            if (row.event == "astra.route" && fields.find(R"("astra_round":1)") != fields.npos &&
                fields.find(R"("failed_action":2)") != fields.npos &&
                fields.find(R"("request_observation":)") != fields.npos &&
                fields.find(R"("observation_id":)") != fields.npos &&
                fields.find(R"("available_m":)") != fields.npos) {
                const auto data = JsonObject::Parse(winrt::to_hstring(line)).GetNamedObject(L"data");
                rejectedRound = observationLog.contains(number(data, L"observation_id"));
            }
            if (row.event == "astra.route" && row.reason == "STAGE_REACHED" &&
                fields.find(R"("astra_round":1)") != fields.npos &&
                fields.find(R"("expected_x_m":10)") != fields.npos &&
                fields.find(R"("actual_y_m":)") != fields.npos) stoppedRound = true;
            if (row.event == "astra.route" && row.reason == "PLAN_CHANGED" &&
                fields.find(R"("route_check":"stop")") != fields.npos &&
                fields.find(R"("action":1)") != fields.npos && fields.find(R"("expected_x_m":10)") != fields.npos &&
                fields.find(R"("failed_action":3)") != fields.npos && fields.find(R"("conflict_x_m":-1)") != fields.npos) {
                const auto data = JsonObject::Parse(winrt::to_hstring(line)).GetNamedObject(L"data");
                const auto observed = number(data, L"observation_id");
                const auto conflict = data.HasKey(L"failed_action_observation") ?
                    number(data, L"failed_action_observation") : observed;
                if (observationLog.contains(observed) && observationLog.contains(conflict)) {
                    failedActionObservation = conflict;
                    measuredStopY = data.GetNamedNumber(L"actual_y_m");
                    measuredFirstStop = observed;
                }
            }
            if (row.event == "astra.route" && row.reason == "PLAN_UNSAFE" &&
                fields.find(R"("route_check":"release")") != fields.npos &&
                fields.find(R"("astra_round":2)") != fields.npos &&
                fields.find(R"("failed_action":1)") != fields.npos && fields.find(R"("conflict_x_m":27)") != fields.npos) {
                const auto data = JsonObject::Parse(winrt::to_hstring(line)).GetNamedObject(L"data");
                releaseObstructionObserved = observationLog.contains(number(data, L"observation_id"));
                ++releaseObstructionLogs;
            }
        }
        return true;
    }, source};

    Lyon() {
        auto& t = obs.sample;
        t.available = (1 << channelCount) - 1;
        t.paused = 0;
        t.connected = t.rearKnown = 1;
        t.job = 1;
        t.geometry.cargoKg = 8000;
        t.serviceBrake = 1;
        t.city = {"lyon"};
        t.company = {"tradeaux"};
        t.geometry.build = {"1.62.0.65535"};
        fixedTrailer(t.geometry);
        t.geometry.config.steerable = 48;
        for (unsigned i = 0; i < 6; ++i) t.geometry.config.wheels[i].x = i % 2 ? 1.f : -1.f;
        t.geometry.updateTrailerModel();
        t.angles.valid = t.angles.subscribed = 48;
        paintOutline(image, 800);
        Profile profile;
        profile.version = 7;
        profile.resolution = image.size();
        profile.views[0] = {{0,0}, image(cv::Rect(0,0,8,8)).clone()};
        Observer observer({}, profile);
        t.captured = monoUs();
        observer.push(t);
        obs = observer.observe({t.captured, image}, t.captured);
        CHECK(obs.marker && obs.arcs && obs.inspected);
        scene.version = scene.targetId = 1;
        scene.matches = 1;
        scene.groundMask = cv::Mat::zeros(image.size(), CV_8U);
        scene.groundMask(cv::Rect(500, 35, 500, 800)).setTo(255);
        scene.reason = "clear";
        scene.available = 2;
        scene.required = .5;
        scene.vehicle = {3.6, .4, 7, .6, .8, .12, .15, .85, 1.15, .1,
            {{false, 3, 0, 2, 1.25}, {false, 0, 0, 2, 1}, {true, 2, 0, 6, 1.25}}, .35, .5};
        scene.vehicle.axle = AxleResponse{1, -.5, -.2, .4, .45, .35, .04, .08};
        scene.rearLayout = AxleLayout{-3, {4, 5, 6}, 1};
        scene.maxCargoKg = 10000;
        scene.rig = {{14.6, 0, 0}, {8, 0, 0}, 0};
        scene.yard = {{}, 45, 32};
    }
    void capture(ParkingSession& session, unsigned alternate, bool sameTelemetry, bool logNow = false) {
        const auto now = simulatedTime ? simulatedTime.fetch_add(20000) + 20000 : monoUs();
        if (!sameTelemetry) obs.sample.captured = now;
        obs.rig = scene.rig;
        ObservationData data{evidence(observation + 1, obs, Frame{now, image}, scene), {}};
        session.observe(request.attempt, ++observation, obs, Frame{now, image}, scene,
            Response{1, {-.6, -.3, 0., .3, .6}, .175}, 1, data, {}, "INVALID_PROFILE", logNow, alternate);
        if (logNow && !data.fields.empty()) log.record("observation", "", request.attempt, {}, std::move(data));
    }
    Command tick(ParkingSession& session, unsigned alternate = 0, bool sameTelemetry = false) {
        ++request.seq;
        if (!observation) session.update(request);
        capture(session, alternate, sameTelemetry);
        // Model a separate pipe poll at this capture so a faster next frame
        // does not discard the worker's result before it can be observed.
        Sleep(2);
        return session.update(request);
    }
    void setStop(double x, double y = 0) {
        scene.rig.trailer = {x, y, 0};
        scene.rig.truck = {x + 6.6, y, 0};
        obs.sample.speedMps = obs.sample.steer = 0;
        obs.sample.serviceBrake = 1;
    }
};

std::string completed(std::string strategy = "pull_forward") {
    return R"(event: response.completed
data: {"type":"response.completed","response":{"status":"completed","model":"gpt-6.3-astra","usage":{"input_tokens":803,"output_tokens":43},"output":[{"type":"message","content":[{"type":"output_text","text":"{\"view\":1,\"status\":\"complete\",\"corners\":[[755,60],[845,60],[740,140],[860,140],[732,183],[868,183]],\"front_rad\":-1.57,\"conflict\":false,\"obstacles\":[],\"unknown\":[],\"strategy\":\")" + strategy + R"(\",\"reason\":\"private explanation\"}"}]}]}}

)";
}

std::string plan() {
    return R"(data: {"type":"response.completed","response":{"status":"completed","model":"gpt-6.3-astra","usage":{"input_tokens":803,"output_tokens":43},"output":[{"type":"message","content":[{"type":"output_text","text":"{\"version\":1,\"units\":\"m,rad\",\"frame\":\"target\",\"reference\":\"trailer_sdk\",\"target_id\":1,\"view\":1,\"kind\":\"full\",\"reason\":\"private explanation\",\"evidence\":{\"status\":\"complete\",\"corners\":[[755,60],[845,60],[740,140],[860,140],[732,183],[868,183]],\"front_rad\":-1.57,\"conflict\":false,\"obstacles\":[],\"unknown\":[]},\"actions\":[{\"direction\":\"reverse\",\"x_m\":0,\"y_m\":0,\"heading_rad\":0,\"articulation_rad\":0}]}"}]}]}}

)";
}

std::string actionsReply(std::string_view kind, std::initializer_list<ParkingAction> actions, unsigned view = 1) {
    auto response = plan();
    const auto offset = response.find('{');
    auto event = JsonObject::Parse(winrt::to_hstring(response.substr(offset)));
    auto message = event.GetNamedObject(L"response").GetNamedArray(L"output").GetObjectAt(0)
        .GetNamedArray(L"content").GetObjectAt(0);
    auto proposal = JsonObject::Parse(message.GetNamedString(L"text"));
    using JsonValue = winrt::Windows::Data::Json::JsonValue;
    proposal.SetNamedValue(L"kind", JsonValue::CreateStringValue(winrt::to_hstring(kind)));
    proposal.SetNamedValue(L"view", JsonValue::CreateNumberValue(view));
    winrt::Windows::Data::Json::JsonArray list;
    for (const auto& action : actions) {
        JsonObject stop;
        stop.SetNamedValue(L"direction", JsonValue::CreateStringValue(action.direction > 0 ? L"forward" : L"reverse"));
        stop.SetNamedValue(L"x_m", JsonValue::CreateNumberValue(action.trailer.x));
        stop.SetNamedValue(L"y_m", JsonValue::CreateNumberValue(action.trailer.y));
        stop.SetNamedValue(L"heading_rad", JsonValue::CreateNumberValue(action.trailer.angle));
        stop.SetNamedValue(L"articulation_rad", JsonValue::CreateNumberValue(action.articulation));
        list.Append(stop);
    }
    if (kind == "hold") proposal.Remove(L"actions");
    else proposal.SetNamedValue(L"actions", list);
    if (kind == "stage") {
        proposal.SetNamedValue(L"improvement", JsonValue::CreateStringValue(L"Increase adjustment space"));
        winrt::Windows::Data::Json::JsonArray recheck;
        recheck.Append(JsonValue::CreateStringValue(L"Confirm the actual stop"));
        proposal.SetNamedValue(L"recheck", recheck);
    }
    message.SetNamedValue(L"text", JsonValue::CreateStringValue(proposal.Stringify()));
    return "data: " + winrt::to_string(event.Stringify()) + "\n\n";
}

JsonObject planningInput(std::string body, std::string* instructions = nullptr) {
    auto envelope = JsonObject::Parse(winrt::to_hstring(body));
    auto content = envelope.GetNamedArray(L"input").GetObjectAt(0).GetNamedArray(L"content");
    auto prompt = winrt::to_string(content.GetObjectAt(0).GetNamedString(L"text"));
    const auto end = prompt.find('\n');
    if (instructions) *instructions = prompt.substr(0, end);
    return JsonObject::Parse(winrt::to_hstring(prompt.substr(end + 1)));
}

void authorize(Lyon& yard, ParkingSession& session) {
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && c.brake == 1 && c.status.phase != Phase::rejected);
        return c.status.phase == Phase::ready;
    });
    yard.request.authorization = yard.request.attempt;
    CHECK(!yard.tick(session).direction);
    yard.request.released = true;
}

void driveDirection(Lyon& yard, ParkingSession& session, int direction) {
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && (!c.direction || c.direction == direction));
        return c.direction == direction && c.throttle > 0;
    });
    if (!yard.request.firstMotion) yard.request.firstMotion = yard.obs.sample.captured;
}

void fullPlanShiftsWithoutAskingAgain() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string) {
        ++calls;
        return actionsReply("full", {{1, {10, 0, 0}, 0}, {-1, {}, 0}});
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10);
    unsigned stationaryFrames{};
    eventually([&] {
        ++stationaryFrames;
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.throttle);
        if (c.direction != -1) return false;
        CHECK(stationaryFrames > 1 && c.brake == 1);
        return true;
    });
    yard.obs.sample.engineGear = -1;
    driveDirection(yard, session, -1);
    CHECK(calls == 1);
}

void laterObstructionIdentifiesTheFailedActionAfterStopping(bool superseded, bool logBacklogged = false) {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    const auto pipe = std::this_thread::get_id();
    const double finalY = superseded ? -.09 : -.06;
    std::atomic<unsigned> calls{}, stoppedUpdates{};
    std::atomic<bool> feedbackReceived{}, failedLaterAction{}, measuredStop{};
    std::atomic<bool> watchStop{}, checkingConflict{}, releaseCheck{};
    ParkingSession session(yard.log, [&](std::string body) {
        if (++calls == 1) return actionsReply("full", {{1, {10, 0, 0}, 0}, {1, {12, 0, 0}, 0}, {-1, {}, 0}});
        const auto previous = planningInput(std::move(body)).GetNamedObject(L"previous");
        const auto failed = previous.GetNamedArray(L"failed_action");
        const auto conflict = previous.GetNamedValue(L"conflict_m");
        failedLaterAction = previous.GetNamedString(L"result") == L"rejected" &&
            previous.GetNamedString(L"reason") == L"PLAN_CHANGED" && previous.GetNamedNumber(L"action") == 3 &&
            failed.GetStringAt(0) == L"reverse" && failed.GetNumberAt(1) == 0 &&
            conflict.ValueType() == winrt::Windows::Data::Json::JsonValueType::Array &&
            conflict.GetArray().GetNumberAt(0) == -1 && conflict.GetArray().GetNumberAt(1) == 0 &&
            previous.GetNamedNumber(L"available_m") < previous.GetNamedNumber(L"required_m");
        const auto matchesPose = [&](const wchar_t* field, const std::array<double, 4>& pose) {
            if (!previous.HasKey(field)) return false;
            const auto sent = previous.GetNamedArray(field);
            if (sent.Size() != pose.size()) return false;
            for (unsigned i = 0; i < sent.Size(); ++i)
                if (!(std::abs(sent.GetNumberAt(i) - pose[i]) < 1e-6)) return false;
            return true;
        };
        measuredStop = matchesPose(L"expected", {10, 0, 0, 0}) &&
            matchesPose(L"actual", {10, finalY, 0, 0}) &&
            matchesPose(L"stop_error", {0, finalY, 0, 0});
        feedbackReceived = true;
        return completed("stop");
    }, [&] {
        // The first stop sample begins the stationary check. Pause the worker
        // before handling the second sample, which checks the remaining route.
        if (watchStop && std::this_thread::get_id() != pipe && ++stoppedUpdates == 2) {
            checkingConflict = true;
            eventually([&] { return releaseCheck.load(); });
        }
        return yard.simulatedTime.load();
    });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10, -.06);
    yard.scene.obstacles = {{{-1, 0, 0}, .4, 3}};
    yard.scene.occupiedCount = 1;
    Id conflictObservation{}, stopObservation{};
    if (superseded) {
        watchStop = true;
        yard.tick(session);
        eventually([&] { return stoppedUpdates == 1; });
        if (logBacklogged) {
            yard.holdLogWrite = true;
            CHECK(yard.log.record("heartbeat"));
            eventually([&] { return yard.logHeld.load(); });
            // Fill the ordinary slots while leaving the evidence reserve free.
            while (yard.log.record("heartbeat")) {}
        }
        // The monitor logs a changed obstacle scene even before the worker
        // decides whether it prevents the next action.
        yard.capture(session, 0, false, logBacklogged);
        eventually([&] { return checkingConflict.load(); });
        conflictObservation = yard.observation;
        yard.setStop(10, finalY);
        yard.capture(session, 0, false);
        stopObservation = yard.observation;
        releaseCheck = true;
        eventually([&] {
            ++yard.request.seq;
            return std::string_view(session.update(yard.request).status.reason.data()) == "PLAN_CHANGED";
        });
        yard.resumeLog = true;
    }
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.direction && !c.throttle && c.brake == 1);
        return feedbackReceived.load();
    });
    CHECK(failedLaterAction && calls == 2);
    CHECK(measuredStop);
    if (superseded) {
        eventually([&] { return yard.measuredFirstStop == stopObservation; });
        CHECK(yard.failedActionObservation == conflictObservation);
        CHECK(std::abs(yard.measuredStopY - finalY) < 1e-6);
    } else eventually([&] { return yard.measuredFirstStop.load(); });
}

void firstDirectionNeedsTheLatestWholeRouteCheck() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    const auto pipe = std::this_thread::get_id();
    std::atomic<unsigned> beforeDirection{}, calls{};
    std::atomic<bool> computing{}, resume{}, rejectedLaterAction{};
    ParkingSession session(yard.log, [&](std::string body) {
        if (++calls == 1) return actionsReply("full", {{1, {10, 0, 0}, 0}, {-1, {}, 0}});
        const auto previous = planningInput(std::move(body)).GetNamedObject(L"previous");
        rejectedLaterAction = previous.GetNamedString(L"result") == L"rejected" &&
            previous.GetNamedNumber(L"action") == 2 && !previous.HasKey(L"expected") &&
            !previous.HasKey(L"actual") && !previous.HasKey(L"stop_error");
        return completed("stop");
    }, [&] {
        if (std::this_thread::get_id() != pipe && beforeDirection && ++beforeDirection == 3) {
            // The release check has finished and the controller is about to decide.
            computing = true;
            eventually([&] { return resume.load(); });
        }
        return yard.simulatedTime.load();
    });
    authorize(yard, session);
    yard.obs.sample.engineGear = -1; // Forward with zero throttle can still request a shift.
    CHECK(!session.update(yard.request).direction);
    beforeDirection = 1;
    CHECK(!yard.tick(session).direction);
    eventually([&] { return computing.load(); });
    yard.scene.obstacles = {{{-1, 0, 0}, .4, 3}};
    yard.scene.occupiedCount = 1;
    const auto intervening = yard.tick(session, 0, true);
    resume = true;
    CHECK(!intervening.direction && intervening.brake == 1);
    // This frame reuses the last telemetry sample. Its image still replaces
    // the old route's clearance evidence before any further telemetry arrives.
    eventually([&] { return yard.rejectedRound.load(); });
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.direction && !c.throttle && c.brake == 1);
        return rejectedLaterAction.load();
    });
    CHECK(calls == 2);
    CHECK(!yard.chosen);
}

void stageUsesMeasuredArrival(double side) {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    std::atomic<double> reportedSide{};
    ParkingSession session(yard.log, [&](std::string body) {
        if (++calls == 1) return actionsReply("stage", {{1, {10, 0, 0}, 0}});
        const auto input = planningInput(std::move(body));
        const auto previous = input.GetNamedObject(L"previous");
        const auto actual = previous.GetNamedArray(L"actual");
        const auto expected = previous.GetNamedArray(L"expected");
        if (previous.GetNamedString(L"result") != L"arrived" || expected.GetNumberAt(0) != 10 ||
            input.GetNamedNumber(L"remaining_s") >= 180 ||
            previous.GetNamedObject(L"space_change").GetNamedNumber(L"occupied_added") != 1)
            throw std::runtime_error("missing measured round feedback");
        reportedSide = actual.GetNumberAt(1);
        if (reportedSide > 0) return actionsReply("full", {{1, {12, .06, 0}, 0}, {-1, {}, 0}});
        return actionsReply("full", {{-1, {}, 0}});
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10, side * .06);
    yard.scene.obstacles.push_back({{25, 12, 0}, 1, 1});
    yard.scene.occupiedCount = 1;
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && c.brake == 1);
        return reportedSide.load() != 0;
    });
    const int direction = side > 0 ? 1 : -1;
    yard.obs.sample.engineGear = direction;
    driveDirection(yard, session, direction);
    CHECK(calls == 2 && std::abs(reportedSide.load() - side * .06) < 1e-6);
    eventually([&] { return yard.stoppedRound.load(); });
}

void boundedUnknownLeavesTheStageAvailable() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    yard.scene.calibratedYard = yard.scene.yard;
    yard.scene.yard.halfWidth = 25;
    yard.scene.obstacles = {{{25, 12, 0}, 1, 1}};
    yard.scene.unknown = 2; // One mapped region and one unsurveyed boundary.
    std::atomic<unsigned> calls{};
    std::atomic<bool> arrived{};
    ParkingSession session(yard.log, [&](std::string body) {
        const auto input = planningInput(std::move(body));
        const auto unknown = input.GetNamedArray(L"unknown");
        CHECK(input.GetNamedArray(L"yard").GetNumberAt(4) == 25);
        CHECK(unknown.Size() == 1 && unknown.GetArrayAt(0).GetNumberAt(0) == 25);
        CHECK(unknown.GetArrayAt(0).GetNumberAt(1) == 12);
        if (++calls == 1) return actionsReply("stage", {{1, {10, 0, 0}, 0}});
        arrived = input.GetNamedObject(L"previous").GetNamedString(L"result") == L"arrived";
        return completed("stop");
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10);
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.direction && c.brake == 1);
        return arrived.load();
    });
    CHECK(calls == 2);
}

void rejectedPrefixIsNeverDriven() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    yard.scene.obstacles.push_back({{-1, 0, 0}, .4, 3});
    yard.scene.occupiedCount = 1;
    std::atomic<unsigned> calls{};
    std::atomic<bool> conflict{};
    ParkingSession session(yard.log, [&](std::string body) {
        if (++calls == 1) return actionsReply("full", {{1, {10, 0, 0}, 0}, {-1, {}, 0}});
        const auto previous = planningInput(std::move(body)).GetNamedObject(L"previous");
        const auto failed = previous.GetNamedArray(L"failed_action");
        const auto location = previous.GetNamedArray(L"conflict_m");
        conflict = previous.GetNamedNumber(L"action") == 2 && failed.GetStringAt(0) == L"reverse" &&
            failed.GetNumberAt(1) == 0 && previous.HasKey(L"available_m") &&
            location.Size() == 2 && location.GetNumberAt(0) == -1 && location.GetNumberAt(1) == 0;
        return actionsReply("stage", {{1, {10, 0, 0}, 0}});
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    CHECK(calls == 2 && conflict);
    eventually([&] { return yard.rejectedRound.load(); });
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
}

void repeatedRejectionStopsOneAttempt() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    yard.scene.obstacles.push_back({{-1, 0, 0}, .4, 3});
    yard.scene.occupiedCount = 1;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string) {
        ++calls;
        return actionsReply("full", {{1, {10, 0, 0}, 0}, {-1, {}, 0}});
    }, [&] { return yard.simulatedTime.load(); });
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.direction && c.brake == 1 && !c.authorization);
        if (c.status.phase != Phase::rejected) return false;
        CHECK(std::string_view(c.status.reason.data()) == "NO_PROGRESS");
        return true;
    });
    CHECK(calls == 3);
}

void changesDuringModelWait(bool accepted) {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    std::atomic<bool> waiting{}, release{}, returned{};
    ParkingSession session(yard.log, [&](std::string) {
        if (++calls == 1) return actionsReply("stage", {{1, {10, 0, 0}, 0}});
        waiting = true;
        eventually([&] { return release.load(); });
        returned = true;
        return plan();
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10);
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.throttle);
        return waiting.load();
    });
    if (accepted) {
        yard.obs.accepted = true;
        yard.obs.prompt = "acceptance";
    } else yard.request.authorization = 0;
    const auto interruption = yard.tick(session);
    release = true;
    if (accepted) {
        CHECK(interruption.stop && interruption.status.phase == Phase::accepted &&
              interruption.status.firstAcceptance > yard.request.firstMotion);
    } else CHECK(!interruption.seq);
    eventually([&] { return returned.load(); });
    auto late = yard.tick(session);
    CHECK(!late.direction && !late.throttle && calls == 2);
    if (accepted) CHECK(late.stop && late.status.phase == Phase::accepted);
    else CHECK(!late.seq);
}

enum class RecognitionOutcome { hold, accepted, corrected, noProgress, retryAfterRejection };

void missedRecognitionReplansFromMeasuredStop(RecognitionOutcome outcome) {
    const bool accepted = outcome == RecognitionOutcome::accepted;
    const bool corrected = outcome == RecognitionOutcome::corrected;
    const bool exhausted = outcome == RecognitionOutcome::noProgress;
    const bool retry = outcome == RecognitionOutcome::retryAfterRejection;
    const double expectedX = exhausted ? -.20 : 0;
    const double actualX = exhausted ? -.22 : .02;
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    yard.setStop(2);
    const auto attempted = yard.request.attempt;
    std::atomic<unsigned> calls{};
    std::atomic<bool> waiting{}, release{}, retryHasRecoveryLimit{};
    double initialBudget{};
    ParkingSession session(yard.log, [&](std::string body) {
        std::string instructions;
        const auto input = planningInput(std::move(body), &instructions);
        const bool hasRecoveryLimit = instructions.find("The game has not recognized this stop.") != instructions.npos;
        const auto budget = input.GetNamedNumber(L"remaining_s");
        if (++calls == 1) {
            CHECK(!hasRecoveryLimit);
            initialBudget = budget;
            return actionsReply("full", {{-1, {expectedX, 0, 0}, 0}});
        }
        CHECK(input.GetNamedNumber(L"target_id") == 1 && budget > 0 && initialBudget - budget >= .75);
        const auto previous = input.GetNamedObject(L"previous");
        CHECK(previous.GetNamedString(L"result") == L"rejected");
        if (retry && calls == 3) {
            const auto reason = previous.GetNamedString(L"reason");
            CHECK(reason == L"PLAN_NODE_LIMIT" || reason == L"NO_SAFE_PLAN" || reason == L"PLAN_UNSAFE");
            CHECK(input.Size() == 23);
            retryHasRecoveryLimit = hasRecoveryLimit &&
                instructions.find("within arrival.longitudinal_m of travel") != instructions.npos;
            return actionsReply("hold", {});
        }
        if (exhausted && calls == 3) {
            CHECK(previous.GetNamedString(L"reason") == L"RECOGNITION_LIMIT");
            CHECK(previous.GetNamedNumber(L"required_m") > previous.GetNamedNumber(L"available_m"));
            return actionsReply("stage", {{1, {-.02, .06, 0}, 0}});
        }
        CHECK(calls == 2);
        CHECK(previous.GetNamedString(L"reason") == L"NOT_RECOGNIZED" && previous.GetNamedNumber(L"action") == 1);
        const auto expected = previous.GetNamedArray(L"expected");
        const auto actual = previous.GetNamedArray(L"actual");
        const auto error = previous.GetNamedArray(L"stop_error");
        CHECK(expected.GetNumberAt(0) == expectedX && expected.GetNumberAt(1) == 0);
        CHECK(std::abs(actual.GetNumberAt(0) - actualX) < 1e-6 && std::abs(actual.GetNumberAt(1) - .06) < 1e-6);
        CHECK(std::abs(error.GetNumberAt(0) - (actualX - expectedX)) < 1e-6 &&
              std::abs(error.GetNumberAt(1) - .06) < 1e-6);
        waiting = true;
        if (accepted || corrected) eventually([&] { return release.load(); });
        if (exhausted) return actionsReply("full", {{1, {.23, .06, 0}, 0}});
        // The requested SDK point is in the yard, but its stopped trailer overhangs the boundary.
        if (retry) return actionsReply("stage", {{1, {4, 31.5, 0}, 0}});
        if (accepted || corrected) return actionsReply("full", {{1, {.22, .06, 0}, 0}});
        return actionsReply("hold", {});
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = -1;
    driveDirection(yard, session, -1);
    yard.setStop(actualX, .06);
    auto checkHold = [&](const Command& command) {
        CHECK(!command.direction && !command.throttle && command.brake == 1 && command.authorization == attempted);
    };
    eventually([&] {
        const auto command = yard.tick(session);
        if (command.stop) throw std::runtime_error(command.status.reason.data());
        if (std::string_view(command.status.reason.data()) != "ALIGNED") return false;
        checkHold(command);
        return true;
    });
    eventually([&] {
        const auto command = yard.tick(session);
        checkHold(command);
        if (command.stop) throw std::runtime_error(command.status.reason.data());
        return std::string_view(command.status.reason.data()) == "NOT_RECOGNIZED";
    });
    for (int frame = 0; frame < 3; ++frame) {
        const auto command = yard.tick(session, 0, true);
        checkHold(command);
        CHECK(!command.stop && calls == 1);
    }
    eventually([&] {
        const auto command = yard.tick(session);
        checkHold(command);
        return waiting.load();
    });
    if (accepted) {
        yard.obs.accepted = true;
        yard.obs.prompt = "acceptance";
        const auto command = yard.tick(session);
        release = true;
        checkHold(command);
        CHECK(command.stop && command.status.phase == Phase::accepted);
        CHECK(command.status.firstAcceptance > yard.request.firstMotion);
    } else if (corrected) {
        yard.obs.sample.engineGear = 1;
        release = true;
        driveDirection(yard, session, 1);
        yard.setStop(.22, .06);
    }
    eventually([&] {
        const auto command = yard.tick(session);
        checkHold(command);
        if (!command.stop) return false;
        if (accepted) {
            CHECK(command.status.phase == Phase::accepted);
            return yard.supersededRecovery.load();
        }
        CHECK(command.status.phase == Phase::incomplete);
        CHECK(std::string_view(command.status.reason.data()) ==
            (exhausted ? "NO_PROGRESS" : corrected ? "NOT_RECOGNIZED" : "ASTRA_STOP"));
        return true;
    });
    CHECK(calls == (exhausted || retry ? 3u : 2u) && session.attempt() == attempted);
    if (retry) CHECK(retryHasRecoveryLimit);
    if (exhausted) eventually([&] { return yard.limitedRecoveryLogged && yard.recognitionLimitLogs == 2; });
}

void modelWaitExpiresWithinOriginalAttempt() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<bool> waiting{}, release{};
    ParkingSession session(yard.log, [&](std::string) {
        waiting = true;
        eventually([&] { return release.load(); });
        return plan();
    }, [&] { return yard.simulatedTime.load(); });
    eventually([&] {
        auto c = yard.tick(session);
        CHECK(!c.direction && c.brake == 1);
        return waiting.load();
    });
    yard.simulatedTime = yard.request.attempt + Command::parkingLimitUs;
    auto expired = yard.tick(session);
    release = true;
    CHECK(!expired.direction && expired.status.phase == Phase::rejected);
    CHECK(std::string_view(expired.status.reason.data()) == "EXPIRED");
}

void obstacleNoticeUsesFreshObservationAndActualDisplay() {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string) { ++calls; return plan(); },
                           [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = -1;
    driveDirection(yard, session, -1);
    auto block = [&] {
        yard.scene.reason = "blocked";
        yard.scene.obstacles = {{{0, 0, 0}, 1, 3}};
        yard.scene.occupiedCount = 1;
        eventually([&] {
            auto c = yard.tick(session);
            CHECK(!c.stop && !c.throttle);
            return c.status.phase == Phase::waiting && std::string_view(c.status.reason.data()) == "BLOCKED";
        });
    };
    auto clear = [&] {
        yard.scene.reason = "clear";
        yard.scene.obstacles.clear();
        yard.scene.occupiedCount = 0;
        Id round{};
        eventually([&] {
            auto c = yard.tick(session);
            CHECK(!c.stop && !c.direction && !c.throttle);
            if (c.status.phase == Phase::resuming) round = c.status.resumeRound;
            return round != 0;
        });
        return round;
    };
    block();
    const Id first = clear();
    yard.request.countdown = {first, yard.simulatedTime};
    block();
    const Id second = clear();
    CHECK(second > first);
    auto holdNotice = [&](Id until) {
        while (yard.simulatedTime + 60000 < until) {
            yard.simulatedTime += 40000;
            const auto c = yard.tick(session);
            CHECK(!c.direction && !c.throttle && c.status.phase == Phase::resuming && c.status.resumeRound == second);
            Sleep(20);
        }
    };
    holdNotice(second + Countdown::durationUs);
    yard.request.countdown = {second, yard.simulatedTime};
    holdNotice(yard.request.countdown.shown + Countdown::durationUs);
    driveDirection(yard, session, -1);
    CHECK(calls == 1);

    block();
    yard.simulatedTime += Countdown::waitLimitUs;
    ++yard.request.seq;
    const auto timeout = session.update(yard.request);
    CHECK(timeout.stop && !timeout.direction && std::string_view(timeout.status.reason.data()) == "BLOCKED_TIMEOUT");
}

void settledObstructionReplansWithinTheSameHold(bool gearOnly) {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    std::atomic<bool> rejected{}, reportedStop{};
    ParkingSession session(yard.log, [&](std::string body) {
        if (++calls == 1) return plan();
        const auto input = planningInput(std::move(body));
        const auto previous = input.GetNamedObject(L"previous");
        rejected = previous.GetNamedString(L"result") == L"rejected" &&
            previous.GetNamedString(L"reason") == L"PLAN_CHANGED" &&
            previous.GetNamedArray(L"failed_action").GetStringAt(0) == L"reverse" &&
            input.GetNamedNumber(L"remaining_s") < 15;
        reportedStop = previous.HasKey(L"expected") || previous.HasKey(L"actual") || previous.HasKey(L"stop_error");
        // The replacement can start in time even though completing the
        // twelve-metre stage takes longer than the remaining wait budget.
        return actionsReply("stage", {{1, {20, 0, 0}, 0}});
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    if (gearOnly) {
        yard.obs.sample.engineGear = 1;
        eventually([&] {
            const auto c = yard.tick(session);
            CHECK(!c.stop && !c.throttle && c.brake == 1);
            return c.direction == -1;
        });
        yard.setStop(8.03); // A small pose change in the observation while speed remains zero.
    } else {
        yard.obs.sample.engineGear = -1;
        driveDirection(yard, session, -1);
    }
    yard.scene.reason = "blocked";
    yard.scene.obstacles = {{{3.6, 0, 0}, .3, 3}};
    yard.scene.occupiedCount = 1;
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && c.brake == 1);
        return c.status.phase == Phase::waiting;
    });

    yard.scene.reason = "clear";
    yard.scene.obstacles = {{{-1, 0, 0}, .4, 3}};
    yard.scene.moving = 1;
    for (int i = 0; i < 3; ++i) {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && c.brake == 1 && calls == 1);
    }
    yard.scene.moving = 0;
    yard.obs.sample.engineGear = 1;
    Id round{};
    eventually([&] {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && !c.throttle && c.brake == 1);
        CHECK(c.authorization == yard.request.attempt);
        if (c.status.phase == Phase::resuming) round = c.status.resumeRound;
        return round != 0;
    });
    CHECK(rejected && calls == 2);
    CHECK(reportedStop == !gearOnly);
    if (gearOnly) return;
    yard.request.countdown = {round, yard.simulatedTime};
    const auto nearby = Box{{3.6, 0, 0}, .3, 3};
    const auto behind = Box{{-1, 0, 0}, .4, 3};
    yard.scene.reason = "blocked";
    yard.scene.obstacles = {nearby};
    yard.capture(session, 0, true);
    const auto blockedBeforePoll = yard.observation;
    yard.scene.reason = "clear";
    yard.scene.obstacles = {behind};
    // No poll saw the blockage and both new images reuse the telemetry
    // that named the cancelled countdown. Do not start that round again.
    for (int i = 0; i < 3; ++i) {
        const auto c = yard.tick(session, 0, true);
        CHECK(!c.stop && !c.direction && c.brake == 1 && c.status.phase == Phase::waiting && !c.status.resumeRound);
    }
    eventually([&] { return yard.blockedObservation == blockedBeforePoll; });
    yard.scene.reason = "blocked";
    yard.scene.obstacles = {nearby};
    for (int i = 0; i < 10; ++i) {
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && !c.throttle && c.brake == 1 && calls == 2);
        CHECK(c.status.phase == Phase::waiting && !c.status.resumeRound);
    }
    yard.scene.reason = "clear";
    auto blockLaterLeg = [&](bool changed) {
        yard.scene.obstacles = {behind, {{27, 0, 0}, .3, 3}};
        yard.scene.occupiedCount = 2;
        yard.scene.moving = 1;
        yard.capture(session, 0, false, changed);
        if (changed) eventually([&] { return yard.releaseObstructionLogs.load() != 0; });
        for (int i = 0; i < 10; ++i) {
            const auto c = yard.tick(session);
            CHECK(!c.stop && !c.direction && c.brake == 1 && c.status.phase == Phase::waiting && calls == 2);
        }
    };
    auto clearLaterLeg = [&] {
        const auto lastNotice = round;
        yard.scene.obstacles = {behind};
        yard.scene.occupiedCount = 1;
        yard.scene.moving = 0;
        eventually([&] {
            const auto c = yard.tick(session);
            CHECK(!c.stop && !c.direction && !c.throttle && c.brake == 1 && calls == 2);
            CHECK(c.authorization == yard.request.attempt);
            if (c.status.phase == Phase::resuming) round = c.status.resumeRound;
            return round > lastNotice;
        });
    };
    blockLaterLeg(true);
    clearLaterLeg();
    blockLaterLeg(false);
    clearLaterLeg();
    yard.request.countdown = {round, yard.simulatedTime};
    while (yard.simulatedTime + 60000 < yard.request.countdown.shown + Countdown::durationUs) {
        yard.simulatedTime += 40000;
        const auto c = yard.tick(session);
        CHECK(!c.stop && !c.direction && c.brake == 1 && c.status.resumeRound == round);
    }
    driveDirection(yard, session, 1);
    CHECK(calls == 2);
    eventually([&] { return yard.chosen.load(); });
    CHECK(yard.releaseObstructionLogs == 1 && yard.releaseObstructionObserved);
}

void validatesThenReleasesOnlyAfterGrant() {
    Lyon yard;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string) {
        ++calls;
        return plan();
    });
    eventually([&] {
        const auto command = yard.tick(session);
        CHECK(!command.direction && !command.throttle && command.brake == 1);
        CHECK(command.status.phase != Phase::rejected);
        return command.status.phase == Phase::ready;
    });
    if (calls != 1) throw std::runtime_error("expected one initial planning call");
    yard.request.authorization = yard.request.attempt;
    auto handover = yard.tick(session);
    CHECK(!handover.direction && handover.brake == 1);
    yard.request.released = true;
    yard.obs.sample.engineGear = -1;
    eventually([&] {
        const auto command = yard.tick(session);
        CHECK(!command.stop);
        return command.direction == -1 && command.throttle > 0;
    });
    if (calls != 1) throw std::runtime_error("armed route caused another planning call");
}

std::string moreViews(unsigned view) {
    return R"(data: {"type":"response.completed","response":{"status":"completed","model":"gpt-6.3-astra","output":[{"type":"message","content":[{"type":"output_text","text":"{\"version\":1,\"units\":\"m,rad\",\"frame\":\"target\",\"reference\":\"trailer_sdk\",\"target_id\":1,\"view\":)"
        + std::to_string(view) +
        R"(,\"kind\":\"more_views\",\"reason\":\"private explanation\",\"evidence\":{\"status\":\"partial\",\"corners\":[[755,60]],\"front_rad\":null,\"conflict\":false,\"obstacles\":[],\"unknown\":[]}}"}]}]}}

)";
}

void recheckReplyAgainstNewPixels() {
    Lyon yard;
    std::atomic<bool> requested{}, release{};
    auto chosen = plan();
    chosen.replace(chosen.find("[755,60]"), 8, "[751,60]");
    ParkingSession session(yard.log, [&](std::string) {
        requested = true;
        eventually([&] { return release.load(); });
        return chosen;
    });
    CHECK(yard.tick(session).status.phase == Phase::interpreting);
    CHECK(yard.tick(session).status.phase == Phase::interpreting);
    eventually([&] { return requested.load(); });
    yard.image.setTo(cv::Scalar(50, 80, 100));
    paintOutline(yard.image, 804);
    Profile profile;
    profile.version = 7;
    profile.resolution = yard.image.size();
    profile.views[0] = {{0,0}, yard.image(cv::Rect(0,0,8,8)).clone()};
    Observer observer({}, profile);
    observer.push(yard.obs.sample);
    const auto captured = yard.obs.sample.captured;
    yard.obs = observer.observe({captured, yard.image}, captured);
    CHECK(yard.obs.marker);
    release = true;
    eventually([&] {
        auto c = yard.tick(session);
        CHECK(!c.direction && c.brake == 1);
        if (c.status.phase != Phase::rejected) return false;
        CHECK(std::string_view(c.status.reason.data()) == "TARGET_CHANGED");
        return true;
    });
}

void calibratedGroundExcludesOtherViews() {
    Lyon yard;
    paintOutline(yard.image, 1200);
    Profile profile;
    profile.version = 7;
    profile.resolution = yard.image.size();
    profile.views[1] = {{0,0}, yard.image(cv::Rect(0,0,8,8)).clone()};
    Observer observer({}, profile, {cv::Mat{}, yard.scene.groundMask});
    observer.push(yard.obs.sample);
    auto obs = observer.observe({yard.obs.sample.captured, yard.image}, yard.obs.sample.captured);
    CHECK(obs.marker && obs.arcs && obs.candidates == 1 && obs.view == 2);
    CHECK(std::abs(obs.marker->x - 800) < 3);
}

void seekCalibratedViewBeforeSending() {
    Lyon yard;
    const auto original = yard.obs;
    const auto scene = yard.scene;
    yard.obs.marker.reset();
    yard.obs.candidates = 0;
    yard.obs.reason = "no_marker";
    yard.scene.targetId = 0;
    yard.scene.reason = "unconfirmed";
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string) {
        ++calls;
        return moreViews(2);
    });
    auto first = yard.tick(session, 2);
    CHECK(first.status.phase == Phase::switching && first.status.requestedView == 2 &&
          !first.direction && first.brake == 1 && calls == 0);
    yard.obs = original;
    yard.obs.view = 2;
    yard.scene = scene;
    eventually([&] {
        auto c = yard.tick(session, 2);
        CHECK(!c.direction && c.brake == 1);
        if (c.status.phase != Phase::rejected) return false;
        CHECK(std::string_view(c.status.reason.data()) == "ASTRA_VIEW_UNAVAILABLE");
        return true;
    });
    if (calls != 1) throw std::runtime_error("marker acquisition sent the wrong number of calls");
}

void requestMoreViews() {
    Lyon yard;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string body) {
        const auto call = ++calls;
        auto envelope = JsonObject::Parse(winrt::to_hstring(body));
        auto content = envelope.GetNamedArray(L"input").GetObjectAt(0).GetNamedArray(L"content");
        auto prompt = winrt::to_string(content.GetObjectAt(0).GetNamedString(L"text"));
        auto input = JsonObject::Parse(winrt::to_hstring(prompt.substr(prompt.find('\n') + 1)));
        if (input.GetNamedNumber(L"view") != call) throw std::runtime_error("wrong source view");
        return moreViews(call);
    });
    eventually([&] {
        auto c = yard.tick(session, 2);
        CHECK(!c.direction && c.brake == 1 && c.status.phase != Phase::rejected);
        return c.status.phase == Phase::switching && c.status.requestedView == 2;
    });
    if (calls != 1) throw std::runtime_error("bad request count before alternate view");
    CHECK(yard.tick(session, 2).status.phase == Phase::switching);
    if (calls != 1) throw std::runtime_error("repeated request before alternate view was observed");
    yard.obs.view = 2;
    eventually([&] {
        auto c = yard.tick(session, 2);
        CHECK(!c.direction && c.brake == 1);
        if (c.status.phase != Phase::rejected) return false;
        CHECK(std::string_view(c.status.reason.data()) == "ASTRA_VIEW_UNAVAILABLE");
        return true;
    });
    CHECK(calls == 2);
    CHECK(yard.tick(session, 2).status.phase == Phase::rejected);
    CHECK(calls == 2);
}

void requestedViewMustRecoverTheLockedBay(bool sameBay, bool expired = false) {
    Lyon yard;
    yard.request.attempt = yard.simulatedTime = 1000000;
    std::atomic<unsigned> calls{};
    ParkingSession session(yard.log, [&](std::string body) {
        const auto call = ++calls;
        if (call == 1) return actionsReply("stage", {{1, {10, 0, 0}, 0}});
        if (call == 2) return moreViews(1);
        const auto input = planningInput(std::move(body));
        CHECK(input.GetNamedNumber(L"view") == 2 && input.GetNamedNumber(L"target_id") == 1);
        return actionsReply("full", {{-1, {}, 0}}, 2);
    }, [&] { return yard.simulatedTime.load(); });
    authorize(yard, session);
    yard.obs.sample.engineGear = 1;
    driveDirection(yard, session, 1);
    yard.setStop(10);
    eventually([&] {
        const auto c = yard.tick(session, 2);
        CHECK(!c.direction && !c.stop && c.brake == 1);
        return c.status.phase == Phase::switching && c.status.requestedView == 2;
    });
    const auto original = yard.obs;
    yard.obs.view = 2;
    yard.obs.marker.reset();
    yard.obs.candidates = 0;
    yard.obs.reason = "no_marker";
    yard.scene.targetId = 0;
    yard.scene.reason = "unconfirmed";
    for (int i = 0; i < 3; ++i) {
        const auto c = yard.tick(session, 2);
        CHECK(!c.direction && !c.stop && c.brake == 1 && calls == 2);
        CHECK(c.status.phase == Phase::switching && c.status.requestedView == 2);
    }
    yard.obs = original;
    yard.obs.view = 2;
    yard.obs.sample.engineGear = -1;
    yard.scene.reason = "clear";
    yard.scene.targetId = sameBay ? 1 : 2;
    if (expired) {
        yard.simulatedTime += Status::viewTimeoutUs;
        const auto c = yard.tick(session, 2);
        CHECK(c.stop && !c.direction && c.brake == 1 && calls == 2);
        CHECK(std::string_view(c.status.reason.data()) == "ASTRA_VIEW_UNAVAILABLE");
    } else if (sameBay) {
        eventually([&] {
            const auto c = yard.tick(session, 2);
            CHECK(!c.stop && c.authorization == yard.request.attempt);
            return c.direction == -1 && c.throttle > 0;
        });
        CHECK(calls == 3);
    } else {
        const auto c = yard.tick(session, 2);
        CHECK(c.stop && !c.direction && c.brake == 1 && calls == 2);
        CHECK(std::string_view(c.status.reason.data()) == "TARGET_CHANGED");
    }
}

void rejectReply(std::string response, std::string_view expected = {}) {
    Lyon yard;
    ParkingSession session(yard.log, [&](std::string) {
        if (response.empty()) throw std::runtime_error("network offline");
        return response;
    });
    eventually([&] {
        auto c = yard.tick(session);
        CHECK(!c.direction && c.brake == 1 && c.status.phase != Phase::ready);
        if (c.status.phase != Phase::rejected) return false;
        CHECK(expected.empty() || expected == c.status.reason.data());
        CHECK(!session.lockedTarget(yard.request.attempt, yard.obs));
        return true;
    });
    if (response.empty()) eventually([&] { return yard.unknownUsage.load(); });
}

void staleDuringWait(auto change) {
    Lyon yard;
    std::atomic<bool> sent{}, release{};
    ParkingSession session(yard.log, [&](std::string) {
        sent = true;
        eventually([&] { return release.load(); });
        return completed("reverse");
    });
    auto c = yard.tick(session);
    yard.tick(session);
    eventually([&] { return sent.load(); });
    change(yard);
    auto stale = yard.tick(session);
    release = true;
    CHECK(c.status.phase == Phase::interpreting);
    CHECK(stale.status.phase == Phase::rejected && stale.brake == 1 && !stale.direction);
    Sleep(20);
    CHECK(yard.tick(session).status.phase == Phase::rejected);
}

int main() try {
    JsonApartment apartment;
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_OPENAI", nullptr);
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_KEY", L"local-test-only");
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_ENDPOINT", nullptr);
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_FIELDS", nullptr);
    CHECK(!astra::openAI());
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_OPENAI", L"1");
    CHECK(!astra::openAI());
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_ENDPOINT", L"https://api.openai.com/v1/responses");
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_FIELDS", L"masked_image,view");
    CHECK(!astra::openAI());
    constexpr auto approved =
        L"masked_image,version,units,frame,reference,target_id,target,view,frame_delay_us,marker,"
        L"truck,trailer,articulation_rad,speed_mps,axle_rad,yard,obstacles,unknown,limits,arrival,error,missing,remaining_s,previous,"
        L"marker.corners,marker.front_rad,limits.wheelbase_m,limits.hitch_m,limits.drawbar_m,limits.max_steer_rad,"
        L"limits.steer_rate_rad_s,limits.recoverable_rad,limits.hard_rad,limits.margin_m,limits.stop_m,limits.bodies,"
        L"arrival.longitudinal_m,arrival.lateral_m,arrival.heading_rad,arrival.articulation_rad,error.position_m,error.heading_rad,"
        L"previous.result,previous.actual,previous.expected,previous.action,previous.reason,previous.conflict_m,"
        L"previous.shortfall_m,previous.required_m,previous.available_m,previous.missing,previous.failed_action,"
        L"previous.space_change,previous.space_change.occupied_added,previous.space_change.occupied_removed,"
        L"previous.space_change.unknown_added,previous.space_change.unknown_removed,previous.stop_error";
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_FIELDS", approved);
    for (auto uri : {L"http://localhost/v1/responses", L"https://u:p@example.com/v1/responses",
                     L"https://example.com/v1/responses?send=true", L"https://example.com/v1/responses#part",
                     L"https://example.com/api/other", L"https://example.com/a/../v1/responses",
                     L"https://example.com:0/v1/responses"}) {
        SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_ENDPOINT", uri);
        CHECK(!astra::openAI());
    }
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_ENDPOINT", L"https://example.com:8443/proxy/v1/responses");
    CHECK(astra::openAI());
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_ENDPOINT", L"https://api.openai.com/v1/responses");
    CHECK(astra::openAI());
    SetEnvironmentVariableW(L"DOCKPILOT_ASTRA_KEY", nullptr);
    CHECK(!astra::openAI());
    staleDuringWait([](Lyon& a) { a.obs.sample.angles.valid = 16; });
    staleDuringWait([](Lyon& a) { a.scene.unknown = 1; });
    staleDuringWait([](Lyon& a) {
        a.scene.unknown = 1;
        a.scene.calibratedYard = a.scene.yard;
        a.scene.intrusionMetres = .5;
        a.scene.yard.halfLength -= .5;
        a.scene.yard.halfWidth -= .5;
    });
    staleDuringWait([](Lyon& a) { a.scene.targetOccupied = true; });
    staleDuringWait([](Lyon& a) { ++a.obs.sample.job; });
    staleDuringWait([](Lyon& a) { a.scene.rig.truck.x += .5; });
    staleDuringWait([](Lyon& a) { ++a.obs.view; });
    staleDuringWait([](Lyon& a) { a.obs.sample.paused = true; });
    staleDuringWait([](Lyon& a) { a.obs.prompt = "acceptance"; });
    {
        Lyon revoked;
        std::atomic<bool> sent{}, release{}, returned{};
        ParkingSession worker(revoked.log, [&](std::string) {
            sent = true;
            eventually([&] { return release.load(); });
            returned = true;
            return completed();
        });
        auto holding = revoked.tick(worker);
        revoked.tick(worker);
        eventually([&] { return sent.load(); });
        revoked.request.attempt = 0;
        worker.update(revoked.request);
        release = true;
        CHECK(holding.status.phase == Phase::interpreting);
        eventually([&] { return returned.load(); });
        auto lateReply = worker.update(revoked.request);
        CHECK(!lateReply.seq && !worker.attempt());
    }
    rejectReply(completed("reverse"), "ASTRA_LEGACY");
    const auto run = [](std::string_view name, auto scenario) {
        try { scenario(); }
        catch (const std::exception& failure) { throw std::runtime_error(std::string(name) + ": " + failure.what()); }
    };
    run("release validated plan", validatesThenReleasesOnlyAfterGrant);
    run("full plan with shift", fullPlanShiftsWithoutAskingAgain);
    run("later obstruction identifies the failed action after stopping", [] { laterObstructionIdentifiesTheFailedActionAfterStopping(false); });
    run("rejected route links the superseding measured stop to the original conflict", [] { laterObstructionIdentifiesTheFailedActionAfterStopping(true); });
    run("rejected route preserves both observations in the log reserve", [] { laterObstructionIdentifiesTheFailedActionAfterStopping(true, true); });
    run("first direction rechecks the full route against the newest observation", firstDirectionNeedsTheLatestWholeRouteCheck);
    run("stage with left deviation", [] { stageUsesMeasuredArrival(-1); });
    run("stage with right deviation", [] { stageUsesMeasuredArrival(1); });
    run("bounded unknown space leaves a safe stage available", boundedUnknownLeavesTheStageAvailable);
    run("reject blocked prefix", rejectedPrefixIsNeverDriven);
    run("three attempts with unresolved conflict", repeatedRejectionStopsOneAttempt);
    run("authorization revoked while replanning", [] { changesDuringModelWait(false); });
    run("acceptance while replanning", [] { changesDuringModelWait(true); });
    run("unrecognized final stop replans with measured feedback", [] {
        missedRecognitionReplansFromMeasuredStop(RecognitionOutcome::hold);
    });
    run("acceptance preempts final stop replanning", [] {
        missedRecognitionReplansFromMeasuredStop(RecognitionOutcome::accepted);
    });
    run("one measured parking correction may move without earning success", [] {
        missedRecognitionReplansFromMeasuredStop(RecognitionOutcome::corrected);
    });
    run("long and staged corrections exhaust the original recovery limit without motion", [] {
        missedRecognitionReplansFromMeasuredStop(RecognitionOutcome::noProgress);
    });
    run("recognition constraint persists after a failed recovery plan", [] {
        missedRecognitionReplansFromMeasuredStop(RecognitionOutcome::retryAfterRejection);
    });
    run("model wait exhausts the attempt budget", modelWaitExpiresWithinOriginalAttempt);
    run("obstacle hold and display countdown", obstacleNoticeUsesFreshObservationAndActualDisplay);
    run("settled obstruction replans without bypassing the displayed countdown", [] { settledObstructionReplansWithinTheSameHold(false); });
    run("obstruction during the initial gear shift has no measured stop", [] { settledObstructionReplansWithinTheSameHold(true); });
    auto adjacent = plan();
    adjacent.replace(adjacent.find("[755,60]"), 8, "[300,250]");
    rejectReply(adjacent, "TARGET_CHANGED");
    rejectReply(completed("stop"));
    rejectReply(completed("more_views"), "ASTRA_LEGACY");
    rejectReply(moreViews(1), "ASTRA_VIEW_UNAVAILABLE");
    requestMoreViews();
    run("requested view recovers the same bay under the grant", [] { requestedViewMustRecoverTheLockedBay(true); });
    run("requested view cannot replace the granted bay", [] { requestedViewMustRecoverTheLockedBay(false); });
    run("a late view cannot renew the granted bay", [] { requestedViewMustRecoverTheLockedBay(true, true); });
    seekCalibratedViewBeforeSending();
    calibratedGroundExcludesOtherViews();
    recheckReplyAgainstNewPixels();
    rejectReply("data: {}");
    rejectReply("");
    auto obstacle = plan();
    obstacle.replace(obstacle.find("[]"), 2, "[[100,200,50,50]]");
    rejectReply(obstacle, "ASTRA_EVIDENCE");
    auto unknown = plan();
    unknown.replace(unknown.rfind("[]"), 2, "[[100,200,50,50]]");
    rejectReply(unknown, "ASTRA_EVIDENCE");
    auto maskedRequest = [](int brightness) {
        Lyon yard;
        yard.scene.groundMask.setTo(255);
        yard.image(cv::Rect(1520, 30, 390, 950)).setTo(cv::Scalar::all(brightness));
        std::string sent;
        {
            ParkingSession session(yard.log, [&](std::string request) {
                sent = std::move(request);
                return completed("stop");
            });
            eventually([&] { return yard.tick(session).status.phase == Phase::rejected; });
        }
        CHECK(!sent.empty());
        auto body = JsonObject::Parse(winrt::to_hstring(sent));
        CHECK(!body.GetNamedBoolean(L"store") && body.GetNamedBoolean(L"stream"));
        auto content = body.GetNamedArray(L"input").GetObjectAt(0).GetNamedArray(L"content");
        auto prompt = winrt::to_string(content.GetObjectAt(0).GetNamedString(L"text"));
        CHECK(prompt.find('\n') != prompt.npos);
        auto input = JsonObject::Parse(winrt::to_hstring(prompt.substr(prompt.find('\n') + 1)));
        CHECK(input.Size() == 23 && input.GetNamedNumber(L"target_id") == 1 &&
              input.GetNamedNumber(L"remaining_s") > 0 && !input.HasKey(L"job") &&
              !input.HasKey(L"captured") && !input.HasKey(L"observation") && !input.HasKey(L"instance"));
        return winrt::to_string(content.GetObjectAt(1).GetNamedString(L"image_url"));
    };
    CHECK(maskedRequest(10) == maskedRequest(250));
    Lyon site;
    ParkingSession offline(site.log);
    auto refused = site.tick(offline);
    CHECK(refused.status.phase == Phase::rejected && refused.brake == 1 && !refused.direction);
    Lyon yard;
    std::atomic<bool> release{}, called{};
    ParkingSession cloud(yard.log, [&](std::string payload) {
        called = payload.find("data:image/jpeg;base64,") != payload.npos && payload.find("articulation_rad") != payload.npos &&
            payload.find("lyon") == payload.npos && payload.find("job_id") == payload.npos;
        eventually([&] { return release.load(); });
        return plan();
    });
    auto wait = yard.tick(cloud);
    yard.tick(cloud);
    release = true;
    CHECK(wait.brake == 1 && !wait.direction && wait.status.phase != Phase::ready);
    eventually([&] {
        auto c = yard.tick(cloud);
        CHECK(!c.direction && c.brake == 1 && c.status.phase != Phase::rejected);
        return called && c.status.phase == Phase::ready;
    });
    eventually([&] { return yard.recorded.load(); });
    CHECK(!yard.chosen && !yard.leaked && yard.sourceSaved);
} catch (const std::exception& error) {
    std::cerr << error.what();
    return 1;
}
