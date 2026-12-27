#include "check.hpp"
#include "fixed_trailer.hpp"
#include "arc_fixture.hpp"
#include "parking.hpp"
#include "decode.hpp"
#include "evidence.hpp"

using namespace dp;

struct Lyon {
    Observation obs{};
    Scene scene{};
    cv::Mat image{cv::Size(1920, 1080), CV_8UC3, cv::Scalar(50, 80, 100)};
    Message request{.instance = 42, .attempt = monoUs()};
    Id observation{};
    Source source{18, 42, "core"};
    std::atomic<bool> recorded{}, chosen{}, leaked{}, unknownUsage{}, sourceSaved{};
    Log log{[this](std::string_view line) {
        if (line.find("private explanation") != line.npos || line.find("base64") != line.npos) leaked = true;
        if (line.find(R"("event":"observation")") != line.npos &&
            line.find(R"("axle_model":1)") != line.npos) sourceSaved = true;
        if (line.find("astra.review") != line.npos || line.find("astra.route") != line.npos) {
            JsonApartment apartment;
            auto row = decode(line, "18");
            auto& fields = row.observation.fields;
            if (row.reason == "ASTRA_UNAVAILABLE" &&
                fields.find(R"("input_tokens":null)") != fields.npos &&
                fields.find(R"("output_tokens":null)") != fields.npos &&
                fields.find(R"("suggestion":null)") != fields.npos) unknownUsage = true;
            if (row.attempt == request.attempt && row.event == "astra.review" &&
                fields.find(R"("input_tokens":803)") != fields.npos && fields.find("gpt-6.3-astra") != fields.npos)
                recorded = true;
            if (row.event == "astra.route" && fields.find(R"("first_direction":1)") != fields.npos &&
                fields.find(R"("adopted":true)") != fields.npos) chosen = true;
        }
        return true;
    }, source};

    Lyon() {
        auto& t = obs.sample;
        t.available = (1 << channelCount) - 1;
        t.paused = 0;
        t.connected = t.rearKnown = 1;
        t.job = 1;
        t.serviceBrake = 1;
        t.city = {"lyon"};
        t.company = {"tradeaux"};
        t.geometry.build = {"1.62.0.65535"};
        fixedTrailer(t.geometry);
        t.geometry.config.steerable = 48;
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
        scene.rig = {{14.6, 0, 0}, {8, 0, 0}, 0};
        scene.yard = {{}, 45, 32};
    }
    Command tick(ParkingSession& session, unsigned alternate = 0) {
        ++request.seq;
        if (!observation) session.update(request);
        auto now = obs.sample.captured = monoUs();
        obs.rig = scene.rig;
        ObservationData data{evidence(observation + 1, obs, Frame{now, image}, scene), {}};
        session.observe(request.attempt, ++observation, obs, Frame{now, image}, scene,
            Response{1, {-.6, -.3, 0., .3, .6}, .175}, 1, data, {}, "INVALID_PROFILE", false, alternate);
        return session.update(request);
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
    CHECK(calls == 1);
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
    CHECK(calls == 1);
    CHECK(yard.tick(session, 2).status.phase == Phase::switching);
    CHECK(calls == 1);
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
        L"previous.shortfall_m,previous.required_m,previous.available_m,previous.missing";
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
    rejectReply(plan(), "ASTRA_UNVERIFIED");
    auto adjacent = plan();
    adjacent.replace(adjacent.find("[755,60]"), 8, "[300,250]");
    rejectReply(adjacent, "TARGET_CHANGED");
    rejectReply(completed("stop"));
    rejectReply(completed("more_views"), "ASTRA_LEGACY");
    rejectReply(moreViews(1), "ASTRA_VIEW_UNAVAILABLE");
    requestMoreViews();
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
    release = true;
    CHECK(wait.brake == 1 && !wait.direction && wait.status.phase != Phase::ready);
    eventually([&] {
        auto c = yard.tick(cloud);
        CHECK(!c.direction && c.brake == 1 && c.status.phase != Phase::ready);
        return called && c.status.phase == Phase::rejected;
    });
    eventually([&] { return yard.recorded.load(); });
    CHECK(!yard.chosen && !yard.leaked && yard.sourceSaved);
} catch (const std::exception& error) {
    std::cerr << error.what();
    return 1;
}
