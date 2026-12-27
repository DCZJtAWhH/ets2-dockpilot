#include "recording.hpp"
#include "decode.hpp"
#include "parking.hpp"
#include "survey.hpp"
#include "calibration.hpp"
#include <iostream>
#include <map>

namespace {
using namespace dp;

using winrt::Windows::Data::Json::JsonValueType;

JsonObject readSurvey(const fs::path& path) {
    std::ifstream stream(path);
    std::string text{std::istreambuf_iterator<char>(stream), {}};
    return JsonObject::Parse(winrt::to_hstring(text));
}

void calibrate(std::string_view recording, const fs::path& path, const fs::path& model) {
    JsonApartment apartment;
    auto config = readSurvey(path);
    auto field = [&](const wchar_t* key) { return winrt::to_string(config.GetNamedString(key)); };
    auto rig = config.GetNamedObject(L"steerable_rig");
    auto reference = config.GetNamedObject(L"manual_stop");
    auto wheels = rig.GetNamedArray(L"wheel_z_m");
    RigSurvey survey{number(rig, L"version"), {config.GetNamedNumber(L"origin_x"), config.GetNamedNumber(L"origin_z")},
                     field(L"build"), field(L"city"), field(L"company"), field(L"truck"), field(L"trailer"),
                     reference.GetNamedNumber(L"wheelbase_m"), reference.GetNamedNumber(L"hitch_m"),
                     {rig.GetNamedNumber(L"hook_z_m"), {wheels.GetNumberAt(0), wheels.GetNumberAt(1), wheels.GetNumberAt(2)},
                      rig.GetNamedNumber(L"half_track_m"), rig.GetNamedNumber(L"geometry_tolerance_m")}};
    if (wheels.Size() != 3 || !survey.version || !survey.layout.valid() || survey.wheelbase <= 0 ||
        std::abs(survey.hitch) >= survey.wheelbase || survey.build.empty() || survey.city.empty() ||
        survey.company.empty() || survey.truck.empty() || survey.trailer.empty())
        throw std::invalid_argument("invalid rig survey");
    CalibrationRun run;
    if (!model.empty()) {
        std::ifstream input(model);
        run.world = WorldModel(input, survey.origin);
    }
    replay(recording, std::cout, 0, nullptr, nullptr, {}, {.sample = [&](Id id, const Telemetry& t, std::string_view owner) {
        run.write(std::cout, recording, id, survey, t, owner);
    }, .modelVersion = run.world.worldVersion()});
    run.finish(std::cout, recording);
}

void reviewSurvey(std::string_view recording, const fs::path& path) {
    JsonApartment apartment;
    auto config = readSurvey(path);
    auto field = [&](const wchar_t* key) { return winrt::to_string(config.GetNamedString(key)); };
    auto source = field(L"reference_recording");
    Origin origin{config.GetNamedNumber(L"origin_x"), config.GetNamedNumber(L"origin_z")};
    auto city = field(L"city"), company = field(L"company"), build = field(L"build");
    auto truck = field(L"truck"), trailer = field(L"trailer");
    auto compatible = [&](const Telemetry& t, const Frame& f, cv::Size window) {
        return window == cv::Size(3840, 2160) && (f.image.size() == cv::Size(1920, 1080) || f.image.size() == window) &&
            destination(t.city) == city && destination(t.company) == company && destination(t.geometry.build) == build &&
            destination(t.geometry.truck) == truck && destination(t.geometry.trailer) == trailer;
    };
    auto load = [&](const wchar_t* name) {
        auto spec = config.GetNamedObject(L"templates").GetNamedArray(name);
        auto value = [&](unsigned i) {
            double n = spec.GetNumberAt(i);
            if (!counter(n) || n > 2147483647) throw std::invalid_argument("invalid survey reference");
            return static_cast<int>(n);
        };
        if (spec.Size() != 5 || !value(0)) throw std::invalid_argument("missing survey reference");
        cv::Rect area(value(1), value(2), value(3), value(4));
        if (area.width <= 0 || area.height <= 0 || area.x > 1920 - area.width || area.y > 1080 - area.height)
            throw std::invalid_argument("invalid survey crop");
        Patch patch;
        replay(source, std::cout, value(0), nullptr, nullptr, [&](Id, const Observation& obs, const Frame& f, cv::Size size) {
            if (!compatible(obs.sample, f, size)) throw std::invalid_argument("incompatible survey reference");
            patch = {area.tl(), survey::normalized(f.image)(area).clone()};
            cv::Scalar mean, deviation;
            cv::meanStdDev(patch.image, mean, deviation);
            if (cv::norm(deviation) < 12) throw std::invalid_argument("blank survey crop");
            return std::string{};
        });
        return patch;
    };
    survey::Templates patches{load(L"unload"), load(L"engine"), load(L"shutdown"), load(L"skip"), load(L"cab")};
    survey::Sequence sequence;
    replay(recording, std::cout, 0, nullptr, nullptr, [&](Id, const Observation& obs, const Frame& f, cv::Size size) {
        if (f.image.empty()) {
            sequence.update(obs, 0, {}, {});
            return std::string{};
        }
        if (!compatible(obs.sample, f, size)) {
            sequence = {};
            return std::string(R"(,"survey":null)");
        }
        auto image = survey::normalized(f.image);
        auto prompt = patches.prompt(image);
        auto detection = survey::detect(image, survey::correlation(image, patches.cab) >= 0.95);
        auto side = detection.verdict().status == "ambiguous" ? "ambiguous" : detection.side;
        auto onset = sequence.update(obs, f.captured, side, prompt);
        auto fields = survey::pixels(detection);
        if (obs.rig) {
            auto p = local(obs.sample.trailer, origin);
            fields += std::format(R"(,"trailer_sdk_local_m_rad":[{},{},{}])", p.x, p.y, p.angle);
        }
        return std::format(R"(,"survey":{{"outlines":{},"side":"{}","prompt":"{}","acceptance_onset_us":{}{}}})",
            detection.limited ? "null" : std::to_string(detection.count), side, prompt,
            onset ? std::to_string(onset) : "null", fields);
    });
}

std::optional<Id> loggedId(const JsonObject& data, const wchar_t* key) {
    if (!data.HasKey(key) || data.GetNamedValue(key).ValueType() == JsonValueType::Null) return {};
    return number(data, key);
}

bool initialPlan(const JsonObject& data) {
    if (data.GetNamedNumber(L"direction") || loggedId(data, L"plan_id") != 1 ||
        loggedId(data, L"segment") != 0) return false;
    // A direction change can also hold the brake on plan 1, but starts a later segment.
    for (auto key : {L"progress_m", L"reference_mps", L"reference_steer_rad", L"reference_articulation_rad",
                     L"reference_truck_x_m", L"reference_truck_y_m", L"reference_truck_rad",
                     L"reference_trailer_x_m", L"reference_trailer_y_m", L"reference_trailer_rad",
                     L"lateral_m", L"heading_rad", L"articulation_error_rad", L"overshoot_m",
                     L"saturated", L"saturation_us"})
        if (!data.HasKey(key) || data.GetNamedValue(key).ValueType() != JsonValueType::Null) return false;
    return true;
}

struct LoggedDecision {
    Row seen{}, original{};
    Id command{};
    double ageUs{}, length{};
    bool preferPull{};

    void add(Row row, const JsonObject& data) {
        auto& event = row.event == "observation" ? seen : original;
        if (event.seq) throw std::invalid_argument("duplicate decision evidence");
        event = std::move(row);
        if (event.event == "observation" || data.GetNamedBoolean(L"stop", true)) return;
        if (event.reason.empty()) {
            if (!initialPlan(data)) return;
            length = data.GetNamedNumber(L"path_m");
            if (data.HasKey(L"prefer_pull")) preferPull = data.GetNamedBoolean(L"prefer_pull");
        } else if (event.reason != "BLOCKED") return;
        command = number(data, L"command_id");
        ageUs = data.GetNamedNumber(L"age_us");
    }

    bool authorized(const Row& grant, const Row& revoke) const {
        return command && original.authorization == grant.authorization &&
            original.instance == std::to_string(grant.connection.peer) && seen.instance == original.instance &&
            seen.seq < original.seq && seen.mono <= original.mono && original.mono < revoke.mono &&
            seen.captured >= grant.attempt && seen.frame >= grant.mono && seen.frame <= seen.mono;
    }

    bool matches(Id recording, const Observation& obs, const Frame& frame, const Scene& scene) const {
        const auto& t = obs.sample;
        return seen.observation.recording == recording && seen.frame == frame.captured && seen.frame >= t.captured &&
            seen.captured == t.captured && original.captured == t.captured &&
            original.mono - t.captured < Command::lifetimeUs && std::round(ageUs) >= obs.age &&
            std::round(ageUs) <= original.mono - t.captured && t.job && seen.target.job == t.job &&
            scene.targetId && seen.target.bay == scene.targetId && seen.target.world == scene.version &&
            original.target.bay == scene.targetId && original.target.world == scene.version &&
            (scene.reason == "clear" || scene.reason == "blocked") && obs.prompt == "none";
    }
};

constexpr auto unknown = R"(,"decision":"unknown","authorization":"unknown","countdown":"unknown")";

std::string unknownDecision(Id, const Observation&, const Frame&, const Scene&) {
    return unknown;
}

DecisionReview decisions(RecordingAttempt owner, Id recording, const fs::path& folder) try {
    if (!owner.attempt) return unknownDecision;
    JsonApartment apartment;
    auto run = std::to_string(owner.run);
    Row grant{}, revoke{};
    std::map<Id, LoggedDecision> entries;
    for (const auto& segment : segments()) {
        if (segment.path.parent_path().filename().string() != run) continue;
        std::ifstream input(segment.path);
        std::string line;
        while (std::getline(input, line)) {
            auto row = decode(line, run);
            if (row.attempt != owner.attempt) continue;
            if (row.process == "plugin") {
                if (row.event != "authorization.granted" && row.event != "authorization.revoked") continue;
                auto& event = row.event == "authorization.granted" ? grant : revoke;
                if (event.seq) return unknownDecision;
                event = std::move(row);
                continue;
            }
            if (row.event != "maneuver" && row.event != "observation") continue;
            auto data = JsonObject::Parse(winrt::to_hstring(line)).GetNamedObject(L"data");
            entries[number(data, L"observation_id")].add(std::move(row), data);
        }
        if (!input.eof()) throw std::runtime_error("cannot read log");
    }
    if (grant.authorization != owner.attempt || revoke.authorization != owner.attempt ||
        !grant.connection.peer || grant.seq >= revoke.seq || grant.mono < owner.attempt ||
        grant.instance != revoke.instance || grant.connection.peer != revoke.connection.peer)
        return unknownDecision;

    return [=, entries = std::move(entries), response = parkingProfile(folder)]
           (Id id, const Observation& obs, const Frame& frame, const Scene& scene) -> std::string {
        auto found = entries.find(id);
        if (found == entries.end() || !response || !response->validFor(scene)) return unknown;
        const auto& entry = found->second;
        if (!entry.authorized(grant, revoke) || !entry.matches(recording, obs, frame, scene)) return unknown;
        // Logs are sparse. Never carry a route or countdown across unobserved decisions.
        const auto& t = obs.sample;
        const auto preference = entry.preferPull ? Strategy::pullForward : Strategy::reverse;
        auto d = Maneuver(*response, {}, preference).next(grant.connection.peer, grant.authorization, entry.command, t, scene,
                                          entry.ageUs / 1e6, {}, scene.reason == "blocked" ? t.captured : 0);
        if (d.command.stop) return unknown;
        auto comparison = std::format(R"(,"original_command_id":{},"original_reason_code":"{}")"
                                      R"(,"countdown":"unknown","authorization":"recorded")",
                                      entry.command, entry.original.reason);
        if (std::string_view(d.reason) == "BLOCKED")
            return comparison + R"(,"decision":"waiting","reason_code":"BLOCKED")";
        if (!d.plan || !d.search.length || entry.original.reason == "BLOCKED") return unknown;
        return comparison + std::format(R"(,"decision":"planning","plan_id":{},"path_m":{},"original_path_m":{},"prefer_pull":{})",
                                        d.plan, d.search.length, entry.length, d.preferPull);
    };
} catch (const winrt::hresult_error&) {
    return unknownDecision;
} catch (const std::invalid_argument&) {
    return unknownDecision;
}
}

static void precompute(const dp::fs::path& folder, const dp::Scene& scene) {
    if (scene.reason != "clear" || scene.matches != 1)
        throw std::invalid_argument(std::format("target unavailable ({})", scene.reason));
    dp::Search search;
    std::ostringstream data;
    if (!search.save(scene, data)) throw std::runtime_error("cannot prepare target");
    const auto path = folder / (std::to_string(scene.targetId) + ".dps");
    const auto temp = folder / std::format("{}.{}.tmp", scene.targetId, GetCurrentProcessId());
    const auto bytes = data.view();
    DWORD written{};
    bool saved{};
    {
        dp::Handle file(CreateFileW(temp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr));
        if (!file) throw std::runtime_error("cannot create temporary cache");
        saved = WriteFile(file.value, bytes.data(), static_cast<DWORD>(bytes.size()), &written, nullptr)
             && written == bytes.size();
    }
    try {
        std::ifstream input(temp, std::ios::binary);
        if (!saved || !search.load(scene, input)) throw std::runtime_error("cannot verify cache");
        input.close();
        if (!MoveFileW(temp.c_str(), path.c_str()))
            throw std::runtime_error("cannot publish cache (check existing file and permissions)");
    } catch (...) {
        DeleteFileW(temp.c_str());
        throw;
    }
}

static std::vector<dp::Id> attemptRecordings(dp::RecordingAttempt owner) {
    std::vector<dp::Id> ids;
    for (const auto& file : dp::fs::directory_iterator(dp::recordingsRoot())) {
        if (file.path().extension() != ".dpr" || file.is_symlink() || !file.is_regular_file()) continue;
        auto name = file.path().stem().string();
        if (!dp::digits(name) || name.size() > 19 || name.front() == '0') continue;
        std::ifstream input(dp::recordingPath(name), std::ios::binary);
        auto header = dp::readRecord<dp::Header>(input);
        if (!input || !header.attempt() || !header.validLayout()) continue;
        auto key = dp::readRecord<dp::RecordingAttempt>(input);
        if (input && key == owner) ids.push_back(std::stoull(name));
    }
    std::ranges::sort(ids);
    return ids;
}

int main(int argc, char** argv) try {
    std::string_view action = argc > 1 ? argv[1] : "";
    if (action == "yard" && argc == 4 && dp::digits(argv[2]) && *argv[3]) {
        dp::replay(argv[2], std::cout, 0, nullptr, nullptr, {}, {.yard = argv[3], .segment = dp::YardReview{}});
        return std::cout ? 0 : 1;
    }
    if (action == "calibrate" && (argc == 4 || argc == 5) && dp::digits(argv[2])) {
        calibrate(argv[2], argv[3], argc == 5 ? argv[4] : "");
        return std::cout ? 0 : 1;
    }
    if (action == "survey" && argc == 4 && dp::digits(argv[2])) {
        reviewSurvey(argv[2], argv[3]);
        return std::cout ? 0 : 1;
    }
    if (argc == 4 && (action == "replay-attempt" || action == "clear-attempt") &&
        dp::digits(argv[2]) && dp::digits(argv[3])) {
        dp::RecordingAttempt owner{std::stoull(argv[2]), std::stoull(argv[3])};
        if (!owner.run || !owner.attempt) return 2;
        auto ids = attemptRecordings(owner);
        if (ids.empty()) throw std::invalid_argument("no attempt recordings");
        for (auto id : ids) {
            auto recording = std::to_string(id);
            if (action == "replay-attempt") dp::replay(recording, std::cout);
            else if (!DeleteFileW(dp::recordingPath(recording).c_str())) return 1;
        }
        return std::cout ? 0 : 1;
    }
    if (argc == 4 && (action == "frame" || action == "precompute") && dp::digits(argv[2]) && dp::digits(argv[3])) {
        auto observation = std::stoull(argv[3]);
        if (!observation) return 2;
        dp::replay(argv[2], std::cout, observation, action == "precompute" ? precompute : nullptr);
        return 0;
    }
    if (argc == 3 && dp::digits(argv[2])) {
        if (action == "clear") return DeleteFileW(dp::recordingPath(argv[2]).c_str()) ? 0 : 1;
        if (action == "replay" || action == "decisions") {
            dp::replay(argv[2], std::cout, 0, nullptr, action == "decisions" ? decisions : nullptr);
            return std::cout ? 0 : 1;
        }
    }
    std::cerr << "Usage: dockpilot-replay replay RECORDING | decisions RECORDING | frame RECORDING OBSERVATION | "
                 "survey RECORDING PROFILE.json | calibrate RECORDING PROFILE.json [world.txt] | "
                 "yard RECORDING DIRECTORY | precompute RECORDING OBSERVATION | clear RECORDING | "
                 "replay-attempt RUN ATTEMPT | clear-attempt RUN ATTEMPT\n";
    return 2;
} catch (const std::exception& error) {
    if (argc > 1 && std::string_view(argv[1]) == "survey")
        std::cerr << "Survey failed: " << error.what() << '\n';
    else if (argc > 1 && std::string_view(argv[1]) == "precompute")
        std::cerr << "Precompute failed: " << error.what() << '\n';
    else
        std::cerr << "Recording unavailable, incomplete or incompatible\n";
    return 1;
} catch (...) {
    std::cerr << "Recording unavailable, incomplete or incompatible\n";
    return 1;
}
