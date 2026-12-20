#pragma once
#include "profile.hpp"
#include "evidence.hpp"
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#ifdef DOCKPILOT_FAKE_CAPTURE
#include "parking_signals.hpp"
#endif

namespace dp {
inline WorldModel loadWorld(Origin origin, const fs::path& folder) {
    std::ifstream input(folder / "world.txt");
    return input ? WorldModel(input, origin) : WorldModel{};
}

inline fs::path checkedRecordingPath(fs::path path) {
    DWORD attributes = GetFileAttributesW(path.c_str());
    if (attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_REPARSE_POINT))
        throw std::invalid_argument("redirected recording");
    return path;
}

inline fs::path recordingsRoot() {
    return checkedRecordingPath(checkedRecordingPath(dataRoot()) / "recordings");
}

inline fs::path recordingPath(std::string_view recording) {
    if (!digits(recording)) throw std::invalid_argument("invalid recording");
    return checkedRecordingPath(recordingsRoot() / (std::string(recording) + ".dpr"));
}

// Local x64 debug format. Version and record size must match before decoding.
struct Header {
    static constexpr uint32_t legacyVersion = 0x31525044;
    static constexpr uint32_t catalogVersion = 0x32525044;
    static constexpr uint32_t continuedVersion = 0x33525044;
    static constexpr uint32_t contextVersion = 0x34525044;
    static constexpr uint32_t attemptVersion = 0x35525044;
    uint32_t version = contextVersion, stride = sizeof(Telemetry);
    Origin origin;
};

struct RecordingAttempt {
    Id run{}, attempt{};
    bool operator==(const RecordingAttempt&) const = default;
};

inline constexpr std::array<std::string_view, 4> promptCodes{"none", "acceptance", "detach", "skip"};
struct Original {
    uint32_t candidates, accepted, located, view;
    uint32_t prompt, inspected;
    Marker marker;
    double score;
};

class Recording {
    std::ofstream output;
public:
    Recording(Id recording, Origin origin, Id world = 0, Id previousObservation = 0, RecordingAttempt owner = {}) {
        auto path = recordingPath(std::to_string(recording));
        fs::create_directories(path.parent_path());
        if (fs::exists(path)) throw std::runtime_error("recording already exists");
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path, std::ios::binary, _SH_DENYWR);
        Header header{.origin = origin};
        if (owner.attempt) header.version = Header::attemptVersion;
        output.write(reinterpret_cast<const char*>(&header), sizeof(header));
        if (owner.attempt) output.write(reinterpret_cast<const char*>(&owner), sizeof(owner));
        output.write(reinterpret_cast<const char*>(&world), sizeof(world));
        output.write(reinterpret_cast<const char*>(&previousObservation), sizeof(previousObservation));
    }
    void append(const std::deque<Telemetry>& samples, Id now, const Frame& frame, const Observation& obs,
                Id commandWindowUs = 0) {
        Id count = samples.size();
        output.write(reinterpret_cast<const char*>(&commandWindowUs), sizeof(commandWindowUs));
        output.write(reinterpret_cast<const char*>(&now), sizeof(now));
        output.write(reinterpret_cast<const char*>(&count), sizeof(count));
        for (const auto& t : samples) output.write(reinterpret_cast<const char*>(&t), sizeof(t));
        Original original{obs.candidates, obs.accepted, obs.marker.has_value(), obs.view,
                          static_cast<uint32_t>(std::ranges::find(promptCodes, obs.prompt) - promptCodes.begin()),
                          obs.inspected, obs.marker.value_or(Marker{}), obs.score};
        output.write(reinterpret_cast<const char*>(&original), sizeof(original));
        std::vector<unsigned char> png;
        if (!frame.image.empty() && !cv::imencode(".png", frame.image, png, {cv::IMWRITE_PNG_COMPRESSION, 1}))
            throw std::runtime_error("frame encoding failed");
        Id bytes = png.size();
        output.write(reinterpret_cast<const char*>(&frame.captured), sizeof(frame.captured));
        output.write(reinterpret_cast<const char*>(&bytes), sizeof(bytes));
        if (bytes) output.write(reinterpret_cast<const char*>(png.data()), bytes);
#ifdef DOCKPILOT_FAKE_CAPTURE
        ImageSignal slowDisk{GetCurrentProcessId(), L"slow-disk"};
        eventually([&] { return !slowDisk.visible(); });
#endif
        output.flush();
    }
};

template<typename T>
T readRecord(std::istream& input) {
    static_assert(std::is_trivially_copyable_v<T>);
    T value{};
    input.read(reinterpret_cast<char*>(&value), sizeof(value));
    return value;
}

inline std::string destination(const auto& code) {
    std::string id(code.begin(), std::find(code.begin(), code.end(), '\0'));
    if (id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.") != id.npos)
        throw std::invalid_argument("bad destination");
    return id;
}

inline void extractFrame(std::string_view recording, Id id, const std::vector<unsigned char>& png) {
    auto path = std::format("{}-{}.png", recording, id);
    Handle output(CreateFileA(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr));
    DWORD written{};
    if (!output || !WriteFile(output.value, png.data(), static_cast<DWORD>(png.size()), &written, nullptr)
        || written != png.size()) throw std::runtime_error("cannot save frame");
}

using DecisionReview = std::function<std::string(Id, const Observation&, const Frame&, const Scene&)>;

inline void replay(std::string_view recording, std::ostream& out, Id selected = 0,
                   void (*precompute)(const fs::path&, const Scene&) = nullptr,
                   DecisionReview (*decisions)(RecordingAttempt, Id, const fs::path&) = nullptr) {
    const Id extract = precompute ? 0 : selected;
    std::ifstream input(recordingPath(recording), std::ios::binary, _SH_DENYWR);
    input.exceptions(std::ios::badbit | std::ios::failbit);
    auto header = readRecord<Header>(input);
    // M2 records end before rig geometry. Leave any appended fields unknown.
    constexpr uint32_t m2Stride = 296;
    static_assert(sizeof(Telemetry) >= m2Stride);
    Id recordedWorld{}, previousObservation{};
    std::string identity;
    RecordingAttempt owner;
    if (header.version == Header::attemptVersion) {
        owner = readRecord<RecordingAttempt>(input);
        if (!owner.run || !owner.attempt) throw std::invalid_argument("missing attempt");
        identity = std::format(R"(,"run_id":"{}","attempt_id":{})", owner.run, owner.attempt);
    }
    const bool context = header.version == Header::contextVersion || header.version == Header::attemptVersion;
    if (context || header.version == Header::catalogVersion || header.version == Header::continuedVersion) {
        recordedWorld = readRecord<Id>(input);
        if (context || header.version == Header::continuedVersion) previousObservation = readRecord<Id>(input);
        if ((!context && !recordedWorld && !previousObservation) || header.stride != sizeof(Telemetry))
            throw std::invalid_argument("bad recording header");
    } else if (header.version != Header::legacyVersion || (header.stride != sizeof(Telemetry) && header.stride != m2Stride))
        throw std::invalid_argument("wrong recording version");
    auto folder = recordedWorld ? calibrationRoot() / std::to_string(recordedWorld) : dataRoot() / "profile";
    auto calibration = extract ? Calibration{} : loadCalibration(folder);
    if ((precompute || decisions) && (calibration.origin.x != header.origin.x || calibration.origin.z != header.origin.z))
        throw std::invalid_argument("recorded origin mismatch");
    DecisionReview review;
    if (decisions) review = decisions(owner, std::stoull(std::string(recording)), folder);
    Observer observer(header.origin, std::move(calibration.profile));
    auto world = extract ? WorldModel{} : loadWorld(header.origin, folder);
    Id id = previousObservation;
    while (input.peek() != EOF) {
        if (id >= 9007199254740991ULL) throw std::invalid_argument("invalid observation id");
        ++id;
        const Id commandWindowUs = context ? readRecord<Id>(input) : 0;
        if (commandWindowUs && commandWindowUs != Command::lifetimeUs)
            throw std::invalid_argument("bad command window");
        Id now = readRecord<Id>(input);
        auto count = readRecord<Id>(input);
        if (count > 64) throw std::invalid_argument("bad sample count");
        while (count--) {
            Telemetry sample{};
            input.read(reinterpret_cast<char*>(&sample), header.stride);
            observer.push(sample);
        }
        auto original = readRecord<Original>(input);
        Frame frame{readRecord<Id>(input)};
        Id bytes = readRecord<Id>(input);
        if (bytes > 64 * segmentBytes) throw std::invalid_argument("bad frame size");
        if (extract && id != extract) {
            input.seekg(bytes, std::ios::cur);
            continue;
        }
        if (bytes) {
            std::vector<unsigned char> png(bytes);
            input.read(reinterpret_cast<char*>(png.data()), bytes);
            frame.image = cv::imdecode(png, cv::IMREAD_COLOR);
            if (frame.image.empty()) throw std::invalid_argument("bad frame");
            if (extract) return extractFrame(recording, id, png);
        }
        if (extract) throw std::invalid_argument("no frame");
        auto obs = observer.observe(frame, now);
        auto scene = world.observe(obs, frame, double(commandWindowUs) / 1e6);
        if (recordedWorld && scene.version && recordedWorld != scene.version)
            throw std::invalid_argument("recorded depot mismatch");
        if (precompute) {
            if (id == selected) return precompute(folder, scene);
            continue;
        }
        auto& t = obs.sample;
        auto raw = [&](Channel c, const Placement& p) {
            return t.has(c) ? std::format("[{},{},{},{}]", p.x, p.height, p.z, p.turns) : std::string("null");
        };
        out << std::format(
            R"({{"recording_id":"{}"{},"sim_time":{},"destination_city":"{}","destination_company":"{}")"
            R"(,"truck_model":"{}","trailer_model":"{}","game_build":"{}")"
            R"(,"original_accepted":{},"original_prompt":"{}","original_candidates":{},"original_view":{},"original_score":{}{})"
            R"(,"origin_x":{},"origin_z":{},"rear_z":{},"truck_sdk":{},"trailer_sdk":{}{}}})" "\n",
            recording, identity, t.captured ? std::to_string(t.sim) : "null", destination(t.city), destination(t.company),
            destination(t.geometry.truck), destination(t.geometry.trailer), destination(t.geometry.build),
            !!original.accepted, promptCodes.at(original.prompt),
            original.inspected ? std::to_string(original.candidates) : "null",
            original.view ? std::to_string(original.view) : "null",
            original.candidates ? std::format("{}", original.score) : "null",
            original.located ? std::format(
                R"(,"original_marker_x_px":{},"original_marker_y_px":{},"original_marker_rad":{})",
                original.marker.x, original.marker.y, original.marker.angle) : "",
            header.origin.x, header.origin.z, t.rearKnown ? std::format("{}", t.rearZ) : "null",
            raw(truckPose, t.truck), raw(trailerPose, t.trailer),
            evidence(id, obs, frame, scene) + (review ? review(id, obs, frame, scene) : ""));
    }
    if (id == previousObservation || selected) throw std::invalid_argument("missing observation");
}
}
