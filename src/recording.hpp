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
    static constexpr uint32_t oldContext = 0x34525044;
    static constexpr uint32_t oldAttempt = 0x35525044;
    static constexpr uint32_t oldCompact = 0x36525044;
    static constexpr uint32_t staticContext = 0x37525044;
    static constexpr uint32_t staticAttempt = 0x38525044;
    static constexpr uint32_t staticCompact = 0x39525044;
    static constexpr uint32_t contextVersion = 0x41525044; // DPRA
    static constexpr uint32_t attemptVersion = 0x42525044;
    static constexpr uint32_t compactVersion = 0x43525044;
    uint32_t version = contextVersion, stride = sizeof(Telemetry);
    Origin origin;

    bool attempt() const { return version == attemptVersion || version == staticAttempt || version == oldAttempt; }
    bool compact() const { return version == compactVersion || version == staticCompact || version == oldCompact; }
    bool validLayout() const {
        switch (version) {
        case contextVersion: case attemptVersion: case compactVersion:
            return stride == sizeof(Telemetry);
        case staticContext: case staticAttempt: case staticCompact:
            return stride == offsetof(Telemetry, angles);
        case legacyVersion:
            if (stride == 296) return true; // M2, before RigGeometry
            [[fallthrough]];
        case catalogVersion: case continuedVersion: case oldContext: case oldAttempt: case oldCompact:
            return stride == 504; // Before TrailerConfig
        default:
            return false;
        }
    }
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

// DPR6, DPR9 and DPRC store the original window dimensions alongside each JPEG so a 1080p
// recording of a 4K window cannot be mistaken for native 1080p calibration.
struct WindowSize {
    int32_t width, height;
    cv::Size stored() const {
        if (width <= 0 || height <= 0 || width > 16384 || height > 16384)
            throw std::invalid_argument("bad recording dimensions");
        double scale = std::min({1., 1920. / width, 1080. / height});
        return {std::max(1, cvRound(width * scale)), std::max(1, cvRound(height * scale))};
    }
};

class Recording {
    std::ofstream output;
    bool compact;
public:
    enum class Images { lossless, compact };
    Recording(Id recording, Origin origin, Id world = 0, Id previousObservation = 0, RecordingAttempt owner = {},
              Images images = Images::lossless) : compact(images == Images::compact) {
        if (compact && owner.attempt) throw std::invalid_argument("lossless attempt required");
        auto path = recordingPath(std::to_string(recording));
        fs::create_directories(path.parent_path());
        if (fs::exists(path)) throw std::runtime_error("recording already exists");
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path, std::ios::binary, _SH_DENYWR);
        Header header{.origin = origin};
        if (compact) header.version = Header::compactVersion;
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
        std::vector<unsigned char> encoded;
        WindowSize originalSize{frame.image.cols, frame.image.rows};
        if (!frame.image.empty()) {
            if (compact) {
                cv::Mat image;
                auto size = originalSize.stored();
                if (size == frame.image.size()) image = frame.image;
                else cv::resize(frame.image, image, size, 0, 0, cv::INTER_AREA);
                if (!cv::imencode(".jpg", image, encoded, {cv::IMWRITE_JPEG_QUALITY, 90}))
                    throw std::runtime_error("JPEG encoding failed");
            } else if (!cv::imencode(".png", frame.image, encoded))
                throw std::runtime_error("PNG encoding failed");
        }
        Id bytes = encoded.size();
        output.write(reinterpret_cast<const char*>(&frame.captured), sizeof(frame.captured));
        output.write(reinterpret_cast<const char*>(&bytes), sizeof(bytes));
        if (bytes && compact) output.write(reinterpret_cast<const char*>(&originalSize), sizeof(originalSize));
        if (bytes) output.write(reinterpret_cast<const char*>(encoded.data()), bytes);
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
// Offline surveys use stored pixels, independent of the installed driving profile.
using SurveyReview = std::function<std::string(Id, const Observation&, const Frame&, cv::Size)>;

struct CalibrationReview {
    std::function<void(Id, const Telemetry&, std::string_view)> sample;
    Id modelVersion{};
    fs::path yard;
    std::function<std::string(const Observation&, const Frame&, const Scene&,
                              const std::deque<Telemetry>&, Origin)> segment;
};

inline std::string occupancyEvidence(const Scene& scene) {
    if (!scene.targetId) return R"(,"occupancy":null,"intrusion_m":null)";
    auto result = std::format(R"(,"intrusion_m":{},"occupancy":[)", scene.intrusionMetres);
    for (size_t i = 0; i < scene.obstacles.size(); ++i) {
        const auto& b = scene.obstacles[i];
        if (i) result += ',';
        result += std::format(R"({{"kind":"{}","x_m":{},"y_m":{},"heading_rad":{},"half_length_m":{},"half_width_m":{}}})",
                              scene.obstacleKind(i), b.center.x, b.center.y, b.center.angle, b.halfLength, b.halfWidth);
    }
    return result + ']';
}

inline void replay(std::string_view recording, std::ostream& out, Id selected = 0,
                   void (*precompute)(const fs::path&, const Scene&) = nullptr,
                   DecisionReview (*decisions)(RecordingAttempt, Id, const fs::path&) = nullptr,
                   SurveyReview survey = {}, CalibrationReview analysis = {}) {
    const Id extract = precompute ? 0 : selected;
    std::ifstream input(recordingPath(recording), std::ios::binary, _SH_DENYWR);
    input.exceptions(std::ios::badbit | std::ios::failbit);
    auto header = readRecord<Header>(input);
    if (!header.validLayout()) throw std::invalid_argument("wrong recording version or stride");
    Id recordedWorld{}, previousObservation{};
    std::string identity;
    RecordingAttempt owner;
    if (header.attempt()) {
        owner = readRecord<RecordingAttempt>(input);
        if (!owner.run || !owner.attempt) throw std::invalid_argument("missing attempt");
        identity = std::format(R"(,"run_id":"{}","attempt_id":{})", owner.run, owner.attempt);
    }
    const bool compact = header.compact();
    const bool context = compact || header.attempt() || header.version == Header::contextVersion ||
                         header.version == Header::staticContext || header.version == Header::oldContext;
    if (context || header.version == Header::catalogVersion || header.version == Header::continuedVersion) {
        recordedWorld = readRecord<Id>(input);
        if (context || header.version == Header::continuedVersion) previousObservation = readRecord<Id>(input);
        if (!context && !recordedWorld && !previousObservation)
            throw std::invalid_argument("bad recording header");
    }
    auto folder = recordedWorld ? calibrationRoot() / std::to_string(recordedWorld) : dataRoot() / "profile";
    const bool yard = !analysis.yard.empty();
    if (yard) folder = analysis.yard;
    const bool offline = extract || survey || analysis.sample;
    auto calibration = offline ? Calibration{} : loadCalibration(folder);
    if (yard) {
        if (!calibration.profile.version) throw std::invalid_argument("missing yard profile");
        // Raw SDK placements can be reprojected for an independent survey.
        header.origin = calibration.origin;
    }
    if ((precompute || decisions) && (calibration.origin.x != header.origin.x || calibration.origin.z != header.origin.z))
        throw std::invalid_argument("recorded origin mismatch");
    DecisionReview review;
    if (decisions) review = decisions(owner, std::stoull(std::string(recording)), folder);
    const auto profileSize = calibration.profile.resolution;
    auto world = offline ? WorldModel{} : loadWorld(header.origin, folder);
    Observer observer(header.origin, std::move(calibration.profile), world.groundMasks());
    if (yard && !world.worldVersion()) throw std::invalid_argument("missing yard calibration");
    const auto version = analysis.sample ? analysis.modelVersion : world.worldVersion();
    if (recordedWorld && version && recordedWorld != version)
        throw std::invalid_argument("recorded depot mismatch");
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
            if (header.stride < offsetof(Telemetry, angles)) sample.geometry.config.source = TrailerConfig::Source::legacy;
            if (analysis.sample) analysis.sample(id, sample, identity);
            else observer.push(sample);
        }
        auto original = readRecord<Original>(input);
        Frame frame{readRecord<Id>(input)};
        Id bytes = readRecord<Id>(input);
        if (bytes > 64 * segmentBytes) throw std::invalid_argument("bad frame size");
        WindowSize source{};
        if (bytes && compact) source = readRecord<WindowSize>(input);
        if (analysis.sample) {
            input.ignore(bytes);
            if (static_cast<Id>(input.gcount()) != bytes) throw std::invalid_argument("short frame");
            continue;
        }
        if (extract && id != extract) {
            input.seekg(bytes, std::ios::cur);
            continue;
        }
        std::string dimensions;
        if (bytes) {
            std::vector<unsigned char> encoded(bytes);
            input.read(reinterpret_cast<char*>(encoded.data()), bytes);
            frame.image = cv::imdecode(encoded, cv::IMREAD_COLOR);
            if (frame.image.empty()) throw std::invalid_argument("bad frame");
            if (compact) {
                if (source.stored() != frame.image.size()) throw std::invalid_argument("wrong frame resolution");
                dimensions = std::format(R"(,"original_width":{},"original_height":{},"stored_width":{},"stored_height":{})",
                                         source.width, source.height, frame.image.cols, frame.image.rows);
                if (extract && !survey) {
                    if (!cv::imencode(".png", frame.image, encoded)) throw std::runtime_error("cannot export PNG");
                } else if (!profileSize.empty() && frame.image.size() != cv::Size(source.width, source.height)) {
                    // Template and ground coordinates refer to the original game window.
                    cv::resize(frame.image, frame.image, {source.width, source.height}, 0, 0, cv::INTER_LINEAR);
                }
            }
            if (extract && !survey) return extractFrame(recording, id, encoded);
        }
        if (extract && !bytes) throw std::invalid_argument("no frame");
        auto obs = observer.observe(frame, now);
        if (survey) {
            auto originalSize = compact ? cv::Size(source.width, source.height) : frame.image.size();
            auto fields = survey(id, obs, frame, originalSize);
            if (extract) return;
            dimensions += fields;
        }
        auto scene = world.observe(obs, frame, double(commandWindowUs) / 1e6);
        if (yard) dimensions += occupancyEvidence(scene);
        if (analysis.segment) dimensions += analysis.segment(obs, frame, scene, observer.recentSamples(), header.origin);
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
            dimensions + evidence(id, obs, frame, scene) + (review ? review(id, obs, frame, scene) : ""));
    }
    if (id == previousObservation || selected) throw std::invalid_argument("missing observation");
}
}
