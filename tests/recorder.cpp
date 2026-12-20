#include "check.hpp"
#include "arc_fixture.hpp"
#include "recorder.hpp"
#include <sstream>

using namespace dp;

static void compactFrames() {
    // No real-time sleeps. Exercise a full size frame, a missing image, a new
    // segment before the next deadline, and a non-16:9 window.
    cv::Mat wide(2160, 3840, CV_8UC3, cv::Scalar(13, 80, 200));
    paintGreenCorner(wide);
    Id first{}, next{};
    {
        Log log([](std::string_view) { return true; }, {1, 2, "core"});
        Recorder recorder(log, 1);
        auto submit = [&](Id seq, Id time, const cv::Mat& image) {
            Telemetry t{};
            t.captured = t.sim = time;
            t.paused = 0;
            return recorder.submit({0, seq, time, {}, 0, {t}, {time, image}, {}}).value();
        };
        first = submit(1, 10000, wide);
        CHECK(submit(2, 209999, wide) == first);
        recorder.finish();
        next = submit(3, 209999, wide(cv::Rect(0, 0, 2560, 1920)));
        CHECK(next && first != next);
    }
    std::stringstream a, b;
    replay(std::to_string(first), a);
    replay(std::to_string(next), b);
    std::string line;
    CHECK(std::getline(a, line) && line.find(R"("width":1920,"height":1080)") != line.npos);
    CHECK(line.find(R"("original_width":3840,"original_height":2160)") != line.npos);
    CHECK(line.find("unknown_view") != line.npos && line.find("visible_arcs") == line.npos);
    CHECK(std::getline(a, line) && line.find(R"("frame_us":null)") != line.npos);
    CHECK(line.find(R"("sim_time":209999,)") != line.npos);
    CHECK(std::getline(b, line) && line.find(R"("width":1440,"height":1080)") != line.npos);
    CHECK(line.find(R"("observation_id":3,)") != line.npos);
    CHECK(wide.size() == cv::Size(3840, 2160));
    auto name = std::to_string(first);
    replay(name, a, 1);
    std::string file = name + "-1.png";
    {
        std::ifstream input(file, std::ios::binary);
        std::vector<unsigned char> bytes(std::istreambuf_iterator<char>{input}, {});
        CHECK(bytes.size() > 8 && bytes[0] == 137 && bytes[1] == 'P');
        CHECK(cv::imdecode(bytes, cv::IMREAD_COLOR).size() == cv::Size(1920, 1080));
    }
    CHECK(fs::remove(file));
    // Calibration patches reference the original 4K image, including pixels
    // outside the dimensions of the stored JPEG.
    auto profile = dataRoot() / "profile";
    fs::create_directories(profile);
    std::ofstream(profile / "profile.txt") << "0 0 3840 2160 3300 2000 -1 -1 0 0 0 0 0 0";
    for (auto patch : {"view1.png", "acceptance.png", "detach.png", "skip.png"})
        CHECK(cv::imwrite((profile / patch).string(), wide(cv::Rect(0, 0, 8, 8))));
    std::stringstream calibrated;
    replay(name, calibrated);
    CHECK(std::getline(calibrated, line) && line.find(R"("width":3840,"height":2160,"view":1,)") != line.npos);
    CHECK(line.find(R"("arc_candidates":1)") != line.npos);
    checkWindowCorner(line);
    CHECK(line.find(R"("arc_reason":"incomplete_geometry")") != line.npos);
    CHECK(line.find("center_px") == line.npos && line.find(R"("accepted":false)") != line.npos);
    for (auto entry : {"profile.txt", "view1.png", "acceptance.png", "detach.png", "skip.png"})
        CHECK(fs::remove(profile / entry));
    CHECK(fs::remove(profile));
    CHECK(fs::remove(recordingPath(name)));
    CHECK(fs::remove(recordingPath(std::to_string(next))));
}

// A stall long enough to exhaust even the telemetry buffer must leave a
// replayable prefix and restart with the actual observation number after the gap.
static void recoverAfterStall(ImageSignal& slowDisk) {
    slowDisk.set();
    Id first{}, next{}, seq{}, gap{};
    std::string events;
    {
        Log log([&](std::string_view line) { events += line; return true; }, {1, 2, "core"});
        Recorder recorder(log, 1);
        auto submit = [&] {
            ++seq;
            return recorder.submit({0, seq, seq, {}, 0, {}, {}, {}}).value();
        };
        first = submit();
        while (seq < 300 && submit()) {}
        gap = seq;
        slowDisk.set(false);
        CHECK(first && gap < 300);
        eventually([&] { next = submit(); return next != 0; });
        CHECK(next != first);
    }
    CHECK(events.find("RECORDING_BACKLOG") != events.npos);
    CHECK(events.find(std::format(R"("observation_id":{}}})", gap)) != events.npos);
    std::stringstream before, after;
    replay(std::to_string(first), before);
    replay(std::to_string(next), after);
    auto lines = before.str();
    CHECK(static_cast<Id>(std::count(lines.begin(), lines.end(), '\n')) == gap - 1);
    CHECK(after.str().find(std::format(R"("observation_id":{},)", seq)) != std::string::npos);
    CHECK(fs::remove(recordingPath(std::to_string(first))));
    CHECK(fs::remove(recordingPath(std::to_string(next))));
}

// With no arguments hold the writer to reproduce a slow disk deterministically.
// Optionally feed a local game screenshot at the real capture cadence.
int main(int argc, char** argv) try {
    auto root = fs::absolute("recorder-" + std::to_string(monoUs()));
    CHECK(SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()));
    cv::Mat image(48, 64, CV_8UC3, cv::Scalar(20, 80, 90));
    if (argc > 1) {
        std::ifstream file(argv[1], std::ios::binary);
        CHECK(file);
        std::vector<unsigned char> bytes(std::istreambuf_iterator<char>{file}, {});
        image = cv::imdecode(bytes, cv::IMREAD_COLOR);
        CHECK(!image.empty());
    }
    const Id count = argc > 2 ? std::stoull(argv[2]) : 12;
    ImageSignal slowDisk{GetCurrentProcessId(), L"slow-disk"};
    slowDisk.set(argc == 1);
    Id recording{}, accepted{};
    auto start = monoUs();
    {
        Log log([](std::string_view line) {
            if (line.find("recording.failed") != line.npos) std::cerr << line;
            return true;
        }, {1, 2, "core"});
        Recorder recorder(log, 1);
        for (Id i = 1; i <= count; ++i) {
            Telemetry t{};
            t.captured = t.sim = i * 34000;
            t.paused = 0;
            auto id = recorder.submit({0, i, t.captured, {}, 0, {t}, {t.captured, image}, {}});
            if (i == 1) recording = id.value_or(0);
            if (id && id == recording) ++accepted;
            if (argc > 1) std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
                std::chrono::microseconds(start + i * 34000)));
        }
        slowDisk.set(false);
        recorder.finish();
    }
    auto path = recordingPath(std::to_string(recording));
    std::cout << "accepted=" << accepted << "/" << count << " elapsed_us=" << monoUs() - start
              << " bytes=" << fs::file_size(path) << "\n";
    CHECK(accepted == count);
    std::stringstream stream;
    replay(std::to_string(recording), stream);
    std::string line;
    Id frames{}, rows{};
    while (std::getline(stream, line)) {
        ++rows;
        CHECK(line.find(std::format(R"("observation_id":{},)", rows)) != line.npos);
        CHECK(line.find(std::format(R"("sim_time":{},)", rows * 34000)) != line.npos);
        if (line.find(R"("frame_us":null)") == line.npos) {
            ++frames;
            CHECK(line.find(std::format(R"("frame_us":{},)", rows * 34000)) != line.npos);
        }
    }
    std::cout << "replayed=" << rows << " frames=" << frames << '\n';
    CHECK(rows == count && frames > 0);
    if (argc == 1) {
        CHECK(frames == 2);
        compactFrames();
        recoverAfterStall(slowDisk);
    } else {
        CHECK(frames == 1 + (count - 1) * 34000 / 200000);
    }
    CHECK(fs::remove(path));
    CHECK(fs::remove(recordingsRoot()));
    CHECK(fs::remove(dataRoot()));
    CHECK(fs::remove(root));
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
