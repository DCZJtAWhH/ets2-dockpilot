#pragma once
#include "files.hpp"
#include "observation.hpp"
#include <fstream>
#include <opencv2/imgcodecs.hpp>

namespace dp {
inline fs::path calibrationRoot() {
    std::wstring path(32768, L'\0');
    auto n = GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()));
    if (!n || n >= path.size()) throw std::runtime_error("unknown module location");
    path.resize(n);
    return fs::path(path).parent_path() / "calibration";
}

struct Calibration {
    Origin origin{};
    Profile profile{};
};

inline Calibration loadCalibration(const fs::path& folder) {
    std::ifstream settings(folder / "profile.txt");
    if (!settings) return {};
    Calibration c;
    auto& p = c.profile;
    auto& size = p.resolution;
    if (!(settings >> c.origin.x >> c.origin.z >> size.width >> size.height) ||
        size.width < 1 || size.height < 1 || size.width > 16384 || size.height > 16384)
        throw std::invalid_argument("invalid profile");
    auto read = [&](const char* name, Patch& patch, bool optional = false) {
        if (!(settings >> patch.at.x >> patch.at.y)) throw std::invalid_argument("missing patch position");
        if (optional && patch.at == cv::Point(-1, -1)) return;
        std::ifstream input(folder / name, std::ios::binary);
        std::vector<unsigned char> bytes(std::istreambuf_iterator<char>(input), {});
        if (!bytes.empty()) patch.image = cv::imdecode(bytes, cv::IMREAD_COLOR);
        if (patch.image.empty() || patch.at.x < 0 || patch.at.y < 0 ||
            patch.at.x > size.width - patch.image.cols || patch.at.y > size.height - patch.image.rows)
            throw std::invalid_argument("invalid patch");
    };
    read("view1.png", p.views[0]);
    read("view2.png", p.views[1], true);
    read("acceptance.png", p.acceptance);
    read("detach.png", p.detach);
    read("skip.png", p.skip);
    std::string version;
    p.version = 1;
    if (settings >> version) {
        if (!digits(version)) throw std::invalid_argument("invalid profile version");
        p.version = std::stoull(version);
        if (!p.version || settings >> version) throw std::invalid_argument("invalid profile version");
    }
    return c;
}
}
