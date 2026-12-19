#pragma once
#include "log.hpp"
#include <filesystem>
#include <vector>

namespace dp {
namespace fs = std::filesystem;

inline fs::path dataRoot() {
    std::vector<wchar_t> path(32768);
    auto size = GetEnvironmentVariableW(L"LOCALAPPDATA", path.data(), 32768);
    if (!size || size >= 32768) throw std::runtime_error("LOCALAPPDATA unavailable");
    return fs::path(path.data()) / "DockPilot";
}

inline fs::path logsRoot() { return dataRoot() / "logs"; }

inline bool digits(std::string_view text) {
    return !text.empty() && text.size() <= 20 && text.find_first_not_of("0123456789") == text.npos;
}

inline bool logName(const fs::path& path) {
    if (path.extension() != ".jsonl") return false;
    auto stem = path.stem().string();
    if (!stem.starts_with("plugin-") && !stem.starts_with("core-")) return false;
    auto ids = std::string_view(stem).substr(stem.find('-') + 1);
    auto split = ids.find('-');
    return split != ids.npos && digits(ids.substr(0, split)) && digits(ids.substr(split + 1));
}

struct Segment {
    fs::path path;
    fs::file_time_type modified;
    uintmax_t size;
};

inline std::vector<Segment> segments() {
    std::vector<Segment> result;
    auto root = logsRoot();
    if (!fs::exists(root)) return result;
    for (auto& dir : fs::directory_iterator(root)) {
        if (!digits(dir.path().filename().string()) || !dir.is_directory() ||
            (GetFileAttributesW(dir.path().c_str()) & FILE_ATTRIBUTE_REPARSE_POINT)) continue;
        for (auto& file : fs::directory_iterator(dir)) {
            if (!logName(file.path()) || !file.is_regular_file() || file.is_symlink()) continue;
            std::error_code error;
            auto size = file.file_size(error);
            if (error) continue;
            auto time = file.last_write_time(error);
            if (!error) result.push_back({file.path(), time, size});
        }
    }
    return result;
}

inline constexpr Id segmentBytes = 1024 * 1024;

inline void prune() {
    auto files = segments();
    std::ranges::sort(files, {}, &Segment::modified);
    uintmax_t total = segmentBytes; // Reserve the next segment before opening it.
    for (auto& file : files) total += file.size;
    auto cutoff = fs::file_time_type::clock::now() - std::chrono::days(30);
    for (auto& file : files) {
        if (total <= 64 * segmentBytes && file.modified >= cutoff) break;
        // Open writers deny FILE_SHARE_DELETE, including across processes.
        if (DeleteFileW(file.path.c_str())) total -= file.size;
    }
}

class Files {
    Source source;
    Handle file{nullptr};
    Id part{}, bytes{};
    void closePart() {
        CloseHandle(file.value);
        file.value = nullptr;
        ++part;
        bytes = 0;
    }
public:
    explicit Files(Source identity) : source(identity) {}

    bool operator()(std::string_view line) {
        if (file && bytes + line.size() > segmentBytes) closePart();
        if (!file) {
            prune();
            auto folder = logsRoot() / std::to_string(source.run);
            fs::create_directories(folder);
            auto path = folder / std::format("{}-{}-{}.jsonl", source.process, source.instance, part);
            file.value = CreateFileW(path.c_str(), GENERIC_WRITE, FILE_SHARE_READ,
                                     nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
            if (!file) return false;
        }
        DWORD written{};
        if (!WriteFile(file.value, line.data(), static_cast<DWORD>(line.size()), &written, nullptr)
            || written != line.size()) {
            closePart();
            return false;
        }
        bytes += written;
        return true;
    }
};
}
