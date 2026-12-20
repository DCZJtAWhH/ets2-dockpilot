#include "recording.hpp"
#include "search.hpp"
#include <iostream>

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

int main(int argc, char** argv) try {
    std::string_view action = argc > 1 ? argv[1] : "";
    if (argc == 4 && (action == "frame" || action == "precompute") && dp::digits(argv[2]) && dp::digits(argv[3])) {
        auto observation = std::stoull(argv[3]);
        if (!observation) return 2;
        dp::replay(argv[2], std::cout, observation, action == "precompute" ? precompute : nullptr);
        return 0;
    }
    if (argc == 3 && dp::digits(argv[2])) {
        if (action == "clear") return DeleteFileW(dp::recordingPath(argv[2]).c_str()) ? 0 : 1;
        if (action == "replay") {
            dp::replay(argv[2], std::cout);
            return std::cout ? 0 : 1;
        }
    }
    std::cerr << "Usage: dockpilot-replay replay ATTEMPT | frame ATTEMPT OBSERVATION | "
                 "precompute ATTEMPT OBSERVATION | clear ATTEMPT\n";
    return 2;
} catch (const std::exception& error) {
    if (argc > 1 && std::string_view(argv[1]) == "precompute")
        std::cerr << "Precompute failed: " << error.what() << '\n';
    else
        std::cerr << "Recording unavailable, incomplete or incompatible\n";
    return 1;
} catch (...) {
    std::cerr << "Recording unavailable, incomplete or incompatible\n";
    return 1;
}
