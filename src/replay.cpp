#include "recording.hpp"
#include <iostream>

int main(int argc, char** argv) try {
    if (argc == 4 && std::string_view(argv[1]) == "frame" && dp::digits(argv[2]) && dp::digits(argv[3])) {
        auto frame = std::stoull(argv[3]);
        if (!frame) return 2;
        dp::replay(argv[2], std::cout, frame);
        return 0;
    }
    if (argc == 3 && dp::digits(argv[2])) {
        std::string_view action = argv[1];
        if (action == "clear") return DeleteFileW(dp::recordingPath(argv[2]).c_str()) ? 0 : 1;
        if (action == "replay") {
            dp::replay(argv[2], std::cout);
            return std::cout ? 0 : 1;
        }
    }
    std::cerr << "Usage: dockpilot-replay replay ATTEMPT | frame ATTEMPT OBSERVATION | clear ATTEMPT\n";
    return 2;
} catch (...) {
    std::cerr << "Recording unavailable, incomplete or incompatible\n";
    return 1;
}
