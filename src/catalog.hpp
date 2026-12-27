#pragma once
#include "parking.hpp"
#include "recording.hpp"
#include <sstream>

namespace dp {
struct Site {
    Id world{}, profile{}, depot{}, rig{};
    std::string build, city, company, truck, trailer, device;
    cv::Size size;
    unsigned view{};
    Origin origin{};
    double radius{};
    fs::path folder;

    bool nearby(const Telemetry& t) const {
        return t.has(truckPose) && t.has(coupling) && t.connected &&
            matchesJob(t, city, company) && matchesRig(t.geometry, truck, trailer) &&
            std::hypot(t.truck.x - origin.x, t.truck.z - origin.z) <= radius;
    }
};

class Catalog {
    std::vector<Site> sites;
    Site legacy;
public:
    Catalog() {
        legacy.folder = dataRoot() / "profile";
        auto folder = calibrationRoot();
        auto file = folder / "catalog.txt";
        if (!fs::exists(file)) return;
        std::ifstream in(file);
        std::string line;
        if (!std::getline(in, line) || line != "DP1") throw std::invalid_argument("unknown catalog");
        while (std::getline(in, line)) {
            std::istringstream row(line);
            Site s;
            if (!(row >> s.world >> s.profile >> s.depot >> s.rig >> s.build >> s.city >> s.company
                      >> s.truck >> s.trailer >> s.device >> s.size.width >> s.size.height >> s.view
                      >> s.origin.x >> s.origin.z >> s.radius) || !(row >> std::ws).eof() ||
                !s.world || !s.profile || !s.depot || !s.rig || !(s.radius > 0) ||
                std::max({s.world, s.profile, s.depot, s.rig}) > 9007199254740991ULL ||
                sites.size() >= 256 || std::ranges::find(sites, s.world, &Site::world) != sites.end())
                throw std::invalid_argument("invalid catalog");
            s.folder = folder / std::to_string(s.world);
            sites.push_back(std::move(s));
        }
        if (!in.eof()) throw std::runtime_error("incomplete catalog");
    }

    struct Selection {
        const Site* site{};
        const char* failure{"INVALID_PROFILE"};
    };
    Selection match(const Telemetry& t) const {
        if (sites.empty()) return {&legacy};
        const Site* result{};
        bool knownBuild{};
        for (const auto& s : sites) {
            if (!matchesCode(t.geometry.build, s.build)) continue;
            knownBuild = true;
            if (!s.nearby(t)) continue;
            if (result) return {};
            result = &s;
        }
        if (!knownBuild) return {nullptr, "UNSUPPORTED_BUILD"};
        return {result};
    }
};

// Owned only by the observer thread. Neither IPC nor the SDK loads these files.
struct Survey {
    Origin origin{};
    Observer observer{origin};
    WorldModel world;
    std::optional<Response> response;
    Survey() = default;
    Survey(const Site& s, const Telemetry& t) {
        auto c = loadCalibration(s.folder);
        origin = c.origin;
        world = loadWorld(origin, s.folder);
        response = parkingProfile(s.folder);
        if (s.world && (s.device != "keyboard" || s.profile != c.profile.version ||
            s.size != c.profile.resolution || s.view != world.calibratedView() ||
            s.origin.x != origin.x || s.origin.z != origin.z ||
            !world.matchesCatalog(s.world, c.profile, t))) throw std::invalid_argument("catalog mismatch");
        if (const auto view = world.additionalView(); view && c.profile.views[view - 1].image.empty())
            throw std::invalid_argument("missing calibrated view template");
        observer = Observer(origin, std::move(c.profile), world.groundMasks());
    }
};
}
