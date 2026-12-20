#include "decode.hpp"
#include <iostream>
#include <map>
#include <tuple>

namespace {
using namespace dp;
int timeline(std::string_view run, Id attempt) {
    std::vector<Row> rows;
    size_t gaps = 0;
    for (auto& segment : segments()) {
        if (segment.path.parent_path().filename().string() != run) continue;
        std::ifstream input(segment.path);
        if (!input) ++gaps;
        std::string line;
        while (std::getline(input, line)) {
            try {
                rows.push_back(decode(line, run));
            } catch (const winrt::hresult_error&) {
                ++gaps;
            } catch (const std::invalid_argument&) {
                ++gaps;
            }
        }
        if (input.bad()) ++gaps;
    }
    std::ranges::sort(rows, {}, [](auto& r) {
        return std::tie(r.mono, r.process, r.instance, r.seq);
    });
    std::map<std::pair<std::string, std::string>, Id> previous;
    std::set<std::string> peers;
    struct Attempt {
        bool requested{}, finished{}, rejected{}, observed{}, test{}, granted{}, takeover{}, accepted{}, parked{};
        std::string first, finalReason;
        Row::Target target{};
        bool conflict{}, recognizedParked{};

        void observe(const Row& row) {
            observed = !row.attempt && row.observation.recording;
            if (!requested || finished) return;
            if (row.promptConflict || (!granted && row.accepted) || (accepted && !row.accepted)) conflict = true;
            accepted = granted && row.accepted;
            recognizedParked = accepted && row.parked;
            // A view switch can leave the bay unknown during startup only.
            const auto& next = row.target;
            if (!next.bay && !granted) return;
            if (!next.job || !next.world || !next.bay || (target.job && target.job != next.job) ||
                (target.bay && target != next)) conflict = true;
            target = next;
        }
    };
    std::map<Id, Attempt> attempts;
    std::set<std::string> openPlugins;
    for (const auto& row : rows) {
        auto& last = previous[{row.process, row.instance}];
        if (row.seq <= last) continue;
        if (row.seq != last + 1) ++gaps;
        last = row.seq;
        auto key = row.attempt ? row.attempt : row.observation.recording;
        if (attempt && key && key != attempt) continue;
        if (row.connection.peer) peers.insert(std::to_string(row.connection.peer));
        std::cout << row.encode(run);
        if (row.event == "plugin.loaded") openPlugins.insert(row.instance);
        if (row.event == "plugin.stopped") openPlugins.erase(row.instance);
        if (!key) continue;
        auto& status = attempts[key];
        if (row.warning() && status.first.empty()) status.first = row.reason;
        if (row.control) status.test = true;
        if (row.process == "plugin" && row.event == "authorization.granted") {
            if (!status.target.bay) status.conflict = true;
            status.granted = true;
        }
        if (row.event == "takeover.player") status.takeover = true;
        if (row.process == "core" && row.event == "observation") status.observe(row);
        if (row.process == "plugin" && !status.finished && status.recognizedParked && row.parked)
            status.parked = true;
        if (row.process == "plugin" && row.event == "attempt.requested") {
            status.requested = true;
            status.target.job = row.target.job;
        }
        if (row.process == "plugin" && row.event == "attempt.finished") {
            status.finished = true;
            status.finalReason = row.reason;
        }
        if (row.process == "core" && row.event == "attempt.rejected") status.rejected = true;
    }
    if (rows.empty() || (attempt && !attempts.contains(attempt))) return 2;
    size_t unknown = 0;
    for (auto& [id, status] : attempts) {
        if (status.observed && !status.requested) continue;
        if (status.finalReason == "COMPLETED" &&
            (!status.parked || !status.requested || status.takeover || status.conflict))
            status.finished = false;
        if (!status.finished) ++unknown;
        if (!status.finished || !status.requested || (!status.test && !status.rejected)) ++gaps;
    }
    gaps += openPlugins.size();
    size_t missing = 0;
    for (auto& peer : peers)
        if (!previous.contains({"core", peer})) ++missing;
    gaps += missing;
    const auto& status = attempts[attempt];
    auto outcome = !attempt ? "run" : unknown ? "unknown" :
        status.observed && !status.requested ? "observed" : status.takeover ? "takeover" :
        status.finalReason == "COMPLETED" ? "completed" : status.granted ? "incomplete" : "rejected";
    auto code = [](const auto& value) { return value.empty() ? "null" : std::format("\"{}\"", value); };
    std::cout << std::format(
        R"({{"schema_version":1,"run_id":"{}","event":"summary","gaps":{},"missing_instances":{},"unknown_attempts":{},"open_plugins":{},"result":"{}","first_anomaly":{},"final_reason":{}}})" "\n",
        run, gaps, missing, unknown, openPlugins.size(), outcome, code(status.first), code(status.finalReason));
    return std::cout ? 0 : 1;
}
}

int main(int argc, char** argv) try {
    if (argc == 2 && std::string_view(argv[1]) == "clear") {
        size_t removed = 0, busy = 0;
        for (auto& file : segments()) {
            if (DeleteFileW(file.path.c_str())) ++removed;
            else if (GetLastError() == ERROR_SHARING_VIOLATION) ++busy;
            else if (GetLastError() != ERROR_FILE_NOT_FOUND) return 1;
        }
        std::cout << std::format("Removed {}, skipped {} open logs\n", removed, busy);
        return 0;
    }
    JsonApartment apartment;
    if ((argc == 3 || argc == 4) && std::string_view(argv[1]) == "export" &&
        digits(argv[2]) && (argc == 3 || digits(argv[3]))) {
        Id attempt = argc == 4 ? std::stoull(argv[3]) : 0;
        if (argc == 3 || attempt) return timeline(argv[2], attempt);
    }
    std::cerr << "Usage: dockpilot-diag export RUN [ATTEMPT] | clear\n";
    return 2;
} catch (...) {
    std::cerr << "Cannot read diagnostic logs\n";
    return 1;
}
