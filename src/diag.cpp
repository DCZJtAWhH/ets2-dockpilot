#include "decode.hpp"
#include <iostream>
#include <map>
#include <tuple>

namespace {
using namespace dp;

bool fresh(Id captured, Id logged) {
    return captured && captured <= logged && logged - captured < Command::lifetimeUs;
}

// Only a completed attempt needs the full plugin handoff. Rejections and
// historical observation-only recordings can lack a driving authorization.
struct Completion {
    static constexpr std::array<std::string_view, 7> order{
        "attempt.requested", "authorization.granted", "input.motion", "safety.parked",
        "authorization.revoked", "input.cleared", "attempt.finished"};
    size_t next{};
    std::string plugin;
    std::string core;

    bool accept(const Row& row) {
        if (row.authorization && row.authorization != row.attempt) return false;
        // The attempt ID is the start-key timestamp. Logging may follow the deadline.
        // A pending capture can still carry this ID after the terminal event.
        if ((row.accepted && next < order.size()) || row.event == "input.motion" || row.event == "safety.parked") {
            if (row.captured < row.attempt ||
                std::max(row.captured, row.frame) - row.attempt >= Command::parkingLimitUs) return false;
        }
        const bool step = std::ranges::find(order, row.event) != order.end();
        if (row.process == "core") return !step && row.instance == core;
        if (next == 0) {
            if (row.event != order.front()) return false;
            plugin = row.instance;
            core = std::to_string(row.connection.peer);
        }
        if (!row.connection.peer || plugin.starts_with('0') || row.instance != plugin ||
            std::to_string(row.connection.peer) != core) return false;
        if (!step) return row.event != "observation";
        const bool terminal = row.event == "authorization.revoked" || row.event == "input.cleared" ||
                              row.event == "attempt.finished";
        if (next == order.size() || row.event != order[next] ||
            row.authorization != (next ? row.attempt : 0) ||
            row.reason != (terminal ? "COMPLETED" : "")) return false;
        ++next;
        return true;
    }
};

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
    std::map<std::pair<std::string, std::string>, const Row*> previous;
    std::set<std::string> peers;
    struct Attempt {
        bool requested{}, finished{}, duplicateTerminal{}, rejected{}, observed{}, test{}, takeover{}, parked{};
        Id granted{}, motion{}, firstAcceptance{}, recognizedParked{}, requestedView{}, viewStarted{}, sourceObservation{};
        const Row* missingBay{};
        std::optional<Id> reportedAcceptance;
        std::string first, finalReason;
        Row::Target target{};
        Completion completion;
        bool conflict{};

        void control(const Row& row) {
            if (!row.commandHold && requestedView) conflict = true;
            if (granted && row.requestedView && row.authorization == row.attempt && !requestedView) {
                requestedView = row.requestedView;
                viewStarted = row.issued;
                sourceObservation = row.observationId;
            }
        }
        void observe(const Row& row) {
            observed = !row.attempt && row.observation.recording;
            if (!requested || finished) return;
            if (row.promptConflict || (firstAcceptance && !row.accepted)) conflict = true;
            if (row.accepted) {
                if (!granted || !fresh(row.captured, row.mono) || row.frame < row.captured ||
                    row.frame > row.mono || !row.clear) conflict = true;
                // The plugin may log motion after the core logs a later sample.
                if (!firstAcceptance || row.captured < firstAcceptance) firstAcceptance = row.captured;
            }
            recognizedParked = row.accepted && row.parked ? row.captured : 0;
            // A view switch may hide the bay, but cannot change a known job or profile.
            const auto& next = row.target;
            const bool synchronized = fresh(row.captured, row.mono) && row.frame >= row.captured && row.frame <= row.mono;
            const bool inRequestedView = requestedView && row.view == requestedView &&
                row.frame > viewStarted && row.observationId > sourceObservation &&
                row.mono - viewStarted < Status::viewTimeoutUs;
            const bool held = synchronized && row.heldBrake && row.promptFree;
            if (granted && target.bay && row.requestedViewTransition && inRequestedView && held) {
                auto expected = target;
                expected.bay = 0;
                if (next != expected || (missingBay && (row.captured < missingBay->captured ||
                    row.frame <= missingBay->frame || row.observationId <= missingBay->observationId))) conflict = true;
                missingBay = &row;
                return;
            }
            if (missingBay) {
                if (!inRequestedView || next != target || !held || row.accepted || row.captured < missingBay->captured ||
                    row.frame <= missingBay->frame || row.observationId <= missingBay->observationId) conflict = true;
                missingBay = nullptr;
                requestedView = 0;
            } else if (inRequestedView && held && next == target && !row.accepted) {
                requestedView = 0;
            }
            const bool switching = !next.bay && !granted;
            if (!switching && target.bay && target != next) conflict = true;
            auto match = [&](Id& known, Id observed) {
                if (!known) known = observed;
                else if (known != observed && (observed || !switching)) conflict = true;
            };
            match(target.job, next.job);
            match(target.world, next.world);
            match(target.depot, next.depot);
            match(target.rig, next.rig);
            if (switching) return;
            if (!next.job || !next.world || !next.bay) conflict = true;
            target = next;
        }
    };
    std::map<Id, Attempt> attempts;
    std::set<std::string> openPlugins;
    for (const auto& row : rows) {
        auto& last = previous[{row.process, row.instance}];
        // Suppress identical copies only. Keep conflicting rows in the export so
        // that a reused sequence cannot hide a revocation or a contradictory sample.
        const bool regressed = last && row.seq <= last->seq;
        if (regressed && row.seq == last->seq && row.encode(run) == last->encode(run)) continue;
        if (row.seq != (last ? last->seq : 0) + 1) ++gaps;
        if (!regressed) last = &row;
        auto key = row.attempt ? row.attempt : row.observation.recording;
        if (attempt && key && key != attempt) continue;
        if (row.connection.peer) peers.insert(std::to_string(row.connection.peer));
        std::cout << row.encode(run);
        if (row.event == "plugin.loaded") openPlugins.insert(row.instance);
        if (row.event == "plugin.stopped") openPlugins.erase(row.instance);
        // A failed manual recording can have an ID without a single observation.
        if (!key || (!row.attempt && row.event == "recording.failed")) continue;
        auto& status = attempts[key];
        if (row.attempt && (regressed || !status.completion.accept(row))) status.conflict = true;
        if (row.warning() && status.first.empty()) status.first = row.reason;
        if (row.control) status.test = true;
        if (row.process == "plugin" && row.event == "authorization.granted") {
            if (!status.target.bay) status.conflict = true;
            status.granted = row.mono;
        }
        if (row.event == "takeover.player") status.takeover = true;
        if (row.event == "input.motion") {
            if (!row.moving || row.captured <= status.granted || !fresh(row.captured, row.mono))
                status.conflict = true;
            status.motion = row.captured;
        }
        if (row.process == "core" && row.event == "observation") status.observe(row);
        if (row.process == "core" && row.event == "control.request") status.control(row);
        if (row.maneuverEvidence() &&
            (row.invalidManeuverIdentity || (row.target.bay && row.target.bay != status.target.bay) ||
             (row.target.world && row.target.world != status.target.world))) status.conflict = true;
        if (row.invalidAcceptance) status.conflict = true;
        if (row.reportedAcceptance) {
            if (status.reportedAcceptance && status.reportedAcceptance != row.reportedAcceptance)
                status.conflict = true;
            status.reportedAcceptance = row.reportedAcceptance;
        }
        if (row.process == "plugin" && !status.finished && status.recognizedParked && row.parked &&
            row.captured >= status.recognizedParked && row.captured <= row.mono &&
            fresh(status.recognizedParked, row.mono))
            status.parked = true;
        if (row.process == "plugin" && row.event == "attempt.requested") {
            status.requested = true;
            status.target.job = row.target.job;
        }
        if (row.process == "plugin" && row.event == "attempt.finished") {
            if (status.finished) status.duplicateTerminal = true;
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
            (!status.parked || !status.requested || status.takeover || status.rejected || status.conflict || status.requestedView ||
             status.firstAcceptance <= status.motion ||
             (status.reportedAcceptance && *status.reportedAcceptance != status.firstAcceptance) ||
             status.completion.next != Completion::order.size()))
            status.finished = false;
        if (status.duplicateTerminal) {
            status.finished = false;
            status.finalReason.clear();
        }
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
