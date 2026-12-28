#pragma once
#include <winrt/Windows.Foundation.Collections.h>
#include "files.hpp"
#include <winrt/Windows.Data.Json.h>
#include <cmath>
#include <fstream>
#include <set>

namespace dp {

using winrt::Windows::Data::Json::JsonObject;

struct JsonApartment {
    JsonApartment() { winrt::init_apartment(); }
    ~JsonApartment() { winrt::uninit_apartment(); }
};

inline bool counter(double value) {
    return value >= 0 && value <= 9007199254740991.0 && value == std::floor(value);
}

inline std::string astraActionFields(int direction, std::array<double, 4> pose) {
    return std::format(
        R"({{"direction":{},"trailer_x_m":{},"trailer_y_m":{},"trailer_rad":{},"articulation_rad":{}}})",
        direction, pose[0], pose[1], pose[2], pose[3]);
}

inline Id number(const JsonObject& object, const wchar_t* key) {
    double value = object.GetNamedNumber(key);
    if (!counter(value)) throw std::invalid_argument("invalid counter");
    return static_cast<Id>(value);
}

inline bool timestamp(std::string_view value) {
    constexpr std::string_view pattern = "0000-00-00T00:00:00.000Z";
    if (value.size() != pattern.size()) return false;
    for (size_t i = 0; i < value.size(); ++i) {
        if (pattern[i] == '0' ? (value[i] < '0' || value[i] > '9') : value[i] != pattern[i])
            return false;
    }
    return true;
}

inline std::string typedFields(const JsonObject& data, std::initializer_list<const wchar_t*> numbers,
                               std::initializer_list<const wchar_t*> flags) {
    using Type = winrt::Windows::Data::Json::JsonValueType;
    std::string fields;
    for (auto key : numbers) {
        if (!data.HasKey(key)) continue;
        auto v = data.GetNamedValue(key);
        fields += std::format(R"(,"{}":{})", winrt::to_string(key),
            v.ValueType() == Type::Null ? "null" : std::format("{}", v.GetNumber()));
    }
    for (auto key : flags) {
        if (!data.HasKey(key)) continue;
        auto v = data.GetNamedValue(key);
        fields += std::format(R"(,"{}":{})", winrt::to_string(key),
            v.ValueType() == Type::Null ? "null" : v.GetBoolean() ? "true" : "false");
    }
    return fields;
}

inline std::string controlFields(const JsonObject& data) {
    return typedFields(data,
        {L"phase_id", L"resume_seconds", L"view", L"requested_view", L"sample_epoch", L"sample_job",
         L"astra_round", L"observation_id", L"axle_model",
         L"authorization_id", L"command_id", L"captured_us", L"speed_mps", L"gear", L"displayed_gear", L"steering",
         L"brake", L"throttle", L"target_steering", L"target_throttle", L"target_brake",
         L"direction", L"issued_us", L"expires_us", L"wheel_subscribed", L"wheel_valid", L"left_rad", L"right_rad"},
        {L"parking_brake", L"connected", L"up", L"down", L"park", L"stop"});
}

inline std::string observationFields(const JsonObject& data) {
    auto fields = R"(,"source":"scs")" + typedFields(data,
        {L"available", L"subscribed", L"marker_threshold", L"profile_version", L"patch_threshold",
         L"observation_id", L"captured_us", L"age_us", L"epoch", L"job_id", L"speed_mps",
         L"depot_id", L"rig_id", L"vision_us",
         L"gear", L"displayed_gear", L"steering", L"brake", L"throttle", L"truck_x_m", L"truck_y_m", L"truck_rad",
         L"trailer_x_m", L"trailer_y_m", L"trailer_rad", L"articulation_rad", L"frame_us",
         L"frame_age_us", L"width", L"height", L"view", L"requested_view", L"candidates", L"score",
         L"wheelbase_m", L"hitch_m", L"drawbar_m", L"axle_z_m", L"cargo_kg", L"trailer_wheels",
         L"axle_model", L"axle_angle_rad", L"axle_sweep_error_m",
         L"trailer_angle_subscribed", L"trailer_angle_mask", L"trailer_angles_us",
         L"trailer_position_mask", L"trailer_steer_known_mask", L"trailer_steerable_mask",
         L"trailer_hook_x_m", L"trailer_hook_y_m", L"trailer_hook_z_m", L"trailer_mean_z_m", L"trailer_span_m",
         L"world_version", L"target_id", L"target_x_m", L"target_y_m", L"target_rad", L"obstacles",
         L"moving", L"unknown_areas", L"available_m", L"required_m", L"margin_m",
         L"map_candidates", L"position_limit_m", L"heading_limit_rad", L"position_error_m", L"heading_error_rad",
         L"safe_x_m", L"safe_y_m", L"safe_half_length_m", L"safe_half_width_m",
         L"marker_x_px", L"marker_y_px", L"marker_rad"},
        {L"paused", L"connected", L"parking_brake", L"rear_known", L"accepted"});
    auto code = [&](const wchar_t* key, std::initializer_list<std::string_view> allowed) {
        auto text = winrt::to_string(data.GetNamedString(key));
        if (std::find(allowed.begin(), allowed.end(), text) == allowed.end())
            throw std::invalid_argument("unknown observation evidence");
        fields += std::format(R"(,"{}":"{}")", winrt::to_string(key), text);
    };
    if (data.HasKey(L"arc_status")) {
        code(L"arc_status", {"none", "partial", "complete", "ambiguous"});
        code(L"arc_reason", {"no_arc", "incomplete_geometry", "unique_outline", "multiple_outlines",
                             "conflicting_arcs", "candidate_limit"});
        fields += typedFields(data, {L"white_components", L"near_score_min", L"far_score_min", L"arc_score_max"}, {});
        auto arcs = data.GetNamedArray(L"visible_arcs");
        if (arcs.Size() > 1024 || arcs.Size() != number(data, L"arc_candidates"))
            throw std::invalid_argument("invalid arc count");
        auto point = [](const auto& px) {
            return std::format("[{},{}]", px.GetNumberAt(0), px.GetNumberAt(1));
        };
        fields += std::format(R"(,"arc_candidates":{},"visible_arcs":[)", arcs.Size());
        for (uint32_t i = 0; i < arcs.Size(); ++i) {
            auto arc = arcs.GetObjectAt(i);
            auto color = winrt::to_string(arc.GetNamedString(L"color"));
            if (color != "white" && color != "green") throw std::invalid_argument("unknown arc color");
            if (i) fields += ',';
            fields += std::format(R"({{"px":{},"color":"{}","score":{}}})",
                point(arc.GetNamedArray(L"px")), color, arc.GetNamedNumber(L"score"));
        }
        fields += ']';
        if (data.GetNamedString(L"arc_status") == L"complete")
            fields += std::format(R"(,"center_px":{},"front_rad":{})",
                point(data.GetNamedArray(L"center_px")), data.GetNamedNumber(L"front_rad"));
    }
    if (data.HasKey(L"trailer_angles_rad")) {
        auto angles = data.GetNamedArray(L"trailer_angles_rad");
        if (angles.Size() > TrailerConfig{}.wheels.size()) throw std::invalid_argument("too many angles");
        fields += R"(,"trailer_angles_rad":[)";
        for (uint32_t i = 0; i < angles.Size(); ++i) {
            if (i) fields += ',';
            auto v = angles.GetAt(i);
            fields += v.ValueType() == winrt::Windows::Data::Json::JsonValueType::Null ?
                "null" : std::format("{}", v.GetNumber());
        }
        fields += ']';
    }
    if (data.HasKey(L"trailer_config_source")) {
        code(L"trailer_config_source", {"none", "trailer", "trailer.0"});
        code(L"trailer_config_reason", {"legacy", "detached", "no_config", "empty", "missing_count",
            "unsupported_count", "steerable", "missing_steer", "missing_position", "missing_hook",
            "nonpositive_length", "ok"});
        code(L"trailer_axle_type", {"unknown", "fixed", "steerable"});
        auto points = data.GetNamedArray(L"trailer_positions_m");
        if (points.Size() > TrailerConfig{}.wheels.size()) throw std::invalid_argument("too many wheels");
        fields += R"(,"trailer_positions_m":[)";
        for (uint32_t i = 0; i < points.Size(); ++i) {
            auto p = points.GetObjectAt(i);
            if (i) fields += ',';
            fields += std::format(R"({{"index":{},"x":{},"y":{},"z":{}}})", number(p, L"index"),
                                  p.GetNamedNumber(L"x"), p.GetNamedNumber(L"y"), p.GetNamedNumber(L"z"));
        }
        fields += ']';
    }
    static const std::set<std::string> reasons{
        "no_frame", "old_frame", "no_sample", "old_sample", "paused", "unknown_view", "view_changed",
        "frozen", "ambiguous", "no_marker", "direction_unknown", "marker", "old_prompt"};
    static const std::set<std::string> prompts{"none", "acceptance", "skip", "detach"};
    auto reason = winrt::to_string(data.GetNamedString(L"visual_reason"));
    auto prompt = winrt::to_string(data.GetNamedString(L"prompt"));
    if (data.HasKey(L"world_reason")) {
        static const std::set<std::string> worldReasons{
            "uncalibrated", "wrong_job", "wrong_rig", "unconfirmed", "misaligned", "overload",
            "ambiguous_target", "no_target", "clear", "blocked"};
        auto world = winrt::to_string(data.GetNamedString(L"world_reason"));
        if (!worldReasons.contains(world)) throw std::invalid_argument("unknown world evidence");
        fields += std::format(R"(,"world_reason":"{}")", world);
    }
    if (!reasons.contains(reason) || !prompts.contains(prompt)) throw std::invalid_argument("unknown evidence");
    return fields + std::format(R"(,"visual_reason":"{}","prompt":"{}")", reason, prompt);
}

// Rebuild from typed fields and known codes. Never forward raw input or data objects.
inline Row decode(std::string_view line, std::string_view run) {
    static const std::set<std::string> events{
        "plugin.loaded", "plugin.stopped", "core.started", "core.stopped", "core.launch",
        "core.ready", "core.disconnected", "core.restart", "core.disabled", "heartbeat",
        "self_check.passed", "self_check.failed", "attempt.requested", "attempt.rejected",
        "attempt.finished", "attempt.interrupted", "observation", "observation.failed", "recording.failed",
        "profile.invalid", "profile.loaded", "profile.released", "recording.suspended", "recording.sampled",
        "control.request", "maneuver", "trial.recording", "trial.preflight",
        "astra.request", "astra.review", "astra.route", "plan", "recovery", "authorization.granted", "authorization.revoked",
        "brake.handover", "brake.released", "input.applied", "input.rejected", "input.feedback", "input.motion",
        "input.cleared", "takeover.requested", "takeover.player", "safety.brake_requested",
        "safety.stopped", "safety.parked", "safety.last_input", "safety.last_feedback", "bindings.checked"};
    static const std::set<std::string> reasons{
        "", "M1_DISABLED", "INVALID_HELLO", "START_FAILED", "CORE_EXITED", "PIPE_LOST",
        "VERSION_MISMATCH", "SELF_CHECK_FAILED", "HEARTBEAT_TIMEOUT", "INVALID_HEARTBEAT",
        "RESTART_LIMIT", "RECORD_INTERRUPTED", "INVALID_PROFILE", "WRITE_FAILED", "RECORDING_BACKLOG", "OBSERVER_ERROR",
        "EXIT", "DRIVING", "BRAKE", "NOT_READY", "FOCUS_LOST", "PAUSED", "RELOAD", "JOB_CHANGED",
        "STALE_TELEMETRY", "CORE_LOST", "INVALID_COMMAND", "EXPIRED", "SHIFT_FAILED", "PARK_FAILED",
        "NO_RESPONSE", "OVERSPEED", "TEST_STOP", "UNCONFIRMED", "WRONG_DIRECTION", "SUPERSEDED", "REVOKED",
        "INPUT_TIMEOUT", "INACTIVE", "STEERING", "THROTTLE", "SHIFT", "PARK", "INVALID_BINDINGS",
        "NO_SAFE_PLAN", "PLAN_TIMEOUT", "FOLD_LIMIT", "BLOCKED", "BLOCKED_TIMEOUT", "NO_PROGRESS", "TARGET_CHANGED", "DEVIATION",
        "RESUMING", "SATURATION", "ALIGNED", "PULL_REQUIRED", "OVERSHOOT",
        "NO_JOB", "MOVING", "TRAILER_DISCONNECTED",
        "SAVE_NOT_VERIFIED", "NO_CLEARANCE", "WRONG_BUILD", "WRONG_JOB", "WRONG_RIG", "WRONG_LOAD", "WRONG_START",
        "WHEEL_UNSUBSCRIBED", "WHEEL_MISSING", "WHEEL_SIGN", "TRIAL_COMPLETE", "STEER_LIMIT",
        "SAMPLE_GAP", "LEG_LIMIT", "RECORDING_FAILED", "RECORDING_STALE",
        "STEERABLE_TRAILER", "UNKNOWN_TRAILER_AXLES", "INVALID_TRAILER_GEOMETRY",
        "COMPLETED", "ALREADY_ACCEPTED", "DISPLAY_UNAVAILABLE", "UNSUPPORTED", "VIEW_LOST",
        "ASTRA_LEGACY", "ASTRA_STOP", "ASTRA_INVALID", "ASTRA_UNAVAILABLE", "ASTRA_DISABLED", "ASTRA_UNVERIFIED",
        "ASTRA_VERSION", "ASTRA_UNITS", "ASTRA_FRAME", "ASTRA_REFERENCE", "ASTRA_FIELDS", "ASTRA_REASON",
        "ASTRA_STAGE", "ASTRA_ACTIONS", "ASTRA_ACTION", "ASTRA_NUMBER", "ASTRA_RANGE", "ASTRA_ENDPOINT",
        "ASTRA_JSON", "ASTRA_EVIDENCE", "ASTRA_STREAM", "ASTRA_VIEW_UNAVAILABLE",
        "PLAN_OBSERVATION", "PLAN_IDENTITY", "PLAN_ACTION", "PLAN_NODE_LIMIT", "PLAN_UNSAFE",
        "STAGE_NO_SPACE", "STAGE_REACHED", "ACTION_STOPPED", "NOT_STOPPED", "PLAN_CHANGED",
        "AUTHORIZATION_REVOKED", "REAR_AXLE_LIMIT",
        "LOCAL_OVERRIDE", "REFINING", "NOT_RECOGNIZED", "RECOGNITION_LIMIT", "CONTACT_RISK", "OLD_PROMPT", "LOW_RATE", "UNSUPPORTED_BUILD"};
    auto json = JsonObject::Parse(winrt::to_hstring(line));
    auto text = [&](const wchar_t* key) { return winrt::to_string(json.GetNamedString(key)); };
    auto data = json.GetNamedObject(L"data");
    Row row{text(L"process"), text(L"instance_id"), text(L"event"), text(L"reason_code"), text(L"utc"),
            number(json, L"seq"), number(json, L"mono_us"), 0, number(data, L"dropped"),
            number(data, L"write_failures"), number(data, L"queue_peak")};
    auto present = [&](const wchar_t* key) {
        return data.HasKey(key) &&
            data.GetNamedValue(key).ValueType() != winrt::Windows::Data::Json::JsonValueType::Null;
    };
    auto version = [&](const wchar_t* key) {
        if (!json.HasKey(key) || json.GetNamedValue(key).ValueType() ==
            winrt::Windows::Data::Json::JsonValueType::Null) return std::string{};
        auto value = text(key);
        if (value.size() > 32 || value.find_first_not_of("0123456789.") != value.npos)
            throw std::invalid_argument("bad version");
        return value;
    };
    row.modVersion = version(L"mod_version");
    row.gameBuild = version(L"game_build");
    if (json.HasKey(L"protocol_version")) row.protocol = number(json, L"protocol_version");
    if (json.HasKey(L"game_sdk_version") && json.GetNamedValue(L"game_sdk_version").ValueType() !=
        winrt::Windows::Data::Json::JsonValueType::Null) row.gameSdk = number(json, L"game_sdk_version");
    if (present(L"peer_instance_id")) {
        auto peer = winrt::to_string(data.GetNamedString(L"peer_instance_id"));
        if (!digits(peer) || peer.size() > 19) throw std::invalid_argument("bad peer");
        row.connection.peer = std::stoull(peer);
        row.connection.lastSeq = number(data, L"last_message_seq");
    }
    if (present(L"exit_code"))
        row.connection.exitCode = static_cast<DWORD>(number(data, L"exit_code"));
    if (json.GetNamedValue(L"attempt_id").ValueType() != winrt::Windows::Data::Json::JsonValueType::Null)
        row.attempt = number(json, L"attempt_id");
    row.control = data.HasKey(L"authorization_id");
    if (!row.maneuverEvidence() && present(L"authorization_id")) row.authorization = number(data, L"authorization_id");
    if (row.event == "observation" || row.control) {
        if (json.GetNamedValue(L"sim_time").ValueType() != winrt::Windows::Data::Json::JsonValueType::Null)
            row.observation.simulation = number(json, L"sim_time");
    }
    if ((row.event == "observation" || row.event == "trial.preflight" || row.event == "recording.failed" || row.event == "recording.sampled") &&
        json.GetNamedValue(L"recording_id").ValueType() != winrt::Windows::Data::Json::JsonValueType::Null)
        row.observation.recording = number(json, L"recording_id");
    if (row.event == "trial.recording") {
        row.observation.recording = number(json, L"recording_id");
        row.observation.fields = typedFields(data, {L"batch_id", L"test_id", L"start_id", L"cargo_kg",
                                                   L"target_mps", L"fps", L"first"}, {L"review"});
    } else if (row.event == "recording.failed" || row.event == "recording.sampled") {
        row.observation.fields = typedFields(data, {L"observation_id"}, {});
    } else if (row.event.starts_with("astra.")) {
        row.observation.fields = typedFields(data,
            {L"request_observation", L"view", L"astra_us", L"input_tokens", L"output_tokens", L"suggestion",
             L"verified_corners", L"observation_id", L"target_id", L"plan_id", L"first_direction", L"search_stage",
             L"astra_round", L"captured_us", L"plan_kind", L"action_count", L"validation_us", L"failed_action",
             L"failed_action_observation",
             L"available_m", L"required_m", L"conflict_x_m", L"conflict_y_m", L"action", L"direction",
             L"expected_x_m", L"expected_y_m", L"expected_rad", L"expected_articulation_rad",
             L"actual_x_m", L"actual_y_m", L"actual_rad", L"actual_articulation_rad",
             L"error_x_m", L"error_y_m", L"error_rad", L"error_articulation_rad",
             L"proposal_corners", L"proposal_front_rad"},
            {L"adopted", L"model_confirms_target", L"model_hazards_confirmed"});
        if (data.GetNamedString(L"model", L"") == L"gpt-6.3-astra")
            row.observation.fields += R"(,"model":"gpt-6.3-astra")";
        if (data.HasKey(L"route_check")) {
            auto check = winrt::to_string(data.GetNamedString(L"route_check"));
            if (check != "validate" && check != "release" && check != "stop" && check != "evidence")
                throw std::invalid_argument("unknown route check");
            row.observation.fields += std::format(R"(,"route_check":"{}")", check);
        }
        if (data.HasKey(L"actions")) {
            auto actions = data.GetNamedArray(L"actions");
            if (actions.Size() != std::min<Id>(number(data, L"action_count"), astraDiagnosticActionLimit))
                throw std::invalid_argument("invalid action evidence count");
            auto& fields = row.observation.fields;
            fields += R"(,"actions":[)";
            for (uint32_t i = 0; i < actions.Size(); ++i) {
                const auto action = actions.GetObjectAt(i);
                const auto direction = action.GetNamedNumber(L"direction");
                if (direction != -1 && direction != 1) throw std::invalid_argument("unknown action direction");
                if (i) fields += ',';
                fields += astraActionFields(static_cast<int>(direction),
                    {action.GetNamedNumber(L"trailer_x_m"), action.GetNamedNumber(L"trailer_y_m"),
                     action.GetNamedNumber(L"trailer_rad"), action.GetNamedNumber(L"articulation_rad")});
            }
            fields += ']';
        }
    } else if (row.maneuverEvidence()) {
        // Do not drop a contradictory decision when a supplied ID is malformed.
        auto identity = [&](const wchar_t* key, Id& id) {
            if (!data.HasKey(key)) return;
            using Type = winrt::Windows::Data::Json::JsonValueType;
            auto value = data.GetNamedValue(key);
            if (value.ValueType() != Type::Null) {
                const auto n = value.ValueType() == Type::Number ? value.GetNumber() : 0.;
                if (counter(n) && n > 0) id = static_cast<Id>(n);
                else row.invalidManeuverIdentity = true;
            }
            row.observation.fields += std::format(R"(,"{}":{})", winrt::to_string(key),
                id ? std::to_string(id) : "null");
        };
        identity(L"authorization_id", row.authorization);
        identity(L"target_id", row.target.bay);
        identity(L"world_version", row.target.world);
        if (row.invalidManeuverIdentity) row.observation.fields += R"(,"invalid_maneuver_identity":true)";
        row.observation.fields += typedFields(data,
            {L"command_id", L"captured_us", L"observation_id", L"plan_id", L"astra_round",
             L"axle_model", L"axle_angle_rad", L"axle_error_rad",
             L"search_stage", L"planning_us", L"nodes", L"collision_rejects", L"fold_rejects", L"pruned",
             L"path_m", L"changes", L"segment", L"minimum_m", L"retries", L"progress_m",
             L"target_longitudinal_m", L"target_lateral_m", L"target_heading_rad", L"articulation_rad",
             L"lateral_m", L"heading_rad", L"articulation_error_rad", L"overshoot_m", L"reference_mps",
             L"age_us", L"remaining_us", L"resume_us", L"saturation_us",
             L"truck_x_m", L"truck_y_m", L"truck_rad", L"trailer_x_m", L"trailer_y_m", L"trailer_rad",
             L"target_x_m", L"target_y_m", L"target_rad", L"available_m", L"required_m",
             L"margin_m", L"recoverable_rad", L"hard_rad", L"reference_articulation_rad", L"reference_steer_rad",
             L"reference_truck_x_m", L"reference_truck_y_m", L"reference_truck_rad",
             L"reference_trailer_x_m", L"reference_trailer_y_m", L"reference_trailer_rad",
             L"plan_observation_id", L"plan_captured_us", L"plan_articulation_rad",
             L"plan_truck_x_m", L"plan_truck_y_m", L"plan_truck_rad",
             L"plan_trailer_x_m", L"plan_trailer_y_m", L"plan_trailer_rad",
             L"speed_mps", L"gear", L"displayed_gear", L"steering", L"brake", L"throttle", L"issued_us", L"expires_us",
             L"target_steering", L"target_throttle", L"target_brake", L"direction"},
            {L"prefer_pull", L"saturated", L"stop", L"parking_brake", L"connected"});
    } else if (row.control) {
        row.observation.fields = controlFields(data);
    } else if (row.event == "observation") {
        row.observation.fields = observationFields(data);
        row.accepted = data.GetNamedBoolean(L"accepted", false);
        const auto prompt = data.GetNamedString(L"prompt");
        row.promptFree = prompt == L"none";
        row.promptConflict = row.accepted != (prompt == L"acceptance");
        auto id = [&](const wchar_t* key) { return present(key) ? number(data, key) : Id{}; };
        row.target = {id(L"job_id"), id(L"world_version"), id(L"target_id"), id(L"depot_id"), id(L"rig_id")};
        row.frame = id(L"frame_us");
        row.observationId = id(L"observation_id");
        row.view = id(L"view");
        row.heldBrake = present(L"connected") && data.GetNamedBoolean(L"connected") &&
            present(L"paused") && !data.GetNamedBoolean(L"paused") &&
            present(L"speed_mps") && std::abs(data.GetNamedNumber(L"speed_mps")) <= .02 &&
            present(L"brake") && data.GetNamedNumber(L"brake") >= .95 && data.GetNamedNumber(L"brake") <= 1;
        const auto reason = data.GetNamedString(L"visual_reason");
        row.requestedViewTransition = !row.target.bay && (row.view == 1 || row.view == 2) &&
            row.view == id(L"requested_view") && !row.accepted && row.promptFree &&
            data.GetNamedString(L"world_reason", L"") == L"unconfirmed" &&
            (reason == L"view_changed" || reason == L"no_marker");
        if (row.accepted && present(L"required_m") && present(L"available_m")) {
            const auto required = data.GetNamedNumber(L"required_m");
            row.clear = data.GetNamedString(L"world_reason", L"") == L"clear" && required > 0 &&
                data.GetNamedNumber(L"available_m") > required;
        }
    }
    if (data.HasKey(L"context")) {
        auto samples = data.GetNamedArray(L"context");
        if (samples.Size() > ControlData::contextLimit) throw std::invalid_argument("oversized context");
        auto& fields = row.observation.fields;
        fields += R"(,"context":[)";
        for (uint32_t i = 0; i < samples.Size(); ++i) {
            auto sample = samples.GetObjectAt(i);
            if (i) fields += ',';
            fields += std::format(R"({{"seq":{},"mono_us":{}{}}})",
                number(sample, L"seq"), number(sample, L"mono_us"), controlFields(sample));
        }
        fields += ']';
    }
    if (present(L"captured_us")) row.captured = number(data, L"captured_us");
    if (row.event == "control.request") {
        row.commandHold = present(L"direction") && data.GetNamedNumber(L"direction") == 0 &&
            present(L"target_throttle") && data.GetNamedNumber(L"target_throttle") == 0 &&
            present(L"target_brake") && data.GetNamedNumber(L"target_brake") == 1;
        if (row.commandHold && !data.GetNamedBoolean(L"stop", true) &&
            present(L"command_id") && number(data, L"command_id") &&
            present(L"phase_id") && number(data, L"phase_id") == unsigned(Phase::switching) &&
            present(L"view") && present(L"requested_view") && present(L"observation_id") && present(L"issued_us")) {
            const auto view = number(data, L"view"), requested = number(data, L"requested_view");
            row.issued = number(data, L"issued_us");
            row.observationId = number(data, L"observation_id");
            if ((view == 1 || view == 2) && (requested == 1 || requested == 2) && view != requested &&
                row.issued && row.issued <= row.mono && row.observationId)
                row.requestedView = requested;
        }
    }
    if (row.event == "control.request" && present(L"first_acceptance_us")) {
        // Preserve malformed evidence as a conflict instead of dropping the entire request.
        auto value = data.GetNamedValue(L"first_acceptance_us");
        if (value.ValueType() == winrt::Windows::Data::Json::JsonValueType::Number && counter(value.GetNumber())) {
            row.reportedAcceptance = static_cast<Id>(value.GetNumber());
            if (present(L"issued_us") && value.GetNumber() > data.GetNamedNumber(L"issued_us"))
                row.invalidAcceptance = true;
            row.observation.fields += std::format(R"(,"first_acceptance_us":{})", *row.reportedAcceptance);
        } else {
            row.invalidAcceptance = true;
            row.observation.fields += R"(,"invalid_first_acceptance":true)";
        }
    }
    if (row.event == "input.motion") {
        const auto speed = data.GetNamedNumber(L"speed_mps", 0.);
        row.moving = present(L"command_id") && number(data, L"command_id") &&
            data.GetNamedBoolean(L"connected", false) && !data.GetNamedBoolean(L"parking_brake", true) &&
            std::abs(speed) > .02 && std::abs(speed) <= 5. / 3.6 && speed * data.GetNamedNumber(L"gear", 0.) > 0;
    }
    if ((row.control && row.event == "safety.parked") || row.accepted)
        row.parked = data.GetNamedBoolean(L"connected", false) && data.GetNamedBoolean(L"parking_brake", false) &&
            std::abs(data.GetNamedNumber(L"speed_mps", 1.)) <= .02;
    if (row.event == "attempt.requested") {
        if (present(L"job_id")) row.target.job = number(data, L"job_id");
        row.observation.fields += typedFields(data, {L"job_id"}, {L"debug_recording"});
    }
    if (number(json, L"schema_version") != 1 || text(L"run_id") != run ||
        (row.process != "plugin" && row.process != "core") || !digits(row.instance) ||
        !events.contains(row.event) || !reasons.contains(row.reason) || !timestamp(row.utc) || !row.seq)
        throw std::invalid_argument("unknown record");
    return row;
}
}
