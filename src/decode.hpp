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

inline Id number(const JsonObject& object, const wchar_t* key) {
    double value = object.GetNamedNumber(key);
    if (value < 0 || value > 9007199254740991.0 || value != std::floor(value))
        throw std::invalid_argument("invalid counter");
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

// Rebuild from typed fields and known codes. Never forward raw input or data objects.
inline Row decode(std::string_view line, std::string_view run) {
    static const std::set<std::string> events{
        "plugin.loaded", "plugin.stopped", "core.started", "core.stopped", "core.launch",
        "core.ready", "core.disconnected", "core.restart", "core.disabled", "heartbeat",
        "self_check.passed", "self_check.failed", "attempt.requested", "attempt.rejected",
        "attempt.finished", "attempt.interrupted"};
    static const std::set<std::string> reasons{
        "", "M1_DISABLED", "INVALID_HELLO", "START_FAILED", "CORE_EXITED", "PIPE_LOST",
        "VERSION_MISMATCH", "SELF_CHECK_FAILED", "HEARTBEAT_TIMEOUT", "INVALID_HEARTBEAT",
        "RESTART_LIMIT", "RECORD_INTERRUPTED"};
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
    if (number(json, L"schema_version") != 1 || text(L"run_id") != run ||
        (row.process != "plugin" && row.process != "core") || !digits(row.instance) ||
        !events.contains(row.event) || !reasons.contains(row.reason) || !timestamp(row.utc) || !row.seq)
        throw std::invalid_argument("unknown record");
    return row;
}
}
