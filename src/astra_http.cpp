#include "astra.hpp"
#include "log.hpp"
#include <winhttp.h>
#include <memory>

namespace dp::astra {
namespace {
void require(bool ok) {
    if (!ok) throw std::runtime_error("Astra unavailable");
}
auto handle(HINTERNET value) {
    require(value != nullptr);
    return std::unique_ptr<void, decltype(&WinHttpCloseHandle)>(value, WinHttpCloseHandle);
}

std::wstring setting(const wchar_t* name) {
    wchar_t value[1024]{};
    const auto size = GetEnvironmentVariableW(name, value, DWORD(std::size(value)));
    return size < std::size(value) ? std::wstring(value, size) : std::wstring{};
}

bool permitsPlanning() {
    return enabled(L"DOCKPILOT_ASTRA_OPENAI") && setting(L"DOCKPILOT_ASTRA_FIELDS") == planningFields;
}

struct Endpoint {
    std::wstring approved, host, path;
    INTERNET_PORT port;
};

std::optional<Endpoint> parseEndpoint(std::wstring url) {
    if (!url.starts_with(L"https://") || url.find_first_of(L"@?#\\%") != url.npos ||
        !std::ranges::all_of(url, [](wchar_t c) { return c > 32 && c < 127; })) return {};
    URL_COMPONENTS parts{};
    parts.dwStructSize = sizeof(parts);
    parts.dwHostNameLength = parts.dwUrlPathLength = parts.dwExtraInfoLength =
        parts.dwUserNameLength = parts.dwPasswordLength = DWORD(-1);
    if (!WinHttpCrackUrl(url.c_str(), DWORD(url.size()), 0, &parts) || parts.nScheme != INTERNET_SCHEME_HTTPS ||
        !parts.nPort || !parts.dwHostNameLength || !parts.dwUrlPathLength || parts.dwExtraInfoLength ||
        parts.dwUserNameLength || parts.dwPasswordLength) return {};
    auto host = std::wstring(parts.lpszHostName, parts.dwHostNameLength);
    auto path = std::wstring(parts.lpszUrlPath, parts.dwUrlPathLength);
    if (!path.ends_with(L"/responses") || path.find(L"//") != path.npos || path.find(L"/./") != path.npos ||
        path.find(L"/../") != path.npos) return {};
    return Endpoint{std::move(url), std::move(host), std::move(path), parts.nPort};
}

std::string post(const Endpoint& endpoint, std::string body) {
    const auto key = setting(L"DOCKPILOT_ASTRA_KEY");
    require(permitsPlanning() && setting(L"DOCKPILOT_ASTRA_ENDPOINT") == endpoint.approved && !key.empty());
    for (wchar_t ch : key) require(ch > 32 && ch < 127);
    auto session = handle(WinHttpOpen(L"DockPilot", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
        WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0));
    require(WinHttpSetTimeouts(session.get(), 5000, 5000, 5000, 30000) != 0);
    auto server = handle(WinHttpConnect(session.get(), endpoint.host.c_str(), endpoint.port, 0));
    auto request = handle(WinHttpOpenRequest(server.get(), L"POST", endpoint.path.c_str(), nullptr,
        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE));
    DWORD disable = WINHTTP_DISABLE_REDIRECTS | WINHTTP_DISABLE_COOKIES | WINHTTP_DISABLE_AUTHENTICATION;
    require(WinHttpSetOption(request.get(), WINHTTP_OPTION_DISABLE_FEATURE, &disable, sizeof(disable)) != 0);
    auto headers = std::wstring(L"Content-Type: application/json\r\nAccept: text/event-stream\r\nAuthorization: Bearer ") + key;
    const DWORD size = DWORD(body.size());
    require(WinHttpSendRequest(request.get(), headers.c_str(), DWORD(headers.size()), body.data(), size, size, 0) != 0);
    require(WinHttpReceiveResponse(request.get(), nullptr) != 0);
    DWORD status{}, length = sizeof(status);
    require(WinHttpQueryHeaders(request.get(), WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
        nullptr, &status, &length, nullptr) && status == 200);
    std::string response;
    const auto start = monoUs();
    for (;;) {
        char buffer[8192];
        DWORD count{};
        require(WinHttpReadData(request.get(), buffer, sizeof(buffer), &count) != 0);
        if (!count) return response;
        require(response.size() + count <= 1024 * 1024 && monoUs() - start < Command::parkingLimitUs);
        response.append(buffer, count);
    }
}
}

Transport openAI() {
    if (!permitsPlanning() || setting(L"DOCKPILOT_ASTRA_KEY").empty()) return {};
    auto endpoint = parseEndpoint(setting(L"DOCKPILOT_ASTRA_ENDPOINT"));
    if (!endpoint) return {};
    return [endpoint = std::move(*endpoint)](std::string body) {
        return post(endpoint, std::move(body));
    };
}
}
