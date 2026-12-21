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

std::string post(std::string body) {
    wchar_t key[512]{};
    auto n = GetEnvironmentVariableW(L"DOCKPILOT_ASTRA_KEY", key, DWORD(std::size(key)));
    require(enabled(L"DOCKPILOT_ASTRA_OPENAI") && n && n < std::size(key));
    for (wchar_t ch : std::wstring_view(key)) require(ch > 32 && ch < 127);
    auto session = handle(WinHttpOpen(L"DockPilot", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
        WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0));
    require(WinHttpSetTimeouts(session.get(), 5000, 5000, 5000, 30000) != 0);
    auto server = handle(WinHttpConnect(session.get(), L"api.openai.com", INTERNET_DEFAULT_HTTPS_PORT, 0));
    auto request = handle(WinHttpOpenRequest(server.get(), L"POST", L"/v1/responses", nullptr,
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
    if (!enabled(L"DOCKPILOT_ASTRA_OPENAI") || !GetEnvironmentVariableW(L"DOCKPILOT_ASTRA_KEY", nullptr, 0))
        return {};
    return post;
}
}
