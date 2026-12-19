#pragma once
#include <windows.h>
#include <string>

inline HWND panel() {
    HWND found{};
    EnumWindows([](HWND window, LPARAM param) -> BOOL {
        DWORD pid{};
        GetWindowThreadProcessId(window, &pid);
        if (pid == GetCurrentProcessId() && IsWindowVisible(window)) {
            wchar_t name[32]{};
            GetClassNameW(window, name, 32);
            if (std::wstring_view(name) == L"Static") {
                *reinterpret_cast<HWND*>(param) = window;
                return FALSE;
            }
        }
        return TRUE;
    }, reinterpret_cast<LPARAM>(&found));
    return found;
}

inline std::wstring hint() {
    wchar_t text[512]{};
    if (auto window = panel()) GetWindowTextW(window, text, 512);
    return text;
}
