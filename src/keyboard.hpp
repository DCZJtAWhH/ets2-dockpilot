#pragma once
#include "control.hpp"
#include <windows.h>
#include <array>
#include <charconv>
#include <string_view>

namespace dp {
struct Keyboard {
    static constexpr std::string_view defaultDriving = "65,68,87,37,39,38,16,17,32";
    int start{}, exit{};
    std::array<int, 32> driving{}, brakes{}, views{};
    bool customDriving{};

    static auto snapshot(bool& focused) {
#ifdef DOCKPILOT_FAKE_KEYS
        char pressed[64]{};
        GetEnvironmentVariableA("SIM_KEYS", pressed, sizeof pressed);
        focused = pressed[0] != '-';
        return [pressed](int key) { return std::string_view(pressed).find(char(key)) != std::string_view::npos; };
#else
        DWORD pid{};
        GetWindowThreadProcessId(GetForegroundWindow(), &pid);
        focused = pid == GetCurrentProcessId();
        return [](int key) { return (GetAsyncKeyState(key) & 0x8000) != 0; };
#endif
    }

    bool view() const {
        bool focused{};
        auto down = snapshot(focused);
        if (!focused) return false;
        for (int key : views) {
            if (!key) break;
            if (down(key)) return true;
        }
        return false;
    }

    Keys read(bool& focused) const {
        auto down = snapshot(focused);
        if (!focused) return {};
        Keys keys{down(start), down(exit)};
        for (size_t i = 0; i < driving.size() && driving[i]; ++i) {
            if (!down(driving[i])) continue;
            static constexpr const char* actions[]{"STEERING", "STEERING", "THROTTLE",
                "STEERING", "STEERING", "THROTTLE", "SHIFT", "SHIFT", "PARK"};
            keys.driving = true;
            keys.action = customDriving ? "DRIVING" : actions[i];
            break;
        }
        for (unsigned i = 0; i < brakes.size() && brakes[i]; ++i)
            if (down(brakes[i])) keys.brakes |= 1u << i;
        return keys;
    }

    bool configure(bool parking = false) {
        std::array<bool, 256> used{};
        auto parse = [&](const char* name, std::string_view defaults, int* keys, size_t count) {
            char buffer[128];
            auto length = GetEnvironmentVariableA(name, buffer, sizeof buffer);
            if (length >= sizeof buffer || (!length && GetLastError() != ERROR_ENVVAR_NOT_FOUND))
                return false;
            auto list = length ? std::string_view(buffer, length) : defaults;
            if (keys == driving.data()) customDriving = list != defaultDriving;
            for (size_t i = 0; i < count; ++i) {
                auto& key = keys[i];
                auto end = list.data() + list.size();
                auto [next, ec] = std::from_chars(list.data(), end, key);
                if (ec != std::errc{} || key < VK_BACK || key > 254) return false;
                // A generic modifier also fires for either physical side.
                int group = key >= VK_LSHIFT && key <= VK_RMENU ? VK_SHIFT + (key - VK_LSHIFT) / 2 : key;
                if (used[group]) return false;
                used[group] = true;
                if (next == end) return true;
                if (*next != ',') return false;
                list.remove_prefix(next + 1 - list.data());
            }
            return false;
        };
        return parse("DOCKPILOT_START_KEY", "219", &start, 1) &&
               parse("DOCKPILOT_EXIT_KEY", "221", &exit, 1) &&
               parse("DOCKPILOT_DRIVING_KEYS", defaultDriving, driving.data(), driving.size()) &&
               parse("DOCKPILOT_BRAKE_KEYS", "83,40", brakes.data(), brakes.size()) &&
               (!parking || parse("DOCKPILOT_VIEW_KEYS", "49,50,51,52,53,54,55,56,57", views.data(), views.size()));
    }
};
}
