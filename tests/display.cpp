#include "check.hpp"
#include "keyboard.hpp"
#include "display.hpp"
#include "hint.hpp"

using namespace dp;

int main() try {
    CHECK(SetEnvironmentVariableA("DOCKPILOT_DRIVING_KEYS", "65,68,87"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_BRAKE_KEYS", "83"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_START_KEY", "90"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_EXIT_KEY", "88"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_VIEW_KEYS", "90"));
    Keyboard keyboard;
    CHECK(!keyboard.configure(true));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_VIEW_KEYS", "49,50"));
    CHECK(keyboard.configure(true));
    CHECK(SetEnvironmentVariableA("SIM_KEYS", "Z2"));
    bool focused{};
    auto keys = keyboard.read(focused);
    CHECK(focused && keys.start && !keys.driving && keyboard.view());

    CHECK(SetEnvironmentVariableA("DOCKPILOT_HINT_X", "100"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_HINT_Y", "100"));
    CHECK(SetEnvironmentVariableA("DOCKPILOT_HINT_SIZE", "24"));
    Display display;
    std::jthread ui([&](std::stop_token stop) { display.run(stop); });
    CHECK(hint().empty());
    Id now = 100, attempt = 42;
    auto tick = [&](Status status) {
        return display.tick(now, attempt, status, keyboard.view(), true, keyboard.exit, false);
    };
    CHECK(SetEnvironmentVariableA("SIM_KEYS", "Z"));
    Status change{.phase = Phase::switching, .view = 2, .requestedView = 1};
    CHECK(tick(change) == 0);
    eventually([] { return hint().find(L"即将切换") != std::wstring::npos; });
    auto window = panel();
    auto style = GetWindowLongPtrW(window, GWL_EXSTYLE);
    CHECK((style & WS_EX_NOACTIVATE) && (style & WS_EX_TRANSPARENT) && (style & WS_EX_LAYERED));
    RECT bounds{};
    CHECK(GetWindowRect(window, &bounds));
    CHECK(bounds.right == -24000 + 1920 && bounds.bottom == -24000 + 1080);
    auto font = reinterpret_cast<HFONT>(SendMessageW(window, WM_GETFONT, 0, 0));
    LOGFONTW description{};
    CHECK(GetObjectW(font, sizeof description, &description));
    CHECK(description.lfHeight == -24);
    auto notice = hint();
    CHECK(notice.find(L"#42") != notice.npos);
    CHECK(notice.find(L"系统制动") != notice.npos);
    CHECK(notice.find(L"X") != notice.npos);
    CHECK(tick(change) == 0);
    now += 500000;
    CHECK(tick(change) == 0);
    now += 500000;
    CHECK(tick(change) == 1);
    CHECK(tick(change) == 0);
    CHECK(tick({.phase = Phase::reversing, .view = 1}) == 0);
    CHECK(tick({.phase = Phase::completed}) == 2);
    CHECK(tick({.phase = Phase::completed}) == 0);
    ++attempt;
    CHECK(tick(change) == 0);
    eventually([] { return hint().find(L"#43") != std::wstring::npos; });
    CHECK(tick(change) == 0);
    now += 1100000;
    CHECK(tick(change) == 1);
    CHECK(SetEnvironmentVariableA("SIM_KEYS", "1"));
    CHECK(tick({.phase = Phase::reversing, .view = 1}) == 0);
    CHECK(SetEnvironmentVariableA("SIM_KEYS", ""));
    CHECK(tick(change) == 0);
    CHECK(tick({.phase = Phase::player}) == 0);
    ++attempt;
    CHECK(SetEnvironmentVariableA("SIM_KEYS", "2"));
    CHECK(tick(change) == 0);
    eventually([] { return hint().find(L"#44") != std::wstring::npos; });
    CHECK(SetEnvironmentVariableA("SIM_KEYS", ""));
    CHECK(tick(change) == 0);
    now += 1100000;
    CHECK(tick(change) == 0);
    CHECK(hint().find(L"保留") != std::wstring::npos);
    CHECK(tick({.phase = Phase::rejected, .reason = {"INVALID_PROFILE"}}) == 0);
    tick({.phase = Phase::idle});
    eventually([] { return hint().find(L"未启动") != std::wstring::npos; });
    CHECK(hint().find(L"玩家驾驶") != std::wstring::npos);
    CHECK(hint().find(L"INVALID_PROFILE") != std::wstring::npos);
    CHECK(hint().find(L"标定") != std::wstring::npos);
    ++attempt;
    auto see = [&](Status status, std::wstring_view prompt) {
        CHECK(!tick(status));
        eventually([&] { return hint().find(prompt) != std::wstring::npos; });
        auto text = hint();
        CHECK(text.find(L"#45") != text.npos);
        CHECK(text.find(L"按 X 退出") != text.npos);
        CHECK(text.find(L"系统") != text.npos);
    };
    see({Phase::checking}, L"检查");
    see({Phase::ready, {"BRAKE_HELD"}}, L"松开");
    see({Phase::planning}, L"规划");
    see({Phase::adjusting}, L"调整");
    see({Phase::reversing}, L"倒车");
    see({Phase::waiting, {"BLOCKED"}}, L"等待");
    see({Phase::resuming, {}, 3}, L"3 秒");
    see({Phase::accepted}, L"核实驻车");
    tick({Phase::completed});
    eventually([] { return hint().find(L"游戏已认可停靠，驻车已确认") != std::wstring::npos; });
    CHECK(hint().find(L"玩家驾驶") != std::wstring::npos);
    ++attempt;
    tick({Phase::checking});
    tick({Phase::takeover, {"CORE_LOST"}});
    tick({Phase::incomplete, {"CORE_LOST"}});
    eventually([] { return hint().find(L"立即接管") != std::wstring::npos; });
    CHECK(hint().find(L"停车未确认") != std::wstring::npos);
    CHECK(hint().find(L"玩家驾驶") == std::wstring::npos);
    tick({Phase::player, {"EXIT"}});
    eventually([] { return hint().find(L"已接管") != std::wstring::npos; });
    ++attempt;
    display.tick(now, attempt, {Phase::incomplete, {"NO_SAFE_PLAN"}}, false, true, keyboard.exit, true);
    eventually([] { return hint().find(L"未完成") != std::wstring::npos; });
    CHECK(hint().find(L"诊断受限") != std::wstring::npos);
    CHECK(hint().find(L"NO_SAFE_PLAN") != std::wstring::npos);
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << "\n";
    return 1;
}
