#pragma once
#include "control.hpp"
#include <windows.h>
#include <atomic>
#include <charconv>
#include <algorithm>
#include <format>
#include <mutex>
#include <thread>
#include <utility>

namespace dp {
class Display {
    struct Notice {
        Id attempt{};
        Status status{};
        int exitKey{};
        bool limited{}, retained{};
        ULONGLONG until{};
    };
    std::mutex mutex;
    Notice current;
    // The input callback owns camera state. Only the UI thread touches HWNDs.
    std::atomic<ULONGLONG> rendered{};
    std::atomic<Id> announced{};
    std::atomic<Id> countdown{};
    Id active{}, notified{};
    unsigned original{};
    bool overridden{}, switched{};
    static bool finished(Phase phase) {
        return phase == Phase::completed || phase == Phase::rejected || phase == Phase::player ||
            phase == Phase::incomplete || phase == Phase::takeover;
    }
    unsigned camera(Id now, Id attempt, const Status& status, bool playerView, bool focused) {
        if (active != attempt) {
            active = attempt;
            original = 0;
            notified = 0;
            overridden = switched = false;
        }
        if (playerView || !focused) overridden = true;
        if (overridden) return 0;
        if (original && status.view) {
            if (status.view != original) switched = true;
            else if (switched) overridden = true;
        }
        if (finished(status.phase)) {
            overridden = true;
            return switched && status.view != original ? original : 0;
        }
        if (original || status.phase != Phase::switching || announced != attempt) return 0;
        if (!notified) notified = now;
        if (now - notified < 1000000 || status.requestedView == status.view ||
            (status.view != 1 && status.view != 2) ||
            (status.requestedView != 1 && status.requestedView != 2)) return 0;
        original = status.view;
        return status.requestedView;
    }
    static std::wstring exitName(int key) {
        wchar_t text[64]{};
        auto code = MapVirtualKeyW(key, MAPVK_VK_TO_VSC_EX);
        auto extended = (code >> 8) == 0xe0 ? 1 << 24 : 0;
        if (code && GetKeyNameTextW(((code & 255) << 16) | extended, text, 64)) return text;
        return std::format(L"VK {}", key);
    }
    static std::wstring phaseName(const Notice& n, std::string_view reason) {
        switch (n.status.phase) {
        case Phase::interpreting: return L"已制动，等待 Astra 判读";
        case Phase::checking: return L"检查入库条件";
        case Phase::switching: return n.retained ? L"保留玩家视角" : L"即将切换原生视角";
        case Phase::ready: return reason == "BRAKE_HELD" ? L"请松开行车制动" : L"复核起步条件";
        case Phase::planning:
            if (reason == "STAGE_REACHED") return L"阶段停稳，等待 Astra 重新规划";
            if (reason == "ACTION_STOPPED") return L"已停稳，复核下一段";
            return L"规划路线";
        case Phase::adjusting: return L"调整车组姿态";
        case Phase::reversing: return L"倒车入库";
        case Phase::waiting:
            if (reason == "BRAKE_HELD") return L"遇阻等待，松开行车制动后复核";
            if (reason == "ALIGNED") return L"等待游戏停靠认可";
            return reason == "BLOCKED" ? L"遇阻等待" : L"正在制动";
        case Phase::resuming: return std::format(L"{} 秒后继续", n.status.seconds);
        case Phase::accepted: return L"游戏已认可停靠，正在核实驻车";
        case Phase::takeover: return L"请立即接管，停车未确认";
        case Phase::player: return L"你已接管，自动入库已退出";
        case Phase::incomplete: return L"未完成";
        case Phase::rejected: return L"未启动";
        case Phase::completed: return L"游戏已认可停靠，驻车已确认，可自行卸货";
        default: return L"待命";
        }
    }
    static std::wstring_view explain(std::string_view reason) {
        if (reason == "BLOCKED") return L"停车空间不足";
        if (reason == "BLOCKED_TIMEOUT") return L"遇阻等待超时";
        if (reason == "MOVING") return L"请先停稳车组";
        if (reason == "TRAILER_DISCONNECTED") return L"挂车未连接";
        if (reason == "STEERABLE_TRAILER") return L"暂不支持可转向挂车";
        if (reason == "UNKNOWN_TRAILER_AXLES") return L"挂车轴型未知";
        if (reason == "INVALID_TRAILER_GEOMETRY") return L"挂车几何数据缺失或无效";
        if (reason == "NO_JOB") return L"当前没有货运任务";
        if (reason == "INVALID_PROFILE") return L"缺少匹配的标定";
        if (reason == "UNSUPPORTED_BUILD") return L"当前游戏版本尚未适配";
        if (reason == "UNSUPPORTED") return L"当前游戏与标定组合未经验证";
        if (reason == "NOT_RECOGNIZED") return L"游戏尚未认可停靠";
        if (reason == "RECOGNITION_LIMIT") return L"微调方案超出限制";
        if (reason == "CONTACT_RISK") return L"无法排除碰撞";
        if (reason == "OLD_PROMPT") return L"无法确认提示属于本次停车";
        if (reason == "NOT_READY") return L"请核对车组、任务和停车条件";
        if (reason == "ALREADY_ACCEPTED") return L"游戏已认可停靠，请保持原位";
        if (reason == "UNCONFIRMED") return L"无法确认安全";
        if (reason == "VIEW_LOST") return L"视角或画面不可用";
        if (reason == "ASTRA_VIEW_UNAVAILABLE") return L"没有可用于复核的新视角";
        if (reason == "ASTRA_DISABLED") return L"未许可 Astra 地址和外发字段";
        if (reason == "ASTRA_EVIDENCE") return L"无法复核 Astra 现场证据";
        if (reason == "ASTRA_UNAVAILABLE") return L"Astra 暂不可用";
        if (reason == "ASTRA_STOP") return L"Astra 建议保持停车";
        if (reason == "WHEEL_MISSING" || reason == "WHEEL_UNSUBSCRIBED") return L"末轴轮角不可用";
        if (reason == "REAR_AXLE_LIMIT") return L"末轴轮角超出标定范围";
        if (reason == "TARGET_CHANGED") return L"目标车位失效";
        if (reason == "NO_SAFE_PLAN") return L"未找到安全路线";
        if (reason == "NO_PROGRESS") return L"调整无进展";
        if (reason == "PLAN_TIMEOUT" || reason == "EXPIRED") return L"已超时";
        if (reason == "CORE_LOST") return L"后台失联";
        if (reason == "FOLD_LIMIT") return L"铰接角过大";
        if (reason == "PARK_FAILED") return L"驻车未确认";
        if (reason == "SHIFT_FAILED") return L"换挡未确认";
        if (reason == "NO_RESPONSE") return L"控制未生效";
        if (reason == "STALE_TELEMETRY") return L"遥测中断";
        return L"";
    }
    static std::wstring caption(const Notice& n) {
        auto& s = n.status;
        std::string_view reason(s.reason.data(), strnlen_s(s.reason.data(), s.reason.size()));
        auto owner = s.phase == Phase::reversing || s.phase == Phase::adjusting ? L"系统驾驶" : L"系统制动";
        auto control = finished(s.phase) ? std::wstring(L"玩家驾驶") :
            std::format(L"{}    按 {} 退出", owner, exitName(n.exitKey));
        if (s.phase == Phase::takeover) control = std::format(L"接管请求    按 {} 退出", exitName(n.exitKey));
        auto detail = phaseName(n, reason);
        if (auto message = explain(reason); !message.empty()) detail += std::format(L"  {}", message);
        return std::format(L"DockPilot  #{}    {}\r\n{}   {}{}", n.attempt, control, detail,
                           std::wstring(reason.begin(), reason.end()), n.limited ? L"    诊断受限" : L"");
    }

    static int preference(const char* name, int value, int low, int high) {
        char buffer[8]{};
        auto length = GetEnvironmentVariableA(name, buffer, sizeof buffer);
        if (!length || length >= sizeof buffer) return value;
        int option{};
        auto [end, error] = std::from_chars(buffer, buffer + length, option);
        if (error != std::errc{} || end != buffer + length || option < low || option > high) return value;
        return option;
    }
    static bool gameArea(RECT& rect) {
#ifdef DOCKPILOT_FAKE_KEYS
        rect = {-24000, -24000, -24000 + 1920, -24000 + 1080};
        return true;
#else
        HWND game = GetForegroundWindow();
        DWORD pid{};
        POINT point{};
        if (!game || !GetWindowThreadProcessId(game, &pid) || pid != GetCurrentProcessId() ||
            !GetClientRect(game, &rect) || !ClientToScreen(game, &point)) return false;
        return OffsetRect(&rect, point.x, point.y) != FALSE;
#endif
    }

    void refresh(HWND window, std::stop_token stop, int size, int x, int y) {
        std::wstring previous;
        while (!stop.stop_requested()) {
            MSG msg{};
            while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) DispatchMessageW(&msg);
            Notice n;
            {
                std::lock_guard lock(mutex);
                n = current;
            }
            RECT rect{};
            auto now = GetTickCount64();
            bool valid = gameArea(rect) && rect.right - rect.left >= 22 * size && rect.bottom - rect.top >= 6 * size;
            Id visible{};
            if (valid && n.attempt && (!n.until || now < n.until)) {
                auto text = caption(n);
                auto width = std::min<int>(36 * size, rect.right - rect.left);
                auto height = size * (width < 32 * size ? 6 : 4);
                int left = rect.left + (rect.right - rect.left - width) * x / 100;
                int top = rect.top + (rect.bottom - rect.top - height) * y / 100;
                valid = (text == previous || SetWindowTextW(window, text.c_str())) &&
                    SetWindowPos(window, HWND_TOPMOST, left, top, width, height, SWP_NOACTIVATE | SWP_SHOWWINDOW) &&
                    UpdateWindow(window);
                if (valid) {
                    previous = std::move(text);
                    if (n.status.phase == Phase::switching) announced = n.attempt;
                    if (n.status.phase == Phase::resuming) visible = n.status.resumeRound;
                }
            } else if (IsWindowVisible(window)) ShowWindow(window, SW_HIDE);
            countdown = visible;
            rendered = valid ? now : 0;
            MsgWaitForMultipleObjectsEx(0, nullptr, 100, QS_SENDMESSAGE, MWMO_INPUTAVAILABLE);
        }
    }

public:
    Id visibleCountdown() const { return countdown.load(); }
    bool ready() const {
#ifdef DOCKPILOT_FAKE_KEYS
        return true;
#else
        auto last = rendered.load();
        return last && GetTickCount64() - last < 500;
#endif
    }
    unsigned tick(Id now, Id attempt, const Status& status, bool playerView, bool focused, int exitKey, bool limited) {
        if (!attempt || status.phase == Phase::idle) return 0;
        unsigned pulse = camera(now, attempt, status, playerView, focused);
        ULONGLONG until = finished(status.phase) ? GetTickCount64() + 10000 : 0;
        std::lock_guard lock(mutex);
        if (attempt == current.attempt && current.status.phase == Phase::takeover &&
            status.phase == Phase::incomplete) return 0;
        current = {attempt, status, exitKey, limited, overridden, until};
        return pulse;
    }

    void run(std::stop_token stop) {
        auto window = CreateWindowExW(WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW,
            L"STATIC", L"", WS_POPUP | WS_BORDER | SS_CENTER | SS_NOPREFIX, 0, 0, 0, 0,
            nullptr, nullptr, nullptr, nullptr);
        if (!window) return;
        int size = preference("DOCKPILOT_HINT_SIZE", 20, 16, 32);
        int x = preference("DOCKPILOT_HINT_X", 50, 0, 100);
        int y = preference("DOCKPILOT_HINT_Y", 4, 0, 100);
        HFONT font = CreateFontW(-size, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
            OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH, L"Microsoft YaHei UI");
        if (font && SetLayeredWindowAttributes(window, 0, 235, LWA_ALPHA)) {
            SendMessageW(window, WM_SETFONT, reinterpret_cast<WPARAM>(font), FALSE);
            try {
                refresh(window, stop, size, x, y);
            } catch (...) {
                // Fail closed on UI errors. The SDK continues to handle player input.
            }
        }
        countdown = 0;
        rendered = 0;
        DestroyWindow(window);
        if (font) DeleteObject(font);
    }
};
}
