#pragma once
#include "hint.hpp"

void camera(const fs::path& root) {
    auto out = sample("Z");
    CHECK(out.brake == 1 && !viewPulse);
    bool announced{};
    eventually([&] {
        out = sample("Z", out);
        CHECK(out.brake == 1 && !out.throttle && !out.up && !out.down);
        CHECK(messages.find("authorization.granted") == std::string::npos);
        if (!announced) {
            CHECK(!viewPulse);
            auto text = hint();
            announced = text.find(L"即将切换") != text.npos && text.find(L"按 X 退出") != text.npos;
        }
        return viewPulse != 0;
    });
    CHECK(announced && viewPulse == 1);
    std::ofstream(root / "DockPilot" / "switched");
    eventually([&] {
        out = sample("Z", out);
        CHECK(!viewPulse && !out.throttle);
        return messages.find("authorization.granted") != std::string::npos;
    });
    CHECK(sample("X", out) == dp::Output{});
    CHECK(viewPulse == 2);
    CHECK(messages.find("takeover.player EXIT") != std::string::npos);
    CHECK(sample("") == dp::Output{} && !viewPulse);
    eventually([] { return hint().find(L"已接管") != std::wstring::npos; });
}
