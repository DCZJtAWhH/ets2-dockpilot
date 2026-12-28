#pragma once
#include "check.hpp"
#include "link.hpp"

// Keep the simulated image independent of the diagnostics disk. The host
// and its parking-core share manual-reset events for the lifetime of a run.
class ImageSignal {
    dp::Handle event;
public:
    ImageSignal(DWORD game, const wchar_t* name)
        : event(CreateEventW(nullptr, TRUE, FALSE,
                (L"Local\\DockPilotTest-" + std::to_wstring(game) + L"-" + name).c_str())) {
        CHECK(event);
    }
    void set(bool visible = true) {
        CHECK(visible ? SetEvent(event.value) : ResetEvent(event.value));
    }
    bool visible() const {
        auto result = WaitForSingleObject(event.value, 0);
        CHECK(result == WAIT_OBJECT_0 || result == WAIT_TIMEOUT);
        return result == WAIT_OBJECT_0;
    }
};

struct ParkingSignals {
    DWORD game;
    ImageSignal allowed{game, L"allowed"};
    ImageSignal lyon{game, L"lyon"};
    ImageSignal alternateView{game, L"alternate-view"};
    ImageSignal blind{game, L"blind"};
    ImageSignal blocked{game, L"blocked"};
    ImageSignal intrusion{game, L"intrusion"};
    ImageSignal contact{game, L"contact"};
    ImageSignal paced{game, L"paced"};
    ImageSignal brief{game, L"brief"};
    ImageSignal slowFrame{game, L"slow-frame"};
    ImageSignal delayed{game, L"delayed"};
};
