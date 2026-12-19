#pragma once
#include "observation.hpp"
#include <d3d11.h>
#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Graphics.Capture.h>
#include <winrt/Windows.Graphics.DirectX.Direct3D11.h>
#include <windows.graphics.capture.interop.h>
#include <windows.graphics.directx.direct3d11.interop.h>

namespace dp {
namespace gfx = winrt::Windows::Graphics;

// One foreground game window, never the desktop. The worker owns the device and polls
// a bounded pool so the SDK and pipe threads never wait for graphics or compression.
class WindowCapture {
    winrt::com_ptr<ID3D11Device> device;
    winrt::com_ptr<ID3D11DeviceContext> context;
    winrt::com_ptr<ID3D11Texture2D> staging;
    gfx::Capture::Direct3D11CaptureFramePool pool{nullptr};
    gfx::Capture::GraphicsCaptureSession session{nullptr};
    gfx::SizeInt32 size{};
public:
    HWND window;
    explicit WindowCapture(HWND hwnd) : window(hwnd) {
        using namespace winrt;
        auto factory = get_activation_factory<gfx::Capture::GraphicsCaptureItem, IGraphicsCaptureItemInterop>();
        gfx::Capture::GraphicsCaptureItem item{nullptr};
        check_hresult(factory->CreateForWindow(hwnd, guid_of<gfx::Capture::GraphicsCaptureItem>(), put_abi(item)));
        size = item.Size();
        check_hresult(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr,
            D3D11_CREATE_DEVICE_BGRA_SUPPORT, nullptr, 0, D3D11_SDK_VERSION, device.put(), nullptr, context.put()));
        com_ptr<::IInspectable> inspectable;
        check_hresult(CreateDirect3D11DeviceFromDXGIDevice(device.as<IDXGIDevice>().get(), inspectable.put()));
        pool = gfx::Capture::Direct3D11CaptureFramePool::CreateFreeThreaded(
            inspectable.as<gfx::DirectX::Direct3D11::IDirect3DDevice>(),
            gfx::DirectX::DirectXPixelFormat::B8G8R8A8UIntNormalized, 2, size);
        session = pool.CreateCaptureSession(item);
        session.StartCapture();
    }
    ~WindowCapture() {
        try { session.Close(); pool.Close(); } catch (...) {}
    }

    Frame next() {
        auto frame = pool.TryGetNextFrame();
        if (!frame) return {};
        if (auto newer = pool.TryGetNextFrame()) frame = newer;
        auto content = frame.ContentSize();
        if (content.Width != size.Width || content.Height != size.Height)
            throw std::runtime_error("window resized");
        using Access = ::Windows::Graphics::DirectX::Direct3D11::IDirect3DDxgiInterfaceAccess;
        winrt::com_ptr<ID3D11Texture2D> texture;
        winrt::check_hresult(frame.Surface().as<Access>()->GetInterface(IID_PPV_ARGS(texture.put())));
        if (!staging) {
            D3D11_TEXTURE2D_DESC desc{};
            texture->GetDesc(&desc);
            desc.Usage = D3D11_USAGE_STAGING;
            desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
            desc.BindFlags = desc.MiscFlags = 0;
            winrt::check_hresult(device->CreateTexture2D(&desc, nullptr, staging.put()));
        }
        // SystemRelativeTime and MSVC steady_clock are QPC-based, in 100 ns and us here.
        Frame result{static_cast<Id>(frame.SystemRelativeTime().count() / 10)};
        context->CopyResource(staging.get(), texture.get());
        D3D11_MAPPED_SUBRESOURCE mapped{};
        winrt::check_hresult(context->Map(staging.get(), 0, D3D11_MAP_READ, 0, &mapped));
        try {
            cv::Mat pixels(size.Height, size.Width, CV_8UC4, mapped.pData, mapped.RowPitch);
            cv::cvtColor(pixels, result.image, cv::COLOR_BGRA2BGR);
        } catch (...) {
            context->Unmap(staging.get(), 0);
            throw;
        }
        context->Unmap(staging.get(), 0);
        return result;
    }
};

class GameCapture {
    DWORD game;
    std::optional<WindowCapture> capture;
    Id retry{};
public:
    explicit GameCapture(DWORD pid) : game(pid) {}
    Frame poll(bool enabled) {
        auto window = GetForegroundWindow();
        DWORD pid{};
        if (window) GetWindowThreadProcessId(window, &pid);
        if (!enabled || !game || pid != game || IsIconic(window)) {
            capture.reset();
            return {};
        }
        if (monoUs() < retry) return {};
        try {
            if (!capture || capture->window != window) capture.emplace(window);
            return capture->next();
        } catch (...) {
            capture.reset();
            retry = monoUs() + 1000000;
            return {};
        }
    }
};
}
