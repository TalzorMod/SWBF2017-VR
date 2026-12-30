#include "common/log.hpp"
#include "safety/offline_guard.hpp"
#include "xr/xr_session.hpp"

#include <windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <cstdio>
#include <filesystem>

namespace {

LRESULT CALLBACK smoke_wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    return DefWindowProcW(hwnd, msg, wp, lp);
}

}  // namespace

int main() {
    const std::filesystem::path log_path =
        std::filesystem::current_path() / "smoke_openxr.log";
    swbf2vr::log::init(log_path);

    const auto guard = swbf2vr::safety::evaluate(true);
    std::printf("Guard: %s\n", guard.reason.c_str());

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = smoke_wnd_proc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = L"SWBF2VR_SmokeWnd";
    RegisterClassExW(&wc);

    HWND hwnd = CreateWindowExW(0, wc.lpszClassName, L"SWBF2VR Smoke", WS_OVERLAPPEDWINDOW,
                                0, 0, 1280, 720, nullptr, nullptr, wc.hInstance, nullptr);

    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 1;
    sd.BufferDesc.Width = 1280;
    sd.BufferDesc.Height = 720;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT | DXGI_USAGE_SHADER_INPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    IDXGISwapChain* sc = nullptr;
    ID3D11Device* dev = nullptr;
    ID3D11DeviceContext* ctx = nullptr;

    HRESULT hr = D3D11CreateDeviceAndSwapChain(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
        &fl, 1, D3D11_SDK_VERSION, &sd, &sc, &dev, nullptr, &ctx);
    if (FAILED(hr) || !sc || !dev || !ctx) {
        std::fprintf(stderr, "D3D11CreateDeviceAndSwapChain failed: 0x%08lX\n", hr);
        if (hwnd) DestroyWindow(hwnd);
        return 1;
    }

    ID3D11Texture2D* bb = nullptr;
    ID3D11RenderTargetView* bb_rtv = nullptr;
    if (SUCCEEDED(sc->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&bb))) && bb) {
        dev->CreateRenderTargetView(bb, nullptr, &bb_rtv);
        bb->Release();
    }

    swbf2vr::xr::XrTheaterSession xr;
    xr.set_reticle_scale(0.62f);
    xr.set_reticle_depth_m(12.0f);
    xr.set_sbs_asym_fov(true);
    swbf2vr::xr::ControllerState ctrl{};
    for (int i = 0; i < 5; ++i) {
        if (bb_rtv) {
            const float clear_col[4] = {0.05f, 0.1f, 0.25f, 1.0f};
            ctx->ClearRenderTargetView(bb_rtv, clear_col);
        }
        xr.tick_frame(sc, dev, ctx, swbf2vr::xr::RenderMode::Theater,
                      2.8f, 2.2f, 0.0f, 0.65f, 1.0f, 0.65f, ctrl);
        Sleep(10);
    }

    for (int i = 0; i < 5; ++i) {
        swbf2vr::xr::EyeRenderTargetPose left_eye{};
        swbf2vr::xr::EyeRenderTargetPose right_eye{};
        if (i > 0) {
            xr.acquire_stereo_pair(left_eye, right_eye);
        }
        if (bb_rtv) {
            const float clear_col[4] = {0.1f, 0.25f, 0.2f, 1.0f};
            ctx->ClearRenderTargetView(bb_rtv, clear_col);
        }
        xr.tick_frame(sc, dev, ctx, swbf2vr::xr::RenderMode::StereoSBS,
                      2.8f, 2.2f, 0.0f, 0.65f, 1.0f, 0.65f, ctrl);
        Sleep(10);
    }

    const auto sbs_st = xr.status();
    std::printf("  StereoSBS: frames_submitted=%llu q=%u eye_swap=%ux%u reticle=%d reticle_scale=%.2f sbs_fov=%s fps=%.1f frame_ms=%.2f (game=%.2f wait=%.2f blit=%.2f end=%.2f) period_ms=%.2f\n",
                static_cast<unsigned long long>(sbs_st.frames_submitted),
                sbs_st.pending_queue_depth,
                sbs_st.eye_width, sbs_st.eye_height,
                sbs_st.vr_reticle ? 1 : 0,
                sbs_st.reticle_scale,
                sbs_st.sbs_asym_fov ? "asym" : "sym",
                sbs_st.avg_fps, sbs_st.avg_frame_ms,
                sbs_st.avg_game_ms, sbs_st.avg_wait_ms, sbs_st.avg_blit_ms, sbs_st.avg_end_ms,
                sbs_st.predicted_period_ms);

    ID3D11Texture2D* mono_native_bb = nullptr;
    if (SUCCEEDED(sc->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&mono_native_bb))) &&
        mono_native_bb) {
        ID3D11Texture2D* mock_native[2]{mono_native_bb, mono_native_bb};
        for (int i = 0; i < 5; ++i) {
            int mono_eye = -1;
            swbf2vr::xr::EyeRenderTargetPose mono_pose{};
            if (i > 0) {
                xr.acquire_eye_camera(true, mono_eye, mono_pose);
            }
            if (bb_rtv) {
                const float clear_col[4] = {0.15f, 0.2f, 0.3f, 1.0f};
                ctx->ClearRenderTargetView(bb_rtv, clear_col);
            }
            xr.tick_frame(sc, dev, ctx, swbf2vr::xr::RenderMode::Mono6DOF,
                          2.8f, 2.2f, 0.0f, 0.65f, 1.0f, 0.65f, ctrl, mock_native, false);
            Sleep(10);
        }
        mono_native_bb->Release();
        const auto mono_st = xr.status();
        std::printf("  Mono6DOF: frames_submitted=%llu native_rt=%d reticle=%d\n",
                    static_cast<unsigned long long>(mono_st.frames_submitted),
                    mono_st.native_eye_rt ? 1 : 0,
                    mono_st.vr_reticle ? 1 : 0);
    }

    for (int i = 0; i < 6; ++i) {
        int pred_eye = -1;
        swbf2vr::xr::EyeRenderTargetPose pred_pose{};
        if (i > 0) {
            xr.acquire_eye_camera(true, pred_eye, pred_pose);
        }
        if (bb_rtv) {
            const float clear_col[4] = {(i % 2 == 0) ? 0.2f : 0.05f, 0.15f, 0.35f, 1.0f};
            ctx->ClearRenderTargetView(bb_rtv, clear_col);
        }
        xr.tick_frame(sc, dev, ctx, swbf2vr::xr::RenderMode::StereoAER,
                      2.8f, 2.2f, 0.0f, 0.65f, 1.0f, 0.65f, ctrl);
        Sleep(10);
    }

    int active_eye = -1;
    swbf2vr::xr::EyeRenderTargetPose eye_pose{};
    const bool have_eye = xr.get_active_eye_camera(active_eye, eye_pose);

    const auto st = xr.status();
    std::printf("OpenXR Smoke Result:\n");
    std::printf("  initialized=%d session_running=%d state=%d\n",
                st.initialized ? 1 : 0, st.session_running ? 1 : 0, st.session_state);
    std::printf("  runtime='%s' system='%s'\n",
                st.runtime_name.c_str(), st.system_name.c_str());
    std::printf("  rec_eye=%ux%u eye_swap=%ux%u quad=%ux%u frames_submitted=%llu q=%u fps=%.1f frame_ms=%.2f (game=%.2f wait=%.2f blit=%.2f end=%.2f) period_ms=%.2f\n",
                st.rec_eye_width, st.rec_eye_height,
                st.eye_width, st.eye_height,
                st.quad_width, st.quad_height,
                static_cast<unsigned long long>(st.frames_submitted),
                st.pending_queue_depth,
                st.avg_fps, st.avg_frame_ms,
                st.avg_game_ms, st.avg_wait_ms, st.avg_blit_ms, st.avg_end_ms,
                st.predicted_period_ms);
    std::printf("  active_eye=%d eye_pose_valid=%d rel_pos=(%.3f,%.3f,%.3f) eye_fov=(%.5f,%.5f,%.5f,%.5f)\n",
                active_eye, have_eye ? 1 : 0,
                eye_pose.rel_pos.x, eye_pose.rel_pos.y, eye_pose.rel_pos.z,
                eye_pose.fov.left, eye_pose.fov.right, eye_pose.fov.up, eye_pose.fov.down);
    if (st.head_valid) {
        std::printf("  head_pos=(%.3f,%.3f,%.3f)\n", st.head_pos.x, st.head_pos.y, st.head_pos.z);
    }
    if (st.views_valid) {
        std::printf("  ipd=%.1fmm L_fov=(%.1f,%.1f,%.1f,%.1f)deg R_fov=(%.1f,%.1f,%.1f,%.1f)deg\n",
                    st.ipd_m * 1000.0f,
                    st.left_fov_deg[0], st.left_fov_deg[1], st.left_fov_deg[2], st.left_fov_deg[3],
                    st.right_fov_deg[0], st.right_fov_deg[1], st.right_fov_deg[2], st.right_fov_deg[3]);
    }
    if (!st.last_error.empty()) {
        std::printf("  note='%s'\n", st.last_error.c_str());
    }

    xr.shutdown();
    if (bb_rtv) bb_rtv->Release();
    ctx->Release();
    dev->Release();
    sc->Release();
    DestroyWindow(hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    swbf2vr::log::shutdown();

    // Success if OpenXR runtime loaded cleanly (even if headset is currently asleep/idle)
    return st.runtime_name.empty() ? 1 : 0;
}
