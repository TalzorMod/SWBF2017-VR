#include "core/core.hpp"

#include "common/config.hpp"
#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "common/version.hpp"
#include "control/pipe_server.hpp"
#include "engine/firing_data.hpp"
#include "engine/frostbite.hpp"
#include "hooks/aim_hook.hpp"
#include "hooks/camera_hook.hpp"
#include "hooks/muzzle.hpp"
#include "hooks/present_hook.hpp"
#include "hooks/sky_hook.hpp"
#include "hooks/stereo_sbs_hook.hpp"
#include "hooks/xinput_hook.hpp"
#include "safety/offline_guard.hpp"
#include "xr/vr_menu.hpp"
#include "xr/xr_session.hpp"

#include <MinHook.h>
#include <windows.h>
#include <xinput.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

namespace swbf2vr::core {

namespace {

std::filesystem::path get_exe_dir() {
    wchar_t buf[MAX_PATH]{};
    GetModuleFileNameW(nullptr, buf, MAX_PATH);
    return std::filesystem::path(buf).parent_path();
}

std::mutex g_cfg_mutex;
config::Config g_cfg{};
config::WeaponOffsetSwitcher g_weapon_offsets;
std::filesystem::path g_ini_path;
xr::XrTheaterSession g_xr;

std::atomic<int> g_render_mode{static_cast<int>(xr::RenderMode::Theater)};
std::atomic<bool> g_shutting_down{false};
std::atomic<bool> g_pending_enter_vr{false};
std::atomic<bool> g_pending_leave_vr{false};
std::atomic<bool> g_pending_mode_refresh{false};
std::atomic<int> g_pending_menu_cmd{0};  // 0=none, 1=open, 2=close, 3=toggle
std::atomic<int> g_pending_mode_cmd{-1}; // -1=none, >=0 RenderMode from pipe thread

float g_saved_res_scale = 1.0f;
bool g_have_saved_res_scale = false;
bool g_hid_ui_for_sbs = false;

bool g_prev_f5 = false;
bool g_prev_f6 = false;
bool g_prev_f7 = false;
bool g_prev_f8 = false;
bool g_prev_f9 = false;
bool g_prev_f10 = false;
bool g_prev_f11 = false;

bool g_prev_aim_live = false;
bool g_prev_two_handed = false;
bool g_prev_menu_nav_active = false;
bool g_prev_in_menu_diorama = false;
bool g_prev_raw_dpad_down = false;
bool g_suppress_b_after_menu_close = false;
bool g_had_gameplay_this_level = false;
bool g_parked_cursor_this_level = false;
bool g_logged_menu_dpad_this_level = false;
bool g_logged_menu_btn_this_level = false;
bool g_last_xr_ctrl_active = false;
uint64_t g_xr_input_frames = 0;
bool g_menu_changed = false;
bool g_menu_was_open = false;
uint64_t g_prev_respawn_count = 0;
uint64_t g_prev_client_state_gen = 0;
uint64_t g_last_perf_log_ms = 0;
uint64_t g_quit_confirm_until_ms = 0;
float g_smoothed_vignette = 0.0f;
uint64_t g_last_vignette_ms = 0;
uint64_t g_snap_vignette_until_ms = 0;
std::atomic<bool> g_core_hooks_installed{false};
std::atomic<bool> g_logged_cam_state{false};
xr::ControllerShortcutProcessor g_shortcuts;
xr::StickDpadProcessor g_stick_dpad;
xr::MenuNavigationDetector g_menu_nav;
xr::MenuStickDpadProcessor g_menu_stick_dpad;
xr::MainMenuEscHelper g_main_menu_esc;
xr::SnapTurnProcessor g_snap_turn;
xr::PhysicalGestureDetector g_gestures;
xr::VrMenu g_vr_menu;
xr::DisplayKeepAwakeTracker g_display_keep_awake;

void update_vr_display_keep_awake(bool want_awake, uint64_t now_ms) {
    const xr::DisplayKeepAwakeAction act = g_display_keep_awake.update(want_awake, now_ms);
    if (act == xr::DisplayKeepAwakeAction::Engage || act == xr::DisplayKeepAwakeAction::Refresh) {
        SetThreadExecutionState(ES_CONTINUOUS | ES_DISPLAY_REQUIRED | ES_SYSTEM_REQUIRED);
        if (act == xr::DisplayKeepAwakeAction::Engage) {
            log::write("core: VR display keep-awake ENGAGED (prevents monitor sleep / HDR drop)");
        }
    } else if (act == xr::DisplayKeepAwakeAction::Release) {
        SetThreadExecutionState(ES_CONTINUOUS);
        log::write("core: VR display keep-awake released");
    }
}

void disarm_vr_hooks_for_shutdown();
void disarm_vr_hooks_for_process_exit_lockfree();

hooks::AimMode parse_aim_mode(const std::string& s) {
    if (s == "hand") return hooks::AimMode::Hand;
    if (s == "off") return hooks::AimMode::Off;
    return hooks::AimMode::Head;
}

const char* mode_name(xr::RenderMode m) {
    switch (m) {
        case xr::RenderMode::Theater: return "theater";
        case xr::RenderMode::StereoSBS: return "stereo_sbs";
        case xr::RenderMode::Mono6DOF: return "mono";
        case xr::RenderMode::StereoAER: return "stereo_aer";
    }
    return "theater";
}

engine::VrQualityConfig build_vr_quality_config(xr::RenderMode mode, const config::Config& cfg) {
    engine::VrQualityConfig q{};
    q.resample_mode = engine::parse_resample_mode(cfg.vr_resample_mode);
    q.taa_sharpness = cfg.vr_taa_sharpness;
    q.lod_scale = cfg.vr_lod_scale;
    q.mip_bias = cfg.vr_mip_bias;
    q.force_anisotropy = cfg.vr_anisotropy;
    q.enable_local_reflections = cfg.vr_local_reflections;
    q.enable_shadow_culling = cfg.vr_shadow_culling;
    if (mode == xr::RenderMode::StereoSBS) {
        q.aa_mode = engine::parse_aa_mode(cfg.sbs_aa_mode);
        q.enable_hbao = cfg.vr_hbao;
        // Disable cross-eye temporal HBAO (DynamicAOTemporalFilterEnable = 0, matching Vanilla SWBF2 2017)
        // and cross-eye volumetric fog/lighting temporal integration in StereoSBS: Frostbite's HBAO
        // temporal table (0x14405A368[viewIdx*0x270]+0x260) is allocated per-rebuild for the active
        // view count without bounds checks in 0x1415E8930, causing erratic left-eye-only AO shadow
        // shifts on Quest/SteamVR while spatial per-eye HBAO and per-eye Root0/Root1 TAA stay clean.
        q.allow_temporal_ao = false;
        q.allow_temporal_volumetrics = false;
        // Exact 1:1 native eye resolution: skip 2-pass LanczosSeparable to save fullscreen passes.
        if (cfg.sbs_native_rt && std::fabs(cfg.sbs_res_scale - 1.0f) < 1e-3f) {
            q.resample_mode = engine::offsets::kResampleLinear;
        }
    } else if (mode == xr::RenderMode::Mono6DOF) {
        q.aa_mode = cfg.mono_taa ? engine::offsets::kAaModeTemporalAA
                                 : engine::parse_aa_mode(cfg.sbs_aa_mode);
        q.enable_hbao = cfg.vr_hbao;
        q.allow_temporal_ao = cfg.mono_taa;
        q.allow_temporal_volumetrics = cfg.mono_taa;
        if (cfg.sbs_native_rt) {
            q.resample_mode = engine::offsets::kResampleLinear;
        }
    } else {
        q.aa_mode = engine::offsets::kAaModeFxaaHigh;
        q.enable_hbao = false;
        q.allow_temporal_ao = false;
        q.allow_temporal_volumetrics = false;
        q.enable_shadow_culling = false;
    }
    return q;
}

void log_aim_diag(const char* tag, xr::RenderMode mode, const xr::XrStatusSnapshot& xr_st) {
    if (mode == xr::RenderMode::Theater) {
        return;
    }
    const hooks::HeadAimState aim_st = hooks::get_head_aim_state();
    constexpr float kRadToDeg = 57.2957795f;
    float base_tf[16]{};
    float base_yaw_deg = 0.0f;
    float base_pitch_deg = 0.0f;
    const bool have_base = hooks::get_base_game_transform(base_tf);
    if (have_base) {
        const float len_xz = std::hypot(base_tf[8], base_tf[10]);
        base_yaw_deg = std::atan2(base_tf[8], base_tf[10]) * kRadToDeg;
        base_pitch_deg = std::atan2(-base_tf[9], len_xz) * kRadToDeg;
    }
    const math::Vec3 rel{
        xr_st.head_pos.x - xr_st.anchor_pos.x,
        xr_st.head_pos.y - xr_st.anchor_pos.y,
        xr_st.head_pos.z - xr_st.anchor_pos.z,
    };
    log::write("diag[%s]: mode=%s src=%s live=%d head=(%.2f,%.2f,%.2f)deg views_y=(%.2f,%.2f)deg hand=(%.2f,%.2f)deg aim=(%.2f,%.2f)deg game=(%.2f,%.2f)deg base=(%.2f,%.2f)deg rel_xr=(%.2f,%.2f,%.2f)m retL=(%.4f,%.4f) retR=(%.4f,%.4f)",
               tag, mode_name(mode), aim_st.is_hand ? "hand" : "head", aim_st.live ? 1 : 0,
               xr_st.head_euler_deg[0], xr_st.head_euler_deg[1], xr_st.head_euler_deg[2],
               xr_st.view_yaw_deg[0], xr_st.view_yaw_deg[1],
               xr_st.right_hand_euler_deg[0], xr_st.right_hand_euler_deg[1],
               aim_st.applied_yaw * kRadToDeg, aim_st.applied_pitch * kRadToDeg,
               aim_st.last_game_yaw * kRadToDeg, aim_st.last_game_pitch * kRadToDeg,
               base_yaw_deg, base_pitch_deg,
               rel.x, rel.y, rel.z,
               xr_st.last_ret_u[0], xr_st.last_ret_v[0],
               xr_st.last_ret_u[1], xr_st.last_ret_v[1]);
}

void switch_mode(xr::RenderMode next_mode) {
    if (next_mode != xr::RenderMode::Theater) {
        const auto& syms = engine::symbols();
        if (!syms.resolved || !syms.render_view_update_fn || !syms.build_world_views_fn ||
            !syms.wvd_push_back_fn || !syms.game_renderer_ptr) {
            log::write("core: %s refused, required Frostbite symbols were not resolved",
                       mode_name(next_mode));
            return;
        }
        if (!g_core_hooks_installed.load(std::memory_order_acquire)) {
            log::write("core: %s refused, core VR engine hooks were not installed (staying in Theater)",
                       mode_name(next_mode));
            return;
        }
    }
    const xr::RenderMode prev = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    if (prev != xr::RenderMode::Theater && prev != next_mode) {
        const auto xr_st = g_xr.status();
        const auto spikes = g_xr.consume_perf_window_stats();
        const int active_delay = (prev == xr::RenderMode::StereoAER) ? xr_st.stereo_delay : xr_st.vr_delay;
        const std::string sbs_extra =
            (prev == xr::RenderMode::StereoSBS || prev == xr::RenderMode::Mono6DOF)
                ? (" | " + hooks::format_aim_sync() + " | " + hooks::format_turning() + " | " + hooks::format_sbs_status() + " | " + hooks::format_sky_status())
                : std::string();
        log::write("core: leave %s -> fps=%.1f frame=%.2fms (game=%.2f wait=%.2f blit=%.2f end=%.2f dxgi=%.2f) max=%.1fms(g=%.1f) spikes(>16=%u,>25=%u) period=%.2fms q=%u(drop=%llu miss=%llu) delay=%d eye=%ux%u%s",
                   mode_name(prev), xr_st.avg_fps, xr_st.avg_frame_ms,
                   xr_st.avg_game_ms, xr_st.avg_wait_ms, xr_st.avg_blit_ms, xr_st.avg_end_ms,
                   hooks::get_avg_dxgi_present_ms(),
                   spikes.max_frame_ms, spikes.max_game_ms,
                   spikes.spikes_16ms, spikes.spikes_25ms,
                   xr_st.predicted_period_ms, xr_st.pending_queue_depth,
                   static_cast<unsigned long long>(xr_st.queue_drops),
                   static_cast<unsigned long long>(xr_st.queue_misses),
                   active_delay,
                   xr_st.eye_width, xr_st.eye_height, sbs_extra.c_str());
        log_aim_diag("leave", prev, xr_st);
    }
    g_render_mode.store(static_cast<int>(next_mode), std::memory_order_relaxed);
    bool aim_enabled_cfg = true;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        aim_enabled_cfg = (parse_aim_mode(g_cfg.aim_mode) != hooks::AimMode::Off);
    }
    if (next_mode != xr::RenderMode::Theater) {
        hooks::set_present_force_no_vsync(true);
        hooks::set_camera_override_active(true);
        const hooks::WorldViewMode wvm =
            (next_mode == xr::RenderMode::StereoSBS)
                ? hooks::WorldViewMode::StereoSBS
                : ((next_mode == xr::RenderMode::Mono6DOF)
                       ? hooks::WorldViewMode::NativeMono
                       : hooks::WorldViewMode::Off);
        hooks::set_world_view_mode(wvm);
        hooks::set_sky_projective_fix_active(true);
        if (next_mode != xr::RenderMode::StereoSBS && next_mode != xr::RenderMode::Mono6DOF) {
            hooks::set_native_eye_render_targets({});
            engine::release_native_eye_targets();
        }
        g_xr.recenter();
        hooks::set_head_aim_active(aim_enabled_cfg);
        hooks::request_aim_recenter();
        g_logged_cam_state.store(false, std::memory_order_relaxed);
        g_last_perf_log_ms = GetTickCount64() - 10000ull;
        if (prev == xr::RenderMode::Theater) {
            g_pending_enter_vr.store(true, std::memory_order_relaxed);
        } else if (prev != next_mode) {
            g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        }
    } else {
        hooks::set_present_force_no_vsync(false);
        hooks::set_native_eye_render_targets({});
        engine::release_native_eye_targets();
        hooks::set_world_view_mode(hooks::WorldViewMode::Off);
        hooks::set_sky_projective_fix_active(false);
        hooks::set_camera_override_active(false);
        hooks::set_head_aim_active(false);
        g_logged_cam_state.store(false, std::memory_order_relaxed);
        if (prev != xr::RenderMode::Theater) {
            g_pending_leave_vr.store(true, std::memory_order_relaxed);
        }
    }
    log::write("core: render mode -> %s", mode_name(next_mode));
}

void trigger_toggle_first_person(const char* src) {
    hooks::pulse_virtual_buttons(XINPUT_GAMEPAD_DPAD_DOWN, 750);
    log::write("core: %s -> pulse DPAD_DOWN (750ms) for 1P/3P toggle", src);
}

void trigger_toggle_hud(const char* src) {
    const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    bool native_rt_cfg = true;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        native_rt_cfg = g_cfg.sbs_native_rt;
    }
    // Only toggle Frostbite's global UISettings.DrawEnable in legacy non-native-RT StereoSBS.
    // In Theater or Native-RT modes, always toggle VR HUD overlay cleanly so the Main Menu can never vanish.
    const bool legacy_sbs_ui_toggle = (!native_rt_cfg && cur == xr::RenderMode::StereoSBS);
    if (!legacy_sbs_ui_toggle) {
        bool next_hud = true;
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud = !g_cfg.vr_hud;
            next_hud = g_cfg.vr_hud;
        }
        if (next_hud) {
            bool cur_ui = true;
            if (engine::get_ui_draw(cur_ui) && !cur_ui) {
                engine::set_ui_draw(true);
            }
        }
        g_xr.set_vr_hud(next_hud);
        log::write("core: %s -> vr_hud=%d", src, next_hud ? 1 : 0);
    } else {
        g_hid_ui_for_sbs = false;
        bool cur_ui = true;
        engine::get_ui_draw(cur_ui);
        log::write("core: %s -> %s", src, engine::set_ui_draw(!cur_ui).c_str());
    }
}

void trigger_cycle_vr_mode(const char* src) {
    const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    if (cur == xr::RenderMode::Theater) {
        switch_mode(xr::RenderMode::StereoSBS);
    } else if (cur == xr::RenderMode::StereoSBS) {
        switch_mode(xr::RenderMode::Mono6DOF);
    } else {
        switch_mode(xr::RenderMode::Theater);
    }
    log::write("core: %s -> cycle VR mode (Theater/StereoSBS/Mono6DOF)", src);
}

void trigger_recenter(const char* src) {
    const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    log_aim_diag(src, cur, g_xr.status());
    g_xr.recenter();
    hooks::request_aim_recenter();
}

void trigger_toggle_aim_mode(const char* src) {
    std::string prev_am;
    std::string next_am;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        prev_am = g_cfg.aim_mode;
        const auto pm = parse_aim_mode(prev_am);
        const hooks::AimMode nm = (pm == hooks::AimMode::Head)
            ? hooks::AimMode::Hand
            : hooks::AimMode::Head;
        next_am = hooks::aim_mode_name(nm);
        g_cfg.aim_mode = next_am;
        g_cfg.head_aim = true;
    }
    const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    log_aim_diag(src, cur, g_xr.status());
    hooks::set_head_aim_active(cur != xr::RenderMode::Theater);
    if (prev_am == "off") {
        g_xr.recenter();
        hooks::request_aim_recenter();
    }
    log::write("core: %s -> aim_mode=%s", src, next_am.c_str());
}

int parse_reticle_style_int(const std::string& s) {
    return (s == "dot") ? 1 : 0;
}

const char* menu_mode_label(xr::RenderMode m) {
    switch (m) {
        case xr::RenderMode::Theater:   return "Theater";
        case xr::RenderMode::StereoSBS: return "StereoSBS";
        case xr::RenderMode::Mono6DOF:  return "Mono6DOF";
        case xr::RenderMode::StereoAER: return "StereoAER";
    }
    return "Theater";
}

std::mutex g_save_thread_mutex;
std::thread g_save_thread;
std::atomic<bool> g_bb_fmt_dirty{false};

// Persists In-VR menu edits automatically when the menu closes (off the render thread = 0 ms hitch).
void save_after_menu_close() {
    const bool open = g_vr_menu.is_open();
    const bool closed = g_menu_was_open && !open;
    g_menu_was_open = open;
    if (!closed || !g_menu_changed || g_ini_path.empty()) return;
    g_menu_changed = false;
    config::Config snap{};
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        snap = g_weapon_offsets.for_saving(g_cfg);
    }
    std::lock_guard<std::mutex> tlock(g_save_thread_mutex);
    if (g_save_thread.joinable()) {
        g_save_thread.join();
    }
    g_save_thread = std::thread([snap, path = g_ini_path] {
        static std::mutex busy;
        std::lock_guard<std::mutex> lock(busy);
        log::write("menu: closed, settings saved -> %s", config::save(path, snap) ? "OK" : "FAILED");
    });
}

void apply_vr_menu_action(const xr::VrMenuAction& act, uint64_t now_ms) {
    if (!act.adjust) {
        return;
    }
    if (act.item >= xr::VrMenuItemId::WeaponOwn && act.item <= xr::VrMenuItemId::MuzzleRight &&
        act.item != xr::VrMenuItemId::FireFromGun && hooks::muzzle::weapon_pending()) {
        g_vr_menu.set_toast("ONE MOMENT: CHECKING YOUR GUN", now_ms, 1500u);
        return;
    }
    const bool prev_menu_changed = g_menu_changed;
    if (act.item != xr::VrMenuItemId::RenderMode && act.item != xr::VrMenuItemId::Recenter &&
        act.item != xr::VrMenuItemId::QuitGame) {
        g_menu_changed = (act.item != xr::VrMenuItemId::SaveConfig);
    }
    const int dir = (act.delta < 0) ? -1 : 1;
    switch (act.item) {
        case xr::VrMenuItemId::RenderMode: {
            const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
            const xr::RenderMode order[3] = {
                xr::RenderMode::Theater, xr::RenderMode::StereoSBS, xr::RenderMode::Mono6DOF
            };
            int idx = 1;
            if (cur == xr::RenderMode::Theater) idx = 0;
            else if (cur == xr::RenderMode::Mono6DOF) idx = 2;
            const int next = (idx + dir + 3) % 3;
            switch_mode(order[next]);
            break;
        }
        case xr::VrMenuItemId::AimMode: {
            const char* order[3] = {"head", "hand", "off"};
            std::string prev_am;
            std::string next_am;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                prev_am = g_cfg.aim_mode;
                int idx = (prev_am == "hand") ? 1 : ((prev_am == "off") ? 2 : 0);
                next_am = order[(idx + dir + 3) % 3];
                g_cfg.aim_mode = next_am;
                g_cfg.head_aim = (next_am != "off");
            }
            const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
            hooks::set_head_aim_active(next_am != "off" && cur != xr::RenderMode::Theater);
            if (prev_am == "off" || next_am == "off") {
                g_xr.recenter();
                hooks::request_aim_recenter();
            }
            log::write("menu: aim_mode -> %s", next_am.c_str());
            break;
        }
        case xr::VrMenuItemId::LocomotionMode: {
            std::string next_lm;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.locomotion_mode = (g_cfg.locomotion_mode == "hand") ? "head" : "hand";
                next_lm = g_cfg.locomotion_mode;
            }
            log::write("menu: locomotion_mode -> %s", next_lm.c_str());
            break;
        }
        case xr::VrMenuItemId::AaMode: {
            const char* order[4] = {"smaa", "taa", "fxaa", "none"};
            std::string next_aa;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                int idx = 0;
                for (int i = 0; i < 4; ++i) {
                    if (g_cfg.sbs_aa_mode == order[i]) { idx = i; break; }
                }
                next_aa = order[(idx + dir + 4) % 4];
                g_cfg.sbs_aa_mode = next_aa;
            }
            g_pending_mode_refresh.store(true, std::memory_order_relaxed);
            log::write("menu: sbs_aa_mode -> %s", next_aa.c_str());
            break;
        }
        case xr::VrMenuItemId::StereoHbao: {
            bool en = true;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.vr_hbao = !g_cfg.vr_hbao;
                en = g_cfg.vr_hbao;
            }
            g_pending_mode_refresh.store(true, std::memory_order_relaxed);
            log::write("menu: vr_hbao -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::VrScale: {
            float sc = 0.85f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.vr_scale + dir * 0.05f) * 20.0f) / 20.0f;
                g_cfg.vr_scale = std::clamp(stepped, 0.50f, 1.00f);
                sc = g_cfg.vr_scale;
            }
            log::write("menu: vr_scale -> %.2f", sc);
            break;
        }
        case xr::VrMenuItemId::TurnMode: {
            std::string tm;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.turn_mode = (g_cfg.turn_mode == "snap") ? "smooth" : "snap";
                tm = g_cfg.turn_mode;
            }
            g_snap_turn.reset();
            log::write("menu: turn_mode -> %s", tm.c_str());
            break;
        }
        case xr::VrMenuItemId::TurnSpeed: {
            float spd = 180.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.turn_speed_deg = std::clamp(std::round(g_cfg.turn_speed_deg / 10.0f + dir) * 10.0f, 30.0f, 360.0f);
                spd = g_cfg.turn_speed_deg;
            }
            hooks::set_max_turn_speed(spd);
            log::write("menu: turn_speed_deg -> %.0f", spd);
            break;
        }
        case xr::VrMenuItemId::SnapAngle: {
            constexpr float kAngles[5] = {15.0f, 30.0f, 45.0f, 60.0f, 90.0f};
            float next_deg = 30.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                int idx = 1;
                float best_d = 999.0f;
                for (int i = 0; i < 5; ++i) {
                    const float d = std::fabs(g_cfg.snap_turn_deg - kAngles[i]);
                    if (d < best_d) { best_d = d; idx = i; }
                }
                next_deg = kAngles[(idx + dir + 5) % 5];
                g_cfg.snap_turn_deg = next_deg;
            }
            log::write("menu: snap_turn_deg -> %.0f", next_deg);
            break;
        }
        case xr::VrMenuItemId::HorizonLock: {
            bool en = false;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.horizon_lock = !g_cfg.horizon_lock;
                en = g_cfg.horizon_lock;
            }
            log::write("menu: horizon_lock -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::ThumbrestDpad: {
            bool en = false;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.thumbrest_dpad = !g_cfg.thumbrest_dpad;
                en = g_cfg.thumbrest_dpad;
            }
            log::write("menu: thumbrest_dpad -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::ComfortVignette: {
            constexpr float kLevels[6] = {0.0f, 0.20f, 0.35f, 0.50f, 0.65f, 0.80f};
            float next_v = 0.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                int idx = 0;
                float best_d = 999.0f;
                for (int i = 0; i < 6; ++i) {
                    const float d = std::fabs(g_cfg.comfort_vignette - kLevels[i]);
                    if (d < best_d) { best_d = d; idx = i; }
                }
                next_v = kLevels[(idx + dir + 6) % 6];
                g_cfg.comfort_vignette = next_v;
            }
            log::write("menu: comfort_vignette -> %.2f", next_v);
            break;
        }
        case xr::VrMenuItemId::WeaponOwn: {
            bool ok = false;
            bool own = false;
            std::string wname;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                ok = g_weapon_offsets.set_own(g_cfg, !g_weapon_offsets.has_own(g_cfg));
                own = g_weapon_offsets.has_own(g_cfg);
                wname = g_weapon_offsets.weapon();
            }
            log::write("menu: offsets for %s -> %s", wname.c_str(), own ? "own" : "shared");
            if (!ok) {
                g_menu_changed = prev_menu_changed;
                g_vr_menu.set_toast("WEAPON NOT RECOGNISED YET", now_ms, 2200u);
            }
            break;
        }
        case xr::VrMenuItemId::GripRight:
        case xr::VrMenuItemId::GripUp:
        case xr::VrMenuItemId::GripForward:
        case xr::VrMenuItemId::GripAngle:
        case xr::VrMenuItemId::GripReset: {
            config::Config c{};
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                auto step = [dir](float& m) { m = std::clamp(std::round(m * 100.0f + dir) / 100.0f, -0.30f, 0.30f); };
                if (act.item == xr::VrMenuItemId::GripRight) step(g_cfg.grip_right_m);
                else if (act.item == xr::VrMenuItemId::GripUp) step(g_cfg.grip_up_m);
                else if (act.item == xr::VrMenuItemId::GripForward) step(g_cfg.grip_forward_m);
                else if (act.item == xr::VrMenuItemId::GripAngle) {
                    g_cfg.hand_pitch_offset_deg = std::clamp(std::round(g_cfg.hand_pitch_offset_deg) + dir, -45.0f, 45.0f);
                } else {
                    g_cfg.grip_right_m = g_cfg.grip_up_m = g_cfg.grip_forward_m = 0.0f;
                    g_cfg.hand_pitch_offset_deg = 0.0f;
                }
                c = g_cfg;
            }
            if (act.item == xr::VrMenuItemId::GripReset) {
                g_vr_menu.set_toast("GRIP OFFSETS RESET", now_ms);
            }
            log::write("menu: grip -> right=%.2f up=%.2f fwd=%.2f angle=%.0f", c.grip_right_m, c.grip_up_m,
                       c.grip_forward_m, c.hand_pitch_offset_deg);
            break;
        }
        case xr::VrMenuItemId::FireFromGun:
        case xr::VrMenuItemId::MuzzleForward:
        case xr::VrMenuItemId::MuzzleUp:
        case xr::VrMenuItemId::MuzzleRight: {
            config::Config c{};
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                if (act.item == xr::VrMenuItemId::FireFromGun) {
                    g_cfg.fire_from_gun = !g_cfg.fire_from_gun;
                } else if (act.item == xr::VrMenuItemId::MuzzleForward) {
                    g_cfg.muzzle_forward_m = std::clamp(std::round(g_cfg.muzzle_forward_m * 100.0f + 5.0f * dir) / 100.0f, 0.0f, 1.5f);
                } else if (act.item == xr::VrMenuItemId::MuzzleRight) {
                    g_cfg.muzzle_right_m = std::clamp(std::round(g_cfg.muzzle_right_m * 100.0f + dir) / 100.0f, -0.30f, 0.30f);
                } else {
                    g_cfg.muzzle_up_m = std::clamp(std::round(g_cfg.muzzle_up_m * 100.0f + dir) / 100.0f, -0.30f, 0.30f);
                }
                c = g_cfg;
            }
            log::write("menu: fire_from_gun=%d muzzle fwd=%.2f up=%.2f right=%.2f",
                       c.fire_from_gun ? 1 : 0, c.muzzle_forward_m, c.muzzle_up_m, c.muzzle_right_m);
            break;
        }
        case xr::VrMenuItemId::WeaponSmoothing: {
            int lv = 1;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.weapon_smoothing = (g_cfg.weapon_smoothing + dir + 4) % 4;
                lv = g_cfg.weapon_smoothing;
            }
            log::write("menu: weapon_smoothing -> %d", lv);
            break;
        }
        case xr::VrMenuItemId::TwoHandedGrip: {
            bool en = true;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.two_handed_grip = !g_cfg.two_handed_grip;
                en = g_cfg.two_handed_grip;
            }
            g_xr.set_two_handed_grip(en);
            break;
        }
        case xr::VrMenuItemId::LeftHanded: {
            bool lh = false;
            bool sw = false;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                int state = !g_cfg.left_handed ? 0 : (g_cfg.left_handed_swap_sticks ? 2 : 1);
                state = (state + dir + 3) % 3;
                g_cfg.left_handed = (state != 0);
                g_cfg.left_handed_swap_sticks = (state == 2);
                lh = g_cfg.left_handed;
                sw = g_cfg.left_handed_swap_sticks;
            }
            g_xr.set_left_handed(lh);
            log::write("menu: left_handed -> %d (swap_sticks=%d)", lh ? 1 : 0, sw ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::HeightOffset: {
            float h = 0.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.height_offset_m + dir * 0.05f) * 20.0f) / 20.0f;
                g_cfg.height_offset_m = std::clamp(stepped, -0.60f, 0.60f);
                h = g_cfg.height_offset_m;
            }
            g_xr.set_height_offset_m(h);
            break;
        }
        case xr::VrMenuItemId::Force1pHeroes: {
            bool en = true;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.vr_force_1p_heroes = !g_cfg.vr_force_1p_heroes;
                en = g_cfg.vr_force_1p_heroes;
            }
            hooks::set_force_1p_heroes(en);
            log::write("menu: vr_force_1p_heroes -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::Hero1pFwd:
        case xr::VrMenuItemId::Hero1pUp: {
            float fwd = 0.13f;
            float up = 0.02f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                if (act.item == xr::VrMenuItemId::Hero1pFwd) {
                    const float stepped = std::round((g_cfg.hero_1p_fwd_m + dir * 0.02f) * 50.0f) / 50.0f;
                    g_cfg.hero_1p_fwd_m = std::clamp(stepped, -0.20f, 0.60f);
                } else {
                    const float stepped = std::round((g_cfg.hero_1p_up_m + dir * 0.02f) * 50.0f) / 50.0f;
                    g_cfg.hero_1p_up_m = std::clamp(stepped, -0.30f, 0.50f);
                }
                fwd = g_cfg.hero_1p_fwd_m;
                up = g_cfg.hero_1p_up_m;
            }
            hooks::set_hero_1p_offsets(fwd, up);
            log::write("menu: hero_1p offsets -> fwd=%+.2fm up=%+.2fm", fwd, up);
            break;
        }
        case xr::VrMenuItemId::VrHud:
            trigger_toggle_hud("menu:VrHud");
            break;
        case xr::VrMenuItemId::VrHudScale: {
            float sc = 1.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.vr_hud_scale + dir * 0.10f) * 10.0f) / 10.0f;
                g_cfg.vr_hud_scale = std::clamp(stepped, 0.40f, 2.00f);
                sc = g_cfg.vr_hud_scale;
            }
            g_xr.set_vr_hud_scale(sc);
            log::write("menu: vr_hud_scale -> %.2f", sc);
            break;
        }
        case xr::VrMenuItemId::VrHudOpacity: {
            float op = 1.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.vr_hud_opacity + dir * 0.10f) * 10.0f) / 10.0f;
                g_cfg.vr_hud_opacity = std::clamp(stepped, 0.20f, 1.00f);
                op = g_cfg.vr_hud_opacity;
            }
            g_xr.set_vr_hud_opacity(op);
            log::write("menu: vr_hud_opacity -> %.2f", op);
            break;
        }
        case xr::VrMenuItemId::ReticleStyle: {
            bool ret_en = true;
            int style_i = 0;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                int state = !g_cfg.vr_reticle ? 2 : ((g_cfg.reticle_style == "dot") ? 1 : 0);
                state = (state + dir + 3) % 3;
                g_cfg.vr_reticle = (state != 2);
                if (state == 0) g_cfg.reticle_style = "crosshair";
                else if (state == 1) g_cfg.reticle_style = "dot";
                ret_en = g_cfg.vr_reticle;
                style_i = parse_reticle_style_int(g_cfg.reticle_style);
            }
            g_xr.set_vr_reticle(ret_en);
            g_xr.set_reticle_style(style_i);
            break;
        }
        case xr::VrMenuItemId::ReticleScale: {
            float rs = 0.62f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.reticle_scale + dir * 0.05f) * 20.0f) / 20.0f;
                g_cfg.reticle_scale = std::clamp(stepped, 0.15f, 2.00f);
                rs = g_cfg.reticle_scale;
            }
            g_xr.set_reticle_scale(rs);
            log::write("menu: reticle_scale -> %.2f", rs);
            break;
        }
        case xr::VrMenuItemId::MeleeGesture: {
            bool en = true;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.vr_melee_gesture = !g_cfg.vr_melee_gesture;
                en = g_cfg.vr_melee_gesture;
            }
            log::write("menu: vr_melee_gesture -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::CoolingGesture: {
            bool en = false;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.vr_cooling_gesture = !g_cfg.vr_cooling_gesture;
                en = g_cfg.vr_cooling_gesture;
            }
            log::write("menu: vr_cooling_gesture -> %d", en ? 1 : 0);
            break;
        }
        case xr::VrMenuItemId::HapticScale: {
            float hs = 1.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                const float stepped = std::round((g_cfg.haptic_scale + dir * 0.10f) * 10.0f) / 10.0f;
                g_cfg.haptic_scale = std::clamp(stepped, 0.0f, 1.0f);
                hs = g_cfg.haptic_scale;
            }
            log::write("menu: haptic_scale -> %.2f", hs);
            break;
        }
        case xr::VrMenuItemId::Recenter:
            trigger_recenter("menu:Recenter");
            g_vr_menu.set_toast("VIEW & AIM RECENTERED!", now_ms, 1800u);
            break;
        case xr::VrMenuItemId::SaveConfig: {
            config::Config snap{};
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                snap = g_weapon_offsets.for_saving(g_cfg);
            }
            const bool ok = !g_ini_path.empty() && config::save(g_ini_path, snap);
            if (ok) g_menu_changed = false;
            log::write("menu: save_config -> %s (%ls)", ok ? "OK" : "FAILED", g_ini_path.c_str());
            g_vr_menu.set_toast(ok ? "SAVED TO swbf2vr.ini!" : "ERROR SAVING swbf2vr.ini!", now_ms, 2600u);
            break;
        }
        case xr::VrMenuItemId::QuitGame: {
            if (g_quit_confirm_until_ms != 0ull && now_ms < g_quit_confirm_until_ms) {
                g_quit_confirm_until_ms = 0ull;
                if (g_menu_changed && !g_ini_path.empty()) {
                    config::Config snap{};
                    {
                        std::lock_guard<std::mutex> lock(g_cfg_mutex);
                        snap = g_weapon_offsets.for_saving(g_cfg);
                    }
                    const bool saved = config::save(g_ini_path, snap);
                    g_menu_changed = false;
                    log::write("menu: QuitGame saved pending config -> %s", saved ? "OK" : "FAILED");
                }
                g_vr_menu.set_open(false, now_ms);
                const bool posted = hooks::request_game_window_close();
                if (posted) {
                    disarm_vr_hooks_for_shutdown();
                }
                log::write("menu: QuitGame confirmed -> posted WM_CLOSE (ok=%d)",
                           posted ? 1 : 0);
            } else {
                g_quit_confirm_until_ms = now_ms + 4000ull;
                g_vr_menu.set_toast("PRESS A AGAIN TO QUIT GAME", now_ms, 4000u);
            }
            break;
        }
        case xr::VrMenuItemId::Count:
            break;
    }
}

bool provide_camera_pose(bool advance_frame,
                         int& out_eye_idx,
                         xr::EyeRenderTargetPose& out_pose,
                         float& out_world_scale,
                         xr::HeadAimTracking& out_aim) {
    if (!g_xr.acquire_eye_camera(advance_frame, out_eye_idx, out_pose, &out_aim)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    out_world_scale = g_cfg.world_scale;
    return true;
}

bool provide_stereo_pair(const xr::HeadAimTracking* matched_aim,
                         xr::EyeRenderTargetPose& out_left,
                         xr::EyeRenderTargetPose& out_right,
                         float& out_world_scale,
                         float& out_sbs_res_scale) {
    if (!g_xr.acquire_stereo_pair(out_left, out_right, matched_aim)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    out_world_scale = g_cfg.world_scale;
    out_sbs_res_scale = g_cfg.sbs_res_scale;
    return true;
}

std::string handle_pipe_command(const std::string& raw_cmd) {
    if (g_shutting_down.load(std::memory_order_acquire)) {
        return "ERROR shutting down";
    }
    std::istringstream iss(raw_cmd);
    std::string verb;
    iss >> verb;

    if (verb == "ping") {
        return "pong";
    }
    if (verb == "help") {
        return "Commands: ping | status | vr_menu [on|off|toggle] | save_config | vr_mode theater|sbs|stereo|mono | vr_quality balanced|ssaa|native4k|max | turn_mode smooth|snap | turn_speed_deg <30..360> | locomotion_mode head|hand | snap_turn_deg <15..90> | horizon_lock on|off | thumbrest_dpad on|off | weapon_smoothing <0..3> | grip_offset <r> <u> <f> | fire_from_gun on|off | muzzle_offset <fwd> <up> <right> | vr_force_1p_heroes on|off | hero_1p_offset <fwd> <up> | comfort_vignette <0..0.85> | left_handed on|off|sticks | two_handed_grip on|off | height_offset <-0.6..0.6> | reticle_style crosshair|dot | vr_melee_gesture on|off | vr_cooling_gesture on|off | sbs_status | sky_status | sbs_res_scale <0.5..2.0> | sbs_aa_mode smaa|taa|fxaa|none | vr_hbao on|off | vr_local_reflections on|off | vr_shadow_culling on|off | vr_resample_mode lanczos|bicubic_sharp|bicubic|linear | vr_taa_sharpness <0..2> | vr_lod_scale <0.5..4.0> | vr_mip_bias <-1.5..1.0> | vr_anisotropy <-1|0..16> | sbs_native_rt on|off | sbs_fov asym|sym | vr_hud on|off | vr_hud_scale <0.4..2.0> | vr_hud_opacity <0.2..1.0> | vr_hud_depth <0.8..10.0> | vr_hud_mask on|off | vr_weapon_6dof on|off | vr_weapon_y_offset <-0.40..0.20> | haptic_scale <0..1> | haptic_test | controller_shortcuts on|off | vr_reticle on|off | reticle_scale <0.15..2.0> | reticle_depth <1..100> | auto_first_person on|off | toggle_1p | aim_mode head|hand|off|status | hand_pitch <-45..45> | head_aim on|off|status|sign <ys> <ps> | vr_sharpen <0..1> | vr_res_scale <0.5..2.0> | mono_taa on|off | vr_delay <0..2> | stereo_phase | stereo_delay <0..2> | stereo_fov sym|asym | vr_scale <0.25..1.0> | world_scale <0.25..4.0> | ipd_scale <0.0..2.0> | fb_symbols | fb_typeinfo | fb_status | fb_shadows [...] | fb_vtable | fb_scan_rv | fb_rv_trace | fb_vr_clean on|off | fb_fov <deg> | fb_res_scale <0.5..2.0> | fb_ui on|off | dump [path] | peek <hex> <len> | scan <sec> <aob> | recenter | theater on|off | theater size <w> <d>";
    }
    if (verb == "vr_menu") {
        std::string arg;
        iss >> arg;
        if (arg == "on" || arg == "1") {
            g_pending_menu_cmd.store(1, std::memory_order_relaxed);
            return "OK vr_menu=on";
        }
        if (arg == "off" || arg == "0") {
            g_pending_menu_cmd.store(2, std::memory_order_relaxed);
            return "OK vr_menu=off";
        }
        g_pending_menu_cmd.store(3, std::memory_order_relaxed);
        return "OK vr_menu=toggle";
    }
    if (verb == "save_config") {
        config::Config snap{};
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            snap = g_weapon_offsets.for_saving(g_cfg);
        }
        const bool ok = !g_ini_path.empty() && config::save(g_ini_path, snap);
        log::write("pipe: save_config -> %s", ok ? "OK" : "FAILED");
        return ok ? "OK saved swbf2vr.ini" : "ERROR failed to save swbf2vr.ini";
    }
    if (verb == "locomotion_mode") {
        std::string arg;
        iss >> arg;
        if (arg != "head" && arg != "hand") {
            return "ERROR usage: locomotion_mode head|hand";
        }
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.locomotion_mode = arg;
        }
        log::write("pipe: locomotion_mode -> %s", arg.c_str());
        return "OK locomotion_mode=" + arg;
    }
    if (verb == "turn_speed_deg") {
        float deg = 180.0f;
        if (!(iss >> deg)) return "ERROR usage: turn_speed_deg <30..360>";
        const float clamped = std::clamp(deg, 30.0f, 360.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.turn_speed_deg = clamped;
        }
        hooks::set_max_turn_speed(clamped);
        std::ostringstream o;
        o << "OK turn_speed_deg=" << clamped;
        return o.str();
    }
    if (verb == "fire_from_gun") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: fire_from_gun on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.fire_from_gun = en;
        }
        std::ostringstream o;
        o << "OK fire_from_gun=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "muzzle_offset") {
        float fwd = 0.85f, up = 0.12f, right = -0.05f;
        if (!(iss >> fwd >> up >> right)) return "ERROR usage: muzzle_offset <fwd_m> <up_m> <right_m>";
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.muzzle_forward_m = std::clamp(fwd, 0.0f, 1.5f);
            g_cfg.muzzle_up_m = std::clamp(up, -0.30f, 0.30f);
            g_cfg.muzzle_right_m = std::clamp(right, -0.30f, 0.30f);
        }
        std::ostringstream o;
        o << "OK muzzle_offset=(" << std::clamp(fwd, 0.0f, 1.5f) << ","
          << std::clamp(up, -0.30f, 0.30f) << "," << std::clamp(right, -0.30f, 0.30f) << ")";
        return o.str();
    }
    if (verb == "turn_mode") {
        std::string arg;
        iss >> arg;
        if (arg != "smooth" && arg != "snap") {
            return "ERROR usage: turn_mode smooth|snap";
        }
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.turn_mode = arg;
        }
        log::write("pipe: turn_mode -> %s", arg.c_str());
        return "OK turn_mode=" + arg;
    }
    if (verb == "snap_turn_deg") {
        float deg = 30.0f;
        if (!(iss >> deg)) return "ERROR usage: snap_turn_deg <15..90>";
        const float clamped = std::clamp(deg, 15.0f, 90.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.snap_turn_deg = clamped;
        }
        std::ostringstream o;
        o << "OK snap_turn_deg=" << clamped;
        return o.str();
    }
    if (verb == "comfort_vignette") {
        float v = 0.0f;
        if (!(iss >> v)) return "ERROR usage: comfort_vignette <0.0..0.85>";
        const float clamped = std::clamp(v, 0.0f, 0.85f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.comfort_vignette = clamped;
        }
        std::ostringstream o;
        o << "OK comfort_vignette=" << clamped;
        return o.str();
    }
    if (verb == "horizon_lock") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: horizon_lock on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.horizon_lock = en;
        }
        hooks::set_horizon_lock(en);
        std::ostringstream o;
        o << "OK horizon_lock=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "thumbrest_dpad") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: thumbrest_dpad on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.thumbrest_dpad = en;
        }
        std::ostringstream o;
        o << "OK thumbrest_dpad=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "weapon_smoothing") {
        int lv = 1;
        if (!(iss >> lv)) return "ERROR usage: weapon_smoothing <0..3>";
        const int clamped = std::clamp(lv, 0, 3);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.weapon_smoothing = clamped;
        }
        g_xr.set_weapon_smoothing(clamped);
        std::ostringstream o;
        o << "OK weapon_smoothing=" << clamped;
        return o.str();
    }
    if (verb == "grip_offset") {
        float rx = 0.0f, uy = 0.0f, fz = 0.0f;
        if (!(iss >> rx >> uy >> fz)) return "ERROR usage: grip_offset <right_m> <up_m> <fwd_m>";
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.grip_right_m = std::clamp(rx, -0.30f, 0.30f);
            g_cfg.grip_up_m = std::clamp(uy, -0.30f, 0.30f);
            g_cfg.grip_forward_m = std::clamp(fz, -0.30f, 0.30f);
        }
        std::ostringstream o;
        o << "OK grip_offset=(" << std::clamp(rx, -0.30f, 0.30f) << ","
          << std::clamp(uy, -0.30f, 0.30f) << "," << std::clamp(fz, -0.30f, 0.30f) << ")";
        return o.str();
    }
    if (verb == "left_handed") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0" && arg != "sticks") {
            return "ERROR usage: left_handed on|off|sticks";
        }
        const bool lh = (arg == "on" || arg == "1" || arg == "sticks");
        const bool swap_st = (arg == "sticks");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.left_handed = lh;
            g_cfg.left_handed_swap_sticks = swap_st;
        }
        g_xr.set_left_handed(lh);
        std::ostringstream o;
        o << "OK left_handed=" << (lh ? 1 : 0) << " swap_sticks=" << (swap_st ? 1 : 0);
        return o.str();
    }
    if (verb == "two_handed_grip") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: two_handed_grip on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.two_handed_grip = en;
        }
        g_xr.set_two_handed_grip(en);
        std::ostringstream o;
        o << "OK two_handed_grip=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "height_offset") {
        float h = 0.0f;
        if (!(iss >> h)) return "ERROR usage: height_offset <-0.60..0.60>";
        const float clamped = std::clamp(h, -0.60f, 0.60f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.height_offset_m = clamped;
        }
        g_xr.set_height_offset_m(clamped);
        std::ostringstream o;
        o << "OK height_offset=" << clamped;
        return o.str();
    }
    if (verb == "reticle_style") {
        std::string arg;
        iss >> arg;
        if (arg != "crosshair" && arg != "dot") {
            return "ERROR usage: reticle_style crosshair|dot";
        }
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.reticle_style = arg;
        }
        g_xr.set_reticle_style(parse_reticle_style_int(arg));
        return "OK reticle_style=" + arg;
    }
    if (verb == "vr_melee_gesture") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: vr_melee_gesture on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_melee_gesture = en;
        }
        std::ostringstream o;
        o << "OK vr_melee_gesture=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_cooling_gesture") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "1" && arg != "off" && arg != "0") {
            return "ERROR usage: vr_cooling_gesture on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_cooling_gesture = en;
        }
        std::ostringstream o;
        o << "OK vr_cooling_gesture=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "recenter") {
        g_xr.recenter();
        hooks::request_aim_recenter();
        return "OK recentered";
    }
    if (verb == "aim_mode") {
        std::string arg;
        iss >> arg;
        if (arg == "status" || arg.empty()) {
            std::string cur_m;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                cur_m = g_cfg.aim_mode;
            }
            return "aim_mode=" + cur_m + " " + hooks::format_aim_status();
        }
        if (arg == "head" || arg == "hand" || arg == "off") {
            std::string prev_m;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                prev_m = g_cfg.aim_mode;
                g_cfg.aim_mode = arg;
                g_cfg.head_aim = (arg != "off");
            }
            const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
            const bool en = (arg != "off");
            hooks::set_head_aim_active(en && cur != xr::RenderMode::Theater);
            if (prev_m == "off" || arg == "off") {
                g_xr.recenter();
                hooks::request_aim_recenter();
            }
            log::write("pipe: aim_mode -> %s", arg.c_str());
            return "OK aim_mode=" + arg + " " + hooks::format_aim_status();
        }
        return "ERROR usage: aim_mode head|hand|off|status";
    }
    if (verb == "hand_pitch") {
        float deg = 0.0f;
        if (!(iss >> deg)) return "ERROR usage: hand_pitch <-45..45>";
        const float clamped = std::clamp(deg, -45.0f, 45.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.hand_pitch_offset_deg = clamped;
        }
        std::ostringstream o;
        o << "OK hand_pitch=" << clamped;
        return o.str();
    }
    if (verb == "head_aim") {
        std::string arg;
        iss >> arg;
        if (arg == "status" || arg.empty()) {
            return hooks::format_aim_status();
        }
        if (arg == "on" || arg == "1" || arg == "off" || arg == "0") {
            const bool en = (arg == "on" || arg == "1");
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                g_cfg.head_aim = en;
                g_cfg.aim_mode = en ? "head" : "off";
            }
            const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
            hooks::set_head_aim_active(en && cur != xr::RenderMode::Theater);
            return "OK " + hooks::format_aim_status();
        }
        if (arg == "sign") {
            float ys = -1.0f, ps = 1.0f;
            if (!(iss >> ys >> ps)) {
                return "ERROR usage: head_aim sign <yaw_sign> <pitch_sign>";
            }
            hooks::set_head_aim_signs(ys, ps);
            return "OK " + hooks::format_aim_status();
        }
        return "ERROR usage: head_aim on|off|status|sign <ys> <ps>";
    }
    if (verb == "vr_sharpen") {
        float s = 0.42f;
        if (!(iss >> s)) return "ERROR usage: vr_sharpen <0.0..1.0>";
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_cfg.vr_sharpen = std::clamp(s, 0.0f, 1.0f);
        std::ostringstream o;
        o << "OK vr_sharpen=" << g_cfg.vr_sharpen;
        return o.str();
    }
    if (verb == "vr_res_scale") {
        float s = 1.30f;
        if (!(iss >> s)) return "ERROR usage: vr_res_scale <0.5..2.0>";
        const float clamped = std::clamp(s, 0.5f, 2.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_res_scale = clamped;
        }
        const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
        if (cur != xr::RenderMode::Theater) {
            uint32_t bb_w = 0, bb_h = 0;
            g_xr.get_backbuffer_size(bb_w, bb_h);
            return engine::set_resolution_scale(engine::compute_safe_resolution_scale(clamped, bb_w, bb_h));
        }
        std::ostringstream o;
        o << "OK vr_res_scale=" << clamped << " (will apply on VR enter)";
        return o.str();
    }
    if (verb == "mono_taa") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: mono_taa on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.mono_taa = en;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK mono_taa=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_delay") {
        int d = 0;
        if (!(iss >> d)) return "ERROR usage: vr_delay <0..2>";
        d = std::clamp(d, 0, 2);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_delay = d;
        }
        g_xr.set_vr_delay(d);
        std::ostringstream o;
        o << "OK vr_delay=" << d;
        return o.str();
    }
    if (verb == "stereo_phase") {
        const int d = g_xr.cycle_stereo_delay();
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.stereo_delay = d;
        }
        std::ostringstream o;
        o << "OK stereo_delay=" << d;
        return o.str();
    }
    if (verb == "stereo_delay") {
        int d = 1;
        if (!(iss >> d)) return "ERROR usage: stereo_delay <0..2>";
        d = std::clamp(d, 0, 2);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.stereo_delay = d;
        }
        g_xr.set_stereo_delay(d);
        std::ostringstream o;
        o << "OK stereo_delay=" << d;
        return o.str();
    }
    if (verb == "stereo_fov") {
        std::string arg;
        iss >> arg;
        if (arg != "sym" && arg != "asym") {
            return "ERROR usage: stereo_fov sym|asym";
        }
        const bool asym = (arg == "asym");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.stereo_asym_fov = asym;
        }
        g_xr.set_stereo_asym_fov(asym);
        std::ostringstream o;
        o << "OK stereo_fov=" << (asym ? "asym" : "sym");
        return o.str();
    }
    if (verb == "sbs_status") {
        return hooks::format_sbs_status();
    }
    if (verb == "sky_status") {
        return hooks::format_sky_status();
    }
    if (verb == "sbs_res_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: sbs_res_scale <0.5..2.0>";
        const float clamped = std::clamp(s, 0.5f, 2.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.sbs_res_scale = clamped;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK sbs_res_scale=" << clamped;
        return o.str();
    }
    if (verb == "sbs_aa_mode") {
        std::string arg;
        iss >> arg;
        if (arg != "smaa" && arg != "taa" && arg != "fxaa" && arg != "none") {
            return "ERROR usage: sbs_aa_mode smaa|taa|fxaa|none";
        }
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.sbs_aa_mode = arg;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        log::write("pipe: sbs_aa_mode -> %s", arg.c_str());
        return "OK sbs_aa_mode=" + arg;
    }
    if (verb == "vr_hbao") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_hbao on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hbao = en;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_hbao=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_local_reflections") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_local_reflections on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_local_reflections = en;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_local_reflections=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_shadow_culling") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_shadow_culling on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_shadow_culling = en;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_shadow_culling=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_resample_mode") {
        std::string arg;
        iss >> arg;
        if (arg != "lanczos" && arg != "bicubic_sharp" && arg != "bicubic" && arg != "linear") {
            return "ERROR usage: vr_resample_mode lanczos|bicubic_sharp|bicubic|linear";
        }
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_resample_mode = arg;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        return "OK vr_resample_mode=" + arg;
    }
    if (verb == "vr_taa_sharpness") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: vr_taa_sharpness <0.0..2.0>";
        const float clamped = std::clamp(s, 0.0f, 2.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_taa_sharpness = clamped;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_taa_sharpness=" << clamped;
        return o.str();
    }
    if (verb == "vr_lod_scale") {
        float s = 1.35f;
        if (!(iss >> s)) return "ERROR usage: vr_lod_scale <0.5..4.0>";
        const float clamped = std::clamp(s, 0.5f, 4.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_lod_scale = clamped;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_lod_scale=" << clamped;
        return o.str();
    }
    if (verb == "vr_mip_bias") {
        float b = -0.32f;
        if (!(iss >> b)) return "ERROR usage: vr_mip_bias <-1.5..1.0>";
        const float clamped = std::clamp(b, -1.5f, 1.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_mip_bias = clamped;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_mip_bias=" << clamped;
        return o.str();
    }
    if (verb == "vr_anisotropy") {
        int a = 16;
        if (!(iss >> a)) return "ERROR usage: vr_anisotropy <-1|0..16>";
        const int clamped = (a < 0) ? -1 : std::clamp(a, 0, 16);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_anisotropy = clamped;
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK vr_anisotropy=" << clamped;
        return o.str();
    }
    if (verb == "vr_quality") {
        std::string preset;
        iss >> preset;
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            if (preset == "balanced") {
                g_cfg.vr_scale = 0.75f;
                g_cfg.sbs_res_scale = 1.00f;
                g_cfg.sbs_aa_mode = "taa";
                g_cfg.vr_hbao = true;
                g_cfg.vr_resample_mode = "lanczos";
                g_cfg.vr_lod_scale = 1.50f;
                g_cfg.vr_mip_bias = -0.50f;
                g_cfg.vr_anisotropy = 16;
                g_cfg.vr_sharpen = 0.20f;
            } else if (preset == "ssaa") {
                g_cfg.vr_scale = 0.85f;
                g_cfg.sbs_res_scale = 1.15f;
                g_cfg.sbs_aa_mode = "taa";
                g_cfg.vr_hbao = true;
                g_cfg.vr_resample_mode = "lanczos";
                g_cfg.vr_lod_scale = 1.75f;
                g_cfg.vr_mip_bias = -0.60f;
                g_cfg.vr_anisotropy = 16;
                g_cfg.vr_sharpen = 0.18f;
            } else if (preset == "native4k") {
                g_cfg.vr_scale = 1.00f;
                g_cfg.sbs_res_scale = 1.00f;
                g_cfg.sbs_aa_mode = "taa";
                g_cfg.vr_hbao = true;
                g_cfg.vr_resample_mode = "lanczos";
                g_cfg.vr_lod_scale = 1.75f;
                g_cfg.vr_mip_bias = -0.60f;
                g_cfg.vr_anisotropy = 16;
                g_cfg.vr_sharpen = 0.18f;
            } else if (preset == "max") {
                g_cfg.vr_scale = 1.00f;
                g_cfg.sbs_res_scale = 1.10f;
                g_cfg.sbs_aa_mode = "taa";
                g_cfg.vr_hbao = true;
                g_cfg.vr_resample_mode = "lanczos";
                g_cfg.vr_lod_scale = 2.00f;
                g_cfg.vr_mip_bias = -0.75f;
                g_cfg.vr_anisotropy = 16;
                g_cfg.vr_sharpen = 0.15f;
            } else {
                return "ERROR usage: vr_quality balanced|ssaa|native4k|max";
            }
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        log::write("pipe: vr_quality -> %s", preset.c_str());
        return "OK vr_quality=" + preset;
    }
    if (verb == "sbs_fov") {
        std::string arg;
        iss >> arg;
        if (arg != "sym" && arg != "asym") {
            return "ERROR usage: sbs_fov sym|asym";
        }
        const bool asym = (arg == "asym");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.sbs_asym_fov = asym;
        }
        g_xr.set_sbs_asym_fov(asym);
        std::ostringstream o;
        o << "OK sbs_fov=" << (asym ? "asym" : "sym");
        return o.str();
    }
    if (verb == "vr_reticle") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_reticle on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_reticle = en;
        }
        g_xr.set_vr_reticle(en);
        std::ostringstream o;
        o << "OK vr_reticle=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_hud") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_hud on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud = en;
        }
        if (en) {
            bool cur_ui = true;
            if (engine::get_ui_draw(cur_ui) && !cur_ui) {
                engine::set_ui_draw(true);
            }
        }
        g_xr.set_vr_hud(en);
        std::ostringstream o;
        o << "OK vr_hud=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_hud_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: vr_hud_scale <0.4..2.0>";
        const float clamped = std::clamp(s, 0.4f, 2.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud_scale = clamped;
        }
        g_xr.set_vr_hud_scale(clamped);
        std::ostringstream o;
        o << "OK vr_hud_scale=" << clamped;
        return o.str();
    }
    if (verb == "vr_hud_opacity") {
        float op = 1.0f;
        if (!(iss >> op)) return "ERROR usage: vr_hud_opacity <0.2..1.0>";
        const float clamped = std::clamp(op, 0.20f, 1.00f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud_opacity = clamped;
        }
        g_xr.set_vr_hud_opacity(clamped);
        std::ostringstream o;
        o << "OK vr_hud_opacity=" << clamped;
        return o.str();
    }
    if (verb == "vr_hud_depth") {
        float d = 2.2f;
        if (!(iss >> d)) return "ERROR usage: vr_hud_depth <0.8..10.0>";
        const float clamped = std::clamp(d, 0.8f, 10.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud_depth_m = clamped;
        }
        g_xr.set_vr_hud_depth_m(clamped);
        std::ostringstream o;
        o << "OK vr_hud_depth=" << clamped;
        return o.str();
    }
    if (verb == "vr_hud_mask") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_hud_mask on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_hud_mask_center = en;
        }
        g_xr.set_vr_hud_mask_center(en);
        std::ostringstream o;
        o << "OK vr_hud_mask=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_weapon_6dof") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_weapon_6dof on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_weapon_6dof = en;
        }
        hooks::set_weapon_6dof_enabled(en);
        std::ostringstream o;
        o << "OK vr_weapon_6dof=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_weapon_y_offset") {
        float y = -0.12f;
        if (!(iss >> y)) return "ERROR usage: vr_weapon_y_offset <-0.40..0.20>";
        const float clamped = std::clamp(y, -0.40f, 0.20f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_weapon_y_offset = clamped;
        }
        hooks::set_weapon_y_offset(clamped);
        std::ostringstream o;
        o << "OK vr_weapon_y_offset=" << clamped;
        return o.str();
    }
    if (verb == "haptic_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: haptic_scale <0.0..1.0>";
        const float clamped = std::clamp(s, 0.0f, 1.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.haptic_scale = clamped;
        }
        std::ostringstream o;
        o << "OK haptic_scale=" << clamped;
        return o.str();
    }
    if (verb == "haptic_test") {
        hooks::trigger_haptic_pulse(3, 0.75f, 200);
        return "OK haptic_test (200ms both hands)";
    }
    if (verb == "controller_shortcuts") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: controller_shortcuts on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.controller_shortcuts = en;
        }
        std::ostringstream o;
        o << "OK controller_shortcuts=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "sbs_native_rt") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: sbs_native_rt on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.sbs_native_rt = en;
        }
        if (!en) {
            hooks::set_native_eye_render_targets({});
            engine::release_native_eye_targets();
        }
        g_pending_mode_refresh.store(true, std::memory_order_relaxed);
        std::ostringstream o;
        o << "OK sbs_native_rt=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "reticle_scale") {
        float s = 0.62f;
        if (!(iss >> s)) return "ERROR usage: reticle_scale <0.15..2.0>";
        const float clamped = std::clamp(s, 0.15f, 2.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.reticle_scale = clamped;
        }
        g_xr.set_reticle_scale(clamped);
        std::ostringstream o;
        o << "OK reticle_scale=" << clamped;
        return o.str();
    }
    if (verb == "reticle_depth") {
        float d = 12.0f;
        if (!(iss >> d)) return "ERROR usage: reticle_depth <1..100>";
        const float clamped = std::clamp(d, 1.0f, 100.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.reticle_depth_m = clamped;
        }
        g_xr.set_reticle_depth_m(clamped);
        std::ostringstream o;
        o << "OK reticle_depth=" << clamped;
        return o.str();
    }
    if (verb == "auto_first_person") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: auto_first_person on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.auto_first_person = en;
        }
        std::ostringstream o;
        o << "OK auto_first_person=" << (en ? 1 : 0);
        return o.str();
    }
    if (verb == "vr_force_1p_heroes") {
        std::string arg;
        iss >> arg;
        if (arg != "on" && arg != "off" && arg != "1" && arg != "0") {
            return "ERROR usage: vr_force_1p_heroes on|off";
        }
        const bool en = (arg == "on" || arg == "1");
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_force_1p_heroes = en;
        }
        hooks::set_force_1p_heroes(en);
        std::ostringstream o;
        o << "OK vr_force_1p_heroes=" << (en ? 1 : 0) << " hits=" << hooks::get_hero_1p_hits();
        return o.str();
    }
    if (verb == "hero_1p_offset") {
        float fwd = 0.13f, up = 0.02f;
        if (!(iss >> fwd >> up)) return "ERROR usage: hero_1p_offset <fwd_m> <up_m>";
        const float cf = std::clamp(fwd, -0.20f, 0.60f);
        const float cu = std::clamp(up, -0.30f, 0.50f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.hero_1p_fwd_m = cf;
            g_cfg.hero_1p_up_m = cu;
        }
        hooks::set_hero_1p_offsets(cf, cu);
        std::ostringstream o;
        o << "OK hero_1p_offset=(" << cf << "," << cu << ")";
        return o.str();
    }
    if (verb == "toggle_1p") {
        hooks::pulse_virtual_buttons(XINPUT_GAMEPAD_DPAD_DOWN, 750);
        log::write("pipe: toggle_1p -> pulsing DPAD_DOWN (750ms)");
        return "OK pulsing DPAD_DOWN (750ms)";
    }
    if (verb == "vr_mode") {
        std::string arg;
        iss >> arg;
        if (arg == "theater") {
            g_pending_mode_cmd.store(static_cast<int>(xr::RenderMode::Theater), std::memory_order_release);
            return "OK vr_mode=theater";
        }
        if (arg == "stereo" || arg == "sbs") {
            g_pending_mode_cmd.store(static_cast<int>(xr::RenderMode::StereoSBS), std::memory_order_release);
            return "OK vr_mode=stereo_sbs";
        }
        if (arg == "aer") {
            g_pending_mode_cmd.store(static_cast<int>(xr::RenderMode::StereoAER), std::memory_order_release);
            return "OK vr_mode=stereo_aer";
        }
        if (arg == "mono") {
            g_pending_mode_cmd.store(static_cast<int>(xr::RenderMode::Mono6DOF), std::memory_order_release);
            return "OK vr_mode=mono";
        }
        return "ERROR usage: vr_mode theater|sbs|stereo|mono|aer";
    }
    if (verb == "vr_scale") {
        float s = 0.85f;
        if (!(iss >> s)) return "ERROR usage: vr_scale <0.25..1.0>";
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_cfg.vr_scale = std::clamp(s, 0.25f, 1.0f);
        std::ostringstream o;
        o << "OK vr_scale=" << g_cfg.vr_scale;
        return o.str();
    }
    if (verb == "world_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: world_scale <0.25..4.0>";
        const float clamped = std::clamp(s, 0.25f, 4.0f);
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.world_scale = clamped;
        }
        g_xr.set_world_scale(clamped);
        std::ostringstream o;
        o << "OK world_scale=" << clamped;
        return o.str();
    }
    if (verb == "ipd_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: ipd_scale <0.0..2.0>";
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_cfg.ipd_scale = std::clamp(s, 0.0f, 2.0f);
        std::ostringstream o;
        o << "OK ipd_scale=" << g_cfg.ipd_scale;
        return o.str();
    }
    if (verb == "theater") {
        std::string sub;
        iss >> sub;
        if (sub == "on") {
            g_pending_mode_cmd.store(static_cast<int>(xr::RenderMode::Theater), std::memory_order_release);
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.theater = true;
            return "OK theater=1";
        }
        if (sub == "off") {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.theater = false;
            return "OK theater=0";
        }
        if (sub == "size") {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            float w = g_cfg.theater_width_m;
            float d = g_cfg.theater_distance_m;
            if (iss >> w >> d) {
                g_cfg.theater_width_m = w;
                g_cfg.theater_distance_m = d;
                std::ostringstream o;
                o << "OK theater width=" << w << "m distance=" << d << "m";
                return o.str();
            }
            return "ERROR usage: theater size <width_m> <distance_m>";
        }
        return "ERROR usage: theater on|off | theater size <w> <d>";
    }
    if (verb == "status") {
        const auto xr_st = g_xr.status();
        const mem::ModuleInfo mod = mem::get_main_module_info();
        const auto& syms = engine::symbols();
        const auto& flds = engine::fields();
        config::Config cfg_copy{};
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            cfg_copy = g_cfg;
        }
        const auto cur_mode = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
        const hooks::HeadAimState aim_st = hooks::get_head_aim_state();
        std::ostringstream o;
        o << SWBF2VR_PROJECT_NAME << " v" << SWBF2VR_VERSION_STRING
          << " | mode=" << mode_name(cur_mode)
          << " cstate=" << engine::client_state_name(engine::get_client_state())
          << " syms=" << (syms.resolved ? 1 : 0)
          << " ti_fields=" << flds.resolved_field_count
          << " sbs_hits=" << hooks::get_stereo_sbs_hits()
          << " cam_hits=" << hooks::get_camera_hook_hits()
          << " h1p=" << hooks::get_hero_1p_hits() << "/" << hooks::get_hero_1p_raw_calls()
          << " hero1p=" << (cfg_copy.vr_force_1p_heroes ? 1 : 0)
          << "(" << cfg_copy.hero_1p_fwd_m << "," << cfg_copy.hero_1p_up_m << ")"
          << " aim_mode=" << cfg_copy.aim_mode
          << " head_aim=" << (aim_st.live ? 1 : (aim_st.active ? 2 : 0))
          << " gaim=" << (aim_st.gameplay_active ? 1 : 0)
          << " hand_pitch=" << cfg_copy.hand_pitch_offset_deg
          << " rhand=" << (xr_st.right_hand_valid ? 1 : 0)
          << " aim_hits=" << aim_st.hits
          << " | base=0x" << std::hex << mod.base
          << " ts=0x" << mod.timestamp << std::dec
          << " | presents=" << hooks::get_present_count()
          << " | vr_scale=" << cfg_copy.vr_scale
          << " vr_res=" << cfg_copy.vr_res_scale
          << " sbs_res=" << cfg_copy.sbs_res_scale
          << " sbs_aa=" << cfg_copy.sbs_aa_mode
          << " hbao=" << (cfg_copy.vr_hbao ? 1 : 0)
          << " resample=" << cfg_copy.vr_resample_mode
          << " lod=" << cfg_copy.vr_lod_scale
          << " mip=" << cfg_copy.vr_mip_bias
          << " aniso=" << cfg_copy.vr_anisotropy
          << " native_rt=" << (cfg_copy.sbs_native_rt ? 1 : 0)
          << " (active=" << (xr_st.native_eye_rt ? 1 : 0) << ")"
          << " sharpen=" << cfg_copy.vr_sharpen
          << " mono_taa=" << (cfg_copy.mono_taa ? 1 : 0)
          << " reticle=" << (xr_st.vr_reticle ? 1 : 0)
          << "(" << cfg_copy.reticle_style << ")"
          << " reticle_scale=" << xr_st.reticle_scale
          << " ret_depth=" << xr_st.reticle_depth_m
          << " turn=" << cfg_copy.turn_mode << "(" << cfg_copy.snap_turn_deg << "deg,max=" << cfg_copy.turn_speed_deg << ")"
          << " loco=" << cfg_copy.locomotion_mode
          << " ffg=" << (cfg_copy.fire_from_gun ? 1 : 0)
          << " weapon=" << engine::firing::short_weapon_name(hooks::muzzle::current_weapon())
          << " hlock=" << (cfg_copy.horizon_lock ? 1 : 0)
          << " dpad=" << (cfg_copy.thumbrest_dpad ? 1 : 0)
          << " wsmooth=" << cfg_copy.weapon_smoothing
          << " vig=" << cfg_copy.comfort_vignette
          << " lh=" << (cfg_copy.left_handed ? 1 : 0)
          << "(sw=" << (cfg_copy.left_handed_swap_sticks ? 1 : 0) << ")"
          << " 2h=" << (cfg_copy.two_handed_grip ? 1 : 0)
          << "(act=" << (xr_st.two_handed_active ? 1 : 0) << ")"
          << " h_off=" << cfg_copy.height_offset_m
          << " melee=" << (cfg_copy.vr_melee_gesture ? 1 : 0)
          << " cool=" << (cfg_copy.vr_cooling_gesture ? 1 : 0)
          << " menu=" << (xr_st.menu_visible ? 1 : 0)
          << " lhand=" << (xr_st.left_hand_valid ? 1 : 0)
          << " vr_hud=" << (xr_st.vr_hud ? 1 : 0)
          << "(act=" << (xr_st.vr_hud_active ? 1 : 0)
          << ",sc=" << xr_st.vr_hud_scale
          << ",op=" << xr_st.vr_hud_opacity
          << ",d=" << xr_st.vr_hud_depth_m
          << ",mask=" << (xr_st.vr_hud_mask_center ? 1 : 0) << ")"
          << " fp6dof=" << (cfg_copy.vr_weapon_6dof ? 1 : 0)
          << "(" << hooks::get_weapon_6dof_hits() << ",y=" << cfg_copy.vr_weapon_y_offset << ")"
          << " haptic=" << cfg_copy.haptic_scale
          << "(pkts=" << hooks::get_rumble_packets() << ")"
          << " pad_sc=" << (cfg_copy.controller_shortcuts ? 1 : 0)
          << " auto_1p=" << (cfg_copy.auto_first_person ? 1 : 0)
          << " fg=" << (hooks::is_foreground_enabled() ? 1 : 0)
          << " respawns=" << aim_st.respawn_count
          << " sbs_fov=" << (xr_st.sbs_asym_fov ? "asym" : "sym")
          << " world_scale=" << cfg_copy.world_scale
          << " ipd_scale=" << cfg_copy.ipd_scale
          << " vr_delay=" << xr_st.vr_delay
          << " delay=" << xr_st.stereo_delay
          << " sfov=" << (xr_st.stereo_asym_fov ? "asym" : "sym")
          << " | xr_init=" << (xr_st.initialized ? 1 : 0)
          << " xr_run=" << (xr_st.session_running ? 1 : 0)
          << " xr_frames=" << xr_st.frames_submitted
          << " q=" << xr_st.pending_queue_depth
          << " q_drop=" << xr_st.queue_drops
          << " q_miss=" << xr_st.queue_misses
          << " fps=" << xr_st.avg_fps
          << " frame_ms=" << xr_st.avg_frame_ms
          << " game_ms=" << xr_st.avg_game_ms
          << " wait_ms=" << xr_st.avg_wait_ms
          << " blit_ms=" << xr_st.avg_blit_ms
          << " end_ms=" << xr_st.avg_end_ms
          << " dxgi_ms=" << hooks::get_avg_dxgi_present_ms()
          << " period_ms=" << xr_st.predicted_period_ms
          << " runtime='" << xr_st.runtime_name << "'"
          << " system='" << xr_st.system_name << "'"
          << " rec_eye=" << xr_st.rec_eye_width << "x" << xr_st.rec_eye_height
          << " bb=" << xr_st.bb_width << "x" << xr_st.bb_height
          << " eye_swap=" << xr_st.eye_width << "x" << xr_st.eye_height
          << " quad=" << xr_st.quad_width << "x" << xr_st.quad_height;
        if (xr_st.head_valid) {
            const float yaw_deg = math::extract_yaw_rad(xr_st.head_orient) * 57.2957795f;
            char hb[128]{};
            std::snprintf(hb, sizeof(hb), " | head=(%.2f,%.2f,%.2f) yaw=%.1fdeg",
                          xr_st.head_pos.x, xr_st.head_pos.y, xr_st.head_pos.z, yaw_deg);
            o << hb;
        }
        if (xr_st.views_valid) {
            char vb[160]{};
            std::snprintf(vb, sizeof(vb),
                          " | ipd=%.1fmm L_fov=(%.1f,%.1f,%.1f,%.1f)deg",
                          xr_st.ipd_m * 1000.0f,
                          xr_st.left_fov_deg[0], xr_st.left_fov_deg[1],
                          xr_st.left_fov_deg[2], xr_st.left_fov_deg[3]);
            o << vb;
        }
        if (!xr_st.last_error.empty()) {
            o << " last_err='" << xr_st.last_error << "'";
        }
        return o.str();
    }

    if (verb == "fb_symbols") {
        return engine::format_symbols_summary();
    }
    if (verb == "fb_typeinfo") {
        return engine::dump_typeinfo_summary();
    }
    if (verb == "fb_status") {
        return engine::format_status();
    }
    if (verb == "fb_shadows") {
        std::string opt, val;
        iss >> opt >> val;
        if (opt.empty() || opt == "status") {
            return engine::format_shadow_status();
        }
        return engine::set_shadow_option(opt, val);
    }
    if (verb == "fb_vtable") {
        return engine::dump_game_renderer_vtable(32);
    }
    if (verb == "fb_scan_rv") {
        return engine::scan_render_view();
    }
    if (verb == "fb_rv_trace") {
        return hooks::format_rv_trace();
    }
    if (verb == "fb_vr_clean") {
        std::string arg;
        iss >> arg;
        const auto cur_mode = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
        config::Config cfg_copy{};
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            cfg_copy = g_cfg;
        }
        const engine::VrQualityConfig quality = build_vr_quality_config(cur_mode, cfg_copy);
        if (arg == "on" || arg == "1") return engine::set_vr_clean(true, quality);
        if (arg == "off" || arg == "0") return engine::set_vr_clean(false, quality);
        return "ERROR usage: fb_vr_clean on|off";
    }
    if (verb == "fb_fov") {
        float deg = -1.0f;
        if (!(iss >> deg)) return "ERROR usage: fb_fov <deg> (-1 = default)";
        return engine::set_force_fov(deg);
    }
    if (verb == "fb_res_scale") {
        float s = 1.0f;
        if (!(iss >> s)) return "ERROR usage: fb_res_scale <0.5..2.0>";
        return engine::set_resolution_scale(s);
    }
    if (verb == "fb_ui") {
        std::string arg;
        iss >> arg;
        if (arg == "on" || arg == "1") return engine::set_ui_draw(true);
        if (arg == "off" || arg == "0") return engine::set_ui_draw(false);
        return "ERROR usage: fb_ui on|off";
    }

    bool research = false;
    std::string dump_dir;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        research = g_cfg.research;
        dump_dir = g_cfg.dump_dir;
    }
    if (!research) {
        return "ERROR research=0 in swbf2vr.ini";
    }

    if (verb == "dump") {
        std::string custom_path;
        std::getline(iss >> std::ws, custom_path);
        std::filesystem::path out_path = custom_path.empty()
            ? (std::filesystem::path(dump_dir) / "swbf2017_mem.bin")
            : std::filesystem::path(custom_path);
        std::string summary;
        mem::dump_main_module(out_path, summary);
        log::write("pipe: dump -> %s", summary.c_str());
        return summary;
    }
    if (verb == "peek") {
        std::string addr_str;
        size_t len = 16;
        iss >> addr_str >> len;
        if (addr_str.empty()) {
            return "ERROR usage: peek <hex_addr> <len>";
        }
        const uintptr_t addr = static_cast<uintptr_t>(std::strtoull(addr_str.c_str(), nullptr, 16));
        return mem::hex_peek(addr, len);
    }
    if (verb == "scan") {
        std::string sec;
        std::string pat;
        iss >> sec;
        std::getline(iss >> std::ws, pat);
        if (sec.empty() || pat.empty()) {
            return "ERROR usage: scan <section> <aob>";
        }
        const auto res = mem::aob_scan_section(sec, pat);
        if (!res.has_value()) {
            return "NOT_FOUND";
        }
        std::ostringstream o;
        o << "FOUND 0x" << std::hex << *res;
        return o.str();
    }

    return "ERROR unknown command (try 'help')";
}

void on_present(IDXGISwapChain* sc, ID3D11Device* dev, ID3D11DeviceContext* ctx) {
    crash::Scope crash_scope(crash::Step::Present);
    engine::tick_deferred_rt_releases();

    if (g_shutting_down.load(std::memory_order_acquire)) {
        update_vr_display_keep_awake(false, GetTickCount64());
        hooks::set_native_eye_render_targets({});
        hooks::clear_orig_world_d3d_rtv();
        engine::release_native_eye_targets();
        return;
    }

    const uint64_t now_ms = GetTickCount64();

    const int pending_mode = g_pending_mode_cmd.exchange(-1, std::memory_order_acq_rel);
    if (pending_mode >= 0 && pending_mode <= static_cast<int>(xr::RenderMode::StereoAER)) {
        switch_mode(static_cast<xr::RenderMode>(pending_mode));
    }

    // React immediately to Frostbite ClientState transitions (LeaveIngame / WaitingForUnload /
    // StartLoadingLevel / Ingame) instead of waiting for heuristic timeouts.
    const uint64_t cs_gen = engine::get_client_state_generation();
    if (cs_gen != g_prev_client_state_gen) {
        g_prev_client_state_gen = cs_gen;
        const engine::ClientState cs = engine::get_client_state();
        if (engine::is_client_state_transition_reset(cs)) {
            hooks::notify_sbs_respawn();
            hooks::muzzle::notify_level_unload();
            hooks::reset_virtual_gamepad_pulses();
            hooks::publish_virtual_gamepad_state(xr::ControllerState{});
            g_menu_nav.reset();
            g_menu_stick_dpad.reset();
            g_main_menu_esc.reset();
            g_shortcuts.reset();
            g_stick_dpad.reset();
            g_snap_turn.reset();
            g_gestures.reset();
            g_prev_aim_live = false;
            g_prev_two_handed = false;
            g_prev_menu_nav_active = false;
            g_prev_in_menu_diorama = false;
            g_suppress_b_after_menu_close = false;
            g_had_gameplay_this_level = false;
            g_parked_cursor_this_level = false;
            g_logged_menu_dpad_this_level = false;
            g_logged_menu_btn_this_level = false;
        } else if (cs == engine::ClientState::Ingame) {
            g_menu_nav.notify_level_entered(now_ms);
            if (!hooks::is_game_window_focused()) {
                const bool restored = hooks::request_game_window_focus();
                log::write("core: game window was unfocused on ClientState::Ingame -> focus_restored=%d",
                           restored ? 1 : 0);
            }
            if (static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed)) != xr::RenderMode::Theater) {
                g_pending_mode_refresh.store(true, std::memory_order_relaxed);
                if (!hooks::get_head_aim_state().live) {
                    g_xr.recenter();
                }
            }
        }
    }

    const bool win_focused = hooks::is_game_window_focused();
    const bool f5_down = win_focused && ((GetAsyncKeyState(VK_F5) & 0x8000) != 0);
    const bool f6_down = win_focused && ((GetAsyncKeyState(VK_F6) & 0x8000) != 0);
    const bool f7_down = win_focused && ((GetAsyncKeyState(VK_F7) & 0x8000) != 0);
    const bool f8_down = win_focused && ((GetAsyncKeyState(VK_F8) & 0x8000) != 0);
    const bool f9_down = win_focused && ((GetAsyncKeyState(VK_F9) & 0x8000) != 0);
    const bool f10_down = win_focused && ((GetAsyncKeyState(VK_F10) & 0x8000) != 0);
    const bool f11_down = win_focused && ((GetAsyncKeyState(VK_F11) & 0x8000) != 0);

    if (f5_down && !g_prev_f5) {
        trigger_toggle_first_person("F5");
    }
    if (f6_down && !g_prev_f6) {
        trigger_cycle_vr_mode("F6");
    }
    if (f7_down && !g_prev_f7) {
        trigger_toggle_hud("F7");
    }
    if (f8_down && !g_prev_f8) {
        g_vr_menu.toggle(now_ms);
        hooks::trigger_haptic_pulse(3, 0.35f, 45);
        log::write("core: F8 -> vr_menu=%d", g_vr_menu.is_open() ? 1 : 0);
    }
    const int pending_menu = g_pending_menu_cmd.exchange(0, std::memory_order_relaxed);
    if (pending_menu == 1) {
        g_vr_menu.set_open(true, now_ms);
    } else if (pending_menu == 2) {
        g_vr_menu.set_open(false, now_ms);
    } else if (pending_menu == 3) {
        g_vr_menu.toggle(now_ms);
    }
    if (f9_down && !g_prev_f9) {
        trigger_recenter("F9");
    }
    if (f10_down && !g_prev_f10) {
        const auto cur = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
        if (cur == xr::RenderMode::StereoAER) {
            const int d = g_xr.cycle_stereo_delay();
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.stereo_delay = d;
        } else {
            const int d = g_xr.cycle_vr_delay();
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            g_cfg.vr_delay = d;
        }
    }
    if (f11_down && !g_prev_f11) {
        trigger_toggle_aim_mode("F11");
    }
    g_prev_f5 = f5_down;
    g_prev_f6 = f6_down;
    g_prev_f7 = f7_down;
    g_prev_f8 = f8_down;
    g_prev_f9 = f9_down;
    g_prev_f10 = f10_down;
    g_prev_f11 = f11_down;

    config::Config cfg_copy{};
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg_copy = g_cfg;
    }

    const auto mode = static_cast<xr::RenderMode>(g_render_mode.load(std::memory_order_relaxed));
    update_vr_display_keep_awake(mode != xr::RenderMode::Theater, now_ms);
    static uint64_t g_menu_close_grace_until_ms = 0;
    if (g_vr_menu.is_open()) {
        g_menu_close_grace_until_ms = now_ms + 500ull;
    }
    hooks::set_present_input_guard(
        mode != xr::RenderMode::Theater || g_vr_menu.is_open() || now_ms < g_menu_close_grace_until_ms,
        g_vr_menu.is_open());
    const engine::VrQualityConfig quality = build_vr_quality_config(mode, cfg_copy);
    uint32_t bb_w = 0;
    uint32_t bb_h = 0;
    g_xr.get_backbuffer_size(bb_w, bb_h);
    const float eff_res = engine::compute_safe_resolution_scale(cfg_copy.vr_res_scale, bb_w, bb_h);
    const float target_rs =
        (mode == xr::RenderMode::StereoSBS || (mode == xr::RenderMode::Mono6DOF && cfg_copy.sbs_native_rt))
            ? 1.0f : eff_res;
    const bool need_hide_ui_for_sbs = (mode == xr::RenderMode::StereoSBS && !cfg_copy.sbs_native_rt);

    if (g_pending_enter_vr.exchange(false, std::memory_order_relaxed)) {
        if (!hooks::is_game_window_focused()) {
            const bool restored = hooks::request_game_window_focus();
            log::write("core: game window was unfocused on VR enter -> focus_restored=%d (SWBF2 mutes audio when unfocused)",
                       restored ? 1 : 0);
        }
        float cur_rs = 1.0f;
        if (engine::get_resolution_scale(cur_rs)) {
            g_saved_res_scale = cur_rs;
            g_have_saved_res_scale = true;
        }
        log::write("core: enter VR resScale (bb=%ux%u req=%.2f target=%.2f) -> %s",
                   bb_w, bb_h, cfg_copy.vr_res_scale, target_rs,
                   engine::set_resolution_scale(target_rs).c_str());
        if (need_hide_ui_for_sbs) {
            bool cur_ui = true;
            if (engine::get_ui_draw(cur_ui) && cur_ui) {
                log::write("core: StereoSBS auto-hide 2D UI -> %s", engine::set_ui_draw(false).c_str());
                g_hid_ui_for_sbs = true;
            }
        }
        if (cfg_copy.auto_vr_clean) {
            log::write("core: enter VR -> %s", engine::set_vr_clean(true, quality).c_str());
            if (quality.aa_mode == engine::offsets::kAaModeTemporalAA) {
                engine::request_taa_module_rebuild();
            }
        }
    }
    if (g_pending_leave_vr.exchange(false, std::memory_order_relaxed)) {
        if (g_hid_ui_for_sbs) {
            log::write("core: leave StereoSBS restore 2D UI -> %s", engine::set_ui_draw(true).c_str());
            g_hid_ui_for_sbs = false;
        }
        log::write("core: leave VR -> %s", engine::set_force_fov(-1.0f).c_str());
        if (cfg_copy.auto_vr_clean) {
            log::write("core: leave VR clean -> %s", engine::set_vr_clean(false, quality).c_str());
        }
        if (g_have_saved_res_scale) {
            log::write("core: leave VR resScale -> %s", engine::set_resolution_scale(g_saved_res_scale).c_str());
            g_have_saved_res_scale = false;
        }
    }
    if (g_pending_mode_refresh.exchange(false, std::memory_order_relaxed) &&
        mode != xr::RenderMode::Theater) {
        if (need_hide_ui_for_sbs) {
            bool cur_ui = true;
            if (engine::get_ui_draw(cur_ui) && cur_ui) {
                log::write("core: StereoSBS auto-hide 2D UI -> %s", engine::set_ui_draw(false).c_str());
                g_hid_ui_for_sbs = true;
            }
        } else if (g_hid_ui_for_sbs) {
            log::write("core: leave StereoSBS restore 2D UI -> %s", engine::set_ui_draw(true).c_str());
            g_hid_ui_for_sbs = false;
        }
        engine::enforce_resolution_scale(target_rs);
        if (cfg_copy.auto_vr_clean) {
            engine::enforce_vr_clean(quality);
            if (quality.aa_mode == engine::offsets::kAaModeTemporalAA) {
                engine::request_taa_module_rebuild();
            }
            log::write("core: mode refresh (%s, aa=%s, hbao=%d) -> %s",
                       mode_name(mode), engine::aa_mode_name(quality.aa_mode),
                       quality.enable_hbao ? 1 : 0, engine::format_status().c_str());
        }
    }

    if (mode != xr::RenderMode::Theater && cfg_copy.auto_vr_clean) {
        engine::tick_taa_module_rebuild(quality);
    }

    hooks::set_virtual_gamepad_enabled(cfg_copy.virtual_gamepad);
    hooks::set_horizon_lock(cfg_copy.horizon_lock);
    hooks::set_max_turn_speed(cfg_copy.turn_speed_deg);
    g_xr.set_weapon_smoothing(cfg_copy.weapon_smoothing);
    {
        const std::string weapon = hooks::muzzle::current_weapon();
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        if (weapon != g_weapon_offsets.weapon()) {
            const bool changed = g_weapon_offsets.select(g_cfg, weapon);
            log::write("core: offsets for %s: %s", weapon.c_str(), g_weapon_offsets.has_own(g_cfg) ? "own" : "shared");
            if (changed) {
                config::set_offsets(cfg_copy, config::get_offsets(g_cfg));
            }
        }
    }
    const bool h1p_now = hooks::is_hero_1p_active_recently(now_ms);
    const bool h1p_body_fb = h1p_now && hooks::is_hero_3p_body_fallback_active();
    hooks::muzzle::set_settings({
        cfg_copy.fire_from_gun,
        cfg_copy.muzzle_right_m,
        cfg_copy.muzzle_up_m,
        cfg_copy.muzzle_forward_m,
        cfg_copy.world_scale,
        h1p_now && !h1p_body_fb,
        h1p_body_fb,
    });
    hooks::muzzle::on_tick(mode != xr::RenderMode::Theater && hooks::get_head_aim_state().live);

    // Enforce VR quality settings periodically in ALL non-Theater modes (including Starfighter
    // Assault & Vehicles where infantry aim_st.live is false).
    if (mode != xr::RenderMode::Theater &&
        (hooks::get_present_count() % 60u) == 0u) {
        engine::enforce_resolution_scale(target_rs);
        if (cfg_copy.auto_vr_clean) {
            engine::enforce_vr_clean(quality);
        }
    }
    const xr::RenderMode effective_mode =
        (mode == xr::RenderMode::Theater && !cfg_copy.theater) ? xr::RenderMode::Theater : mode;

    if (g_bb_fmt_dirty.exchange(false, std::memory_order_acq_rel)) {
        g_xr.sync_backbuffer_format(sc);
    }

    ID3D11Texture2D* native_eye_ptrs[2]{nullptr, nullptr};
    ID3D11Texture2D* native_depth_ptrs[2]{nullptr, nullptr};
    bool pass_native_eyes = false;
    bool pass_native_depth = false;
    const bool want_native_rt =
        cfg_copy.sbs_native_rt &&
        (effective_mode == xr::RenderMode::StereoSBS || effective_mode == xr::RenderMode::Mono6DOF);
    const hooks::NativeEyeColorDecision eye_color = hooks::decide_native_eye_color_mode(
        g_xr.is_backbuffer_hdr_float(), hooks::get_world_output_color_space());
    if (want_native_rt) {
        uint32_t target_eye_w = 0;
        uint32_t target_eye_h = 0;
        if (g_xr.get_target_eye_size(cfg_copy.vr_scale, target_eye_w, target_eye_h)) {
            engine::NativeEyeTargets nat_rt{};
            if (engine::ensure_native_eye_targets(target_eye_w, target_eye_h, eye_color.use_fp16_rt, nat_rt) && nat_rt.valid) {
                hooks::NativeEyeRenderTargets h_rt{};
                h_rt.rtv[0] = nat_rt.rtv[0];
                h_rt.rtv[1] = nat_rt.rtv[1];
                h_rt.color_tex[0] = nat_rt.color_tex[0];
                h_rt.color_tex[1] = nat_rt.color_tex[1];
                h_rt.width = nat_rt.width;
                h_rt.height = nat_rt.height;
                h_rt.active = true;
                hooks::set_native_eye_render_targets(h_rt);
                if (hooks::is_using_native_eye_rt()) {
                    if (effective_mode == xr::RenderMode::StereoSBS) {
                        native_eye_ptrs[0] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_color_tex[0]);
                        native_eye_ptrs[1] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_color_tex[1]);
                        pass_native_eyes = (native_eye_ptrs[0] != nullptr && native_eye_ptrs[1] != nullptr);
                        native_depth_ptrs[0] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_depth_tex[0]);
                        native_depth_ptrs[1] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_depth_tex[1]);
                        pass_native_depth = (native_depth_ptrs[0] != nullptr && native_depth_ptrs[1] != nullptr);
                    } else {
                        native_eye_ptrs[0] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_color_tex[0]);
                        native_eye_ptrs[1] = native_eye_ptrs[0];
                        pass_native_eyes = (native_eye_ptrs[0] != nullptr);
                        native_depth_ptrs[0] = static_cast<ID3D11Texture2D*>(nat_rt.d3d_depth_tex[0]);
                        native_depth_ptrs[1] = native_depth_ptrs[0];
                        pass_native_depth = (native_depth_ptrs[0] != nullptr);
                    }
                }
            } else {
                hooks::set_native_eye_render_targets({});
            }
        } else {
            hooks::set_native_eye_render_targets({});
        }
    } else {
        hooks::set_native_eye_render_targets({});
    }

    bool ui_visible = false;
    engine::get_ui_draw(ui_visible);

    if (mode != xr::RenderMode::Theater) {
        const hooks::HeadAimState aim_st = hooks::get_head_aim_state();
        const bool aim_any_live = aim_st.live || aim_st.gameplay_active;
        const bool had_cam_state = g_logged_cam_state.load(std::memory_order_relaxed);
        if (had_cam_state &&
            (aim_st.respawn_count != g_prev_respawn_count || (aim_any_live && !g_prev_aim_live))) {
            hooks::notify_sbs_respawn();
            g_xr.recenter_horizontal();
            g_shortcuts.reset();
            g_stick_dpad.reset();
            g_menu_stick_dpad.reset();
            g_main_menu_esc.reset();
        }
        if (had_cam_state && !aim_any_live && g_prev_aim_live) {
            g_shortcuts.reset();
            g_stick_dpad.reset();
            g_menu_stick_dpad.reset();
            g_main_menu_esc.reset();
        }
        if (!had_cam_state || aim_any_live != g_prev_aim_live) {
            log::write("core: gameplay state aim_live=%d gaim=%d respawns=%llu",
                       aim_st.live ? 1 : 0, aim_st.gameplay_active ? 1 : 0,
                       static_cast<unsigned long long>(aim_st.respawn_count));
        }
        g_prev_aim_live = aim_any_live;
        g_prev_respawn_count = aim_st.respawn_count;
        g_logged_cam_state.store(true, std::memory_order_relaxed);

        if (g_last_perf_log_ms == 0) {
            g_last_perf_log_ms = now_ms;
        } else if (now_ms - g_last_perf_log_ms >= 15000ull) {
            g_last_perf_log_ms = now_ms;
            const auto xr_st = g_xr.status();
            const auto spikes = g_xr.consume_perf_window_stats();
            const std::string sbs_extra =
                (mode == xr::RenderMode::StereoSBS || mode == xr::RenderMode::Mono6DOF)
                    ? (" | " + hooks::format_aim_sync() + " | " + hooks::format_turning() + " | " + hooks::format_sbs_status() + " | " + hooks::format_sky_status())
                    : std::string();
            log::write("core: perf[%s] fps=%.1f frame=%.2fms (game=%.2f wait=%.2f blit=%.2f end=%.2f dxgi=%.2f) max=%.1fms(g=%.1f) spikes(>16=%u,>25=%u) period=%.2fms q=%u(drop=%llu miss=%llu) eye=%ux%u aa=%s hbao=%d hudQ=%d depthL=%d aim_live=%d gaim=%d h1p=%llu/%llu cstate=%s focus=%d in(xi=%llu xb=%llu:0x%04X xr=%d/%llu m=%d cur=%d)%s",
                       mode_name(mode), xr_st.avg_fps, xr_st.avg_frame_ms,
                       xr_st.avg_game_ms, xr_st.avg_wait_ms, xr_st.avg_blit_ms, xr_st.avg_end_ms,
                       hooks::get_avg_dxgi_present_ms(),
                       spikes.max_frame_ms, spikes.max_game_ms,
                       spikes.spikes_16ms, spikes.spikes_25ms,
                       xr_st.predicted_period_ms, xr_st.pending_queue_depth,
                       static_cast<unsigned long long>(xr_st.queue_drops),
                       static_cast<unsigned long long>(xr_st.queue_misses),
                       xr_st.eye_width, xr_st.eye_height,
                       engine::aa_mode_name(quality.aa_mode),
                       quality.enable_hbao ? 1 : 0,
                       xr_st.native_hud_quad ? 1 : 0,
                       xr_st.depth_layer_active ? 1 : 0,
                       aim_st.live ? 1 : 0,
                       aim_st.gameplay_active ? 1 : 0,
                       static_cast<unsigned long long>(hooks::get_hero_1p_hits()),
                       static_cast<unsigned long long>(hooks::get_hero_1p_raw_calls()),
                       engine::client_state_name(engine::get_client_state()),
                       hooks::is_game_window_focused() ? 1 : 0,
                       static_cast<unsigned long long>(hooks::get_xinput_poll_count()),
                       static_cast<unsigned long long>(hooks::get_xinput_button_poll_count()),
                       static_cast<unsigned>(hooks::get_last_xinput_buttons()),
                       g_last_xr_ctrl_active ? 1 : 0,
                       static_cast<unsigned long long>(g_xr_input_frames),
                       g_prev_menu_nav_active ? 1 : 0,
                       hooks::is_game_cursor_visible() ? 1 : 0,
                       sbs_extra.c_str());
        }
    }

    const hooks::RumbleState rumble = hooks::get_virtual_rumble(cfg_copy.left_handed);
    const float hap_l = rumble.left * cfg_copy.haptic_scale;
    const float hap_r = rumble.right * cfg_copy.haptic_scale;
    g_xr.set_haptic_rumble(hap_l, hap_r);

    if (g_vr_menu.is_open()) {
        static xr::XrStatusSnapshot s_cached_menu_snap{};
        static uint64_t s_cached_menu_snap_ms = 0;
        if (s_cached_menu_snap_ms == 0 || now_ms < s_cached_menu_snap_ms ||
            (now_ms - s_cached_menu_snap_ms) >= 250ull) {
            s_cached_menu_snap = g_xr.status();
            s_cached_menu_snap_ms = now_ms;
        }
        const auto& xr_snap = s_cached_menu_snap;
        xr::VrMenuDisplayState disp{};
        disp.mode_label = menu_mode_label(mode);
        disp.fps = xr_snap.avg_fps;
        disp.eye_w = xr_snap.eye_width;
        disp.eye_h = xr_snap.eye_height;
        disp.two_handed_active = xr_snap.two_handed_active;
        disp.cfg = cfg_copy;
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            disp.weapon = engine::firing::short_weapon_name(g_weapon_offsets.weapon());
            disp.weapon_own = g_weapon_offsets.has_own(g_cfg);
            disp.weapon_pending = hooks::muzzle::weapon_pending();
        }
        g_vr_menu.render_if_needed(disp, now_ms);
        g_xr.set_menu_overlay(true, g_vr_menu.rgba_pixels(),
                              xr::VrMenu::kWidth, xr::VrMenu::kHeight,
                              g_vr_menu.texture_version());
    } else {
        g_xr.set_menu_overlay(false, nullptr, 0, 0, 0);
    }

    float depth_near_m = 0.06f;
    float depth_far_m = 10000.0f;
    bool depth_rev_z = true;
    if (pass_native_depth) {
        engine::get_render_view_near_far(depth_near_m, depth_far_m, depth_rev_z);
    }

    float base_tf_pre[16]{};
    math::Vec3 obs_cam_pre{};
    const bool have_base_pre = hooks::get_base_game_transform(base_tf_pre);
    const bool have_cam_pre = have_base_pre || hooks::get_observed_main_camera_pos(obs_cam_pre);
    const float cam_y_pre = have_base_pre ? base_tf_pre[13] : obs_cam_pre.y;
    const bool in_menu_diorama_pre = have_cam_pre && (cam_y_pre < -500.0f);
    if (mode != xr::RenderMode::Theater && in_menu_diorama_pre && !g_prev_in_menu_diorama) {
        g_xr.recenter();
        log::write("core: entered Main Menu diorama -> auto-recentered VR view");
    }
    g_prev_in_menu_diorama = in_menu_diorama_pre;
    const bool in_game_menu_pre = g_prev_menu_nav_active || hooks::is_game_cursor_visible() || in_menu_diorama_pre;
    (void)ui_visible;

    // Detect pre-rendered 2D Campaign cutscenes / fullscreen 2D movies when Frostbite stops
    // submitting 3D world views while in StereoSBS / Mono6DOF, and present them cleanly as
    // an opaque VR Theater Quad without tearing down native eye RTs or losing gameplay HUD.
    static uint64_t g_last_world_hits = 0;
    static uint32_t g_stale_world_frames = 0;
    static bool g_in_auto_2d_cutscene = false;
    const uint64_t cur_world_hits = hooks::get_stereo_sbs_hits();
    const hooks::HeadAimState aim_pre = hooks::get_head_aim_state();
    const bool aim_live_pre = aim_pre.live || aim_pre.gameplay_active;
    if (effective_mode == xr::RenderMode::Theater) {
        g_last_world_hits = cur_world_hits;
        g_stale_world_frames = 0;
    } else if (cur_world_hits != g_last_world_hits) {
        g_last_world_hits = cur_world_hits;
        g_stale_world_frames = 0;
    } else if (g_stale_world_frames < 1000u) {
        ++g_stale_world_frames;
    }
    const bool auto_2d_cutscene = xr::should_use_auto_2d_cutscene(
        effective_mode, g_stale_world_frames, aim_live_pre, in_menu_diorama_pre);
    if (auto_2d_cutscene != g_in_auto_2d_cutscene) {
        g_in_auto_2d_cutscene = auto_2d_cutscene;
        if (auto_2d_cutscene) {
            log::write("core: auto 2D cutscene Theater quad ENGAGED (stale_world=%u aim_live=%d)",
                       g_stale_world_frames, aim_live_pre ? 1 : 0);
        } else {
            log::write("core: auto 2D cutscene ended -> resumed %s", mode_name(effective_mode));
        }
    }

    xr::ControllerState ctrl{};
    if (g_xr.tick_frame(sc, dev, ctx, effective_mode,
                        cfg_copy.theater_width_m, cfg_copy.theater_distance_m, cfg_copy.theater_height_m,
                        cfg_copy.vr_scale, cfg_copy.ipd_scale, cfg_copy.vr_sharpen, ctrl,
                        pass_native_eyes ? native_eye_ptrs : nullptr, true,
                        pass_native_depth ? native_depth_ptrs : nullptr,
                        depth_near_m, depth_far_m, depth_rev_z, in_menu_diorama_pre,
                        eye_color.src_is_pq, in_game_menu_pre, auto_2d_cutscene)) {
        const uint16_t dpad_press = g_stick_dpad.process(
            ctrl, cfg_copy.thumbrest_dpad && !g_vr_menu.is_open(),
            cfg_copy.left_handed && cfg_copy.left_handed_swap_sticks);
        const xr::ShortcutResult sc_res = g_shortcuts.process(
            ctrl, now_ms, cfg_copy.controller_shortcuts);
        if (dpad_press != 0) {
            g_shortcuts.mark_menu_used();
            hooks::trigger_haptic_pulse(3, 0.35f, 40);
            if (dpad_press == XINPUT_GAMEPAD_DPAD_DOWN && hooks::get_head_aim_state().live) {
                trigger_toggle_first_person("pad:DPad-Down");
            } else {
                log::write("core: pad:DPad %s", dpad_press == XINPUT_GAMEPAD_DPAD_UP     ? "up"
                                                : dpad_press == XINPUT_GAMEPAD_DPAD_DOWN ? "down"
                                                : dpad_press == XINPUT_GAMEPAD_DPAD_LEFT ? "left"
                                                                                         : "right");
            }
        }
        const bool raw_dpad_down = (ctrl.raw_dpad & XINPUT_GAMEPAD_DPAD_DOWN) != 0;
        if (raw_dpad_down && !g_prev_raw_dpad_down && !g_vr_menu.is_open() && hooks::get_head_aim_state().live) {
            trigger_toggle_first_person("pad:RawDPad-Down");
        }
        g_prev_raw_dpad_down = raw_dpad_down;
        if (sc_res.emit_menu_start_pulse && !g_vr_menu.is_open()) {
            const hooks::HeadAimState aim_menu_chk = hooks::get_head_aim_state();
            const bool any_aim_live = aim_menu_chk.live || aim_menu_chk.gameplay_active;
            const bool in_frontend_or_diorama =
                !any_aim_live && (in_menu_diorama_pre || !g_had_gameplay_this_level);
            if (in_frontend_or_diorama) {
                hooks::send_escape_key_pulse();
                log::write("core: main menu controller Menu tap -> ESC pulse (opens Quit/Back dialog)");
            } else {
                hooks::pulse_virtual_buttons(XINPUT_GAMEPAD_START, 140);
                if (!any_aim_live) {
                    g_menu_nav.notify_menu_opened(now_ms);
                }
            }
        }
        switch (sc_res.action) {
            case xr::ShortcutAction::None:
                break;
            case xr::ShortcutAction::Recenter:
                trigger_recenter("pad:Recenter");
                hooks::trigger_haptic_pulse(3, 0.45f, 75);
                break;
            case xr::ShortcutAction::ToggleAimMode:
                trigger_toggle_aim_mode("pad:AimMode");
                hooks::trigger_haptic_pulse(cfg_copy.left_handed ? 1 : 2, 0.50f, 80);
                break;
            case xr::ShortcutAction::ToggleHud:
                trigger_toggle_hud("pad:Hud");
                hooks::trigger_haptic_pulse(1, 0.45f, 75);
                break;
            case xr::ShortcutAction::CycleVrMode:
                trigger_cycle_vr_mode("pad:CycleMode");
                hooks::trigger_haptic_pulse(3, 0.55f, 95);
                break;
            case xr::ShortcutAction::ToggleFirstPerson:
                trigger_toggle_first_person("pad:1P3P");
                hooks::trigger_haptic_pulse(1, 0.45f, 75);
                break;
            case xr::ShortcutAction::ToggleVrMenu:
                g_vr_menu.toggle(now_ms);
                hooks::trigger_haptic_pulse(3, 0.40f, 55);
                log::write("core: pad:Menu+R3 -> vr_menu=%d", g_vr_menu.is_open() ? 1 : 0);
                break;
        }

        if (g_vr_menu.is_open()) {
            xr::VrMenuKeyInput keys{};
            if (win_focused) {
                keys.up = (GetAsyncKeyState(VK_UP) & 0x8000) != 0;
                keys.down = (GetAsyncKeyState(VK_DOWN) & 0x8000) != 0;
                keys.left = (GetAsyncKeyState(VK_LEFT) & 0x8000) != 0;
                keys.right = (GetAsyncKeyState(VK_RIGHT) & 0x8000) != 0;
                keys.accept = (GetAsyncKeyState(VK_RETURN) & 0x8000) != 0;
                keys.back = (GetAsyncKeyState(VK_ESCAPE) & 0x8000) != 0;
            }

            const xr::VrMenuAction mact = g_vr_menu.update_input(ctrl, keys, now_ms);
            if (mact.navigated) {
                g_quit_confirm_until_ms = 0ull;
                hooks::trigger_haptic_pulse(3, 0.22f, 25);
            }
            if (mact.adjust) {
                if (mact.item != xr::VrMenuItemId::QuitGame) {
                    g_quit_confirm_until_ms = 0ull;
                }
                apply_vr_menu_action(mact, now_ms);
                hooks::trigger_haptic_pulse(3, 0.38f, 45);
            }
            if (mact.closed) {
                g_quit_confirm_until_ms = 0ull;
                g_suppress_b_after_menu_close = true;
                g_menu_close_grace_until_ms = now_ms + 500ull;
                hooks::set_present_input_guard(true, false);
                hooks::trigger_haptic_pulse(3, 0.30f, 35);
                log::write("core: vr_menu closed");
            }
            g_snap_turn.reset();
            g_gestures.reset();
            g_menu_stick_dpad.reset();
            g_smoothed_vignette = 0.0f;
            g_xr.set_vignette_strength(0.0f);

            xr::ControllerState neutral{};
            neutral.active = ctrl.active;
            hooks::publish_virtual_gamepad_state(neutral);
        } else {
            if (g_suppress_b_after_menu_close) {
                if (ctrl.b) {
                    ctrl.b = false;
                } else {
                    g_suppress_b_after_menu_close = false;
                }
            }
            const hooks::HeadAimState aim_st = hooks::get_head_aim_state();
            // gameplay_aim_live tracks live on-foot infantry/hero gameplay even in Theater mode
            // or aim_mode=off so MenuNavigationDetector immediately releases the Left Stick!
            const bool gameplay_aim_live = aim_st.live || aim_st.gameplay_active;
            if (gameplay_aim_live) {
                g_had_gameplay_this_level = true;
            }
            const bool in_vr_gameplay = (mode != xr::RenderMode::Theater && aim_st.live);

            // Two-handed virtual stock haptic feedback & off-hand ability guard
            const bool two_hand_now = in_vr_gameplay && aim_st.is_hand && g_xr.is_two_handed_active();
            if (two_hand_now != g_prev_two_handed) {
                const int support_mask = cfg_copy.left_handed ? 2 : 1;
                hooks::trigger_haptic_pulse(support_mask, two_hand_now ? 0.38f : 0.20f, 35);
                g_prev_two_handed = two_hand_now;
            }

            xr::XInputMappingOptions map_opts{};
            map_opts.left_handed_triggers = cfg_copy.left_handed;
            map_opts.left_handed_swap_sticks = cfg_copy.left_handed && cfg_copy.left_handed_swap_sticks;
            map_opts.lock_look_pitch = in_vr_gameplay && cfg_copy.horizon_lock;
            map_opts.suppress_left_grip = two_hand_now && !cfg_copy.left_handed;
            map_opts.suppress_right_grip = two_hand_now && cfg_copy.left_handed;
            hooks::set_virtual_gamepad_options(map_opts);

            // Snap-Turn vs Smooth-Turn
            const bool swap_sticks = map_opts.left_handed_swap_sticks;
            // Head-oriented locomotion: rotate movement stick from head yaw into Frostbite's aim frame
            // so pushing forward always moves where the player is looking even while Hand-Aim points elsewhere.
            if (in_vr_gameplay && aim_st.is_hand && cfg_copy.locomotion_mode == "head") {
                float head_yaw = 0.0f;
                float head_pitch = 0.0f;
                if (g_xr.get_latest_head_euler(head_yaw, head_pitch)) {
                    if (swap_sticks) {
                        math::rotate_move_to_aim_frame(ctrl.look_x, ctrl.look_y, head_yaw, aim_st.applied_yaw);
                    } else {
                        math::rotate_move_to_aim_frame(ctrl.move_x, ctrl.move_y, head_yaw, aim_st.applied_yaw);
                    }
                }
            }
            const float raw_turn_x = swap_sticks ? ctrl.move_x : ctrl.look_x;
            const float raw_move_x = swap_sticks ? ctrl.look_x : ctrl.move_x;
            const float raw_move_y = swap_sticks ? ctrl.look_y : ctrl.move_y;
            if (in_vr_gameplay && cfg_copy.turn_mode == "snap") {
                const float snap_delta = g_snap_turn.update(raw_turn_x, now_ms, cfg_copy.snap_turn_deg);
                if (swap_sticks) {
                    ctrl.move_x = 0.0f;
                } else {
                    ctrl.look_x = 0.0f;
                }
                if (std::fabs(snap_delta) > 1e-5f) {
                    hooks::add_snap_turn_yaw(snap_delta);
                    hooks::trigger_haptic_pulse(swap_sticks ? 1 : 2, 0.25f, 25);
                    g_snap_vignette_until_ms = now_ms + 130ull;
                }
            } else {
                g_snap_turn.reset();
            }

            // Optional Locomotion Comfort Vignette + Automatic Death/Ragdoll Comfort Vignette
            const float dt_s = (g_last_vignette_ms > 0 && now_ms > g_last_vignette_ms)
                ? std::clamp(static_cast<float>(now_ms - g_last_vignette_ms) * 0.001f, 0.001f, 0.10f)
                : 0.011f;
            g_last_vignette_ms = now_ms;
            if (in_vr_gameplay && cfg_copy.comfort_vignette > 0.001f) {
                const float move_mag = std::clamp(std::hypot(raw_move_x, raw_move_y), 0.0f, 1.0f);
                const float turn_mag = (cfg_copy.turn_mode == "snap")
                    ? ((now_ms < g_snap_vignette_until_ms) ? 1.0f : 0.0f)
                    : std::fabs(raw_turn_x);
                const float motion = std::max(move_mag, turn_mag);
                const float target_vig = (motion > 0.15f)
                    ? cfg_copy.comfort_vignette * std::clamp((motion - 0.15f) / 0.65f, 0.0f, 1.0f)
                    : 0.0f;
                const float rate = (target_vig > g_smoothed_vignette) ? 14.0f : 5.5f;
                g_smoothed_vignette += (target_vig - g_smoothed_vignette) * std::min(1.0f, rate * dt_s);
            } else {
                g_smoothed_vignette = 0.0f;
            }
            const float death_vig = (mode != xr::RenderMode::Theater)
                ? hooks::get_camera_comfort_vignette()
                : 0.0f;
            g_xr.set_vignette_strength(std::max(g_smoothed_vignette, death_vig));

            // Physical VR Gestures (Melee Swing & optional Cooling-Flush Tap)
            if (in_vr_gameplay) {
                const xr::GestureResult g_res = g_gestures.update(
                    ctrl, now_ms, cfg_copy.vr_melee_gesture, cfg_copy.vr_cooling_gesture, cfg_copy.left_handed);
                if (g_res.event == xr::GestureEvent::MeleeSwing) {
                    hooks::pulse_virtual_buttons(XINPUT_GAMEPAD_RIGHT_THUMB, 120);
                    hooks::trigger_haptic_pulse(g_res.hand_mask, 0.72f, 85);
                    log::write("core: gesture -> MeleeSwing (hand=%d)", g_res.hand_mask);
                } else if (g_res.event == xr::GestureEvent::CoolingFlush) {
                    hooks::pulse_virtual_buttons(XINPUT_GAMEPAD_X, 120);
                    hooks::trigger_haptic_pulse(3, 0.45f, 65);
                    log::write("core: gesture -> CoolingFlush");
                }
            } else {
                g_gestures.reset();
            }

            // Menu Left-Stick -> digital D-Pad routing (fixes post-match Victory / End-of-Round
            // and sub-menu navigation on VR controllers without a physical D-Pad while staying
            // 100% off during on-foot infantry/hero gameplay and Starfighter/Vehicle flight —
            // in BOTH VR modes and Theater mode).
            float base_tf[16]{};
            math::Vec3 obs_cam{};
            const bool have_base = hooks::get_base_game_transform(base_tf);
            const bool have_cam = have_base || hooks::get_observed_main_camera_pos(obs_cam);
            const math::Vec3 cam_pos = have_base
                ? math::Vec3{base_tf[12], base_tf[13], base_tf[14]}
                : (have_cam ? obs_cam : math::Vec3{});
            const bool in_menu_diorama = have_cam && (cam_pos.y < -500.0f);
            const bool cursor_vis = hooks::is_game_cursor_visible();
            // Trigger-only signal (NEVER right stick, which users touch in 3D menus / defeat screens!).
            const bool vehicle_trigger_active =
                ctrl.active && (ctrl.left_trigger > 0.50f || ctrl.right_trigger > 0.50f);
            const bool in_game_menu = g_menu_nav.update(
                gameplay_aim_live, cursor_vis, in_menu_diorama, have_cam, cam_pos, now_ms, vehicle_trigger_active);
            if (in_game_menu != g_prev_menu_nav_active) {
                g_prev_menu_nav_active = in_game_menu;
                if (in_game_menu) {
                    // Reset per-menu parking & diagnostic latches on EVERY menu entry
                    // (Respawn, Pause, Victory/End-of-Round, Main Menu) — not only on
                    // level unload — because Victory happens inside the same ClientState::Ingame!
                    g_parked_cursor_this_level = false;
                    g_logged_menu_dpad_this_level = false;
                    g_logged_menu_btn_this_level = false;
                }
                log::write("core: menu stick->dpad %s (why=%s aim_live=%d gaim=%d cursor=%d diorama=%d cam=%d focus=%d xi=%llu)",
                           in_game_menu ? "ENGAGED" : "released",
                           g_menu_nav.last_reason(),
                           aim_st.live ? 1 : 0, aim_st.gameplay_active ? 1 : 0,
                           cursor_vis ? 1 : 0, in_menu_diorama ? 1 : 0, have_cam ? 1 : 0,
                           hooks::is_game_window_focused() ? 1 : 0,
                           static_cast<unsigned long long>(hooks::get_xinput_poll_count()));
            }
            const bool any_menu_ctrl =
                ctrl.active && (std::fabs(ctrl.move_x) > 0.45f || std::fabs(ctrl.move_y) > 0.45f ||
                                std::fabs(ctrl.look_x) > 0.45f || std::fabs(ctrl.look_y) > 0.45f ||
                                ctrl.a || ctrl.b || ctrl.x || ctrl.y);
            static uint64_t g_last_menu_focus_req_ms = 0;
            if (in_game_menu && any_menu_ctrl && !hooks::is_game_window_focused() &&
                (g_last_menu_focus_req_ms == 0 ||
                 (now_ms >= g_last_menu_focus_req_ms && (now_ms - g_last_menu_focus_req_ms) >= 3000ull))) {
                g_last_menu_focus_req_ms = now_ms;
                const bool restored = hooks::request_game_window_focus();
                log::write("core: game window unfocused during menu controller input -> focus_restored=%d",
                           restored ? 1 : 0);
            }
            // In SWBF2 PC FrontEnd / Respawn / Victory menus, a stationary Windows cursor left over UI tiles
            // keeps DiceUIInputManager in Mouse-Hover mode (no PadFocus). Park an idle (>=800ms) cursor
            // once per menu entry to client (2,2) proactively — BEFORE gamepad input arrives — with its
            // synthetic WM_MOUSEMOVE suppressed so Frostbite never sees a fake mouse move.
            if (in_game_menu && !gameplay_aim_live && !g_parked_cursor_this_level &&
                hooks::park_cursor_for_gamepad_menu(now_ms)) {
                g_parked_cursor_this_level = true;
                log::write("core: parked idle cursor to corner for gamepad menu focus (cstate=%s xi=%llu)",
                           engine::client_state_name(engine::get_client_state()),
                           static_cast<unsigned long long>(hooks::get_xinput_poll_count()));
            }
            g_last_xr_ctrl_active = ctrl.active;
            const bool xr_had_input_pre_menu =
                ctrl.active && (ctrl.a || ctrl.b || ctrl.x || ctrl.y ||
                                ctrl.dpad != 0 || ctrl.raw_dpad != 0 ||
                                std::fabs(ctrl.move_x) > 0.25f || std::fabs(ctrl.move_y) > 0.25f ||
                                std::fabs(ctrl.look_x) > 0.25f || std::fabs(ctrl.look_y) > 0.25f);
            const uint16_t menu_dpad_dir = g_menu_stick_dpad.process(ctrl, in_game_menu, map_opts.left_handed_swap_sticks);
            if (menu_dpad_dir != 0 && !g_logged_menu_dpad_this_level) {
                g_logged_menu_dpad_this_level = true;
                log::write("core: menu stick->dpad first dir=0x%X focus=%d cur=%d xi=%llu",
                           static_cast<unsigned>(menu_dpad_dir),
                           hooks::is_game_window_focused() ? 1 : 0,
                           cursor_vis ? 1 : 0,
                           static_cast<unsigned long long>(hooks::get_xinput_poll_count()));
            }
            if (in_game_menu && !gameplay_aim_live && ctrl.active &&
                (ctrl.a || ctrl.b || ctrl.x || ctrl.y) && !g_logged_menu_btn_this_level) {
                g_logged_menu_btn_this_level = true;
                log::write("core: menu first button a=%d b=%d x=%d y=%d focus=%d cur=%d xi=%llu",
                           ctrl.a ? 1 : 0, ctrl.b ? 1 : 0, ctrl.x ? 1 : 0, ctrl.y ? 1 : 0,
                           hooks::is_game_window_focused() ? 1 : 0,
                           cursor_vis ? 1 : 0,
                           static_cast<unsigned long long>(hooks::get_xinput_poll_count()));
            }
            const bool in_frontend_or_diorama = !gameplay_aim_live && (in_menu_diorama || !g_had_gameplay_this_level);
            if (g_main_menu_esc.update(in_frontend_or_diorama && in_game_menu && ctrl.active,
                                       ctrl.b, ctrl.menu, now_ms)) {
                hooks::send_escape_key_pulse();
                hooks::trigger_haptic_pulse(2, 0.35f, 45);
                log::write("core: main menu controller B hold -> ESC pulse (opens Quit/Back dialog)");
            }

            if (xr_had_input_pre_menu || (ctrl.active && ctrl.dpad != 0)) {
                ++g_xr_input_frames;
            }
            hooks::publish_virtual_gamepad_state(ctrl);
        }
    }
    save_after_menu_close();
}

void on_post_present(IDXGISwapChain* sc, ID3D11Device* dev, ID3D11DeviceContext* ctx) {
    if (g_shutting_down.load(std::memory_order_acquire)) {
        return;
    }
    auto* orig_world_rtv = static_cast<ID3D11RenderTargetView*>(hooks::acquire_orig_world_d3d_rtv());
    auto* orig_world_tex = static_cast<ID3D11Texture2D*>(hooks::acquire_orig_world_d3d_tex());
    g_xr.clear_backbuffer_for_hud(sc, dev, ctx, orig_world_rtv, orig_world_tex);
    if (orig_world_tex != nullptr) {
        orig_world_tex->Release();
    }
    if (orig_world_rtv != nullptr) {
        orig_world_rtv->Release();
    }
}

void on_resize(IDXGISwapChain* /*sc*/, UINT w, UINT h) {
    g_bb_fmt_dirty.store(true, std::memory_order_release);
    hooks::clear_orig_world_d3d_rtv();
    hooks::set_native_eye_render_targets({});
    engine::release_native_eye_targets();
    g_xr.on_resize(w, h);
}

void disarm_vr_hooks_for_process_exit_lockfree() {
    // Strictly lock-free atomic disarm safe under Windows OS Loader Lock (DLL_PROCESS_DETACH
    // during process termination): ZERO mutex locks, ZERO COM Release(), ZERO Win32 calls.
    g_shutting_down.store(true, std::memory_order_release);
    g_render_mode.store(static_cast<int>(xr::RenderMode::Theater), std::memory_order_release);
    hooks::set_present_force_no_vsync(false);
    hooks::set_present_input_guard(false, false);
    hooks::disable_sbs_for_process_exit_lockfree();
    hooks::set_sky_projective_fix_active(false);
    hooks::disable_camera_for_process_exit_lockfree();
    hooks::disable_aim_for_process_exit_lockfree();
    hooks::muzzle::stop();
}

void disarm_vr_hooks_for_shutdown() {
    g_shutting_down.store(true, std::memory_order_release);
    g_render_mode.store(static_cast<int>(xr::RenderMode::Theater), std::memory_order_release);
    SetThreadExecutionState(ES_CONTINUOUS);
    hooks::set_present_force_no_vsync(false);
    hooks::set_present_input_guard(false, false);
    hooks::set_world_view_mode(hooks::WorldViewMode::Off);
    hooks::set_sky_projective_fix_active(false);
    hooks::set_camera_override_active(false);
    hooks::set_head_aim_active(false);
    hooks::muzzle::shutdown();
    hooks::set_native_eye_render_targets({});
    hooks::clear_orig_world_d3d_rtv();
    {
        std::lock_guard<std::mutex> tlock(g_save_thread_mutex);
        if (g_save_thread.joinable()) {
            g_save_thread.join();
        }
    }
}

void on_window_closing(unsigned int msg) {
    disarm_vr_hooks_for_shutdown();
    log::write("core: game window closing (msg=0x%X, pinned_shaders=%llu, guarded_shaders=%llu) -> disarmed VR hooks cleanly",
               msg,
               static_cast<unsigned long long>(hooks::get_pinned_direct_shader_count()),
               static_cast<unsigned long long>(hooks::get_guarded_invalid_shader_count()));
}

}  // namespace

void start() {
    const std::filesystem::path exe_dir = get_exe_dir();
    log::init(exe_dir / "swbf2vr.log");
    log::write("=== %s v%s by %s starting ===",
               SWBF2VR_PROJECT_NAME, SWBF2VR_VERSION_STRING, SWBF2VR_BRAND_NAME);

    // Let game static DLL/CRT initialization settle before hooking.
    g_ini_path = exe_dir / "swbf2vr.ini";
    const config::Config loaded = config::load(g_ini_path);
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_cfg = loaded;
    }
    hooks::set_virtual_gamepad_enabled(loaded.virtual_gamepad);
    g_xr.set_vr_delay(loaded.vr_delay);
    g_xr.set_stereo_delay(loaded.stereo_delay);
    g_xr.set_stereo_asym_fov(loaded.stereo_asym_fov);
    g_xr.set_sbs_asym_fov(loaded.sbs_asym_fov);
    g_xr.set_vr_reticle(loaded.vr_reticle);
    g_xr.set_reticle_scale(loaded.reticle_scale);
    g_xr.set_reticle_depth_m(loaded.reticle_depth_m);
    g_xr.set_reticle_style(parse_reticle_style_int(loaded.reticle_style));
    g_xr.set_world_scale(loaded.world_scale);
    g_xr.set_left_handed(loaded.left_handed);
    g_xr.set_two_handed_grip(loaded.two_handed_grip);
    g_xr.set_height_offset_m(loaded.height_offset_m);
    g_xr.set_vr_hud(loaded.vr_hud);
    g_xr.set_vr_hud_scale(loaded.vr_hud_scale);
    g_xr.set_vr_hud_opacity(loaded.vr_hud_opacity);
    g_xr.set_vr_hud_depth_m(loaded.vr_hud_depth_m);
    g_xr.set_vr_hud_mask_center(loaded.vr_hud_mask_center);
    hooks::set_weapon_6dof_enabled(loaded.vr_weapon_6dof);
    hooks::set_weapon_y_offset(loaded.vr_weapon_y_offset);
    hooks::set_force_1p_heroes(loaded.vr_force_1p_heroes);
    hooks::set_hero_1p_offsets(loaded.hero_1p_fwd_m, loaded.hero_1p_up_m);
    hooks::set_horizon_lock(loaded.horizon_lock);
    hooks::set_max_turn_speed(loaded.turn_speed_deg);
    g_xr.set_weapon_smoothing(loaded.weapon_smoothing);
    {
        xr::XInputMappingOptions init_opts{};
        init_opts.left_handed_triggers = loaded.left_handed;
        init_opts.left_handed_swap_sticks = loaded.left_handed && loaded.left_handed_swap_sticks;
        hooks::set_virtual_gamepad_options(init_opts);
    }
    log::write("config: enabled=%d theater=%d vr_scale=%.2f vr_res=%.2f sbs_res=%.2f sbs_aa=%s hbao=%d resample=%s lod=%.2f mip=%.2f aniso=%d native_rt=%d sharpen=%.2f mono_taa=%d reticle=%d(%s) reticle_scale=%.2f ret_depth=%.1f vr_hud=%d(sc=%.2f,op=%.2f,d=%.1fm,mask=%d) fp6dof=%d(y=%.2f) turn=%s(%.0fdeg) vig=%.2f lh=%d(sw=%d) 2h=%d h_off=%+.2fm melee=%d cool=%d haptic=%.2f pad_sc=%d auto_1p=%d sbs_fov=%s aim_mode=%s hand_pitch=%.1f world_scale=%.2f ipd_scale=%.2f culling_fov=%.1f vr_delay=%d delay=%d sfov=%s",
               loaded.enabled ? 1 : 0, loaded.theater ? 1 : 0,
               loaded.vr_scale, loaded.vr_res_scale, loaded.sbs_res_scale,
               loaded.sbs_aa_mode.c_str(), loaded.vr_hbao ? 1 : 0, loaded.vr_resample_mode.c_str(),
               loaded.vr_lod_scale, loaded.vr_mip_bias, loaded.vr_anisotropy,
               loaded.sbs_native_rt ? 1 : 0,
               loaded.vr_sharpen,
               loaded.mono_taa ? 1 : 0, loaded.vr_reticle ? 1 : 0, loaded.reticle_style.c_str(),
               loaded.reticle_scale, loaded.reticle_depth_m,
               loaded.vr_hud ? 1 : 0, loaded.vr_hud_scale, loaded.vr_hud_opacity, loaded.vr_hud_depth_m, loaded.vr_hud_mask_center ? 1 : 0,
               loaded.vr_weapon_6dof ? 1 : 0, loaded.vr_weapon_y_offset,
               loaded.turn_mode.c_str(), loaded.snap_turn_deg, loaded.comfort_vignette,
               loaded.left_handed ? 1 : 0, loaded.left_handed_swap_sticks ? 1 : 0,
               loaded.two_handed_grip ? 1 : 0, loaded.height_offset_m,
               loaded.vr_melee_gesture ? 1 : 0, loaded.vr_cooling_gesture ? 1 : 0,
               loaded.haptic_scale, loaded.controller_shortcuts ? 1 : 0,
               loaded.auto_first_person ? 1 : 0, loaded.sbs_asym_fov ? "asym" : "sym",
               loaded.aim_mode.c_str(), loaded.hand_pitch_offset_deg,
               loaded.world_scale, loaded.ipd_scale, loaded.culling_fov,
               loaded.vr_delay, loaded.stereo_delay, loaded.stereo_asym_fov ? "asym" : "sym");

    log::write("config: horizon_lock=%d locomotion=%s thumbrest_dpad=%d turn_speed=%.0f weapon_smoothing=%d lrefl=%d shcull=%d grip=(%.2f,%.2f,%.2f) fire_from_gun=%d muzzle=(%.2f,%.2f,%.2f) hero1p=%d(%+.2f,%+.2f) weapons=%zu",
               loaded.horizon_lock ? 1 : 0, loaded.locomotion_mode.c_str(),
               loaded.thumbrest_dpad ? 1 : 0, loaded.turn_speed_deg, loaded.weapon_smoothing,
               loaded.vr_local_reflections ? 1 : 0, loaded.vr_shadow_culling ? 1 : 0,
               loaded.grip_right_m, loaded.grip_up_m, loaded.grip_forward_m,
               loaded.fire_from_gun ? 1 : 0, loaded.muzzle_forward_m, loaded.muzzle_up_m, loaded.muzzle_right_m,
               loaded.vr_force_1p_heroes ? 1 : 0, loaded.hero_1p_fwd_m, loaded.hero_1p_up_m,
               loaded.weapons.size());

    if (!loaded.enabled) {
        log::write("core: disabled by swbf2vr.ini");
        return;
    }

    const safety::GuardStatus guard = safety::evaluate(false);
    log::write("safety: %s (exe=%s ts=0x%08X dx12=%d)",
               guard.reason.c_str(), guard.exe_name.c_str(), guard.timestamp,
               guard.dx12_detected ? 1 : 0);
    if (guard.dx12_detected) {
        log::write("ERROR: DirectX 12 is enabled in BootOptions (GstRender.EnableDx12 1). "
                   "SWBF2017-VR requires DirectX 11 — skipping VR/XInput hooks so you can disable DX12 cleanly.");
        CreateThread(nullptr, 0, [](LPVOID) -> DWORD {
            MessageBoxW(
                nullptr,
                L"SWBF2017-VR detected DirectX 12 enabled in Star Wars Battlefront II (BootOptions).\n\n"
                L"Please disable 'Enable DirectX 12' in the game's Video Settings and restart the game to play in VR.",
                L"SWBF2017-VR (TalzorMod) — DirectX 11 Required",
                MB_OK | MB_ICONWARNING | MB_TOPMOST);
            return 0;
        }, nullptr, 0, nullptr);
        return;
    }
    if (!guard.safe) {
        return;
    }
    crash::install(exe_dir / "swbf2vr_crash.log");

    if (MH_Initialize() != MH_OK) {
        log::write("core: MH_Initialize failed");
        return;
    }

    // Reserve two 64 KB MEM_RESERVE holes within +-512 MB of the main executable right at t=0s
    // before Frostbite's boot heap arenas can fill MinHook's +-1 GB trampoline search window.
    // Released immediately before MH_CreateHook so MinHook allocates its 63-slot block cleanly.
    mem::TrampolineHoleGuard trampoline_holes;
    {
        const mem::ModuleInfo early_mod = mem::get_main_module_info();
        if (early_mod.base != 0) {
            const uintptr_t origin = early_mod.base + 0x01000000ull;
            const size_t n = trampoline_holes.reserve_near(origin, 2u, 0x20000000ull);
            log::write("core: reserved %zu MinHook trampoline hole(s) near 0x%llX (h0=0x%llX h1=0x%llX)",
                       n,
                       static_cast<unsigned long long>(origin),
                       static_cast<unsigned long long>(trampoline_holes.address(0)),
                       static_cast<unsigned long long>(trampoline_holes.address(1)));
        }
    }

    // Hook Windows XInput DLLs immediately (before any sleep) so SWBF2's one-shot startup
    // XInputGetState(0) / XInputGetCapabilities(0) probe always sees virtual gamepad slot 0.
    hooks::install_xinput_hook();

    // Let game static DLL/CRT initialization settle before D3D11 / Frostbite hooking.
    Sleep(400);

    const mem::ModuleInfo mod = mem::get_main_module_info();
    if (auto txt = mem::find_section(mod, ".text")) {
        log::write("mem: .text section at VA 0x%X size=%u bytes (ASLR=%d)",
                   txt->virtual_address, txt->virtual_size, mod.has_aslr ? 1 : 0);
    }

    control::start_pipe_server(handle_pipe_command);

    g_xr.set_head_aim_query([]() {
        const hooks::HeadAimState st = hooks::get_head_aim_state();
        const bool h1p = hooks::is_hero_1p_active_recently();
        float lock_yaw = st.applied_yaw;
        float lock_pitch = st.applied_pitch;
        if (st.live && hooks::get_camera_comfort_aim_lock(lock_yaw, lock_pitch)) {
            // Freeze applied aim offset during locked death/orbit camera so Frostbite's continuing
            // AimAssist ticks never subtract head movement (preserves full 1:1 6DOF HMD looking).
            return xr::HeadAimTracking{true, lock_yaw, lock_pitch, false, false, h1p};
        }
        return xr::HeadAimTracking{st.live, st.applied_yaw, st.applied_pitch, st.is_hand, st.hand_tracked, h1p};
    });
    g_xr.set_muzzle_origin_query(hooks::muzzle::get_active_muzzle_offset);

    hooks::install_present_hook(on_present, on_resize, on_post_present, on_window_closing);

    // Dynamic AOB + Frostbite TypeInfo symbol discovery (build-independent)
    const uint64_t t_res0 = GetTickCount64();
    const bool syms_ok = engine::resolve_symbols();
    const uint64_t t_res_ms = GetTickCount64() - t_res0;
    log::write("core: engine::resolve_symbols() -> %s (%llums) | %s",
               syms_ok ? "OK" : "PARTIAL/FAILED",
               static_cast<unsigned long long>(t_res_ms),
               engine::format_symbols_summary().c_str());
    log::write("core: %s", engine::dump_typeinfo_summary().c_str());

    // Release reserved 64 KB hole(s) right before Frostbite MH_CreateHook installation so MinHook
    // grabs its 4 KB (63-slot) trampoline block inside +-512 MB of .text without racing Frostbite's heap.
    trampoline_holes.release_all();

    // Protect Frostbite's cached DX11 shader-bind commands against freed-wrapper crashes
    // (d3d11.dll+0x16800E) during level unload, menu transitions, and game exit.
    hooks::install_dx11_shader_guards();
    hooks::install_client_state_hook();

    if (syms_ok) {
        const bool cam_ok = hooks::install_camera_hook(provide_camera_pose);
        const bool sbs_ok = hooks::install_stereo_sbs_hook(provide_stereo_pair);
        g_core_hooks_installed.store(cam_ok && sbs_ok, std::memory_order_release);
        if (!cam_ok || !sbs_ok) {
            log::write("core: WARNING core VR hooks incomplete (cam=%d sbs=%d) - StereoSBS/Mono6DOF disabled for safety",
                       cam_ok ? 1 : 0, sbs_ok ? 1 : 0);
        }
        hooks::set_weapon_6dof_provider([](const xr::HeadAimTracking* matched_aim,
                                           xr::WeaponHandPose& out_hand,
                                           float& out_world_scale) {
            float pitch_off = 0.0f;
            math::Vec3 grip{};
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                pitch_off = g_cfg.hand_pitch_offset_deg;
                out_world_scale = g_cfg.world_scale;
                grip = {g_cfg.grip_right_m, g_cfg.grip_up_m, g_cfg.grip_forward_m};
            }
            const bool ok = g_xr.get_weapon_hand_pose(pitch_off, out_hand, matched_aim);
            out_hand.grip_offset = grip;
            if (ok && out_hand.valid && out_hand.is_hand_aim) {
                hooks::muzzle::on_drawn(hooks::weapon_delta_for(out_hand), out_world_scale);
            }
            return ok;
        });
        {
            const std::filesystem::path weapon_report =
                loaded.research ? (exe_dir / "swbf2vr_weapons.txt") : std::filesystem::path{};
            hooks::muzzle::start(weapon_report, [](float yaw, float pitch, math::FirstPersonWeaponDelta& out) {
                const xr::HeadAimTracking aim{true, yaw, pitch, true, true};
                xr::WeaponHandPose pose{};
                float pitch_off = 0.0f;
                math::Vec3 grip{};
                {
                    std::lock_guard<std::mutex> lock(g_cfg_mutex);
                    pitch_off = g_cfg.hand_pitch_offset_deg;
                    grip = {g_cfg.grip_right_m, g_cfg.grip_up_m, g_cfg.grip_forward_m};
                }
                if (!g_xr.get_weapon_hand_pose(pitch_off, pose, &aim, true) || !pose.valid) {
                    return false;
                }
                pose.grip_offset = grip;
                out = hooks::weapon_delta_for(pose);
                return true;
            });
        }
        hooks::install_sky_hook();
        hooks::install_aim_hook([](hooks::AimSourceSample& out_sample) {
            bool use_hand = false;
            float pitch_off = 0.0f;
            {
                std::lock_guard<std::mutex> lock(g_cfg_mutex);
                use_hand = (parse_aim_mode(g_cfg.aim_mode) == hooks::AimMode::Hand);
                pitch_off = g_cfg.hand_pitch_offset_deg;
            }
            out_sample.is_hand = use_hand;
            return g_xr.get_latest_aim_euler(use_hand, pitch_off,
                                             out_sample.yaw_rad, out_sample.pitch_rad,
                                             out_sample.head_yaw_rad, out_sample.hand_tracked);
        });
    } else {
        log::write("core: VR engine hooks skipped because core AOB resolution failed (Theater mode still active)");
    }

    log::write("core: v%s hooks active (F5=1P/3P, F6=Mode(Theater/StereoSBS/Mono6DOF), F7=VR HUD, F8=VR Menu, F9=Recenter, F11=Aim Mode | Pad: L3+R3=Recenter, Menu+A/B/X/Y/L3/R3)",
               SWBF2VR_VERSION_STRING);
}

void notify_process_detach(bool process_terminating) {
    if (process_terminating) {
        disarm_vr_hooks_for_process_exit_lockfree();
        return;
    }
    // Explicit FreeLibrary (outside process termination): safe to stop threads, OpenXR, and hooks.
    disarm_vr_hooks_for_shutdown();
    control::stop_pipe_server();
    g_xr.shutdown();
    hooks::remove_client_state_hook();
    hooks::remove_dx11_shader_guards();
    hooks::remove_aim_hook();
    hooks::remove_sky_hook();
    hooks::remove_stereo_sbs_hook();
    hooks::remove_camera_hook();
    hooks::remove_present_hook();
    hooks::remove_xinput_hook();
    MH_Uninitialize();
    crash::uninstall();
    log::shutdown();
}

}  // namespace swbf2vr::core
