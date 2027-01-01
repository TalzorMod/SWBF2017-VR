#include "hooks/stereo_sbs_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"
#include "hooks/aim_hook.hpp"
#include "hooks/camera_hook.hpp"
#include "hooks/present_hook.hpp"

#include <MinHook.h>
#include <windows.h>
#include <unknwn.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

namespace swbf2vr::hooks {

namespace {

using SetupViewsFn = void (*)(uintptr_t wrm, uint32_t view_count, uint32_t frame_idx, uintptr_t view_params_array);
using WvdPushBackFn = void (*)(uintptr_t vec, uintptr_t src_wvd);
using CalculateExposureFn = void (*)(uintptr_t self, uintptr_t payload, uintptr_t out_result, uintptr_t extra);
using GameRendererMergeFn = void (*)(uintptr_t game_renderer,
                                     uintptr_t render_ctx,
                                     uintptr_t out_tex,
                                     uintptr_t opt_tex,
                                     uintptr_t temp_tex,
                                     uintptr_t main_tex,
                                     uintptr_t overlay_tex,
                                     uintptr_t extra_tex,
                                     uintptr_t params_ptr);

SetupViewsFn g_orig_setup_views = nullptr;
void* g_setup_views_target = nullptr;
CalculateExposureFn g_orig_calc_exp = nullptr;
void* g_calc_exp_target = nullptr;
GameRendererMergeFn g_orig_game_renderer_merge = nullptr;
void* g_game_renderer_merge_target = nullptr;
std::mutex g_exposure_hook_mutex;  // Serializes one-time lazy MH_Create/Enable; NEVER locked by detours.
std::atomic<bool> g_calc_exp_enabled{false};
bool g_installed = false;

std::atomic<int> g_wv_mode{static_cast<int>(WorldViewMode::Off)};
std::atomic<bool> g_process_exiting{false};
std::atomic<bool> g_off_state_dirty{false};

std::mutex g_exposure_mutex;
bool g_exp_has_snapshot = false;
uint64_t g_exp_snap_frame_gen = 0;
uint32_t g_exp_snap_master_view = 0;
float g_exp_snap_prev_ev = 0.0f;            // out_result + 0x18 (4 bytes)
uint8_t g_exp_snap_out_scalars[28]{};       // out_result + 0x40..0x5B (28 bytes)
uint8_t g_exp_snap_ctrl_scalars[12]{};      // ExposureController + 0x50..0x5B (12 bytes)
std::atomic<uint64_t> g_sbs_frame_gen{0};
std::atomic<uint64_t> g_exp_synced{0};
std::atomic<uint64_t> g_exp_reordered{0};
std::atomic<bool> g_root1_named{false};
std::atomic<bool> g_logged_root1_once{false};

bool is_user_ptr(uintptr_t p) {
    return p >= 0x10000ull && p < 0x000F000000000000ull;
}

void reset_stereo_exposure_locks() {
    std::lock_guard<std::mutex> lock(g_exposure_mutex);
    g_exp_has_snapshot = false;
    g_exp_snap_frame_gen = 0;
    g_exp_snap_master_view = 0;
}

void detour_calculate_exposure(uintptr_t self, uintptr_t payload, uintptr_t out_result, uintptr_t extra) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_calc_exp(self, payload, out_result, extra);
        return;
    }
    crash::Scope crash_scope(crash::Step::CalcExp);
    g_orig_calc_exp(self, payload, out_result, extra);

    const auto wv_mode = static_cast<WorldViewMode>(g_wv_mode.load(std::memory_order_acquire));
    if (wv_mode != WorldViewMode::StereoSBS || !is_user_ptr(payload) || !is_user_ptr(out_result)) {
        return;
    }

    uintptr_t ec = 0;
    uint32_t view_idx = 0xFFFFFFFFu;
    if (!mem::safe_read(payload + 0x30, &ec, sizeof(ec)) || !is_user_ptr(ec) ||
        !mem::safe_read(ec + engine::offsets::kPostProcessViewIndex, &view_idx, sizeof(view_idx))) {
        return;
    }

    const uint64_t cur_gen = g_sbs_frame_gen.load(std::memory_order_acquire);
    std::lock_guard<std::mutex> lock(g_exposure_mutex);
    const ExposureSyncAction action = decide_stereo_exposure_sync(
        cur_gen, view_idx, g_exp_snap_frame_gen, g_exp_snap_master_view, g_exp_has_snapshot);
    if (action == ExposureSyncAction::Ignore) {
        return;
    }

    if (action == ExposureSyncAction::CaptureAsMaster) {
        float prev_ev = 0.0f;
        uint8_t out_scalars[28]{};
        uint8_t ctrl_scalars[12]{};
        if (mem::safe_read(out_result + 0x18, &prev_ev, sizeof(prev_ev)) &&
            mem::safe_read(out_result + 0x40, out_scalars, sizeof(out_scalars)) &&
            mem::safe_read(ec + 0x50, ctrl_scalars, sizeof(ctrl_scalars))) {
            g_exp_snap_prev_ev = prev_ev;
            std::memcpy(g_exp_snap_out_scalars, out_scalars, sizeof(out_scalars));
            std::memcpy(g_exp_snap_ctrl_scalars, ctrl_scalars, sizeof(ctrl_scalars));
            g_exp_has_snapshot = true;
        }
    } else if (g_exp_has_snapshot) {
        // Mirror the current frame's master eye (Root0 normally, or Root1 if worker threads
        // executed out of order) into the sibling eye for exact same-frame L/R brightness parity.
        std::memcpy(reinterpret_cast<void*>(out_result + 0x18), &g_exp_snap_prev_ev, sizeof(g_exp_snap_prev_ev));
        std::memcpy(reinterpret_cast<void*>(out_result + 0x40), g_exp_snap_out_scalars, sizeof(g_exp_snap_out_scalars));
        std::memcpy(reinterpret_cast<void*>(ec + 0x50), g_exp_snap_ctrl_scalars, sizeof(g_exp_snap_ctrl_scalars));
        g_exp_synced.fetch_add(1, std::memory_order_relaxed);
        if (g_exp_snap_master_view == 1u) {
            g_exp_reordered.fetch_add(1, std::memory_order_relaxed);
        }
    }
}

std::mutex g_provider_mutex;
StereoPairProvider g_provider;
WeaponPoseProvider g_weapon_provider;

std::atomic<bool> g_using_native_rt{false};
std::atomic<bool> g_last_fg_enable{false};
std::atomic<int> g_world_output_space{static_cast<int>(WorldOutputColorSpace::Unknown)};
std::atomic<bool> g_weapon_6dof_enabled{true};
std::atomic<float> g_weapon_y_offset{-0.12f};
std::atomic<uint64_t> g_total_calls{0};
std::atomic<uint64_t> g_sbs_hits{0};
std::atomic<uint64_t> g_weapon_6dof_hits{0};
std::atomic<uint64_t> g_fp_fov_fixes{0};
std::atomic<bool> g_log_next_respawn{false};
std::atomic<bool> g_logged_fp_tf_once{false};
std::atomic<bool> g_logged_fp_fov_once{false};
std::atomic<bool> g_logged_first_vr_wvd{false};
std::atomic<bool> g_logged_fg_unbake_once{false};

std::mutex g_native_rt_mutex;
NativeEyeRenderTargets g_native_rt{};
std::atomic<uintptr_t> g_native_eye_tex0_va{0};
std::atomic<uintptr_t> g_native_eye_tex1_va{0};

std::mutex g_orig_rtv_mutex;
IUnknown* g_orig_world_d3d_rtv = nullptr;
IUnknown* g_orig_world_d3d_tex = nullptr;
std::atomic<uintptr_t> g_orig_world_d3d_tex_fast{0};
std::atomic<bool> g_logged_merge_main_tex_once{false};

void release_orig_world_d3d_rtv_impl() {
    IUnknown* prev_rtv = nullptr;
    IUnknown* prev_tex = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_orig_rtv_mutex);
        prev_rtv = g_orig_world_d3d_rtv;
        g_orig_world_d3d_rtv = nullptr;
        prev_tex = g_orig_world_d3d_tex;
        g_orig_world_d3d_tex = nullptr;
        g_orig_world_d3d_tex_fast.store(0, std::memory_order_relaxed);
    }
    if (prev_rtv != nullptr) {
        prev_rtv->Release();
    }
    if (prev_tex != nullptr) {
        prev_tex->Release();
    }
}

void capture_orig_world_d3d_tex(uintptr_t fb_main_tex, IUnknown* candidate) {
    if (candidate == nullptr) {
        return;
    }
    IUnknown* prev = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_orig_rtv_mutex);
        if (g_orig_world_d3d_tex == candidate) {
            return;
        }
        candidate->AddRef();
        prev = g_orig_world_d3d_tex;
        g_orig_world_d3d_tex = candidate;
        g_orig_world_d3d_tex_fast.store(reinterpret_cast<uintptr_t>(candidate),
                                        std::memory_order_relaxed);
    }
    if (prev != nullptr) {
        prev->Release();
    }
    if (!g_logged_merge_main_tex_once.exchange(true, std::memory_order_relaxed)) {
        log::write("stereo_sbs_hook: captured GameRenderer/MainTexture from GameRenderer::merge (fbTex=0x%llX d3dTex=0x%llX)",
                   static_cast<unsigned long long>(fb_main_tex),
                   static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(candidate)));
    }
}

void detour_game_renderer_merge(uintptr_t game_renderer,
                                uintptr_t render_ctx,
                                uintptr_t out_tex,
                                uintptr_t opt_tex,
                                uintptr_t temp_tex,
                                uintptr_t main_tex,
                                uintptr_t overlay_tex,
                                uintptr_t extra_tex,
                                uintptr_t params_ptr) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_game_renderer_merge(game_renderer, render_ctx, out_tex, opt_tex,
                                   temp_tex, main_tex, overlay_tex, extra_tex, params_ptr);
        return;
    }
    if (g_using_native_rt.load(std::memory_order_relaxed) &&
        is_user_ptr(main_tex) && main_tex != out_tex &&
        main_tex != g_native_eye_tex0_va.load(std::memory_order_relaxed) &&
        main_tex != g_native_eye_tex1_va.load(std::memory_order_relaxed)) {
        uintptr_t d3d_tex_va = 0;
        uintptr_t vtbl_va = 0;
        if (mem::safe_read(main_tex + engine::offsets::kDx11TextureD3D11ResourceOffset,
                           &d3d_tex_va, sizeof(d3d_tex_va)) &&
            is_user_ptr(d3d_tex_va) &&
            d3d_tex_va != g_orig_world_d3d_tex_fast.load(std::memory_order_relaxed) &&
            mem::safe_read(d3d_tex_va, &vtbl_va, sizeof(vtbl_va)) &&
            is_user_ptr(vtbl_va)) {
            capture_orig_world_d3d_tex(main_tex, reinterpret_cast<IUnknown*>(d3d_tex_va));
        }
    }
    g_orig_game_renderer_merge(game_renderer, render_ctx, out_tex, opt_tex,
                               temp_tex, main_tex, overlay_tex, extra_tex, params_ptr);
}

void capture_orig_world_d3d_rtv(uintptr_t wvd0, const NativeEyeRenderTargets& nrt) {
    uintptr_t orig_fb_rtv = 0;
    if (!mem::safe_read(wvd0 + engine::offsets::kWvdOutputColor, &orig_fb_rtv, sizeof(orig_fb_rtv)) ||
        !is_user_ptr(orig_fb_rtv) ||
        orig_fb_rtv == nrt.rtv[0] || orig_fb_rtv == nrt.rtv[1]) {
        return;
    }
    uint32_t color_cnt = 0;
    uintptr_t d3d_rtv_va = 0;
    uintptr_t vtbl_va = 0;
    if (!mem::safe_read(orig_fb_rtv + engine::offsets::kDx11RtvColorCountOffset, &color_cnt, sizeof(color_cnt)) ||
        color_cnt == 0u || color_cnt > 8u ||
        !mem::safe_read(orig_fb_rtv + engine::offsets::kDx11RtvD3D11Rtv0Offset, &d3d_rtv_va, sizeof(d3d_rtv_va)) ||
        !is_user_ptr(d3d_rtv_va) ||
        !mem::safe_read(d3d_rtv_va, &vtbl_va, sizeof(vtbl_va)) ||
        !is_user_ptr(vtbl_va)) {
        return;
    }
    auto* candidate = reinterpret_cast<IUnknown*>(d3d_rtv_va);
    IUnknown* prev = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_orig_rtv_mutex);
        if (g_orig_world_d3d_rtv == candidate) {
            return;
        }
        candidate->AddRef();
        prev = g_orig_world_d3d_rtv;
        g_orig_world_d3d_rtv = candidate;
    }
    if (prev != nullptr) {
        prev->Release();
    }
}

std::mutex g_state_mutex;
bool g_has_prev_eye[2]{false, false};
float g_prev_base_tf[2][16]{};
xr::EyeRenderTargetPose g_prev_eye[2]{};
bool g_has_prev_fp[2]{false, false};
float g_prev_fp_tf[2][16]{};
bool g_has_prev_mesh_delta = false;
float g_prev_mesh_delta[16]{};
uint32_t g_last_half_w = 0;
uint32_t g_last_vp_h = 0;
uint32_t g_last_rw = 0;
uint32_t g_last_rh = 0;

struct ViewportRect {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
};

void write_wvd_target_and_rect(uintptr_t wvd,
                               uintptr_t rtv,
                               uintptr_t color_tex,
                               const ViewportRect& vp_rect,
                               uint32_t rw,
                               uint32_t rh,
                               bool write_targets) {
    // Clear WVD+0x28 (ResolutionScaleTable*) so WorldRenderer (0x140E9E5C9 / 0x140EADF03)
    // uses our exact renderWidth/renderHeight (+0x20/+0x24) instead of the desktop screen table.
    const uintptr_t null_res_table = 0;
    std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdResScaleTable),
                &null_res_table, sizeof(null_res_table));
    if (write_targets) {
        std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdOutputColor),
                    &rtv, sizeof(rtv));
        if (color_tex != 0) {
            std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdOutputColorTex),
                        &color_tex, sizeof(color_tex));
        }
    }
    const uint8_t enable_rs = write_targets ? 0u : 1u;
    std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdEnableResScale), &enable_rs, sizeof(enable_rs));
    std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdViewportRect), &vp_rect, sizeof(ViewportRect));
    std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdRenderWidth), &rw, sizeof(rw));
    std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdRenderHeight), &rh, sizeof(rh));
}

void write_wvd_first_person_transform(uintptr_t dst_mat4, const float tf[16]) {
    std::memcpy(reinterpret_cast<void*>(dst_mat4), tf, 64);
}

math::FirstPersonWeaponDelta make_weapon_delta(const xr::WeaponHandPose& wp) {
    math::FirstPersonWeaponDelta d{};
    d.aim_yaw_rad = wp.aim_yaw_rad;
    d.cancel_head_translation = wp.head_valid;
    if (wp.head_valid) {
        d.head_offset_world = {
            wp.head_pos.x - wp.anchor_pos.x,
            wp.head_pos.y - wp.anchor_pos.y,
            wp.head_pos.z - wp.anchor_pos.z,
        };
    }
    d.grip_offset = wp.grip_offset;
    d.left_handed = wp.left_handed;
    if (!wp.valid || !wp.is_hand_aim) {
        d.apply_hand_6dof = false;
        return d;
    }
    float hy = 0.0f;
    float hp = 0.0f;
    float hr = 0.0f;
    math::extract_euler_yxz(wp.hand_orient, hy, hp, hr);
    const float abs_p = std::fabs(hp);
    const float pole_fade = (abs_p <= 1.26f)
        ? 1.0f
        : std::clamp((1.47f - abs_p) / (1.47f - 1.26f), 0.0f, 1.0f);
    const math::Vec3 ref_pos = wp.head_valid ? wp.head_pos : wp.anchor_pos;
    d.hand_offset_from_head = {
        wp.hand_pos.x - ref_pos.x,
        wp.hand_pos.y - ref_pos.y,
        wp.hand_pos.z - ref_pos.z,
    };
    d.hand_roll_rad = hr * pole_fade;
    d.apply_hand_6dof = true;
    d.lock_grip_to_hand = true;
    d.hand_orient = wp.hand_orient;
    d.aim_pitch_rad = wp.aim_pitch_rad;
    return d;
}

void log_first_person_transform_once(uintptr_t wvd0, const float base_tf[16], const float fp_tf[16], bool hand_6dof) {
    if (g_logged_fp_tf_once.exchange(true, std::memory_order_relaxed)) {
        return;
    }
    float orig_fp[16]{};
    const bool r0 = mem::safe_read(wvd0 + engine::offsets::kWvdFirstPersonTransform, orig_fp, sizeof(orig_fp));
    log::write("stereo_sbs_hook: 1P weapon transform active (hand6dof=%d) origFP=(%.2f,%.2f,%.2f,ok=%d) base=(%.2f,%.2f,%.2f) fp=(%.2f,%.2f,%.2f)",
               hand_6dof ? 1 : 0,
               orig_fp[12], orig_fp[13], orig_fp[14], r0 ? 1 : 0,
               base_tf[12], base_tf[13], base_tf[14],
               fp_tf[12], fp_tf[13], fp_tf[14]);
}

void patch_render_view(uintptr_t rv,
                       const float base_tf[16],
                       const xr::EyeRenderTargetPose& eye,
                       float world_scale,
                       float* out_patched = nullptr) {
    float patched[16]{};
    math::compose_vr_camera_transform(base_tf, eye.rel_pos, eye.rel_orient, world_scale, patched);
    if (out_patched) {
        std::memcpy(out_patched, patched, sizeof(patched));
    }
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvTransform), patched, sizeof(patched));

    uint32_t proj_mode = 1;
    if (mem::safe_read(rv + engine::offsets::kRvProjectionMode, &proj_mode, sizeof(proj_mode)) &&
        proj_mode == 0) {
        const math::FrostbiteProjParams pp = math::compute_frostbite_proj_params(
            eye.fov.left, eye.fov.right, eye.fov.up, eye.fov.down);
        const float vp_off[2] = {pp.off_x, pp.off_y};
        const float vp_scale[2] = {1.0f, 1.0f};
        const float subpixel_zero[2] = {0.0f, 0.0f};
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvViewportOffset), vp_off, sizeof(vp_off));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvViewportScale), vp_scale, sizeof(vp_scale));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvSubpixelOffset), subpixel_zero, sizeof(subpixel_zero));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvFovY), &pp.fov_y_rad, sizeof(pp.fov_y_rad));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvAspect), &pp.aspect, sizeof(pp.aspect));
        // Tighten near clip plane to 0.04m for 1P troopers/vehicles (close blaster & wall clearance),
        // or lift to 0.15m while Hero/3P -> 1P is actively running so the 3P character's own
        // head/hair/helmet clips cleanly in 6DOF VR while lightsabers/blasters remain fully visible.
        float cur_near = 0.0f;
        uint8_t rev_z = 0u;
        if (mem::safe_read(rv + engine::offsets::kRvNearPlane, &cur_near, sizeof(cur_near)) &&
            mem::safe_read(rv + engine::offsets::kRvReversedZ, &rev_z, sizeof(rev_z))) {
            const float target_near = compute_vr_near_plane(
                cur_near, rev_z != 0u, is_hero_1p_active_recently());
            if (std::fabs(target_near - cur_near) > 1e-4f) {
                std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvNearPlane),
                            &target_near, sizeof(target_near));
            }
        }
    }

    auto* dirty_flags = reinterpret_cast<uint32_t*>(rv + engine::offsets::kRvDirtyFlags);
    *dirty_flags |= 0xFu;
    call_original_rv_update(rv, 0xFu, "SWBF2VR::StereoSBS");
}

void skip_flat_1p_fov_in_stereo(uintptr_t wvd) {
    float custom_fov = -1.0f;
    if (mem::safe_read(wvd + engine::offsets::kWvdCustomFirstPersonFov, &custom_fov, sizeof(custom_fov)) &&
        std::isfinite(custom_fov) && std::fabs(custom_fov - (-1.0f)) > 1e-4f) {
        const float disable_override = -1.0f;
        std::memcpy(reinterpret_cast<void*>(wvd + engine::offsets::kWvdCustomFirstPersonFov),
                    &disable_override, sizeof(disable_override));
        g_fp_fov_fixes.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_fp_fov_once.exchange(true, std::memory_order_relaxed)) {
            log::write("stereo_sbs_hook: 1P stereo FOV fix active via WVD+0x2D90 (skipped flat 1P fov=%.3f rad)",
                       custom_fov);
        }
    }
}

bool duplicate_wvd0_to_wvd1(uintptr_t wrm, uintptr_t& out_wvd0, uintptr_t& out_wvd1) {
    const uintptr_t push_fn_va = engine::symbols().wvd_push_back_fn;
    if (push_fn_va == 0) {
        return false;
    }
    constexpr size_t kWvdSize = engine::offsets::kWorldViewDescSize;
    uintptr_t views_begin = 0;
    uintptr_t views_end = 0;
    uintptr_t views_cap = 0;
    if (!mem::safe_read(wrm + engine::offsets::kWrmViewsBegin, &views_begin, sizeof(views_begin)) ||
        !mem::safe_read(wrm + engine::offsets::kWrmViewsEnd, &views_end, sizeof(views_end)) ||
        !mem::safe_read(wrm + engine::offsets::kWrmViewsCap, &views_cap, sizeof(views_cap)) ||
        views_begin < 0x10000ull ||
        views_end != views_begin + kWvdSize) {
        return false;
    }

    auto push_back = reinterpret_cast<WvdPushBackFn>(push_fn_va);
    const uintptr_t vec_ptr = wrm + engine::offsets::kWrmViewsBegin;
    if (views_cap >= views_begin + 2 * kWvdSize) {
        push_back(vec_ptr, views_begin);
    } else {
        // Copy out of the vector first so reallocation inside push_back never aliases src.
        std::vector<uint8_t> staging(kWvdSize);
        std::memcpy(staging.data(), reinterpret_cast<const void*>(views_begin), kWvdSize);
        push_back(vec_ptr, reinterpret_cast<uintptr_t>(staging.data()));
    }

    if (!mem::safe_read(wrm + engine::offsets::kWrmViewsBegin, &views_begin, sizeof(views_begin)) ||
        !mem::safe_read(wrm + engine::offsets::kWrmViewsEnd, &views_end, sizeof(views_end)) ||
        views_begin < 0x10000ull ||
        views_end != views_begin + 2 * kWvdSize) {
        return false;
    }
    out_wvd0 = views_begin;
    out_wvd1 = views_begin + kWvdSize;
    return true;
}

void detour_setup_views(uintptr_t wrm, uint32_t view_count, uint32_t frame_idx, uintptr_t view_params_array) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_setup_views(wrm, view_count, frame_idx, view_params_array);
        return;
    }
    crash::Scope crash_scope(crash::Step::BuildViews);
    g_orig_setup_views(wrm, view_count, frame_idx, view_params_array);
    g_total_calls.fetch_add(1, std::memory_order_relaxed);

    // Sample Frostbite's live DisplayMapping / output transfer function from ViewParams[0]
    // (+0x1026/+0x102C, populated right before setupViews at 0x141507057..0x14150718c).
    if (view_count >= 1u && is_user_ptr(view_params_array)) {
        uint8_t dm_enable = 0u;
        uint32_t out_mode = 0u;
        if (mem::safe_read(view_params_array + engine::offsets::kViewParamsDisplayMappingEnable,
                           &dm_enable, sizeof(dm_enable)) &&
            mem::safe_read(view_params_array + engine::offsets::kViewParamsOutputSpace,
                           &out_mode, sizeof(out_mode))) {
            const WorldOutputColorSpace cs = classify_view_params_output_space(dm_enable, out_mode);
            if (cs != WorldOutputColorSpace::Unknown) {
                const int next_cs = static_cast<int>(cs);
                const int prev_cs = g_world_output_space.exchange(next_cs, std::memory_order_release);
                if (prev_cs != next_cs) {
                    log::write("stereo_sbs_hook: world output color space -> %s (dm=%u mode=%u)",
                               cs == WorldOutputColorSpace::St2084Pq ? "ST.2084 PQ" : "SDR sRGB",
                               static_cast<unsigned>(dm_enable),
                               static_cast<unsigned>(out_mode));
                }
            }
        }
    }

    uintptr_t views_begin = 0;
    uintptr_t views_end = 0;
    constexpr size_t kWvdSize = engine::offsets::kWorldViewDescSize;
    if (wrm != 0 &&
        mem::safe_read(wrm + engine::offsets::kWrmViewsBegin, &views_begin, sizeof(views_begin)) &&
        mem::safe_read(wrm + engine::offsets::kWrmViewsEnd, &views_end, sizeof(views_end)) &&
        views_begin >= 0x10000ull &&
        views_end == views_begin + kWvdSize) {
        uint32_t main_vt = 99;
        ViewportRect main_vp{};
        uint8_t fg_now = 0;
        if (mem::safe_read(views_begin + engine::offsets::kWvdViewType, &main_vt, sizeof(main_vt)) &&
            main_vt == 0 &&
            mem::safe_read(views_begin + engine::offsets::kWvdViewportRect, &main_vp, sizeof(main_vp)) &&
            main_vp.w >= 640 && main_vp.h >= 360 &&
            mem::safe_read(views_begin + engine::offsets::kWvdForegroundEnable, &fg_now, sizeof(fg_now))) {
            g_last_fg_enable.store(fg_now != 0, std::memory_order_relaxed);
        }
    }

    const auto wv_mode = static_cast<WorldViewMode>(g_wv_mode.load(std::memory_order_relaxed));
    if (wv_mode == WorldViewMode::Off || wrm == 0) {
        g_using_native_rt.store(false, std::memory_order_relaxed);
        if (g_off_state_dirty.exchange(false, std::memory_order_acq_rel)) {
            clear_fp_weapon_mesh_delta();
            clear_hero_3p_weapon_mesh_delta();
            std::lock_guard<std::mutex> lock(g_state_mutex);
            g_has_prev_eye[0] = false;
            g_has_prev_eye[1] = false;
            g_has_prev_fp[0] = false;
            g_has_prev_fp[1] = false;
            g_has_prev_mesh_delta = false;
        }
        return;
    }
    g_off_state_dirty.store(true, std::memory_order_relaxed);

    if (!g_logged_first_vr_wvd.exchange(true, std::memory_order_relaxed) &&
        views_begin >= 0x10000ull && views_end > views_begin) {
        uint32_t dbg_vt = 0, dbg_rw = 0, dbg_rh = 0;
        uintptr_t dbg_rst = 0, dbg_rtv = 0, dbg_tex = 0;
        uint8_t dbg_ers = 0, dbg_fg = 0;
        ViewportRect dbg_vp{};
        mem::safe_read(views_begin + engine::offsets::kWvdViewType, &dbg_vt, sizeof(dbg_vt));
        mem::safe_read(views_begin + engine::offsets::kWvdRenderWidth, &dbg_rw, sizeof(dbg_rw));
        mem::safe_read(views_begin + engine::offsets::kWvdRenderHeight, &dbg_rh, sizeof(dbg_rh));
        mem::safe_read(views_begin + engine::offsets::kWvdResScaleTable, &dbg_rst, sizeof(dbg_rst));
        mem::safe_read(views_begin + engine::offsets::kWvdOutputColor, &dbg_rtv, sizeof(dbg_rtv));
        mem::safe_read(views_begin + engine::offsets::kWvdOutputColorTex, &dbg_tex, sizeof(dbg_tex));
        mem::safe_read(views_begin + engine::offsets::kWvdEnableResScale, &dbg_ers, sizeof(dbg_ers));
        mem::safe_read(views_begin + engine::offsets::kWvdViewportRect, &dbg_vp, sizeof(dbg_vp));
        mem::safe_read(views_begin + engine::offsets::kWvdForegroundEnable, &dbg_fg, sizeof(dbg_fg));
        log::write("stereo_sbs_hook: first VR WVD count=%llu vt=%u vp=(%u,%u,%u,%u) res=%ux%u rst=0x%llX rtv=0x%llX tex=0x%llX ers=%u fg=%u",
                   static_cast<unsigned long long>((views_end - views_begin) / kWvdSize),
                   dbg_vt,
                   static_cast<unsigned>(dbg_vp.x), static_cast<unsigned>(dbg_vp.y),
                   static_cast<unsigned>(dbg_vp.w), static_cast<unsigned>(dbg_vp.h),
                   dbg_rw, dbg_rh,
                   static_cast<unsigned long long>(dbg_rst),
                   static_cast<unsigned long long>(dbg_rtv),
                   static_cast<unsigned long long>(dbg_tex),
                   static_cast<unsigned>(dbg_ers), static_cast<unsigned>(dbg_fg));
    }

    if (views_begin < 0x10000ull || views_end != views_begin + kWvdSize) {
        g_using_native_rt.store(false, std::memory_order_relaxed);
        return;
    }

    uint32_t view_type = 99;
    if (!mem::safe_read(views_begin + engine::offsets::kWvdViewType, &view_type, sizeof(view_type)) ||
        view_type != 0) {
        return;
    }

    ViewportRect vp{};
    if (!mem::safe_read(views_begin + engine::offsets::kWvdViewportRect, &vp, sizeof(vp)) ||
        vp.w < 640 || vp.h < 360) {
        return;
    }

    // Only apply 1P infantry weapon transform & FOV override when AimAssist is live and
    // not inside a death/ragdoll comfort-stabilization window (preserves cockpit alignment
    // in Starfighter flight and prevents dragging a dropped weapon while dying).
    const bool death_stabilized = is_death_camera_stabilized();
    const HeadAimState aim_st_sbs = get_head_aim_state();
    const bool infantry_aim_live = (aim_st_sbs.live || aim_st_sbs.gameplay_active) && !death_stabilized;

    if (wv_mode == WorldViewMode::NativeMono) {
        NativeEyeRenderTargets nrt{};
        {
            std::lock_guard<std::mutex> nlock(g_native_rt_mutex);
            nrt = g_native_rt;
        }
        if (!nrt.active || nrt.rtv[0] == 0 || nrt.width < 256 || nrt.height < 256) {
            g_using_native_rt.store(false, std::memory_order_relaxed);
            g_sbs_hits.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        const uint16_t mono_w = static_cast<uint16_t>(nrt.width);
        const uint16_t mono_h = static_cast<uint16_t>(nrt.height);
        const ViewportRect mono_vp{0, 0, mono_w, mono_h};

        bool do_wp = g_weapon_6dof_enabled.load(std::memory_order_relaxed) && infantry_aim_live;
        float mono_eye_tf[16]{};
        float mono_base_tf[16]{};
        xr::WeaponHandPose wp{};
        float wp_scale = 1.0f;
        if (do_wp) {
            WeaponPoseProvider wp_cb;
            {
                std::lock_guard<std::mutex> pl(g_provider_mutex);
                wp_cb = g_weapon_provider;
            }
            if (wp_cb &&
                mem::safe_read(views_begin + engine::offsets::kWvdMainView + engine::offsets::kRvTransform,
                               mono_eye_tf, sizeof(mono_eye_tf))) {
                hooks::CameraPatchMatch cm{};
                const bool matched = hooks::match_camera_patch(mono_eye_tf, cm);
                if (matched) {
                    std::memcpy(mono_base_tf, cm.base_transform, sizeof(mono_base_tf));
                } else {
                    std::memcpy(mono_base_tf, mono_eye_tf, sizeof(mono_base_tf));
                }
                if (!wp_cb(matched ? &cm.aim : nullptr, wp, wp_scale)) {
                    do_wp = false;
                }
            } else {
                do_wp = false;
            }
        }

        std::lock_guard<std::mutex> lock(g_state_mutex);
        capture_orig_world_d3d_rtv(views_begin, nrt);
        write_wvd_target_and_rect(views_begin, nrt.rtv[0], nrt.color_tex[0], mono_vp, nrt.width, nrt.height, true);
        if (infantry_aim_live) {
            skip_flat_1p_fov_in_stereo(views_begin);
        }
        if (do_wp) {
            const math::FirstPersonWeaponDelta delta = weapon_delta_for(wp);

            float mesh_delta[16]{};
            if (math::compute_first_person_weapon_mesh_delta(mono_base_tf, delta, wp_scale, mesh_delta)) {
                set_fp_weapon_mesh_delta(mesh_delta,
                                         g_has_prev_mesh_delta ? g_prev_mesh_delta : mesh_delta,
                                         &mono_base_tf[12]);
                std::memcpy(g_prev_mesh_delta, mesh_delta, sizeof(mesh_delta));
                g_has_prev_mesh_delta = true;
            } else {
                clear_fp_weapon_mesh_delta();
                g_has_prev_mesh_delta = false;
            }
            if (is_hero_1p_active_recently()) {
                update_hero_3p_weapon_mesh_delta(mono_base_tf, delta, wp_scale);
            } else {
                clear_hero_3p_weapon_mesh_delta();
            }

            float fp_tf[16]{};
            math::compute_first_person_weapon_view_transform(mono_base_tf, mono_eye_tf, delta, wp_scale, fp_tf);
            log_first_person_transform_once(views_begin, mono_base_tf, fp_tf, delta.apply_hand_6dof);
            write_wvd_first_person_transform(views_begin + engine::offsets::kWvdFirstPersonTransform, fp_tf);
            write_wvd_first_person_transform(views_begin + engine::offsets::kWvdPrevFirstPersonTransform,
                                             g_has_prev_fp[0] ? g_prev_fp_tf[0] : fp_tf);
            std::memcpy(g_prev_fp_tf[0], fp_tf, sizeof(fp_tf));
            g_has_prev_fp[0] = true;
            g_weapon_6dof_hits.fetch_add(1, std::memory_order_relaxed);
        } else {
            clear_fp_weapon_mesh_delta();
            clear_hero_3p_weapon_mesh_delta();
            g_has_prev_fp[0] = false;
            g_has_prev_mesh_delta = false;
        }
        g_using_native_rt.store(true, std::memory_order_relaxed);
        g_last_half_w = mono_w;
        g_last_vp_h = mono_h;
        g_last_rw = nrt.width;
        g_last_rh = nrt.height;
        g_sbs_hits.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    StereoPairProvider provider_copy;
    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        provider_copy = g_provider;
    }
    if (!provider_copy) {
        return;
    }

    float wvd0_main_tf[16]{};
    float base_main_tf[16]{};
    float base_fg_tf[16]{};
    uint8_t fg_enable = 0;
    if (!mem::safe_read(views_begin + engine::offsets::kWvdMainView + engine::offsets::kRvTransform,
                        wvd0_main_tf, sizeof(wvd0_main_tf)) ||
        !engine::is_orthonormal_transform4x4(wvd0_main_tf) ||
        !mem::safe_read(views_begin + engine::offsets::kWvdForegroundEnable, &fg_enable, sizeof(fg_enable))) {
        return;
    }

    hooks::CameraPatchMatch cam_match{};
    const bool matched_cam = hooks::match_camera_patch(wvd0_main_tf, cam_match);
    if (matched_cam) {
        std::memcpy(base_main_tf, cam_match.base_transform, sizeof(base_main_tf));
    } else {
        std::memcpy(base_main_tf, wvd0_main_tf, sizeof(base_main_tf));
    }

    xr::EyeRenderTargetPose eyes[2]{};
    float world_scale = 1.0f;
    float sbs_res_scale = 1.0f;
    if (!provider_copy(matched_cam ? &cam_match.aim : nullptr,
                       eyes[0], eyes[1], world_scale, sbs_res_scale) ||
        !eyes[0].valid || !eyes[1].valid) {
        return;
    }

    if (g_log_next_respawn.exchange(false, std::memory_order_relaxed)) {
        log::write("stereo_sbs_hook: post-respawn view match=%d(age=%u) fg=%u aim_live=%d vp=%ux%u wvd_pos=(%.2f,%.2f,%.2f) base_pos=(%.2f,%.2f,%.2f)",
                   matched_cam ? 1 : 0,
                   matched_cam ? cam_match.age : 0u,
                   static_cast<unsigned>(fg_enable),
                   infantry_aim_live ? 1 : 0,
                   static_cast<unsigned>(vp.w), static_cast<unsigned>(vp.h),
                   wvd0_main_tf[12], wvd0_main_tf[13], wvd0_main_tf[14],
                   base_main_tf[12], base_main_tf[13], base_main_tf[14]);
    }
    if (fg_enable != 0 &&
        !mem::safe_read(views_begin + engine::offsets::kWvdForegroundView + engine::offsets::kRvTransform,
                        base_fg_tf, sizeof(base_fg_tf))) {
        fg_enable = 0;
    } else if (fg_enable != 0) {
        float resolved_fg_tf[16]{};
        const bool unbaked = resolve_unpatched_aux_view_transform(
            base_fg_tf, wvd0_main_tf, base_main_tf, matched_cam, resolved_fg_tf);
        if (matched_cam && !g_logged_fg_unbake_once.exchange(true, std::memory_order_relaxed)) {
            log::write("stereo_sbs_hook: foregroundView resolve unbaked=%d fg_pos=(%.2f,%.2f,%.2f) wvd_pos=(%.2f,%.2f,%.2f) base_pos=(%.2f,%.2f,%.2f)",
                       unbaked ? 1 : 0,
                       base_fg_tf[12], base_fg_tf[13], base_fg_tf[14],
                       wvd0_main_tf[12], wvd0_main_tf[13], wvd0_main_tf[14],
                       base_main_tf[12], base_main_tf[13], base_main_tf[14]);
        }
        std::memcpy(base_fg_tf, resolved_fg_tf, sizeof(base_fg_tf));
    }

    float base_shadow_cull_tf[16]{};
    bool has_shadow_cull = false;
    if (mem::safe_read(views_begin + engine::offsets::kWvdShadowCullView + engine::offsets::kRvTransform,
                       base_shadow_cull_tf, sizeof(base_shadow_cull_tf)) &&
        engine::is_orthonormal_transform4x4(base_shadow_cull_tf)) {
        has_shadow_cull = true;
        float resolved_sc_tf[16]{};
        resolve_unpatched_aux_view_transform(
            base_shadow_cull_tf, wvd0_main_tf, base_main_tf, matched_cam, resolved_sc_tf);
        std::memcpy(base_shadow_cull_tf, resolved_sc_tf, sizeof(base_shadow_cull_tf));
    }

    uintptr_t wvd0 = 0;
    uintptr_t wvd1 = 0;
    crash::Scope crash_patched(crash::Step::BuildViewsPatched);
    if (!duplicate_wvd0_to_wvd1(wrm, wvd0, wvd1)) {
        g_using_native_rt.store(false, std::memory_order_relaxed);
        return;
    }

    // Assign WVD[1].name = "Root1" (matching WorldRenderModule::setupViews for viewIdx==1).
    // WorldRenderer formats "%s-%s" (e.g. "Root0-mainOpaque") into a CityHash64 pass cache across
    // 62+ draw passes; leaving WVD[1] named "Root0" causes View 0 and View 1 to collide on the same
    // mutable pass entries every frame, producing severe L/R flicker and sky/depth whiteout.
    static constexpr char kFallbackRoot1Name[] = "Root1";
    const uintptr_t root1_name = (engine::symbols().wvd_root1_name_addr != 0)
        ? engine::symbols().wvd_root1_name_addr
        : reinterpret_cast<uintptr_t>(kFallbackRoot1Name);
    std::memcpy(reinterpret_cast<void*>(wvd1 + engine::offsets::kWvdName),
                &root1_name, sizeof(root1_name));
    g_root1_named.store(true, std::memory_order_relaxed);
    if (!g_logged_root1_once.exchange(true, std::memory_order_relaxed)) {
        log::write("stereo_sbs_hook: assigned WVD[1].name=\"Root1\" (0x%llX, native=%d shadowCull=%d)",
                   static_cast<unsigned long long>(root1_name),
                   engine::symbols().wvd_root1_name_addr != 0 ? 1 : 0,
                   has_shadow_cull ? 1 : 0);
    }

    NativeEyeRenderTargets nrt{};
    {
        std::lock_guard<std::mutex> nlock(g_native_rt_mutex);
        nrt = g_native_rt;
    }
    const bool use_native_rt =
        nrt.active && nrt.rtv[0] != 0 && nrt.rtv[1] != 0 &&
        nrt.width >= 256 && nrt.height >= 256;

    const uint16_t eye_vp_w = use_native_rt
        ? static_cast<uint16_t>(nrt.width)
        : static_cast<uint16_t>((vp.w / 2u) & ~1u);
    const uint16_t eye_vp_h = use_native_rt
        ? static_cast<uint16_t>(nrt.height)
        : vp.h;
    const ViewportRect vp_eye[2] = {
        use_native_rt ? ViewportRect{0, 0, eye_vp_w, eye_vp_h}
                      : ViewportRect{vp.x, vp.y, eye_vp_w, eye_vp_h},
        use_native_rt ? ViewportRect{0, 0, eye_vp_w, eye_vp_h}
                      : ViewportRect{static_cast<uint16_t>(vp.x + eye_vp_w), vp.y,
                                     static_cast<uint16_t>(vp.w - eye_vp_w), eye_vp_h},
    };

    uint32_t eye_rw = eye_vp_w;
    uint32_t eye_rh = eye_vp_h;
    engine::compute_sbs_internal_size(eye_vp_w, eye_vp_h, sbs_res_scale, use_native_rt, eye_rw, eye_rh);

    bool do_wp_sbs = g_weapon_6dof_enabled.load(std::memory_order_relaxed) && infantry_aim_live;
    xr::WeaponHandPose sbs_wp{};
    math::FirstPersonWeaponDelta sbs_wp_delta{};
    if (do_wp_sbs) {
        WeaponPoseProvider wp_cb;
        {
            std::lock_guard<std::mutex> pl(g_provider_mutex);
            wp_cb = g_weapon_provider;
        }
        float unused_ws = world_scale;
        if (wp_cb && wp_cb(matched_cam ? &cam_match.aim : nullptr, sbs_wp, unused_ws)) {
            sbs_wp_delta = weapon_delta_for(sbs_wp);
        } else {
            do_wp_sbs = false;
        }
    }

    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_sbs_frame_gen.fetch_add(1, std::memory_order_release);
    if (do_wp_sbs) {
        float mesh_delta[16]{};
        if (math::compute_first_person_weapon_mesh_delta(base_main_tf, sbs_wp_delta, world_scale, mesh_delta)) {
            set_fp_weapon_mesh_delta(mesh_delta,
                                     g_has_prev_mesh_delta ? g_prev_mesh_delta : mesh_delta,
                                     &base_main_tf[12]);
            std::memcpy(g_prev_mesh_delta, mesh_delta, sizeof(mesh_delta));
            g_has_prev_mesh_delta = true;
        } else {
            clear_fp_weapon_mesh_delta();
            g_has_prev_fp[0] = false;
            g_has_prev_fp[1] = false;
            g_has_prev_mesh_delta = false;
        }
        if (is_hero_1p_active_recently()) {
            update_hero_3p_weapon_mesh_delta(base_main_tf, sbs_wp_delta, world_scale);
        } else {
            clear_hero_3p_weapon_mesh_delta();
        }
    } else {
        clear_fp_weapon_mesh_delta();
        clear_hero_3p_weapon_mesh_delta();
        g_has_prev_fp[0] = false;
        g_has_prev_fp[1] = false;
        g_has_prev_mesh_delta = false;
    }
    if (use_native_rt) {
        capture_orig_world_d3d_rtv(wvd0, nrt);
    }
    // Shared cyclopean head-center union frustum for shadowCullView so Root0 and Root1 compute
    // 100% identical Cascaded Shadow Map cascades & texel snapping (eliminates stereo shadow shimmer).
    const xr::EyeRenderTargetPose shadow_eye = make_cyclopean_union_eye_pose(eyes[0], eyes[1]);
    for (int i = 0; i < 2; ++i) {
        const uintptr_t wvd = (i == 0) ? wvd0 : wvd1;
        write_wvd_target_and_rect(wvd, nrt.rtv[i], nrt.color_tex[i], vp_eye[i], eye_rw, eye_rh, use_native_rt);

        // Skip narrow flat-screen 1P weapon FOV override in stereo (preserves eye FOV & convergence).
        if (infantry_aim_live) {
            skip_flat_1p_fov_in_stereo(wvd);
        }

        float patched_eye[16]{};
        patch_render_view(wvd + engine::offsets::kWvdMainView, base_main_tf, eyes[i], world_scale, patched_eye);
        patch_render_view(wvd + engine::offsets::kWvdCullView, base_main_tf, eyes[i], world_scale);
        if (has_shadow_cull) {
            patch_render_view(wvd + engine::offsets::kWvdShadowCullView, base_shadow_cull_tf, shadow_eye, world_scale);
        }

        bool prev_continuous = false;
        if (g_has_prev_eye[i]) {
            const float pdx = base_main_tf[12] - g_prev_base_tf[i][12];
            const float pdy = base_main_tf[13] - g_prev_base_tf[i][13];
            const float pdz = base_main_tf[14] - g_prev_base_tf[i][14];
            prev_continuous = (pdx * pdx + pdy * pdy + pdz * pdz) <= 6.25f;  // <= 2.5m (reset on hard camera cuts)
        }
        if (prev_continuous) {
            patch_render_view(wvd + engine::offsets::kWvdPrevView, g_prev_base_tf[i], g_prev_eye[i], world_scale);
        } else {
            patch_render_view(wvd + engine::offsets::kWvdPrevView, base_main_tf, eyes[i], world_scale);
        }
        std::memcpy(g_prev_base_tf[i], base_main_tf, sizeof(base_main_tf));
        g_prev_eye[i] = eyes[i];
        g_has_prev_eye[i] = true;

        if (fg_enable != 0) {
            patch_render_view(wvd + engine::offsets::kWvdForegroundView, base_fg_tf, eyes[i], world_scale);
        }

        if (do_wp_sbs) {
            float fp_tf[16]{};
            math::compute_first_person_weapon_view_transform(
                base_main_tf, patched_eye, sbs_wp_delta, world_scale, fp_tf);
            if (i == 0) {
                log_first_person_transform_once(wvd0, base_main_tf, fp_tf, sbs_wp_delta.apply_hand_6dof);
            }
            write_wvd_first_person_transform(wvd + engine::offsets::kWvdFirstPersonTransform, fp_tf);
            write_wvd_first_person_transform(wvd + engine::offsets::kWvdPrevFirstPersonTransform,
                                             g_has_prev_fp[i] ? g_prev_fp_tf[i] : fp_tf);
            std::memcpy(g_prev_fp_tf[i], fp_tf, sizeof(fp_tf));
            g_has_prev_fp[i] = true;
            if (i == 0) {
                g_weapon_6dof_hits.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }

    g_using_native_rt.store(use_native_rt, std::memory_order_relaxed);
    g_last_half_w = eye_vp_w;
    g_last_vp_h = eye_vp_h;
    g_last_rw = eye_rw;
    g_last_rh = eye_rh;
    g_sbs_hits.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace

bool install_stereo_sbs_hook(StereoPairProvider provider) {
    if (g_installed) {
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        g_provider = std::move(provider);
    }

    const uintptr_t target_va = engine::symbols().build_world_views_fn;
    if (target_va == 0 || engine::symbols().wvd_push_back_fn == 0) {
        log::write("stereo_sbs_hook: skipped (setupViews/push_back AOB not resolved)");
        return false;
    }

    g_setup_views_target = reinterpret_cast<void*>(target_va);
    const MH_STATUS st_c = MH_CreateHook(g_setup_views_target, reinterpret_cast<void*>(&detour_setup_views),
                                         reinterpret_cast<void**>(&g_orig_setup_views));
    const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(g_setup_views_target) : st_c;
    if (st_c != MH_OK || st_e != MH_OK) {
        log::write("stereo_sbs_hook: MinHook failed at %p (create=%s enable=%s)",
                   g_setup_views_target, MH_StatusToString(st_c), MH_StatusToString(st_e));
        return false;
    }

    g_installed = true;

    // Install CalculateExposure hook at startup (exact 4-arg integer/pointer ABI verified at
    // sole caller 0x1415A73D1; immediate pass-through when wv_mode != StereoSBS). Doing this
    // at startup avoids ANY runtime MinHook Freeze() suspending WASAPI audio threads on F6.
    const auto& sym = engine::symbols();
    if (sym.calculate_exposure_fn != 0) {
        std::lock_guard<std::mutex> lock(g_exposure_hook_mutex);
        void* tgt = reinterpret_cast<void*>(sym.calculate_exposure_fn);
        if (MH_CreateHook(tgt, reinterpret_cast<void*>(&detour_calculate_exposure),
                          reinterpret_cast<void**>(&g_orig_calc_exp)) == MH_OK &&
            MH_EnableHook(tgt) == MH_OK) {
            g_calc_exp_target = tgt;
            g_calc_exp_enabled.store(true, std::memory_order_release);
            log::write("stereo_sbs_hook: installed WorldRenderModule::setupViews (%p) + CalculateExposure (%p) at startup",
                       g_setup_views_target, g_calc_exp_target);
        } else {
            log::write("stereo_sbs_hook: installed WorldRenderModule::setupViews (%p); CalculateExposure hook failed at %p",
                       g_setup_views_target, tgt);
        }
    } else {
        log::write("stereo_sbs_hook: installed WorldRenderModule::setupViews hook at %p (CalculateExposure AOB not resolved)",
                   g_setup_views_target);
    }

    if (sym.game_renderer_merge_fn != 0) {
        void* merge_tgt = reinterpret_cast<void*>(sym.game_renderer_merge_fn);
        if (MH_CreateHook(merge_tgt, reinterpret_cast<void*>(&detour_game_renderer_merge),
                          reinterpret_cast<void**>(&g_orig_game_renderer_merge)) == MH_OK &&
            MH_EnableHook(merge_tgt) == MH_OK) {
            g_game_renderer_merge_target = merge_tgt;
            log::write("stereo_sbs_hook: installed GameRenderer::merge hook at %p (HDR MainTexture HUD clear capture)",
                       g_game_renderer_merge_target);
        } else {
            log::write("stereo_sbs_hook: GameRenderer::merge hook failed at %p", merge_tgt);
        }
    }
    return true;
}

void remove_stereo_sbs_hook() {
    if (!g_installed) {
        return;
    }
    g_wv_mode.store(static_cast<int>(WorldViewMode::Off), std::memory_order_release);
    if (g_game_renderer_merge_target) {
        MH_DisableHook(g_game_renderer_merge_target);
        MH_RemoveHook(g_game_renderer_merge_target);
        g_game_renderer_merge_target = nullptr;
    }
    {
        std::lock_guard<std::mutex> lock(g_exposure_hook_mutex);
        if (g_calc_exp_target) {
            if (g_calc_exp_enabled.exchange(false, std::memory_order_acq_rel)) {
                MH_DisableHook(g_calc_exp_target);
            }
            MH_RemoveHook(g_calc_exp_target);
            g_calc_exp_target = nullptr;
        }
    }
    if (g_setup_views_target) {
        MH_DisableHook(g_setup_views_target);
        MH_RemoveHook(g_setup_views_target);
        g_setup_views_target = nullptr;
    }
    reset_stereo_exposure_locks();
    release_orig_world_d3d_rtv_impl();
    g_root1_named.store(false, std::memory_order_relaxed);
    g_world_output_space.store(static_cast<int>(WorldOutputColorSpace::Unknown), std::memory_order_release);
    g_installed = false;
}

bool should_enable_stereo_exposure_hooks(WorldViewMode mode) {
    return mode == WorldViewMode::StereoSBS;
}

ExposureViewRole classify_exposure_view_index(uint32_t view_idx) {
    if (view_idx == 0u) {
        return ExposureViewRole::Primary;
    }
    if (view_idx == 1u) {
        return ExposureViewRole::Secondary;
    }
    return ExposureViewRole::Ignore;
}

ExposureSyncAction decide_stereo_exposure_sync(uint64_t cur_frame_gen,
                                               uint32_t view_idx,
                                               uint64_t& snap_frame_gen,
                                               uint32_t& snap_master_view,
                                               bool has_snapshot) {
    if (view_idx > 1u) {
        return ExposureSyncAction::Ignore;
    }
    if (!has_snapshot || snap_frame_gen != cur_frame_gen || snap_master_view == view_idx) {
        snap_frame_gen = cur_frame_gen;
        snap_master_view = view_idx;
        return ExposureSyncAction::CaptureAsMaster;
    }
    return ExposureSyncAction::MirrorFromMaster;
}

xr::EyeRenderTargetPose make_cyclopean_union_eye_pose(const xr::EyeRenderTargetPose& left,
                                                      const xr::EyeRenderTargetPose& right) {
    xr::EyeRenderTargetPose out{};
    out.valid = left.valid && right.valid;
    if (!out.valid) {
        return left.valid ? left : right;
    }
    out.rel_pos = {
        0.5f * (left.rel_pos.x + right.rel_pos.x),
        0.5f * (left.rel_pos.y + right.rel_pos.y),
        0.5f * (left.rel_pos.z + right.rel_pos.z),
    };
    const float dot = left.rel_orient.x * right.rel_orient.x +
                      left.rel_orient.y * right.rel_orient.y +
                      left.rel_orient.z * right.rel_orient.z +
                      left.rel_orient.w * right.rel_orient.w;
    const float s = (dot < 0.0f) ? -1.0f : 1.0f;
    out.rel_orient = math::normalize({
        left.rel_orient.x + s * right.rel_orient.x,
        left.rel_orient.y + s * right.rel_orient.y,
        left.rel_orient.z + s * right.rel_orient.z,
        left.rel_orient.w + s * right.rel_orient.w,
    });
    out.fov.left = std::min(left.fov.left, right.fov.left);
    out.fov.right = std::max(left.fov.right, right.fov.right);
    out.fov.up = std::max(left.fov.up, right.fov.up);
    out.fov.down = std::min(left.fov.down, right.fov.down);
    return out;
}

bool resolve_unpatched_aux_view_transform(const float aux_tf[16],
                                          const float wvd0_main_tf[16],
                                          const float base_main_tf[16],
                                          bool matched_cam,
                                          float out_base_aux_tf[16]) {
    if (!aux_tf || !out_base_aux_tf) {
        return false;
    }
    std::memcpy(out_base_aux_tf, aux_tf, sizeof(float) * 16u);
    if (!matched_cam || !wvd0_main_tf || !base_main_tf) {
        return false;
    }
    if (engine::transforms_nearly_equal(aux_tf, wvd0_main_tf, 1e-3f)) {
        std::memcpy(out_base_aux_tf, base_main_tf, sizeof(float) * 16u);
        return true;
    }
    if (engine::transforms_nearly_equal(aux_tf, base_main_tf, 1e-3f)) {
        return false;
    }

    auto basis_alignment = [](const float a[16], const float b[16]) -> float {
        const float d0 = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        const float d1 = a[4] * b[4] + a[5] * b[5] + a[6] * b[6];
        const float d2 = a[8] * b[8] + a[9] * b[9] + a[10] * b[10];
        return (d0 + d1 + d2) / 3.0f;
    };
    const float align_patched = basis_alignment(aux_tf, wvd0_main_tf);
    const float align_base = basis_alignment(aux_tf, base_main_tf);
    const float pos_dx = aux_tf[12] - wvd0_main_tf[12];
    const float pos_dy = aux_tf[13] - wvd0_main_tf[13];
    const float pos_dz = aux_tf[14] - wvd0_main_tf[14];
    const float pos_dist_sq = pos_dx * pos_dx + pos_dy * pos_dy + pos_dz * pos_dz;

    // If aux_tf shares the VR-patched mainView's head orientation (within ~1.8 deg) and is within
    // 0.25m of mainView while base_main_tf differs, Frostbite derived aux_tf from the already-patched
    // mainView (e.g. with ADS/sway position offset). Replace with base_main_tf so eyes[i] is never
    // applied twice when turning the head.
    if (align_patched > 0.9995f && align_patched > align_base + 1e-4f && pos_dist_sq < 0.0625f) {
        std::memcpy(out_base_aux_tf, base_main_tf, sizeof(float) * 16u);
        return true;
    }
    return false;
}

void set_weapon_6dof_provider(WeaponPoseProvider provider) {
    std::lock_guard<std::mutex> lock(g_provider_mutex);
    g_weapon_provider = std::move(provider);
}

void set_weapon_6dof_enabled(bool enabled) {
    const bool prev = g_weapon_6dof_enabled.exchange(enabled, std::memory_order_relaxed);
    if (prev != enabled) {
        if (!enabled) {
            clear_fp_weapon_mesh_delta();
            clear_hero_3p_weapon_mesh_delta();
        }
        std::lock_guard<std::mutex> lock(g_state_mutex);
        g_has_prev_fp[0] = false;
        g_has_prev_fp[1] = false;
        g_has_prev_mesh_delta = false;
    }
    log::write("stereo_sbs_hook: vr_weapon_6dof -> %d", enabled ? 1 : 0);
}

void set_weapon_y_offset(float y_offset_m) {
    const float clamped = std::clamp(y_offset_m, -0.40f, 0.20f);
    g_weapon_y_offset.store(clamped, std::memory_order_relaxed);
    log::write("stereo_sbs_hook: vr_weapon_y_offset -> %.3fm", clamped);
}

math::FirstPersonWeaponDelta weapon_delta_for(const xr::WeaponHandPose& wp) {
    math::FirstPersonWeaponDelta d = make_weapon_delta(wp);
    d.base_y_offset = std::clamp(g_weapon_y_offset.load(std::memory_order_relaxed), -0.40f, 0.20f);
    // Head-Aim needs a 6 cm forward chin offset, whereas locked 6DOF Hand-Aim already anchors the
    // grip at the physical controller (dropping the extra -6 cm keeps Frostbite's 141-bone 1P torso
    // 6 cm further behind the eyes during full arm extension and preserves exact Fire-From-Gun parity).
    d.base_z_offset = (d.apply_hand_6dof && d.lock_grip_to_hand) ? 0.0f : -0.06f;
    return d;
}

void set_world_view_mode(WorldViewMode mode) {
    // CalculateExposure is installed strictly at startup in install_stereo_sbs_hook()
    // (zero runtime MH_EnableHook/Freeze calls on mode switches).
    const int next_v = static_cast<int>(mode);
    const int prev_v = g_wv_mode.exchange(next_v, std::memory_order_acq_rel);
    if (mode == WorldViewMode::Off || next_v != prev_v) {
        g_using_native_rt.store(false, std::memory_order_relaxed);
        release_orig_world_d3d_rtv_impl();
    }
    if (next_v != prev_v) {
        if (mode == WorldViewMode::Off) {
            clear_fp_weapon_mesh_delta();
            clear_hero_3p_weapon_mesh_delta();
        }
        reset_stereo_exposure_locks();
        std::lock_guard<std::mutex> lock(g_state_mutex);
        g_has_prev_eye[0] = false;
        g_has_prev_eye[1] = false;
        g_has_prev_fp[0] = false;
        g_has_prev_fp[1] = false;
        g_has_prev_mesh_delta = false;
    }
}

void disable_sbs_for_process_exit_lockfree() {
    g_process_exiting.store(true, std::memory_order_release);
    g_wv_mode.store(static_cast<int>(WorldViewMode::Off), std::memory_order_release);
    g_using_native_rt.store(false, std::memory_order_release);
}

void set_stereo_sbs_active(bool active) {
    set_world_view_mode(active ? WorldViewMode::StereoSBS : WorldViewMode::Off);
}

void notify_sbs_respawn() {
    g_log_next_respawn.store(true, std::memory_order_relaxed);
    notify_camera_respawn();
    reset_stereo_exposure_locks();
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_has_prev_eye[0] = false;
    g_has_prev_eye[1] = false;
    g_has_prev_fp[0] = false;
    g_has_prev_fp[1] = false;
}

void set_native_eye_render_targets(const NativeEyeRenderTargets& rt) {
    std::lock_guard<std::mutex> lock(g_native_rt_mutex);
    g_native_rt = rt;
    g_native_eye_tex0_va.store(rt.active ? rt.color_tex[0] : 0, std::memory_order_relaxed);
    g_native_eye_tex1_va.store(rt.active ? rt.color_tex[1] : 0, std::memory_order_relaxed);
    if (!rt.active) {
        g_using_native_rt.store(false, std::memory_order_relaxed);
        release_orig_world_d3d_rtv_impl();
    }
}

void* acquire_orig_world_d3d_rtv() {
    std::lock_guard<std::mutex> lock(g_orig_rtv_mutex);
    if (g_orig_world_d3d_rtv != nullptr) {
        g_orig_world_d3d_rtv->AddRef();
    }
    return static_cast<void*>(g_orig_world_d3d_rtv);
}

void* acquire_orig_world_d3d_tex() {
    std::lock_guard<std::mutex> lock(g_orig_rtv_mutex);
    if (g_orig_world_d3d_tex != nullptr) {
        g_orig_world_d3d_tex->AddRef();
    }
    return static_cast<void*>(g_orig_world_d3d_tex);
}

void clear_orig_world_d3d_rtv() {
    release_orig_world_d3d_rtv_impl();
}

bool is_using_native_eye_rt() {
    return g_using_native_rt.load(std::memory_order_relaxed);
}

WorldOutputColorSpace classify_view_params_output_space(uint8_t display_mapping_enable,
                                                        uint32_t output_space_raw) {
    if (display_mapping_enable == 0u) {
        return WorldOutputColorSpace::SdrSrgb;
    }
    if (output_space_raw <= 1u) {
        return WorldOutputColorSpace::St2084Pq;
    }
    if (output_space_raw <= 3u) {
        return WorldOutputColorSpace::SdrSrgb;
    }
    return WorldOutputColorSpace::Unknown;
}

NativeEyeColorDecision decide_native_eye_color_mode(bool backbuffer_is_hdr_float,
                                                    WorldOutputColorSpace world_space) {
    if (world_space == WorldOutputColorSpace::St2084Pq) {
        // Frostbite writes ST.2084 PQ (100 nits = 0.508) into MainTexture even when the DXGI
        // backbuffer is 8-bit SDR (fmt=28, e.g. on SDR monitors or after monitor sleep).
        // Keep FP16 eye RTs + PQ decode active so brightness & precision match HDR 1:1.
        return {true, true};
    }
    if (world_space == WorldOutputColorSpace::SdrSrgb) {
        return {backbuffer_is_hdr_float, false};
    }
    // Pre-setupViews fallback before first ViewParams read.
    return {backbuffer_is_hdr_float, backbuffer_is_hdr_float};
}

WorldOutputColorSpace get_world_output_color_space() {
    return static_cast<WorldOutputColorSpace>(g_world_output_space.load(std::memory_order_acquire));
}

bool is_foreground_enabled() {
    return g_last_fg_enable.load(std::memory_order_relaxed);
}

uint64_t get_stereo_sbs_hits() {
    return g_sbs_hits.load(std::memory_order_relaxed);
}

uint64_t get_weapon_6dof_hits() {
    return g_weapon_6dof_hits.load(std::memory_order_relaxed);
}

StereoExposureStats get_stereo_exposure_stats() {
    StereoExposureStats s{};
    s.exp_hooked = g_calc_exp_enabled.load(std::memory_order_relaxed);
    s.root1_named = g_root1_named.load(std::memory_order_relaxed);
    s.exp_synced = g_exp_synced.load(std::memory_order_relaxed);
    s.exp_reordered = g_exp_reordered.load(std::memory_order_relaxed);
    return s;
}

std::string format_sbs_status() {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    const CameraMatchStats ms = get_camera_match_stats();
    const StereoExposureStats es = get_stereo_exposure_stats();
    char buf[640]{};
    std::snprintf(buf, sizeof(buf),
                  "wv_mode=%d native_rt=%d fg=%d fp6dof=%d(%llu) fp_mesh=%llu(non_wpn_skip=%llu) h3p_wpn=%llu(sock=%llu bone=%llu unexcl=%llu arm=%llu) fp_fov_fix=%llu fp_proj=%llu(inv=%llu) death_stab=%llu dx11_pin=%llu dx11_guard=%llu calls=%llu hits=%llu root1=%d exp_sync=%llu(reord=%llu) cam_match=%llu(aged=%llu) miss=%llu eye_vp=%ux%u internal=%ux%u",
                  g_wv_mode.load(std::memory_order_relaxed),
                  g_using_native_rt.load(std::memory_order_relaxed) ? 1 : 0,
                  g_last_fg_enable.load(std::memory_order_relaxed) ? 1 : 0,
                  g_weapon_6dof_enabled.load(std::memory_order_relaxed) ? 1 : 0,
                  static_cast<unsigned long long>(g_weapon_6dof_hits.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(get_fp_mesh_transform_count()),
                  static_cast<unsigned long long>(get_fp_non_weapon_skipped_count()),
                  static_cast<unsigned long long>(get_hero_3p_weapon_mesh_count()),
                  static_cast<unsigned long long>(get_hero_3p_socket_transform_count()),
                  static_cast<unsigned long long>(get_hero_3p_bone_attach_count()),
                  static_cast<unsigned long long>(get_hero_3p_weapon_unexclude_count()),
                  static_cast<unsigned long long>(get_hero_3p_arm_reveal_count()),
                  static_cast<unsigned long long>(g_fp_fov_fixes.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(get_fp_proj_fix_count()),
                  static_cast<unsigned long long>(get_fp_cache_invalidations()),
                  static_cast<unsigned long long>(get_death_stabilize_count()),
                  static_cast<unsigned long long>(get_pinned_direct_shader_count()),
                  static_cast<unsigned long long>(get_guarded_invalid_shader_count()),
                  static_cast<unsigned long long>(g_total_calls.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_sbs_hits.load(std::memory_order_relaxed)),
                  es.root1_named ? 1 : 0,
                  static_cast<unsigned long long>(es.exp_synced),
                  static_cast<unsigned long long>(es.exp_reordered),
                  static_cast<unsigned long long>(ms.hits),
                  static_cast<unsigned long long>(ms.aged_hits),
                  static_cast<unsigned long long>(ms.misses),
                  g_last_half_w, g_last_vp_h, g_last_rw, g_last_rh);
    return buf;
}

}  // namespace swbf2vr::hooks
