#pragma once

#include "xr/xr_session.hpp"

#include <cstdint>
#include <functional>
#include <string>

namespace swbf2vr::hooks {

using StereoPairProvider = std::function<bool(const xr::HeadAimTracking* matched_aim,
                                              xr::EyeRenderTargetPose& out_left,
                                              xr::EyeRenderTargetPose& out_right,
                                              float& out_world_scale,
                                              float& out_sbs_res_scale)>;
using WeaponPoseProvider = std::function<bool(const xr::HeadAimTracking* matched_aim,
                                              xr::WeaponHandPose& out_hand,
                                              float& out_world_scale)>;

struct NativeEyeRenderTargets {
    uintptr_t rtv[2]{};
    uintptr_t color_tex[2]{};
    uint32_t width = 0;
    uint32_t height = 0;
    bool active = false;
};

enum class WorldViewMode : int {
    Off = 0,
    StereoSBS = 1,
    NativeMono = 2,
};

// Frostbite's live 3D world render output transfer function (from GameRenderer::ViewParams
// +0x1026/+0x102C). With SeparateMainAndOverlay active, Frostbite writes ST.2084 PQ (100 nits
// = 0.508) into MainTexture even when the DXGI desktop swapchain is 8-bit SDR (fmt=28).
enum class WorldOutputColorSpace : int {
    Unknown = 0,
    SdrSrgb = 1,
    St2084Pq = 2,
};

struct NativeEyeColorDecision {
    bool use_fp16_rt = false;  // Create native eye RTs as 0x28 (FP16) vs 0x12 (8-bit UNORM)
    bool src_is_pq = false;    // Decode ST.2084 PQ in kBlitPS
};

enum class StereoEyeRole : int {
    Primary = 0,
    Secondary = 1,
};

// Locks onto the primary eye resource pointer across StereoSBS frames while allowing clean
// re-acquisition after respawns / map loads (when > stale_promote_us elapses without seeing primary).
struct StereoEyeLockState {
    uintptr_t primary_id = 0;
    int64_t last_primary_us = 0;

    void reset() {
        primary_id = 0;
        last_primary_us = 0;
    }

    StereoEyeRole classify(uintptr_t candidate_id,
                           int64_t now_us,
                           int64_t stale_promote_us = 250000) {
        if (candidate_id == 0) {
            return StereoEyeRole::Primary;
        }
        if (primary_id == 0 || candidate_id == primary_id ||
            (now_us - last_primary_us) >= stale_promote_us) {
            primary_id = candidate_id;
            last_primary_us = now_us;
            return StereoEyeRole::Primary;
        }
        return StereoEyeRole::Secondary;
    }
};

enum class ExposureViewRole : int {
    Primary = 0,
    Secondary = 1,
    Ignore = 2,
};

enum class ExposureSyncAction : int {
    Ignore = 0,
    CaptureAsMaster = 1,
    MirrorFromMaster = 2,
};

struct StereoExposureStats {
    bool exp_hooked = false;
    bool root1_named = false;
    uint64_t exp_synced = 0;
    uint64_t exp_reordered = 0;
};

bool install_stereo_sbs_hook(StereoPairProvider provider);
void remove_stereo_sbs_hook();
bool should_enable_stereo_exposure_hooks(WorldViewMode mode);
ExposureViewRole classify_exposure_view_index(uint32_t view_idx);
// Frame-order-independent exposure parity: whichever eye (Root0 or Root1) runs first on a given
// StereoSBS frame_gen becomes that frame's exposure master, and the other eye mirrors it cleanly.
ExposureSyncAction decide_stereo_exposure_sync(uint64_t cur_frame_gen,
                                               uint32_t view_idx,
                                               uint64_t& snap_frame_gen,
                                               uint32_t& snap_master_view,
                                               bool has_snapshot);
// Builds a single cyclopean (head-center) union frustum pose covering both eyes so Root0 and Root1
// share 100% identical Cascaded Shadow Map frustums & texel snapping (zero stereo shadow shimmer).
xr::EyeRenderTargetPose make_cyclopean_union_eye_pose(const xr::EyeRenderTargetPose& left,
                                                      const xr::EyeRenderTargetPose& right);
// Un-bakes HMD head rotation from an auxiliary view (foregroundView / shadowCullView) if Frostbite
// derived it from the already-VR-patched mainView (even with small ADS/sway position offsets).
bool resolve_unpatched_aux_view_transform(const float aux_tf[16],
                                          const float wvd0_main_tf[16],
                                          const float base_main_tf[16],
                                          bool matched_cam,
                                          float out_base_aux_tf[16]);
void set_weapon_6dof_provider(WeaponPoseProvider provider);
void set_weapon_6dof_enabled(bool enabled);
void set_weapon_y_offset(float y_offset_m);
math::FirstPersonWeaponDelta weapon_delta_for(const xr::WeaponHandPose& wp);
void set_world_view_mode(WorldViewMode mode);
// Lock-free shutdown disarm safe to invoke under Windows OS Loader Lock (DLL_PROCESS_DETACH).
void disable_sbs_for_process_exit_lockfree();
void set_stereo_sbs_active(bool active);
void notify_sbs_respawn();
void set_native_eye_render_targets(const NativeEyeRenderTargets& rt);
// Returns an AddRef'd ID3D11RenderTargetView* (as void*) for Frostbite's original WVD[0] output RT
// captured before our native eye RT redirect (so on_post_present can clear it for transparent VR HUD).
// Caller MUST Release() non-null pointers.
void* acquire_orig_world_d3d_rtv();
// Returns an AddRef'd ID3D11Texture2D* (as void*) for GameRenderer/MainTexture/FrameGraph captured
// from GameRenderer::merge (used when WVD[0].outputColor is null in HDR10_Float / FrameGraph mode).
// Caller MUST Release() non-null pointers.
void* acquire_orig_world_d3d_tex();
void clear_orig_world_d3d_rtv();
bool is_using_native_eye_rt();
WorldOutputColorSpace classify_view_params_output_space(uint8_t display_mapping_enable,
                                                        uint32_t output_space_raw);
NativeEyeColorDecision decide_native_eye_color_mode(bool backbuffer_is_hdr_float,
                                                    WorldOutputColorSpace world_space);
WorldOutputColorSpace get_world_output_color_space();
bool is_foreground_enabled();
uint64_t get_stereo_sbs_hits();
uint64_t get_weapon_6dof_hits();
StereoExposureStats get_stereo_exposure_stats();
std::string format_sbs_status();

}  // namespace swbf2vr::hooks
