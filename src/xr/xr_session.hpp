#pragma once

#include "common/math.hpp"
#include "xr/controller_actions.hpp"

#include <d3d11.h>
#include <dxgi.h>
#include <cstdint>
#include <functional>
#include <string>

namespace swbf2vr::xr {

enum class RenderMode {
    Theater = 0,
    StereoSBS = 1,
    Mono6DOF = 2,
    StereoAER = 3,
};

struct EyeFovRad {
    float left = -0.9f;
    float right = 0.8f;
    float up = 0.8f;
    float down = -0.85f;
};

struct EyeRenderTargetPose {
    bool valid = false;
    math::Vec3 rel_pos{};
    math::Quat rel_orient{};
    EyeFovRad fov{};
};

struct HeadAimTracking {
    bool live = false;
    float applied_yaw = 0.0f;
    float applied_pitch = 0.0f;
    bool is_hand = false;
    bool hand_tracked = false;
    bool hero_1p_active = false;
};

struct WeaponHandPose {
    bool valid = false;
    bool head_valid = false;
    math::Vec3 head_pos{};
    math::Vec3 hand_pos{};
    math::Quat hand_orient{};
    math::Vec3 anchor_pos{};
    float aim_yaw_rad = 0.0f;
    float aim_pitch_rad = 0.0f;
    bool is_hand_aim = false;
    bool left_handed = false;
    bool two_handed = false;
    math::Vec3 grip_offset{};
};

using HeadAimQueryFn = std::function<HeadAimTracking()>;
using MuzzleOriginQueryFn = std::function<bool(math::Vec3&)>;

struct PerfWindowStats {
    float max_frame_ms = 0.0f;
    float max_game_ms = 0.0f;
    uint32_t spikes_16ms = 0;
    uint32_t spikes_25ms = 0;
};

struct BackbufferProbeResult {
    uint32_t lit_count = 0;
    uint32_t corner_lit_count = 0;
    float avg_rgb[3]{0.0f, 0.0f, 0.0f};
    float max_rgb[3]{0.0f, 0.0f, 0.0f};
    float avg_alpha = 0.0f;
    bool is_opaque_scene = false;
};

struct VrHudOverlayDecision {
    bool allow = false;
    float menu_dim = 0.0f;
    const char* reason = "off";
};

struct OpenXrQuadGeom {
    float width_m = 0.0f;
    float height_m = 0.0f;
    float depth_m = 2.0f;
};

// Computes exact physical quad size (meters) at depth_m in XR_REFERENCE_SPACE_TYPE_VIEW so a
// native OpenXR XrCompositionLayerQuad matches the angular footprint of half_tan_w & aspect.
OpenXrQuadGeom compute_view_locked_quad_geom(float half_tan_w, float aspect, float depth_m);
// Converts Frostbite depth (reversed-Z: 1.0=near, 0.0=far) to standard OpenXR [0.0=near, 1.0=far].
float convert_frostbite_depth_to_openxr(float fb_depth, bool reversed_z);
// Elastic horizontal room-scale tether: keeps head_pos within max_radius_m horizontally of
// anchor_pos so VR eyes cannot poke outside the Frostbite soldier collision capsule into walls,
// sliding anchor_pos smoothly along XZ so 6DOF head turns/tilts remain 1:1 responsive everywhere.
math::Vec3 tether_gameplay_anchor_xz(const math::Vec3& head_pos,
                                     const math::Vec3& anchor_pos,
                                     float max_radius_m = 0.07f);

// SMPTE ST.2084 PQ EOTF -> linear luminance in nits [0, 10000].
float pq_to_linear_nits(float pq);
// Populates the 1024-entry 1D PQ->linear LUT (100 nits = 1.0, matching Frostbite PqToLinearLut).
void fill_pq_to_linear_lut(float out_lut[1024]);
// Linear-domain 1-LSB sRGB quantization step size used by kBlitPS TPDF dithering.
float approx_srgb_linear_lsb_step(float linear_val);
// Khronos PBR Neutral highlight-desaturating tone mapper (linear HDR -> linear SDR [0, 1]).
void tonemap_hdr_linear_to_sdr(float r, float g, float b, float& out_r, float& out_g, float& out_b);
// Linear scRGB (DXGI_FORMAT_R16G16B16A16_FLOAT, 1.0 = 80 nits) to linear SDR [0, 1].
void tonemap_scrgb_to_sdr(float r, float g, float b, float& out_r, float& out_g, float& out_b);
// ST.2084 PQ (Frostbite native HDR eye RT) to linear SDR [0, 1] (100 nits reference white).
void tonemap_pq_to_sdr(float r, float g, float b, float& out_r, float& out_g, float& out_b);
// Ping-pong staging slot selector that avoids deadlock when one GPU readback slot is still drawing.
int select_free_probe_slot(const bool pending[2], int preferred_slot);
// Exposed HLSL sources so unit tests can verify D3DCompile syntax cleanly.
const char* blit_vs_source();
const char* blit_ps_source();
const char* hud_quad_ps_source();
const char* depth_blit_ps_source();
// IEEE-754 binary16 half-float decoder for DXGI_FORMAT_R16G16B16A16_FLOAT CPU probes.
float half_to_float(uint16_t h);
// Classifies a 4x4 grid of backbuffer RGBA samples (corners at indices 0, 3, 12, 15).
BackbufferProbeResult analyze_backbuffer_samples(const float rgba[16][4], bool is_hdr_scrgb);
// Returns true when the DXGI backbuffer 2D UI layer must be captured for VR display:
// always true in menus (in_menu_diorama or !aim_live && in_game_menu) even if gameplay VR HUD
// is toggled off (vr_hud=0), while respecting vr_hud=0 during Starfighter/Vehicle gameplay.
bool should_capture_vr_ui_overlay(bool use_native,
                                  bool vr_hud_enabled,
                                  bool aim_live,
                                  bool in_menu_diorama,
                                  bool in_game_menu = true);
// Returns true when Frostbite has stopped submitting 3D world views (e.g. pre-rendered 2D Bink
// campaign cutscenes or fullscreen 2D loading movies) so we should present the live 2D backbuffer
// directly as an opaque VR Theater Quad without tearing down StereoSBS/Mono6DOF.
bool should_use_auto_2d_cutscene(RenderMode mode,
                                 uint32_t stale_world_frames,
                                 bool aim_live,
                                 bool in_menu_diorama);
// Decides whether to composite the backbuffer HUD/menu overlay onto VR eyes and how strongly
// to dim the 3D background behind 2D menus (Pause / Defeat / Continue / Error dialogs).
// Starfighter/Vehicle gameplay (!aim_live && !in_menu_diorama && !in_game_menu) gets 0.0 dim.
VrHudOverlayDecision decide_vr_hud_overlay(bool want_vr_hud,
                                           bool aim_live,
                                           bool probe_valid,
                                           const BackbufferProbeResult& probe,
                                           uint32_t orig_rtv_clears,
                                           bool in_menu_diorama = false,
                                           bool in_game_menu = true);

// Blit color-pipeline helpers: PQ sources carry ST.2084 code values (never sRGB), so they must
// sample raw UNORM/FLOAT (no hardware sRGB decode) and run PQ EOTF even on UNORM fallback RTs.
bool should_bind_srgb_srv(DXGI_FORMAT target_format, bool src_is_pq);
float select_blit_source_mode(bool src_is_pq, DXGI_FORMAT active_srv_fmt, DXGI_FORMAT target_format);
// Selects the best OpenXR swapchain format: sRGB formats (RGBA8_SRGB, BGRA8_SRGB) always outrank
// UNORM formats so hardware sRGB OETF is preferred across all runtimes (KRVR, VDXR, SteamVR, Link).
DXGI_FORMAT select_preferred_swapchain_format(const int64_t* formats, size_t count);
// Returns true when the blit/quad pixel shader must apply software Linear->sRGB OETF
// (linear shader math writing into a non-sRGB UNORM swapchain).
bool should_encode_srgb_in_shader(DXGI_FORMAT target_format, bool is_linear);
// Maps typeless Frostbite render-target formats (e.g. R16G16B16A16_TYPELESS, R10G10B10A2_TYPELESS)
// to a concrete typed RTV format suitable for ID3D11Device::CreateRenderTargetView.
DXGI_FORMAT make_rtv_format(DXGI_FORMAT fmt);

// Prevents Windows Display / System Sleep during active VR sessions (no PC mouse/keyboard input
// for 10+ minutes otherwise drops Fullscreen Exclusive HDR -> Windowed SDR and causes resize hitches).
enum class DisplayKeepAwakeAction : int {
    None = 0,
    Engage = 1,
    Refresh = 2,
    Release = 3,
};

class DisplayKeepAwakeTracker {
public:
    static constexpr uint64_t kRefreshIntervalMs = 30000ull;

    DisplayKeepAwakeAction update(bool want_awake, uint64_t now_ms) {
        if (want_awake) {
            if (!engaged_) {
                engaged_ = true;
                last_assert_ms_ = now_ms;
                return DisplayKeepAwakeAction::Engage;
            }
            if (now_ms >= last_assert_ms_ && (now_ms - last_assert_ms_) >= kRefreshIntervalMs) {
                last_assert_ms_ = now_ms;
                return DisplayKeepAwakeAction::Refresh;
            }
            return DisplayKeepAwakeAction::None;
        }
        if (engaged_) {
            engaged_ = false;
            last_assert_ms_ = 0;
            return DisplayKeepAwakeAction::Release;
        }
        return DisplayKeepAwakeAction::None;
    }

    bool is_engaged() const { return engaged_; }

    void reset() {
        engaged_ = false;
        last_assert_ms_ = 0;
    }

private:
    bool engaged_ = false;
    uint64_t last_assert_ms_ = 0;
};

struct XrStatusSnapshot {
    bool initialized = false;
    bool session_running = false;
    std::string runtime_name;
    std::string system_name;
    uint32_t rec_eye_width = 0;
    uint32_t rec_eye_height = 0;
    uint32_t quad_width = 0;
    uint32_t quad_height = 0;
    uint32_t eye_width = 0;
    uint32_t eye_height = 0;
    uint32_t bb_width = 0;
    uint32_t bb_height = 0;
    uint64_t frames_submitted = 0;
    uint32_t pending_queue_depth = 0;
    uint64_t queue_drops = 0;
    uint64_t queue_misses = 0;
    float avg_fps = 0.0f;
    float avg_frame_ms = 0.0f;
    float avg_game_ms = 0.0f;
    float avg_wait_ms = 0.0f;
    float avg_blit_ms = 0.0f;
    float avg_end_ms = 0.0f;
    float predicted_period_ms = 0.0f;
    int vr_delay = 0;
    int stereo_delay = 1;
    bool stereo_asym_fov = false;
    bool sbs_asym_fov = true;
    bool vr_reticle = true;
    float reticle_scale = 0.62f;
    float reticle_depth_m = 12.0f;
    bool vr_hud = true;
    float vr_hud_scale = 1.0f;
    float vr_hud_opacity = 1.0f;
    float vr_hud_depth_m = 2.2f;
    bool vr_hud_mask_center = true;
    bool vr_hud_active = false;
    bool native_hud_quad = false;
    bool depth_layer_active = false;
    bool native_eye_rt = false;
    bool right_hand_valid = false;
    bool left_hand_valid = false;
    bool two_handed_active = false;
    bool left_handed = false;
    float height_offset_m = 0.0f;
    int reticle_style = 0;
    float vignette_strength = 0.0f;
    bool menu_visible = false;
    int session_state = 0;
    bool head_valid = false;
    math::Vec3 head_pos{};
    math::Quat head_orient{};
    math::Vec3 anchor_pos{};
    float anchor_yaw = 0.0f;
    float head_euler_deg[3]{};        // yaw, pitch, roll
    float view_yaw_deg[2]{};          // left, right
    float right_hand_euler_deg[2]{};  // yaw, pitch
    float last_ret_u[2]{0.5f, 0.5f};
    float last_ret_v[2]{0.5f, 0.5f};
    bool views_valid = false;
    float ipd_m = 0.0f;
    float left_fov_deg[4]{};   // left, right, up, down
    float right_fov_deg[4]{};  // left, right, up, down
    std::string last_error;
};

class XrTheaterSession {
public:
    XrTheaterSession() = default;
    ~XrTheaterSession();
    XrTheaterSession(const XrTheaterSession&) = delete;
    XrTheaterSession& operator=(const XrTheaterSession&) = delete;

    bool tick_frame(IDXGISwapChain* swap_chain,
                    ID3D11Device* device,
                    ID3D11DeviceContext* context,
                    RenderMode mode,
                    float width_m,
                    float distance_m,
                    float height_m,
                    float vr_scale,
                    float ipd_scale,
                    float vr_sharpen,
                    ControllerState& out_controllers,
                    ID3D11Texture2D* const* native_eye_tex = nullptr,
                    bool mirror_native_to_desktop = true,
                    ID3D11Texture2D* const* native_eye_depth = nullptr,
                    float depth_near_m = 0.06f,
                    float depth_far_m = 10000.0f,
                    bool depth_reversed_z = true,
                    bool in_menu_diorama = false,
                    bool native_eye_is_pq = true,
                    bool in_game_menu = true,
                    bool auto_2d_cutscene = false);

    void set_head_aim_query(HeadAimQueryFn fn);
    void set_muzzle_origin_query(MuzzleOriginQueryFn fn);
    bool get_latest_head_euler(float& out_yaw_rad, float& out_pitch_rad) const;
    bool get_latest_aim_euler(bool use_hand,
                              float hand_pitch_offset_deg,
                              float& out_yaw_rad,
                              float& out_pitch_rad,
                              float& out_head_yaw_rad,
                              bool& out_hand_tracked) const;
    void set_weapon_smoothing(int level);
    bool get_weapon_hand_pose(float hand_pitch_offset_deg,
                              WeaponHandPose& out_pose,
                              const HeadAimTracking* override_aim = nullptr,
                              bool latest = false) const;

    // Acquire pose for game thread RenderView::update (pushes {eye, pose, fov, aim} into FIFO when advance_frame=true).
    bool acquire_eye_camera(bool advance_frame,
                            int& out_eye_idx,
                            EyeRenderTargetPose& out_pose,
                            HeadAimTracking* out_aim = nullptr);
    // Lock-free-fast non-advancing snapshot read.
    bool get_active_eye_camera(int& out_eye_idx, EyeRenderTargetPose& out_pose) const;
    bool acquire_stereo_pair(EyeRenderTargetPose& out_left,
                             EyeRenderTargetPose& out_right,
                             const HeadAimTracking* override_aim = nullptr);
    void shift_stereo_phase();
    void set_vr_delay(int delay_frames);
    int cycle_vr_delay();
    void set_stereo_delay(int delay_frames);
    int cycle_stereo_delay();
    void set_stereo_asym_fov(bool asym);
    void set_sbs_asym_fov(bool asym);
    void set_vr_reticle(bool enable);
    void set_reticle_scale(float scale);
    void set_reticle_depth_m(float depth_m);
    void set_reticle_style(int style);  // 0=crosshair, 1=dot
    void set_world_scale(float world_scale);
    void set_left_handed(bool left_handed);
    void set_two_handed_grip(bool enable);
    bool is_two_handed_active() const;
    void set_height_offset_m(float offset_m);
    void set_vignette_strength(float strength);
    void set_menu_overlay(bool visible, const uint8_t* rgba, uint32_t w, uint32_t h, uint32_t version);
    void set_vr_hud(bool enable);
    void set_vr_hud_scale(float scale);
    void set_vr_hud_opacity(float opacity);
    void set_vr_hud_depth_m(float depth_m);
    void set_vr_hud_mask_center(bool mask);
    void set_haptic_rumble(float left_amp, float right_amp);
    void clear_backbuffer_for_hud(IDXGISwapChain* swap_chain,
                                  ID3D11Device* device,
                                  ID3D11DeviceContext* context,
                                  ID3D11RenderTargetView* orig_world_rtv = nullptr,
                                  ID3D11Texture2D* orig_world_tex = nullptr);

    void on_resize(uint32_t new_width, uint32_t new_height);
    void recenter();
    void recenter_horizontal();
    void shutdown();
    bool get_backbuffer_size(uint32_t& out_w, uint32_t& out_h) const;
    bool is_backbuffer_hdr_float() const;
    void sync_backbuffer_format(IDXGISwapChain* swap_chain);
    bool get_target_eye_size(float vr_scale, uint32_t& out_w, uint32_t& out_h) const;
    PerfWindowStats consume_perf_window_stats();
    XrStatusSnapshot status() const;

private:
    struct Impl;
    Impl* impl_ = nullptr;
    Impl& ensure_impl();
};

}  // namespace swbf2vr::xr
