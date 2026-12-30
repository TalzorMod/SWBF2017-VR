#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace swbf2vr::engine {

// Dynamically resolved SWBF II (2017) Frostbite 3 code & global addresses (build-independent via AOB).
struct ResolvedSymbols {
    bool resolved = false;
    uintptr_t module_base = 0;
    uintptr_t module_end = 0;

    // Globals
    uintptr_t typeinfo_first_ptr = 0;       // TypeInfo** (m_first)
    uintptr_t settings_manager_ptr = 0;     // SettingsManager**
    uintptr_t game_renderer_ptr = 0;        // GameRenderer**
    uintptr_t dx11_renderer_ptr = 0;        // Dx11Renderer**

    // Functions
    uintptr_t settings_get_object_fn = 0;   // uintptr_t (SettingsManager*, TypeInfo*)
    uintptr_t build_world_views_fn = 0;     // WorldRenderModule::setupViews
    uintptr_t wvd_push_back_fn = 0;         // eastl::vector<WorldViewDesc>::push_back
    uintptr_t render_view_update_fn = 0;    // RenderView::update(rv, name, mask)
    uintptr_t dx11_create_texture_fn = 0;   // Dx11Texture::create(arena, desc)
    uintptr_t dx11_create_rtv_fn = 0;       // Dx11RTV::create(dx11, arena, rtv_desc)
    uintptr_t rtv_desc_ctor_fn = 0;         // RenderTargetViewDesc::ctor(desc)
    uintptr_t build_sky_quad_fn = 0;        // BuildSkyQuad(frustum, a2, rv, out_verts)
    uintptr_t aerial_persp_fn = 0;          // PhysicalSky::AerialPersp(...)
    uintptr_t screen_quad_eyevec_fn = 0;    // ScreenQuadEyeVec(screen_renderer, frustum)
    uintptr_t screen_quad_name_addr = 0;    // "screenRenderQuadPlusEyeVecTex2d"
    uintptr_t render_ctx_draw_immediate_quad_fn = 0;  // RenderContext::drawImmediateQuad (vtable+0x1D0, static startup hook)
    uintptr_t render_ctx_set_compute_shader_fn = 0;   // RenderContext::setComputeShader (vtable+0x348, static startup hook)
    uintptr_t aim_assist_update_fn = 0;     // AimAssist::update(float dt, state, aimer)
    uintptr_t calculate_exposure_fn = 0;    // PostProcess CalculateExposure(self, payload, out_result)
    uintptr_t model_render_cache_draw_fn = 0;  // ModelRenderCache::draw(mrc, draw_ctx)
    uintptr_t dx11_cmd_ps_set_shader_fn = 0;   // Dx11 cmd_PSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_vs_set_shader_fn = 0;   // Dx11 cmd_VSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_hs_set_shader_fn = 0;   // Dx11 cmd_HSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_ds_set_shader_fn = 0;   // Dx11 cmd_DSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_emit_state_block_fn = 0;    // Dx11StateTransitionBlock emit_state_block(ctx_desc, out_hash, out_refs)
    uintptr_t dx11_compile_and_pin_fn = 0;     // Dx11 CompileAndPinStateBlock(entries, table_ptrs, out_pin_vec)
    uintptr_t dx11_pass1_alloc_fn = 0;         // Pass 1 dry-run sizing allocator callback (0x14164A0C0)
    uintptr_t dx11_pass2_alloc_fn = 0;         // Pass 2 block bump-allocator callback (0x141649F50)
    uintptr_t client_enter_state_fn = 0;       // Client::enterState(Client*, newState, oldState)
    uintptr_t wvd_root1_name_addr = 0;      // Static .rdata "Root1" string for WVD[1]+0x08 (distinct pass-cache key)

    // TypeInfo ClassInfo* pointers resolved from TypeInfo::m_first
    uintptr_t ci_world_render_settings = 0;
    uintptr_t ci_game_render_settings = 0;
    uintptr_t ci_global_post_process_settings = 0;
    uintptr_t ci_mesh_settings = 0;
    uintptr_t ci_ui_settings = 0;
    uintptr_t ci_texture_settings = 0;      // Optional (ShaderSystemSettings/TextureSettings)
    uintptr_t ci_dynres_settings = 0;       // Class owning DynamicResolutionScaleEnable (GameRenderSettings/RenderSettings/DxDisplaySettings)
    uintptr_t ci_resample_settings = 0;     // Class owning RenderScaleResampleMode (GameRenderSettings/WorldRenderSettings)
    uintptr_t ci_temporal_ao_settings = 0;  // Class owning TemporalFilterEnable (GlobalPostProcessSettings/WorldRenderSettings)
};

// Dynamically resolved Frostbite Settings field offsets (populated from runtime TypeInfo/FieldInfo).
// Invalid/missing fields remain kInvalidFieldOffset and are safely skipped.
struct ResolvedFieldOffsets {
    static constexpr size_t kInvalid = static_cast<size_t>(-1);

    // GameRenderSettings
    size_t grs_resolution_scale = kInvalid;
    size_t grs_resolution_scale_max = kInvalid;
    size_t grs_resolution_scale_min = kInvalid;
    size_t grs_dyn_res_enable = kInvalid;
    size_t grs_near_plane = kInvalid;
    size_t grs_force_fov = kInvalid;
    size_t grs_fov_multiplier = kInvalid;
    size_t grs_blur_enable = kInvalid;

    // WorldRenderSettings (+ WorldRenderSettingsBase)
    size_t wrs_shadowmap_min_fov = kInvalid;
    size_t wrs_shadowmap_slice_count = kInvalid;
    size_t wrs_shadowmap_view_distance = kInvalid;
    size_t wrs_multisample_count = kInvalid;
    size_t wrs_shadowmaps_enable = kInvalid;
    size_t wrs_shadowmap_cull_volume_enable = kInvalid;
    size_t wrs_shadowmap_accum_enable = kInvalid;
    size_t wrs_shadowmap_accum_reuse_enable = kInvalid;
    size_t wrs_shadowmap_foreground_enable = kInvalid;
    size_t wrs_apply_shadowmaps_enable = kInvalid;
    size_t wrs_generate_shadowmaps_enable = kInvalid;
    size_t wrs_simple_shadowmaps_enable = kInvalid;
    size_t wrs_motion_blur_enable = kInvalid;
    size_t wrs_post_process_aa_mode = kInvalid;
    size_t wrs_taa_sharpness = kInvalid;
    size_t wrs_taa_disocclusion_factor = kInvalid;
    size_t wrs_taa_motion_sharpening = kInvalid;
    size_t wrs_taa_responsiveness = kInvalid;
    size_t wrs_taa_antiflicker_strength = kInvalid;
    size_t wrs_render_scale_resample_mode = kInvalid;
    size_t wrs_render_scale_resample_enable = kInvalid;
    size_t wrs_cloud_shadow_enable = kInvalid;
    size_t wrs_shadow_occlusion_culling_enable = kInvalid;
    size_t wrs_smaa_predicated_thresholding = kInvalid;
    size_t wrs_taa_history_sharpening = kInvalid;
    size_t wrs_vr_hmd_lens_distortion = kInvalid;
    size_t wrs_local_reflection_enable = kInvalid;
    size_t wrs_volumetric_lighting_taa_enable = kInvalid;
    size_t wrs_volumetric_media_temporal = kInvalid;
    size_t wrs_frame_synthesis_mode = kInvalid;

    // GlobalPostProcessSettings
    size_t pps_force_dof_enable = kInvalid;
    size_t pps_force_dof_blur_factor = kInvalid;
    size_t pps_force_dof_blur_add = kInvalid;
    size_t pps_force_simple_dof_blur_max = kInvalid;
    size_t pps_force_sprite_dof_blur_max = kInvalid;
    size_t pps_dynamic_ao_method = kInvalid;
    size_t pps_blur_enable = kInvalid;
    size_t pps_vignette_enable = kInvalid;
    size_t pps_film_grain_enable = kInvalid;
    size_t pps_sprite_dof_enable = kInvalid;
    size_t pps_dynamic_ao_enable = kInvalid;
    size_t pps_ironsights_dof_enable = kInvalid;
    size_t pps_dynamic_ao_temporal_filter = kInvalid;
    size_t pps_temporal_filter_enable = kInvalid;
    size_t pps_screen_space_raytrace_enable = kInvalid;
    size_t pps_enable_lens_distortion = kInvalid;
    size_t pps_chromatic_aberration_allowed = kInvalid;
    size_t pps_lens_distortion_allowed = kInvalid;

    // MeshSettings
    size_t ms_global_lod_scale = kInvalid;
    size_t ms_shadow_distance_scale = kInvalid;

    // UISettings
    size_t uis_draw_enable = kInvalid;

    // TextureSettings / ShaderSystemSettings (optional)
    size_t tex_mip_bias = kInvalid;
    size_t tex_max_anisotropy = kInvalid;

    // Dynamically resolved enum values (with Frostbite 3 defaults)
    uint32_t aa_none = 0u;
    uint32_t aa_fxaa_high = 3u;
    uint32_t aa_smaa1x = 6u;
    uint32_t aa_taa = 8u;

    uint32_t resample_linear = 1u;
    uint32_t resample_bicubic = 2u;
    uint32_t resample_lanczos = 3u;
    uint32_t resample_lanczos_sep = 4u;
    uint32_t resample_bicubic_sharp = 5u;
    uint32_t resample_bicubic_sharp_sep = 6u;

    uint32_t dyn_ao_ssao = 0u;
    uint32_t dyn_ao_hbao = 1u;

    bool typeinfo_resolved = false;
    uint32_t resolved_field_count = 0;
};

namespace offsets {

// GameRenderer fields (verified in GameRenderer::copyView & vtable)
inline constexpr size_t kGrSettingsPtr = 0x0510;
inline constexpr size_t kGrViewParamsCount = 0x0530;
inline constexpr size_t kGrViewParams = 0x0538;
inline constexpr size_t kGrPrevRenderViews = 0x0540;
inline constexpr size_t kGrScreenInfoPtr = 0x0580;

// RenderView fields (SWBF2 2017 size = 0x4F0; transform directly at +0x00)
inline constexpr size_t kRenderViewSize = 0x04F0;
inline constexpr size_t kRvTransform = 0x0000;
inline constexpr size_t kRvViewportOffset = 0x0040;
inline constexpr size_t kRvViewportScale = 0x0048;
inline constexpr size_t kRvSubpixelOffset = 0x0050;
inline constexpr size_t kRvProjectionMode = 0x00AC;
inline constexpr size_t kRvFovY = 0x00B0;
inline constexpr size_t kRvDefaultFovY = 0x00C4;
inline constexpr size_t kRvNearPlane = 0x00C8;
inline constexpr size_t kRvFarPlane = 0x00CC;
inline constexpr size_t kRvAspect = 0x00D0;
inline constexpr size_t kRvReversedZ = 0x00EA;
inline constexpr size_t kRvInfiniteFarPlane = 0x00EC;
inline constexpr size_t kRvUseCustomProj = 0x00ED;
inline constexpr size_t kRvSubpixelEnable = 0x00EE;
inline constexpr size_t kRvDirtyFlags = 0x00F0;
inline constexpr size_t kRvFrustum = 0x0100;
inline constexpr size_t kRvProjectionMatrix = 0x0330;

// Frustum corners offset inside Frustum (8x float4: near/far BL, TL, BR, TR)
inline constexpr size_t kFrustumCornersOffset = 0x0060;

// WorldRenderModule & WorldViewDesc fields (SWBF2 2017 size = 0x2E10)
inline constexpr size_t kWrmViewsBegin = 0xAA80;
inline constexpr size_t kWrmViewsEnd = 0xAA88;
inline constexpr size_t kWrmViewsCap = 0xAA90;
inline constexpr size_t kWorldViewDescSize = 0x2E10;
// GameRenderer::ViewParams fields (passed to WorldRenderModule::setupViews, stride 0x1050;
// verified at 0x141507057..0x14150718c and 0x140bb4021..0x140bb406b).
inline constexpr size_t kViewParamsDisplayMappingEnable = 0x1026;  // uint8_t (from GameRenderSettings+0x12e)
inline constexpr size_t kViewParamsOutputSpace = 0x102C;           // uint32_t (0/1=ST.2084 PQ, 2/3=sRGB when +0x1026!=0)
inline constexpr size_t kWvdName = 0x0008;            // const char* ("Root0", "Root1", ... -> CityHash64 pass-cache key)
inline constexpr size_t kWvdViewType = 0x0010;
inline constexpr size_t kWvdRenderWidth = 0x0020;
inline constexpr size_t kWvdRenderHeight = 0x0024;
inline constexpr size_t kWvdResScaleTable = 0x0028;   // ResolutionScaleTable* (nullptr -> use renderWidth/Height)
inline constexpr size_t kWvdOutputColor = 0x0030;     // Dx11RenderTargetView* (from ViewParams+0xEF8)
inline constexpr size_t kWvdOutputColorTex = 0x0038;  // Dx11Texture* color tex (from ViewParams+0xF00)
inline constexpr size_t kWvdEnableResScale = 0x0040;  // uint8_t (0 for custom RT, 1 for screen)
inline constexpr size_t kWvdViewportRect = 0x0048;    // ViewportRect {u16 x,y,w,h} (from ViewParams+0xF18)
inline constexpr size_t kWvdMainView = 0x0060;
inline constexpr size_t kWvdCullView = 0x0550;
inline constexpr size_t kWvdPrevView = 0x0A40;
inline constexpr size_t kWvdShadowCullView = 0x0F30;
inline constexpr size_t kWvdForegroundView = 0x1420;
inline constexpr size_t kWvdForegroundEnable = 0x2D01;
inline constexpr size_t kWvdFirstPersonTransform = 0x2D10;
inline constexpr size_t kWvdPrevFirstPersonTransform = 0x2D50;
inline constexpr size_t kWvdCustomFirstPersonFov = 0x2D90;

// Dx11Renderer / Dx11Texture / Dx11RenderTargetView
inline constexpr size_t kDx11RendererArenaOffset = 0x0008;
inline constexpr size_t kDx11RendererTierOffset = 0x0F48;
inline constexpr size_t kDx11TextureD3D11ResourceOffset = 0x00F8;
inline constexpr size_t kDx11ObjectAddRefVtbl = 0x0010;
inline constexpr size_t kDx11ObjectReleaseVtbl = 0x0018;
inline constexpr size_t kDx11RtvColorCountOffset = 0x0010;
inline constexpr size_t kDx11RtvD3D11Rtv0Offset = 0x0018;
inline constexpr size_t kDx11RtvWidthOffset = 0x0070;
inline constexpr size_t kDx11RtvHeightOffset = 0x0074;

// PhysicalSky Aerial Perspective CS CB corner ray offsets (float3 each, preserving .w at +0x0C)
inline constexpr uint32_t kAerialPerspShaderHash = 0xF7360720u;
inline constexpr size_t kPhysSkyCbRayTL = 0x03E8;
inline constexpr size_t kPhysSkyCbRayTR = 0x03F8;
inline constexpr size_t kPhysSkyCbRayBL = 0x0408;
inline constexpr size_t kPhysSkyCbRayBR = 0x0418;

// RenderContext vtable offsets used by PhysicalSky CS & ScreenRenderer EyeVec triangle
inline constexpr size_t kRenderCtxVtblSetComputeShader = 0x0348;
inline constexpr size_t kRenderCtxVtblDrawImmediateQuad = 0x01D0;

// AimAssist (m_fpsAimer) & SoldierAimAssistState fields (verified at 0x1416D6997..0x1416D6B1B)
inline constexpr size_t kAimAssistYaw = 0x0068;
inline constexpr size_t kAimAssistPitch = 0x006C;
inline constexpr size_t kAimStateTargetDist = 0x01B4;     // float default aim distance
inline constexpr size_t kAimStateMinPitch = 0x01BC;       // float min pitch rad (maxss at 0x1416D6A41)
inline constexpr size_t kAimStateMaxPitch = 0x01C0;       // float max pitch rad (minss at 0x1416D6A49)
inline constexpr size_t kAimStateMode = 0x01EC;           // uint32_t (0=normal FPS, 1=assisted, 2=look-at)
inline constexpr size_t kAimStateOverrideDist = 0x01F8;   // uint8_t target-tracking / override active flag

// Client fields (verified at 0x140A971B5)
inline constexpr size_t kClientStateOffset = 0x0350;      // uint32_t ClientState enum (0..17)

// PostProcessView / ExposureController fields (verified in ctor 0x1415DE940)
inline constexpr size_t kPostProcessViewIndex = 0x0018;  // uint32_t view index (0 = Root0/Left, 1 = Root1/Right)

// ModelRenderCache & MeshModel fields (verified in 0x140F57AD0 draw, 0x140F5BC10 update, 0x140F598B0 skinning)
inline constexpr intptr_t kMrcBoundingSphereOffset = -0x30; // float[4] bounding sphere (model+0x2B0: cx,cy,cz,r)
inline constexpr intptr_t kMrcWeaponFovOffset = -0x18;      // float weaponFov (model+0x2C8; <0.0002f skips shared fpProjParams)
inline constexpr intptr_t kMrcIsFirstPersonOffset = -0x14;  // uint8_t isFirstPerson (model+0x2CC)
inline constexpr size_t kMrcFlagsOffset = 0x0000;           // uint8_t flags (bit 0x01 rebuilds entries, bit 0x10 clears caches)
inline constexpr uint8_t kMrcRebuildEntriesFlag = 0x01u;
inline constexpr uint8_t kMrcDirtyCacheFlag = 0x10u;
inline constexpr size_t kMrcEntriesBeginOffset = 0x0030;    // eastl::vector<MeshModelEntry> begin (stride 0x50)
inline constexpr size_t kMrcEntriesEndOffset = 0x0038;
inline constexpr size_t kMrcEntrySize = 0x0050;
inline constexpr size_t kMrcEntryFlagsOffset = 0x0000;      // uint8_t flags (bit 0x01 = dirty transform -> runs 0x140F5BC10)
inline constexpr uint8_t kMrcEntryDirtyTransformFlag = 0x01u;
inline constexpr size_t kMrcEntryMeshModelOffset = 0x0008;  // MeshModel*
inline constexpr size_t kMrcEntryCachedOriginPtrOffset = 0x0040;  // const float* cached BoneOrigin pointer
inline constexpr size_t kMeshModelTypeOffset = 0x0040;      // uint32_t (0=Rigid, 1=Skinned, 2=Composite)
inline constexpr size_t kMeshModelCurTransformOffset = 0x0130;   // float[16] LinearTransform (right, up, fwd, trans)
inline constexpr size_t kMeshModelBoneMatricesOffset = 0x01B0;   // float* (boneCount * 12 floats, 3x4 row-major per bone)
inline constexpr size_t kMeshModelBoneCountOffset = 0x01B8;      // uint32_t boneCount
inline constexpr size_t kMeshModelBoneOriginPtrOffset = 0x01C0;  // float* optional float4 world origin for SkinnedMesh
inline constexpr size_t kMeshModelBonesAreLocalOffset = 0x01C8;  // uint8_t != 0 -> CPU rotates bones by CurTransform 3x3
inline constexpr size_t kMeshModelPrevTransformOffset = 0x01E0;  // float[16] previous frame LinearTransform
inline constexpr size_t kMrcParamsBeginOffset = 0x1080;     // eastl::vector<pair<ShaderParams*, ShaderParams*>> begin
inline constexpr size_t kMrcParamsEndOffset = 0x1088;       // end (stride 0x10; +0x08 = fpProjParams)
inline constexpr size_t kMrcParamsEntrySize = 0x0010;
inline constexpr size_t kMrcParamsFpProjOffset = 0x0008;
inline constexpr float kMrcMinWeaponFovRad = 0.0002f;

// Logical AA / Resample IDs (mapped to resolved Frostbite enum values at runtime)
inline constexpr uint32_t kAaModeNone = 0u;
inline constexpr uint32_t kAaModeFxaaHigh = 3u;
inline constexpr uint32_t kAaModeSmaa1x = 6u;
inline constexpr uint32_t kAaModeTemporalAA = 8u;

inline constexpr uint32_t kResampleLinear = 1u;
inline constexpr uint32_t kResampleBicubic = 2u;
inline constexpr uint32_t kResampleLanczos = 3u;
inline constexpr uint32_t kResampleLanczosSeparable = 4u;
inline constexpr uint32_t kResampleBicubicSharp = 5u;
inline constexpr uint32_t kResampleBicubicSharpSeparable = 6u;

inline constexpr uint32_t kDynamicAoSsao = 0u;
inline constexpr uint32_t kDynamicAoHbao = 1u;

}  // namespace offsets

struct VrQualityConfig {
    uint32_t aa_mode = offsets::kAaModeTemporalAA;
    bool enable_hbao = true;
    bool allow_temporal_ao = true;
    bool enable_local_reflections = true;
    bool enable_shadow_culling = true;
    uint32_t resample_mode = offsets::kResampleLanczosSeparable;
    float taa_sharpness = 1.0f;
    float taa_motion_sharpening = 0.75f;
    float taa_responsiveness = 0.50f;
    float taa_antiflicker = 0.50f;
    float lod_scale = 1.75f;
    float mip_bias = -0.60f;
    int32_t force_anisotropy = 16;
};

enum class TaaRebuildPhase : int {
    Idle = 0,
    ForceNoneOneFrame = 1,
    RestoreTaa = 2,
};

struct TaaRebuildStep {
    TaaRebuildPhase next_phase = TaaRebuildPhase::Idle;
    bool write_none_now = false;
    bool write_taa_now = false;
};

// Pure 2-frame TAA module rebuild sequencer: forces aa_mode=None for 1 frame before restoring
// aa_mode=TAA so WorldRenderer (0x140EAF0CE) constructs BOTH Root0 and Root1 TemporalAARenderModules
// identically from the tuned VR TAA parameters (eliminating L/R TAA disparity after Theater->VR).
TaaRebuildStep step_taa_rebuild_state(TaaRebuildPhase cur_phase, bool want_taa, bool trigger_rebuild);
void request_taa_module_rebuild();
void tick_taa_module_rebuild(const VrQualityConfig& quality);
bool get_render_view_near_far(float& out_near, float& out_far, bool& out_reversed_z);

// Perform one-time AOB symbol discovery and runtime Frostbite TypeInfo field resolution.
bool resolve_symbols();
const ResolvedSymbols& symbols();
const ResolvedFieldOffsets& fields();

uint32_t parse_aa_mode(const std::string& name);
const char* aa_mode_name(uint32_t mode);
uint32_t parse_resample_mode(const std::string& name);
const char* resample_mode_name(uint32_t mode);
void compute_sbs_internal_size(uint32_t eye_vp_w,
                               uint32_t eye_vp_h,
                               float requested_scale,
                               bool use_native_rt,
                               uint32_t& out_w,
                               uint32_t& out_h);

bool is_orthonormal_transform4x4(const float m[16]);
bool transforms_nearly_equal(const float a[16], const float b[16], float eps);

uintptr_t get_game_renderer();
uintptr_t get_dx11_renderer();
uintptr_t get_settings_manager();
uintptr_t get_game_render_settings();
uintptr_t get_world_render_settings();
uintptr_t get_ui_settings();
uintptr_t get_settings_by_class_info(uintptr_t class_info_va);
uintptr_t get_render_view();
uintptr_t get_render_view_fast();

std::string format_status();
std::string format_symbols_summary();
std::string dump_typeinfo_summary();
std::string dump_game_renderer_vtable(size_t count = 28);
std::string scan_render_view();
std::string set_vr_clean(bool enable, const VrQualityConfig& quality = VrQualityConfig{});
void enforce_vr_clean(const VrQualityConfig& quality);
std::string set_force_fov(float fov_deg);
bool get_resolution_scale(float& out_scale);
std::string set_resolution_scale(float scale);
float compute_safe_resolution_scale(float requested_scale, uint32_t bb_w, uint32_t bb_h);
void enforce_resolution_scale(float scale);
std::string format_shadow_status();
std::string set_shadow_option(const std::string& opt, const std::string& val);
bool get_ui_draw(bool& out_enabled);
std::string set_ui_draw(bool enable);

enum class ClientState : int32_t {
    Unknown = -1,
    WaitingForStaticBundleLoad = 0,
    LoadProfileOptions = 1,
    LostConnection = 2,
    WaitingForUnload = 3,
    Startup = 4,
    StartServer = 5,
    WaitingForLevel = 6,
    StartLoadingLevel = 7,
    WaitingForLevelLoaded = 8,
    WaitingForLevelLink = 9,
    LevelLinked = 10,
    WaitingForGhosts = 11,
    Ingame = 12,
    LeaveIngame = 13,
    ConnectToServer = 14,
    ShuttingDown = 15,
    Shutdown = 16,
    None = 17,
};

const char* client_state_name(ClientState state);
ClientState client_state_from_u32(uint32_t raw);
bool is_client_state_transition_reset(ClientState state);
bool is_client_state_frontend_or_loading(ClientState state);
void notify_client_state_transition(uintptr_t client_ptr, uint32_t new_state, uint32_t old_state);
ClientState get_client_state();
uint64_t get_client_state_generation();

struct NativeEyeTargets {
    uintptr_t color_tex[2]{};   // Frostbite Dx11Texture*
    uintptr_t depth_tex[2]{};   // Frostbite Dx11Texture*
    uintptr_t rtv[2]{};         // Frostbite Dx11RenderTargetView*
    void* d3d_color_tex[2]{};   // Underlying ID3D11Texture2D* (at color_tex + 0xF8)
    void* d3d_depth_tex[2]{};   // Underlying ID3D11Texture2D* (at depth_tex + 0xF8, SRV-capable)
    uint32_t width = 0;
    uint32_t height = 0;
    bool hdr_float16 = false;
    bool valid = false;
};

bool ensure_native_eye_targets(uint32_t width, uint32_t height, bool hdr_float16, NativeEyeTargets& out);
void tick_deferred_rt_releases();
void release_native_eye_targets();

}  // namespace swbf2vr::engine
