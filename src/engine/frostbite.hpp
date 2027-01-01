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
    uintptr_t model_render_cache_apply_view_filter_fn = 0;  // ModelRenderCache::applyViewFilterToMeshModel(ctx, mm)
    uintptr_t model_render_cache_upload_bones_fn = 0;       // ModelRenderCache::uploadSkinningBones(mrc, entry, outOff, outId)
    uintptr_t cloth_get_render_stream_fn = 0;               // Cloth::getRenderStream(clothMod, outJob, params) [0x140E7ED80]
    uintptr_t cloth_gpu_submit_cs_fn = 0;                   // ClothWrappingGPU::submitCS (vtable+0x38) [0x1408E3910]
    uintptr_t cloth_gpu_mgr_ptr = 0;                        // EAClothGPUWrappingRenderer** [0x143DC68F0]
    uintptr_t game_renderer_merge_fn = 0;                   // GameRenderer::merge(gr, ctx, outTex, opt, temp, mainTex, overlayTex, ...) [0x1414FF3B0]
    uintptr_t skinning_buffer_mgr_ptr = 0;                  // SkinningBufferManager** (per-view skinning slot table)
    uintptr_t skeleton_manager_ptr = 0;                     // SkeletonManager** (pooled 248-bone render SkeletonEntry table)
    uintptr_t dx11_cmd_ps_set_shader_fn = 0;   // Dx11 cmd_PSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_vs_set_shader_fn = 0;   // Dx11 cmd_VSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_hs_set_shader_fn = 0;   // Dx11 cmd_HSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_cmd_ds_set_shader_fn = 0;   // Dx11 cmd_DSSetShader(cmd, ctx) [double-deref wrapper guard]
    uintptr_t dx11_emit_state_block_fn = 0;    // Dx11StateTransitionBlock emit_state_block(ctx_desc, out_hash, out_refs)
    uintptr_t dx11_compile_and_pin_fn = 0;     // Dx11 CompileAndPinStateBlock(entries, table_ptrs, out_pin_vec)
    uintptr_t dx11_pass1_alloc_fn = 0;         // Pass 1 dry-run sizing allocator callback (0x14164A0C0)
    uintptr_t dx11_pass2_alloc_fn = 0;         // Pass 2 block bump-allocator callback (0x141649F50)
    uintptr_t client_enter_state_fn = 0;       // Client::enterState(Client*, newState, oldState)
    uintptr_t soldier_3p_cam_compute_fn = 0;   // SoldierThirdPersonCamera::computeTransform (heroes/reinforcements 1P)
    uintptr_t soldier_3p_fill_sim_state_fn = 0; // SoldierCameraComponent::fillThirdPersonSimState (reads AimSim center vs shoulder pivot)
    uintptr_t mesh_model_manager_ptr = 0;       // MeshModelManager** (ModelHandle -> ModelRenderCache* lookup for local 3P weapons)
    uintptr_t spatial_cull_tree_ptr = 0;        // SpatialCullTree** (per-frame 3P weapon culling sphere update)
    uintptr_t spatial_cull_update_sphere_fn = 0; // SpatialCullTree::updateSphere(tree, handle16, sphere4)
    uintptr_t soldier_weapon_update_sockets_fn = 0; // ClientSoldierWeapon::updateSocketTransforms(weapon, params)
    uintptr_t socket_attach_update_children_fn = 0; // SocketAttachment::updateChildren(socket, list, visible, is1p, boneTf)
    uintptr_t multi_transform_get_bone_fn = 0;      // MultiTransform::getBoneTransform(self, boneIdx, outTf) [0x141768AD0]
    uintptr_t subset_transform_update_fn = 0;       // SubsetTransform::update(self) [0x14176F5D0]
    uintptr_t ant_get_bone_transform_fn = 0;        // AntAnimatableInstance::getBoneTransform(inst, boneIdx, outTf, ws) [0x1408477E0]
    uintptr_t game_anim_update_bone_outputs_fn = 0; // GameAnimatable::updateBoneOutputs(outputs) [0x140D0AA30]
    uintptr_t game_anim_update_bound_entity_fn = 0; // GameAnimatable::updateBoundEntity(bound, gameAnim, propCtx) [0x140D09880]
    uintptr_t transform_query_update_fn = 0;        // TransformQueryEntity::update(updateInfo, self) [0x1406D1860]
    uintptr_t emitter_manager_ptr = 0;              // EmitterManager** [0x143DCB4A0] (EmitterMesh +0x9E0)
    uintptr_t emitter_mesh_build_fn = 0;            // EmitterMesh::build(renderer, viewJobData) [0x14092EA60]
    uintptr_t emitter_graph_pack_gpu_fn = 0;        // EmitterGraph::packGpuData(emitter, outGpuSlot, offset) [0x140964F30]
    uintptr_t wvd_root1_name_addr = 0;      // Static .rdata "Root1" string for WVD[1]+0x08 (distinct pass-cache key)

    // TypeInfo ClassInfo* pointers resolved from TypeInfo::m_first
    uintptr_t ci_world_render_settings = 0;
    uintptr_t ci_game_render_settings = 0;
    uintptr_t ci_global_post_process_settings = 0;
    uintptr_t ci_mesh_settings = 0;
    uintptr_t ci_ui_settings = 0;
    uintptr_t ci_texture_settings = 0;      // Class owning MipmapBias (ShaderSystemSettings/TextureSettings)
    uintptr_t ci_aniso_settings = 0;        // Class owning ForceMaxAnisotropy (may differ from ci_texture_settings)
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
    size_t pps_transparent_dof_enable = kInvalid;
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

// SoldierThirdPersonCamera & ClientSoldierAimingSimulation fields
// (verified at 0x1416DC8FB, 0x1416DD310, 0x1416DD40E, 0x1416DF540, 0x14170A8EF, 0x141723FD9)
inline constexpr size_t kSoldierCamCompEntityOffset = 0x0220;  // ClientSoldierEntity*
inline constexpr size_t kSoldierEntityAnim3pCompOffset = 0x0418; // ClientAntAnimatableComponent* 3P (verified at 0x140B03A9B & 0x140AFB458)
inline constexpr size_t kSoldierEntityCharModel3pHandleOffset = 0x0428; // uint32_t 3P Character ModelHandle (verified at 0x1416E5B6D & 0x140AF636C)
inline constexpr size_t kTransformInstanceNextSiblingOffset = 0x0010; // TransformInstance* nextSibling (verified at 0x14176F359)
inline constexpr size_t kTransformInstanceParentOffset = 0x0018;      // TransformInstance* parent (verified at 0x141764DA8 & 0x14176F5F6)
inline constexpr size_t kTransformInstanceStaticStateOffset = 0x0020; // StaticState* (SubsetTransform+0x20 -> +0x08 = boneMap; 0x14176F6BF)
inline constexpr size_t kTransformInstanceDynamicDataOffset = 0x0028; // DynamicData* (boneIndex at +0x5C on Single/Multi; 0x14176F174)
inline constexpr size_t kTransformInstanceChildrenOffset = 0x0048;    // TransformInstance* firstChild linked list (verified at 0x14176F348)
inline constexpr size_t kSubsetTransformOriginOffset = 0x00D0;        // float[4] bone origin (verified at 0x14176F896 & 0x14176F9C5)
inline constexpr size_t kSubsetTransformOutBonesOffset = 0x00E8;      // float* outBones (N * 12 floats, 3x4 row-major; 0x14176F980)
inline constexpr size_t kSubsetTransformOutBoneCountOffset = 0x00F0;  // uint32_t outBoneCount (verified at 0x14176F96A)
inline constexpr size_t kSubsetTransformHasOriginOffset = 0x00F6;     // uint8_t hasOrigin flag (verified at 0x14176F864 & 0x14176F9D6)
inline constexpr size_t kSoldierEntityWeaponsCompOffset = 0x0A00; // ClientSoldierWeaponsComponent*
inline constexpr size_t kSoldierEntityAimSimOffset = 0x0A20;   // ClientSoldierAimingSimulation*
inline constexpr size_t kAimSimBaseCenterOffset = 0x0230;      // float[4] true un-offset soldier center (*r8)
inline constexpr size_t kAimSimLocalOffset = 0x0240;           // float[4] local over-the-shoulder offset (right, up, back)
inline constexpr size_t kAimSimFollowPosOffset = 0x0250;       // float[4] base + FollowOffset
inline constexpr size_t kAimSimEye318Offset = 0x0260;          // float[4] soldier->0x318->vtable[0] position
inline constexpr size_t kAimSimPivotOffset = 0x0460;           // float[4] shoulder-shifted 3P pivot (copied to sim_state+0x140)
inline constexpr size_t kCam3pSimStatePivotOffset = 0x0140;    // float[4] pivot in SoldierThirdPersonCameraSimState
inline constexpr size_t kCam3pSimStateYawOffset = 0x0160;      // float yaw rad in SoldierThirdPersonCameraSimState
inline constexpr size_t kCam3pRenderStateYawOffset = 0x0020;   // float yaw rad in SoldierThirdPersonCamera render_state

// ClientSoldierWeaponsComponent / ClientSoldierWeapon / MeshModelManager handle-pool fields
// (verified at 0x140D405F0, 0x140E740E1, 0x140E74218, 0x140E7D8F1, 0x1416F99C4, 0x14170C604, 0x14170CC5F)
inline constexpr size_t kWeaponsCompFlags28Offset = 0x0028;         // bit 0x04 = isFirstPerson
inline constexpr size_t kWeaponsCompListBeginOffset = 0x0BA8;       // ClientSoldierWeapon** begin
inline constexpr size_t kWeaponsCompListEndOffset = 0x0BB0;         // ClientSoldierWeapon** end
inline constexpr size_t kWeaponsCompPredictedWeaponOffset = 0x0C80; // ClientSoldierWeapon* predicted/current (0xC28+0x58; verified at 0x141703E7C -> 0x1401F7D00)
inline constexpr size_t kWeaponsCompActiveSlot3pOffset = 0x0FE0;    // struct* -> +0x08 = uint32_t activeIdx (3P)
inline constexpr size_t kWeaponsCompActiveSlot1pOffset = 0x0FE8;    // struct* -> +0x08 = uint32_t activeIdx (1P)
inline constexpr size_t kWeaponsCompActiveSlotIdxOffset = 0x0008;
inline constexpr size_t kWeaponsCompAnim3pOffset = 0x0FC8;          // ClientAntAnimatableComponent* 3P (index 0; verified at 0x1417041E8 & 0x1416F99C4)
inline constexpr size_t kWeaponsCompAnim1pOffset = 0x0FD0;          // ClientAntAnimatableComponent* 1P (index 1; null on 3P-only Heroes)
inline constexpr size_t kAnimCompInstanceOffset = 0x0128;           // AntAnimatableInstance* (verified at 0x14170CCF8)
inline constexpr size_t kAnimInstSkeletonOffset = 0x0148;           // AnimationSkeleton* (verified at 0x140847700)
inline constexpr size_t kAnimSkelAssetOffset = 0x0008;              // SkeletonAsset* (verified at 0x140847750)
inline constexpr size_t kSkeletonAssetBoneNamesOffset = 0x0020;     // const char** (count at ptr - 4; verified at 0x1447BE3C0)
inline constexpr size_t kSkeletonAssetBoneNameHashesOffset = 0x0028;// const uint32_t* FNV-1 32-bit (count at ptr - 4; 0x140848D57)
inline constexpr size_t kSkeletonAssetHierarchyOffset = 0x0030;     // const int32_t* parent index (verified at 0x140847910)
inline constexpr size_t kSkeletonAssetModelPoseOffset = 0x0040;     // const float* LinearTransform[N] stride 0x40 (verified at 0x1447BE420)
inline constexpr size_t kSkeletonAssetInvModelPoseOffset = 0x0048;  // const float* LinearTransform[N] inverse bind pose (verified at 0x1447BE438)
// MeshModel -> PoseProvider -> SkeletonEntry (exact render skeleton matching MeshModel::boneCount,
// e.g. 248-bone visual skeleton with face/hair bones vs 141-bone gameplay skeleton; verified at
// 0x140FE9D5F, 0x141764CC9..0x141764D06, 0x1417616C0, 0x1408467C2..0x14084683C, 0x140A998EE)
inline constexpr size_t kMeshModelPoseProviderOffset = 0x0018;      // PoseProvider* (0x140FE9D5F & 0x141768810)
inline constexpr size_t kPoseProviderPoseDataOffset = 0x0028;       // PoseData* (0x141764CC9 & 0x14176EEDF)
inline constexpr size_t kPoseDataPoseBufOffset = 0x0040;            // PoseBuffer* (0x141764CDB & 0x14176EEE3)
inline constexpr size_t kPoseBufSkeletonHandleOffset = 0x0024;      // uint32_t SkeletonHandle (>= 2; 0x141764CE4)
inline constexpr size_t kSkeletonMgrPoolOffset = 0x0080;            // Chunked SkeletonEntry pool (0x141764CF7)
inline constexpr size_t kSkeletonEntrySize = 0x00C0;                // 0xC0 bytes per SkeletonEntry (0x141761716)
inline constexpr size_t kSkeletonEntryHierarchyOffset = 0x0008;     // const int32_t* render hierarchy (0x1408467F1)
inline constexpr size_t kSkeletonEntryInvModelPoseOffset = 0x0010;  // const float* LinearTransform[N] inv bind pose (0x1408467F6)
inline constexpr size_t kSkeletonEntryBoneNameHashesOffset = 0x0030;// const uint32_t* FNV-1 bone hashes (0x14084682B)
inline constexpr size_t kSkeletonEntryBoneCountOffset = 0x0064;     // uint32_t render boneCount (0x140846800 & 0x14176EF5D)
inline constexpr size_t kSkeletonEntryAssetPtrOffset = 0x0068;      // Optional SkeletonAsset* on 0x140A998D0 path (0x140A998EE)
inline constexpr size_t kSoldierWeapon3pMeshesBeginOffset = 0x0120; // WeaponMeshEntry[] (stride 0x40, handle +0x28)
inline constexpr size_t kSoldierWeapon3pMeshesEndOffset = 0x0128;
inline constexpr size_t kSoldierWeaponMeshEntrySize = 0x0040;
inline constexpr size_t kSoldierWeaponMeshEntryHandleOffset = 0x0028;
inline constexpr size_t kSoldierWeaponSocketsBeginOffset = 0x0140;  // SocketAttachment[] (stride 0x1B8)
inline constexpr size_t kSoldierWeaponSocketsEndOffset = 0x0148;
inline constexpr size_t kSocketAttachmentSize = 0x01B8;
inline constexpr size_t kSocketSkinnedModelsBeginOffset = 0x00B0;   // {u32 handle, ..., i32 viewMode} (stride 0x10)
inline constexpr size_t kSocketSkinnedModelsEndOffset = 0x00B8;
inline constexpr size_t kSocketRigidModelsBeginOffset = 0x00D0;     // {u32 handle, ..., i32 viewMode} (stride 0x10)
inline constexpr size_t kSocketRigidModelsEndOffset = 0x00D8;
inline constexpr size_t kSocketModelItemSize = 0x0010;
inline constexpr size_t kSocketModelItemVisSlotOffset = 0x0008;     // 0 = active 3P, 1 = secondary 3P, 2 = 1P-only
inline constexpr size_t kSocketFlagsOffset = 0x01B0;                // bit 0x01 = hidden/inactive
inline constexpr size_t kMeshMgrHandlePoolOffset = 0x0090;          // Model pool (mgr+0x10+0x80, slot size 0xB0, Sock+0xB0)
inline constexpr size_t kMeshMgrHandleSlotSize = 0x00B0;
inline constexpr size_t kMeshMgrHandleSlotTypeOffset = 0x003C;      // 0 = Model (0x1390), 1 = CompositeModel (0x13A0), 2 = child MeshModel (0x230)
inline constexpr size_t kMeshMgrHandleSlotEntityOffset = 0x0088;    // Model+0x60 (type 0/1) or child MeshModel* (type 2)
inline constexpr size_t kMeshMgrInstancePoolOffset = 0x05E0;        // MeshInstance pool (mgr+0x560+0x80, slot size 0x80, Wep+0x120 & Sock+0xD0)
inline constexpr size_t kMeshMgrInstanceSlotSize = 0x0080;
inline constexpr size_t kMeshMgrInstanceSlotPtrOffset = 0x0058;     // 0x110-byte MeshInstance* (verified at 0x140E73CA3)
inline constexpr size_t kMeshInstanceAabbMinOffset = 0x0000;        // float[4] live local AABB min in MeshModel::CurTransform space (0x140E6A2EC)
inline constexpr size_t kMeshInstanceAabbMaxOffset = 0x0010;        // float[4] live local AABB max in MeshModel::CurTransform space (0x140E6A2F0)
inline constexpr size_t kMeshInstanceMeshAssetOffset = 0x0020;      // MeshAsset* (Asset + 0x18 = const char* Name; 0x140E684F5 & 0x144746C60)
inline constexpr size_t kMeshInstanceMeshSetOffset = 0x0028;        // MeshSet* (verified at 0x140E69CC1)
inline constexpr size_t kMeshInstanceClothModifierOffset = 0x0030;  // Optional ClothWrapping modifier* (verified at 0x140F58C86 -> 0x140E7ED80)
inline constexpr size_t kClothParamsMeshInstanceOffset = 0x0010;    // Cloth stream params+0x10 = MeshInstance* (0x140F58CC3)
inline constexpr size_t kClothParamsOutStreamOffset = 0x0028;       // Cloth stream params+0x28 = CustomVertexStream* (0x140F58D16)
inline constexpr size_t kClothParamsOutLodOffset = 0x0030;          // Cloth stream params+0x30 = int8_t forced LOD (-1 = none; 0x140F58CDE)
inline constexpr size_t kClothParamsOutFlagOffset = 0x0034;         // Cloth stream params+0x34 = uint32_t cloth velocity flag (2 clears 0x40(%rsp); 0x140F58D4D)
inline constexpr size_t kClothStreamMode0Offset = 0x0074;           // CustomVertexStream+0x74 = uint32_t non-velocity stream mode (0x140F56FBA)
inline constexpr size_t kClothStreamMode1Offset = 0x0078;           // CustomVertexStream+0x78 = uint32_t velocity stream mode (0x140F56FB5)
inline constexpr size_t kClothStreamMaxLodOffset = 0x007C;          // CustomVertexStream+0x7C = uint8_t clothLodCount; LODs >= this use standard GPU skinning (0x140F59456 & 0x1408DEDDF)
inline constexpr size_t kClothModDispatchedOffset = 0x0290;         // uint8_t per-frame dispatch guard in Cloth::getRenderStream (0x140E7EDB9)
inline constexpr size_t kClothModObjPtrPtrOffset = 0x0370;          // ClothObject** in ClothWrapping (0x1408E392E)
inline constexpr size_t kClothModGpuLodDataOffset = 0x0390;         // ClothGpuLodData* in GpuWrappedClothState (0x1408E39BD)
inline constexpr size_t kClothObjModeOffset = 0x0029;               // uint8_t ClothObject mode (0=sim, 1=anchor, 2=hybrid sim+skin; 0x1408E3960 & 0x1408E39F9)
inline constexpr size_t kClothObjHasBonesOffset = 0x002B;           // uint8_t ClothObject skeleton skinning enabled flag (0x1408E395A)
inline constexpr size_t kClothGpuLodFlagsOffset = 0x0090;           // uint8_t ClothGpuLodData flags (bit 0 = skip cloth sim -> EAClothWrappingCS skin-only variant 4|mode; 0x1408ED35C & 0x1408E3AD5)
inline constexpr uint8_t kClothGpuSkipSimFlag = 0x01u;
inline constexpr size_t kClothGpuQueueStride = 0x1010;              // Per-(bit0*3+mode) queue stride in EAClothGPUWrappingRenderer (0x1408E3AF0)
inline constexpr size_t kClothGpuQueueChunksOffset = 0x0018;        // Chunk pointer table (64 entries/chunk, 24 bytes/entry; 0x1408E3B14)
inline constexpr size_t kClothGpuQueueCountOffset = 0x1020;         // uint32_t queued job count (0x1408E3AFF)
inline constexpr size_t kClothGpuJobSize = 0x0018;                  // 24 bytes: +0x00 gpuLodData*, +0x08 outBuf*, +0x10 u32 boneOffset, +0x14 u8 mode (0x1408E3B77)
inline constexpr size_t kClothGpuJobBoneOffset = 0x0010;
inline constexpr size_t kAssetNameOffset = 0x0018;                  // Asset::Name const char* (verified at Asset TypeInfo 0x144746C60)
inline constexpr size_t kMeshInstanceOwnerMeshModelOffset = 0x0080; // Owning MeshModel* (verified at 0x140E6B00F & 0x140E6BE53)
inline constexpr size_t kMeshInstanceDeformerOffset = 0x00A8;       // Optional cloth/blendshape Deformer* (verified at 0x140F5865C & 0x140F589C1)
inline constexpr size_t kMeshInstanceDeformerHandleOffset = 0x00C8; // uint32_t deformer skinning slot handle (verified at 0x140F58A97)
inline constexpr size_t kMeshInstanceIncludeViewOffset = 0x00D0;    // Per-instance includeViewHandle (verified at 0x140F5679D)
inline constexpr size_t kMeshInstanceExcludeViewOffset = 0x00D8;    // Per-instance excludeViewHandle (verified at 0x140F567BD)
inline constexpr size_t kMeshInstanceFlagsE2Offset = 0x00E2;        // uint16_t flags (bit 0x20 = inherit view filter from MeshModel; 0x140F567C6)
inline constexpr uint16_t kMeshInstanceInheritViewFlag = 0x0020u;
inline constexpr size_t kMeshInstanceSubEntryPtrOffset = 0x00F0;    // ModelRenderCache sub_entry* (verified at 0x140F567D6)
inline constexpr size_t kSubEntryVisibleViewsMaskOffset = 0x0150;   // uint64_t per-view visible bitmask (verified at 0x140F567DD & 0x140F5818C)
inline constexpr size_t kMeshSetLod0Offset = 0x0020;                // MeshSetLod* LOD 0..N-1 array (verified at 0x140E69CDD & 0x1408DEE74)
inline constexpr size_t kMeshSetLodCountOffset = 0x0090;            // uint8_t MeshSet::lodCount (verified at 0x140F58C44, 0x140F58DB4 & 0x1408DEE21)
inline constexpr size_t kMeshSetLodAabbMinOffset = 0x0000;          // float[4] bind-pose AABB min (verified at 0x140E69FFA)
inline constexpr size_t kMeshSetLodAabbMaxOffset = 0x0010;          // float[4] bind-pose AABB max (verified at 0x140E69FFE)
inline constexpr size_t kMeshSetLodMeshTypeOffset = 0x006C;         // uint32_t (0=Rigid, 1=Skinned, 2=Composite; 0x140E69CF9)
inline constexpr size_t kMeshSetLodBonePartCountOffset = 0x0096;    // uint16_t bonePartCount (verified at 0x140E69FEE)
inline constexpr size_t kMeshSetLodBonePartIndicesOffset = 0x0098;  // const uint16_t* bonePartIndices (verified at 0x140E6A0BB)
inline constexpr size_t kMeshSetLodBonePartAabbsOffset = 0x00A0;    // const float* {min[4], max[4]} stride 0x20 (0x140E6A0B0 & 0x140E6A1F7)
inline constexpr size_t kMeshModelOwnerModelOffset = 0x0030;        // Owning Model* (verified at 0x140FE5B8B & 0x140E6B026)
inline constexpr size_t kMeshModelParentOffset = 0x0038;            // Parent MeshModel* in Model tree (verified at 0x140FE9DED)
inline constexpr size_t kMeshModelInstancesPtrOffset = 0x0048;      // MeshInstance** array (count at uint32_t*(ptr - 4))
inline constexpr size_t kMeshModelIncludeViewOffset = 0x00A8;       // MeshModel includeViewHandle (verified at 0x140F566EF & 0x140FE9CC1)
inline constexpr size_t kMeshModelExcludeViewOffset = 0x00B0;       // MeshModel excludeViewHandle (verified at 0x140F566E8 & 0x140FE9CD8)
inline constexpr size_t kModelToMrcOffset = 0x02E0;                 // Model + 0x2E0 = ModelRenderCache* (verified at 0x140E7CC20)
inline constexpr size_t kRenderEntityToMrcOffset = 0x0280;          // (Model + 0x60) + 0x280 = Model + 0x2E0 (MRC)

// PostProcessView / ExposureController fields (verified in ctor 0x1415DE940)
inline constexpr size_t kPostProcessViewIndex = 0x0018;  // uint32_t view index (0 = Root0/Left, 1 = Root1/Right)

// ModelRenderCache & MeshModel fields (verified in 0x140F57AD0 draw, 0x140F5BC10 update, 0x140F598B0 skinning)
inline constexpr intptr_t kMrcCullHandleOffset = -0x50;     // uint16_t SpatialCullTree handle (model+0x290; 0xFFFF=none)
inline constexpr intptr_t kMrcBoundingSphereOffset = -0x30; // float[4] bounding sphere (model+0x2B0: cx,cy,cz,r)
inline constexpr intptr_t kMrcWeaponFovOffset = -0x18;      // float weaponFov (model+0x2C8; <0.0002f skips shared fpProjParams)
inline constexpr intptr_t kMrcIsFirstPersonOffset = -0x14;  // uint8_t isFirstPerson (model+0x2CC)
inline constexpr size_t kMrcFlagsOffset = 0x0000;           // uint8_t flags (bit 0x01 rebuilds entries, 0x02 dirty view-filter, 0x04 has view-filter, 0x10 clears caches)
inline constexpr uint8_t kMrcRebuildEntriesFlag = 0x01u;
inline constexpr uint8_t kMrcDirtyViewFilterFlag = 0x02u;
inline constexpr uint8_t kMrcHasViewFilterFlag = 0x04u;
inline constexpr uint8_t kMrcDirtyCacheFlag = 0x10u;
inline constexpr size_t kMrcViewTypeMaskOffset = 0x0004;    // uint32_t bitmask of allowed viewTypes (verified at 0x140F57E35)
inline constexpr size_t kMrcDrawCtxMaskAOffset = 0x0000;    // uint64_t viewsBitmask A (verified at 0x140F57B8F)
inline constexpr size_t kMrcDrawCtxMaskBOffset = 0x0008;    // uint64_t viewsBitmask B (verified at 0x140F57B8B)
inline constexpr size_t kMrcDrawCtxViewStartsOffset = 0x0010; // const uint16_t* per-view start slot (verified at 0x140F57F81)
inline constexpr size_t kMrcDrawCtxViewEndsOffset = 0x0018;   // const uint16_t* per-view end slot (verified at 0x140F57F8E)
inline constexpr size_t kMrcDrawCtxViewDescsOffset = 0x0020;  // const uint8_t* ViewDesc array (stride 0x90; 0x140F57FA8)
inline constexpr size_t kMrcViewDescSize = 0x0090;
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
inline constexpr size_t kMeshModelBoneBufferHandleOffset = 0x01D0; // uint32_t SkinningBufferManager handle (0x140F598EA)
inline constexpr size_t kMeshModelPrevTransformOffset = 0x01E0;  // float[16] previous frame LinearTransform
inline constexpr size_t kSkinningMgrCurTableOffset = 0x0420;     // uint32_t* curFrameOffsetTable (0x14151718B)
inline constexpr size_t kSkinningMgrPrevTableOffset = 0x0428;    // uint32_t* prevFrameOffsetTable (0x1415174F0)
inline constexpr uint32_t kSkinningSlotNotUploaded = 0xFFFFFFFEu; // Unallocated slot sentinel (0x141517196)
inline constexpr size_t kMrcParamsBeginOffset = 0x1080;     // eastl::vector<pair<ShaderParams*, ShaderParams*>> begin
inline constexpr size_t kMrcParamsEndOffset = 0x1088;       // end (stride 0x10; +0x08 = fpProjParams)
inline constexpr size_t kMrcParamsEntrySize = 0x0010;
inline constexpr size_t kMrcParamsFpProjOffset = 0x0008;
inline constexpr float kMrcMinWeaponFovRad = 0.0002f;

// TransformQueryEntity / PropertyField fields (verified at 0x1406D1860 & 0x1401D399A)
inline constexpr size_t kTqePropLinearTfOffset = 0x00A8;     // PropertyField* (LinearTransform output)
inline constexpr size_t kPropFieldListenersOffset = 0x0030;  // PropertyListenerList* (two inline-or-heap 16-byte {obj*, u32 propId} lists)

// EmitterManager / EmitterMesh / EmitterGraph fields (verified at 0x14092EAE9, 0x14092F4BA, 0x140964F30)
inline constexpr size_t kEmitterMgrMeshEmittersBeginOffset = 0x09E0;
inline constexpr size_t kEmitterMgrMeshEmittersEndOffset = 0x09E8;
inline constexpr size_t kEmitterMeshTransformOffset = 0x0020;      // float[16] LinearTransform (pos at +0x50)
inline constexpr size_t kEmitterMeshFlagsOffset = 0x00E8;          // uint8_t flags (bit 0x04 = extra transform)
inline constexpr size_t kEmitterMeshTemplateOffset = 0x0388;       // EmitterTemplate* (+0x00 data, +0x18 MeshSet*)
inline constexpr size_t kEmitterTemplateIsLocalOffset = 0x014B;    // uint8_t local-space flag on EmitterTemplateData
inline constexpr size_t kEmitterTemplateCameraSpaceOffset = 0x014D;// uint8_t camera-space override flag on EmitterTemplateData (0x14092F49C)
inline constexpr size_t kEmitterAabbMinOffset = 0x0060;            // float[4] world AABB min on Emitter*
inline constexpr size_t kEmitterAabbMaxOffset = 0x0070;            // float[4] world AABB max on Emitter*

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
    bool allow_temporal_volumetrics = true;
    bool enable_local_reflections = true;
    bool enable_shadow_culling = true;
    uint32_t resample_mode = offsets::kResampleLanczosSeparable;
    float taa_sharpness = 1.0f;
    float taa_motion_sharpening = 0.75f;
    float taa_responsiveness = 0.55f;
    float taa_antiflicker = 0.35f;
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
