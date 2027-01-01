#include "hooks/camera_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"
#include "hooks/aim_hook.hpp"

#include <MinHook.h>
#include <windows.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sstream>
#include <string_view>
#include <vector>

namespace swbf2vr::hooks {

namespace {

// SWBF2 2017 signature: void RenderView::update(RenderView* rv, const char* debugName, uint32_t mask)
using RenderViewUpdateFn = void (*)(uintptr_t rv, const char* debug_name, uint32_t mask);
// SWBF2 2017 signature: void ModelRenderCache::draw(ModelRenderCache* mrc, DrawContext* ctx)
using ModelRenderCacheDrawFn = void (*)(uintptr_t mrc, uintptr_t draw_ctx);
// SWBF2 2017 signature: void ModelRenderCache::applyViewFilterToMeshModel(ViewFilterCtx* ctx, MeshModel* mm)
using MrcApplyViewFilterFn = void (*)(uintptr_t filter_ctx, uintptr_t mesh_model);
// SWBF2 2017 signature: void ModelRenderCache::uploadSkinningBones(ModelRenderCache* mrc, MeshModelEntry* entry, uint32_t* outOff, uint32_t* outId)
using MrcUploadBonesFn = void (*)(uintptr_t mrc, uintptr_t entry, uint32_t* out_off, uint32_t* out_id);
// SWBF2 2017 signature: void* Cloth::getRenderStream(ClothModifier* clothMod, void* outJob, ClothStreamParams* params)
using ClothGetRenderStreamFn = uintptr_t (*)(uintptr_t cloth_mod, uintptr_t out_job, uintptr_t params);
// SWBF2 2017 signature: void SoldierThirdPersonCamera::computeTransform(ctx, dt, simState, renderState, outTransform, extra)
using Soldier3pCamComputeFn = void (*)(uintptr_t ctx,
                                       float dt,
                                       uintptr_t sim_state,
                                       uintptr_t render_state,
                                       float* out_transform,
                                       uintptr_t extra);
// SWBF2 2017 signature: void SoldierCameraComponent::fillThirdPersonSimState(cameraComp, simState)
using Soldier3pFillSimStateFn = void (*)(uintptr_t camera_comp, uintptr_t sim_state);
// SWBF2 2017 signature: void SpatialCullTree::updateSphere(cullTree, uint16_t handle, const float sphere[4])
using SpatialCullUpdateSphereFn = void (*)(uintptr_t cull_tree, uint16_t handle, const float* sphere4);
// SWBF2 2017 signature: void ClientSoldierWeapon::updateSocketTransforms(weapon, params)
using SoldierWeaponUpdateSocketsFn = void (*)(uintptr_t weapon, uintptr_t params);
// SWBF2 2017 signature: void SocketAttachment::updateChildren(socket, list, visible, is1p, boneTf)
using SocketAttachUpdateChildrenFn = void (*)(uintptr_t socket,
                                              uintptr_t list,
                                              uint8_t visible,
                                              uint8_t is_1p,
                                              const float* bone_tf);
// SWBF2 2017 signature: bool MultiTransform::getBoneTransform(self, boneIdx, outLinearTf) [0x141768AD0]
using MultiTransformGetBoneFn = uint8_t (*)(uintptr_t self, int32_t bone_index, float* out_linear_tf);
// SWBF2 2017 signature: void SubsetTransform::update(self) [0x14176F5D0]
using SubsetTransformUpdateFn = void (*)(uintptr_t self);
// SWBF2 2017 signature: void AntAnimatableInstance::getBoneTransform(inst, boneIdx, outLinearTf, worldSpace) [0x1408477E0]
using AntGetBoneTransformFn = void (*)(uintptr_t anim_inst,
                                       int32_t bone_index,
                                       float* out_linear_tf,
                                       uint8_t world_space);
// SWBF2 2017 signature: void GameAnimatable::updateBoneOutputs(boneOutputs) [0x140D0AA30]
using GameAnimUpdateBoneOutputsFn = void (*)(uintptr_t bone_outputs);
// SWBF2 2017 signature: void GameAnimatable::updateBoundEntity(boundObj, gameAnim, propCtx) [0x140D09880]
using GameAnimUpdateBoundEntityFn = void (*)(uintptr_t bound_obj, uintptr_t game_anim, uintptr_t prop_ctx);
// SWBF2 2017 signature: void TransformQueryEntity::update(updateInfo, self) [0x1406D1860]
using TransformQueryUpdateFn = void (*)(uintptr_t update_info, uintptr_t self);
// SWBF2 2017 signature: void EmitterMesh::build(emitterRenderer, viewJobData) [0x14092EA60]
using EmitterMeshBuildFn = void (*)(uintptr_t emitter_renderer, uintptr_t view_job_data);
// SWBF2 2017 signature: void EmitterGraph::packGpuData(emitterGraph, gpuSlot, dataOffset) [0x140964F30]
using EmitterGraphPackGpuFn = void (*)(uintptr_t emitter_graph, uintptr_t gpu_slot, uint32_t data_offset);

RenderViewUpdateFn g_orig_rv_update = nullptr;
void* g_rv_target = nullptr;
ModelRenderCacheDrawFn g_orig_mrc_draw = nullptr;
void* g_mrc_draw_target = nullptr;
MrcApplyViewFilterFn g_orig_mrc_apply_view_filter = nullptr;
void* g_mrc_apply_view_filter_target = nullptr;
MrcUploadBonesFn g_orig_mrc_upload_bones = nullptr;
void* g_mrc_upload_bones_target = nullptr;
ClothGetRenderStreamFn g_orig_cloth_get_stream = nullptr;
void* g_cloth_stream_target = nullptr;
Soldier3pCamComputeFn g_orig_3p_cam_compute = nullptr;
void* g_3p_cam_target = nullptr;
Soldier3pFillSimStateFn g_orig_3p_fill_sim_state = nullptr;
void* g_3p_fill_sim_target = nullptr;
SoldierWeaponUpdateSocketsFn g_orig_weapon_update_sockets = nullptr;
void* g_weapon_sockets_target = nullptr;
SocketAttachUpdateChildrenFn g_orig_socket_update_children = nullptr;
void* g_socket_children_target = nullptr;
MultiTransformGetBoneFn g_orig_multi_transform_get_bone = nullptr;
void* g_multi_transform_get_bone_target = nullptr;
SubsetTransformUpdateFn g_orig_subset_transform_update = nullptr;
void* g_subset_transform_update_target = nullptr;
AntGetBoneTransformFn g_orig_ant_get_bone_transform = nullptr;
void* g_ant_get_bone_target = nullptr;
GameAnimUpdateBoneOutputsFn g_orig_game_anim_bone_outputs = nullptr;
void* g_game_anim_bone_outputs_target = nullptr;
GameAnimUpdateBoundEntityFn g_orig_game_anim_bound_entity = nullptr;
void* g_game_anim_bound_entity_target = nullptr;
TransformQueryUpdateFn g_orig_transform_query_update = nullptr;
void* g_transform_query_update_target = nullptr;
EmitterMeshBuildFn g_orig_emitter_mesh_build = nullptr;
void* g_emitter_mesh_build_target = nullptr;
EmitterGraphPackGpuFn g_orig_emitter_graph_pack_gpu = nullptr;
void* g_emitter_graph_pack_gpu_target = nullptr;
std::mutex g_emitter_mesh_build_mutex;
std::atomic<uint32_t> g_logged_emitter_mesh_cu_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_emitter_mesh_cu_keys{};
std::atomic<uint32_t> g_logged_emitter_graph_cu_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_emitter_graph_cu_keys{};
std::atomic<bool> g_process_exiting{false};
bool g_installed = false;

std::atomic<uint32_t> g_logged_hero_tqe_cap_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_hero_tqe_cap_keys{};
constexpr size_t kMaxHeroSaberVisualTqes = 4u;
std::array<std::atomic<uintptr_t>, kMaxHeroSaberVisualTqes> g_hero_saber_visual_tqes{};
std::atomic<uint32_t> g_hero_saber_visual_tqe_count{0};
std::atomic<uint64_t> g_hero_saber_graph_cache_gen{0};
struct HeroSaberEmitterGraphCacheEntry {
    uintptr_t emitter = 0;
    float local_off[3]{};  // EmitterGraph pos - Wep_Root pos expressed in stamp.wep_rows local frame
    bool has_local_off = false;
    uint64_t last_seen_ms = 0;
};
std::array<HeroSaberEmitterGraphCacheEntry, 4> g_hero_saber_graph_cache{};
uint64_t g_hero_saber_graph_cache_seen_gen = 0ull;
struct HeroSaberEmitterMeshRotEntry {
    uintptr_t emitter = 0;
    float local_rot[9]{};  // R_emitter * R_wep^T (constant rigid rotation of EmitterMesh in Wep_Root space)
    bool has_local_rot = false;
    uint64_t last_seen_ms = 0;
};
std::array<HeroSaberEmitterMeshRotEntry, 4> g_hero_saber_mesh_rot_cache{};
uint64_t g_hero_saber_mesh_rot_seen_gen = 0ull;
thread_local uintptr_t tl_cur_transform_query_entity = 0;

constexpr size_t kMaxHero3pWeaponMrcs = 16u;
constexpr size_t kMaxLocal3pWeapons = 8u;
std::array<std::atomic<uintptr_t>, kMaxHero3pWeaponMrcs> g_hero_3p_mrcs{};
std::array<std::atomic<uintptr_t>, kMaxHero3pWeaponMrcs> g_hero_3p_mesh_filters{};
std::array<std::atomic<uintptr_t>, kMaxHero3pWeaponMrcs> g_hero_3p_mesh_insts{};
std::array<std::atomic<uint8_t>, kMaxHero3pWeaponMrcs> g_hero_3p_body_only_flags{};
std::atomic<uint32_t> g_hero_3p_mrc_count{0};
std::atomic<bool> g_hero_3p_mrc_watch_active{false};
std::atomic<bool> g_hero_3p_using_body_fallback{false};
std::atomic<uintptr_t> g_local_3p_char_mrc{0};
std::atomic<uintptr_t> g_local_3p_char_body_mm{0};
std::atomic<uintptr_t> g_local_3p_pose_provider{0};
std::atomic<uintptr_t> g_local_3p_extra_saber_pose_prov{0};  // Equality tag only (never dereferenced!) for unparented saber child VFX/lights
std::atomic<uintptr_t> g_local_3p_catchup_saber_pose_prov{0};  // Separate equality tag for render-time catch-up saber blade/VFX children (never triggers full world_delta)
std::atomic<uintptr_t> g_local_3p_catchup_saber_mrc{0};  // Equality tag only (never dereferenced!) for accepted stale-sphere catch-up saber MRC
std::atomic<uintptr_t> g_local_3p_anim_inst{0};
std::atomic<uintptr_t> g_local_3p_weapon{0};
std::array<std::atomic<uintptr_t>, kMaxLocal3pWeapons> g_local_3p_weapons{};
std::atomic<uint32_t> g_local_3p_weapon_count{0};
std::atomic<uint64_t> g_local_3p_weapon_ms{0};
std::atomic<float> g_hero_3p_hand_orig_x{0.0f};
std::atomic<float> g_hero_3p_hand_orig_y{0.0f};
std::atomic<float> g_hero_3p_hand_orig_z{0.0f};
std::atomic<uint64_t> g_hero_saber_stamp_ms{0};
std::atomic<float> g_hero_saber_stamp_x{0.0f};
std::atomic<float> g_hero_saber_stamp_y{0.0f};
std::atomic<float> g_hero_saber_stamp_z{0.0f};
std::atomic<uint64_t> g_hero_3p_hero_bone_attach_hits{0};  // Per-Hero counter (reset on spawn) gating unparented draw-time saber fallback
std::atomic<uintptr_t> g_logged_3p_weapon_empty_ptr{0};
std::atomic<uint64_t> g_logged_3p_capture_sig{0};
std::atomic<uint32_t> g_logged_tm_bone_count{0};
std::array<std::atomic<uint64_t>, 12> g_logged_tm_bone_keys{};
std::atomic<uint32_t> g_logged_subset_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_subset_keys{};
std::atomic<uint32_t> g_logged_anim_bone_count{0};
std::array<std::atomic<uint64_t>, 12> g_logged_anim_bone_keys{};
std::atomic<uint32_t> g_logged_unparented_saber_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_unparented_saber_keys{};
std::atomic<uint32_t> g_logged_saber_catchup_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_saber_catchup_keys{};
std::atomic<uint32_t> g_logged_saber_catchup_patched_count{0};
std::array<std::atomic<uint64_t>, 8> g_logged_saber_catchup_patched_keys{};
std::atomic<uint32_t> g_logged_local_char_entries_sig{0};
std::atomic<uint64_t> g_hero_saber_stamp_seq{0};

int64_t qpc_freq_hz() {
    static const int64_t freq = []() {
        LARGE_INTEGER li{};
        return (QueryPerformanceFrequency(&li) && li.QuadPart > 0) ? li.QuadPart : 10000000ll;
    }();
    return freq;
}

int64_t qpc_now_ticks() {
    LARGE_INTEGER li{};
    return QueryPerformanceCounter(&li) ? li.QuadPart : 0ll;
}
std::atomic<uint64_t> g_hero_3p_weapon_mesh_hits{0};
std::atomic<uint64_t> g_hero_3p_socket_hits{0};
std::atomic<uint64_t> g_hero_3p_bone_attach_hits{0};
std::atomic<uint64_t> g_hero_3p_weapon_unexclude_hits{0};
std::atomic<uint64_t> g_hero_3p_arm_reveal_hits{0};
std::atomic<bool> g_logged_hero_3p_wpn_draw_once{false};
std::atomic<bool> g_logged_hero_3p_socket_once{false};
std::atomic<bool> g_logged_hero_3p_cull_once{false};
std::atomic<bool> g_logged_hero_3p_unexclude_once{false};
std::atomic<uintptr_t> g_logged_hero_arm_body_mm{0};
std::atomic<uintptr_t> g_logged_hero_arm_fail_mm{0};
std::atomic<uintptr_t> g_logged_hero_body_filter_mm{0};
std::atomic<uintptr_t> g_logged_hero_cloth_suppress_inst{0};
thread_local bool tl_in_local_3p_weapon_sockets = false;
thread_local bool tl_in_hero_anim_bone_output = false;

constexpr size_t kMaxHeroBodyBones = 1024u;
constexpr size_t kMaxHeroBodyInsts = 16u;
constexpr size_t kMaxHeroBoneOverrides = 8u;

struct HeroArmSkeletonState {
    bool valid = false;
    bool has_upper_arm = false;
    uintptr_t mrc = 0;
    uintptr_t body_mm = 0;
    uintptr_t skel_asset = 0;
    uint32_t render_skel_handle = 0u;
    uint32_t body_bone_count = 0u;
    uint32_t upper_arm_idx = 0xFFFFFFFFu;
    uint32_t forearm_idx = 0xFFFFFFFFu;
    uint32_t hand_idx = 0xFFFFFFFFu;
    uint32_t hand_index_idx = 0xFFFFFFFFu;
    uint32_t hand_middle_idx = 0xFFFFFFFFu;
    uint32_t hand_pinky_idx = 0xFFFFFFFFu;
    uint32_t hand_thumb_idx = 0xFFFFFFFFu;
    uint32_t hips_idx = 0xFFFFFFFFu;
    uint32_t gp_bone_count = 0u;
    uint32_t gp_forearm_idx = 0xFFFFFFFFu;
    uint32_t gp_hand_idx = 0xFFFFFFFFu;
    uint32_t gp_index_idx = 0xFFFFFFFFu;
    uint32_t gp_middle_idx = 0xFFFFFFFFu;
    uint32_t gp_pinky_idx = 0xFFFFFFFFu;
    uint32_t gp_thumb_idx = 0xFFFFFFFFu;
    uint32_t gp_hips_idx = 0xFFFFFFFFu;
    uint32_t upper_kept_count = 0u;
    uint32_t fore_kept_count = 0u;
    uint32_t hand_kept_count = 0u;
    uint32_t kept_count = 0u;
    bool use_left_arm = false;
    float upper_arm_len = 0.0f;
    float shoulder_bind_pos[3]{};
    float elbow_bind_pos[3]{};
    float hand_bind_pos[3]{};
    float index_bind_pos[3]{};
    float middle_bind_pos[3]{};
    float pinky_bind_pos[3]{};
    float thumb_bind_pos[3]{};
    float hips_bind_pos[3]{};
    std::array<uint8_t, kMaxHeroBodyBones> keep_mask{};
    // Per-render-bone HeroAttachBoneClass (0=Unknown, 1=WeaponOrHand, 2=ExcludedBody) for
    // TransformInstance::getParentBoneTransform lightsaber/melee child attachment tracking.
    std::array<uint8_t, kMaxHeroBodyBones> weapon_attach_mask{};
    // Precomputed per-gameplay-bone HeroAttachBoneClass for O(1) AntAnimatableInstance lookup (0 syscalls).
    std::array<uint8_t, kMaxHeroBodyBones> gp_weapon_attach_mask{};
    bool has_gp_attach_mask = false;
    // Cached arm/body MeshInstance* pointers on body_mm (excludes Head/Hair/Helmet MeshInstances).
    std::array<uintptr_t, kMaxHeroBodyInsts> arm_insts{};
    size_t arm_inst_count = 0u;
};

std::mutex g_hero_arm_mutex;
HeroArmSkeletonState g_hero_arm_state{};
std::atomic<bool> g_hero_arm_valid_atomic{false};
std::atomic<uintptr_t> g_local_3p_skel_asset{0};

struct HeroViewUnexcludeScope {
    bool active = false;
    uintptr_t mrc = 0;
    std::array<uintptr_t, 16> weapon_mms{};
    size_t count = 0;
    // Optional selective body arm/hand MeshInstance un-exclude (Head/Hair/Cape stay camera-culled).
    uintptr_t body_mm = 0;
    std::array<uintptr_t, kMaxHeroBodyInsts> body_arm_insts{};
    size_t body_arm_inst_count = 0;
    uint64_t main_eye_view_bits = 0ull;
};
thread_local HeroViewUnexcludeScope tl_hero_view_unexclude{};

struct HeroBoneOverrideItem {
    uintptr_t entry = 0;
    uintptr_t mm = 0;
    const float* bones = nullptr;
    uint32_t bone_count = 0;
    bool is_body = false;
    uint32_t call_index = 0;
};

struct HeroArmBoneUploadScope {
    bool active = false;
    uintptr_t mrc = 0;
    uint64_t frame_gen = 0;
    uintptr_t view_descs_base = 0;
    uintptr_t view_descs_end = 0;
    bool first_view_is_main = true;
    bool cur_view_is_main = false;
    std::array<HeroBoneOverrideItem, kMaxHeroBoneOverrides> items{};
    size_t item_count = 0;
};
thread_local HeroArmBoneUploadScope tl_hero_arm_upload{};
thread_local std::vector<float> tl_hero_arm_bone_scratch;

struct HeroArmSkinningUploadCacheEntry {
    uintptr_t mm = 0;
    uint64_t frame_gen = 0;
    uintptr_t cur_table_ptr = 0;
    uint32_t cur_off = 0xFFFFFFFFu;
    uint32_t cur_prev_off = 0xFFFFFFFFu;
};
std::array<HeroArmSkinningUploadCacheEntry, kMaxHeroBoneOverrides> g_hero_bone_upload_cache{};
std::atomic<uint64_t> g_hero_3p_frame_gen{0};
std::atomic<bool> g_logged_hero_arm_upload_once{false};
std::atomic<bool> g_logged_hero_wpn_upload_once{false};

struct ThirdPersonShoulderSnapshot {
    bool valid = false;
    uint64_t tick_ms = 0;
    float shift_x = 0.0f;
    float shift_z = 0.0f;
    float sim_yaw = 0.0f;
};
std::mutex g_3p_shoulder_mutex;
ThirdPersonShoulderSnapshot g_3p_shoulder{};
std::atomic<uint64_t> g_3p_shoulder_calls{0};
std::atomic<bool> g_logged_3p_shoulder_once{false};

std::mutex g_provider_mutex;
CameraPoseProvider g_provider;
std::atomic<bool> g_override_active{false};
std::atomic<bool> g_force_1p_heroes{true};
std::atomic<float> g_hero_1p_fwd_m{0.13f};
std::atomic<float> g_hero_1p_up_m{0.02f};
std::atomic<uint64_t> g_hero_1p_hits{0};
std::atomic<uint64_t> g_hero_1p_raw_calls{0};
std::atomic<uint64_t> g_hero_1p_active_ms{0};
std::atomic<bool> g_logged_hero_1p_once{false};
std::atomic<bool> g_logged_hero_1p_seen_once{false};
std::atomic<bool> g_logged_hero_1p_skip_once{false};
std::atomic<bool> g_logged_hero_near_clip{false};
std::atomic<uint64_t> g_obs_cam_ms{0};
std::atomic<float> g_obs_cam_x{0.0f};
std::atomic<float> g_obs_cam_y{0.0f};
std::atomic<float> g_obs_cam_z{0.0f};
std::atomic<uint64_t> g_total_calls{0};
std::atomic<uint64_t> g_main_hits{0};
std::atomic<uint64_t> g_eye0_hits{0};
std::atomic<uint64_t> g_eye1_hits{0};
std::atomic<uint64_t> g_asym_frustum_fixes{0};
std::atomic<bool> g_logged_asym_frustum{false};
std::atomic<uint64_t> g_fp_proj_fixes{0};
std::atomic<uint64_t> g_fp_cache_invalidations{0};
std::atomic<uint64_t> g_fp_mesh_transforms{0};
std::atomic<uint64_t> g_fp_non_weapon_skipped{0};
std::atomic<bool> g_logged_fp_proj_fix{false};
std::atomic<bool> g_logged_mrc_fp_fix{false};
std::atomic<bool> g_logged_mrc_cache_inv{false};
std::atomic<bool> g_logged_mrc_mesh_6dof{false};
std::atomic<bool> g_logged_mrc_non_wpn_skip{false};
std::atomic<const char*> g_cached_fp_debug_name{nullptr};

// Serializes in-place 1P MeshModel mutation across Frostbite's parallel render worker pool
// (0x1410BF751: lock xadd +0x10). >99.5% of world meshes return on is_fp == 0 before locking.
std::mutex g_mrc_1p_draw_mutex;

struct FpMeshDeltaState {
    bool active = false;
    float world_delta[16]{};
    float prev_world_delta[16]{};
    float anchor_base_pos[3]{};
};

std::mutex g_fp_mesh_mutex;
FpMeshDeltaState g_fp_mesh_state{};
std::atomic<bool> g_fp_mesh_active_atomic{false};
std::atomic<uint32_t> g_fp_mesh_restore_countdown{0};

constexpr size_t kHeroSaberStampRingSize = 12u;
std::array<HeroSaberStampRecord, kHeroSaberStampRingSize> g_hero_saber_stamp_ring{};
size_t g_hero_saber_stamp_cursor = 0u;

void clear_hero_saber_stamp_ring_locked() {
    for (auto& rec : g_hero_saber_stamp_ring) {
        rec = HeroSaberStampRecord{};
    }
    g_hero_saber_stamp_cursor = 0u;
    g_hero_saber_graph_cache_gen.fetch_add(1ull, std::memory_order_release);
}

void clear_hero_saber_stamp_ring() {
    g_hero_saber_stamp_ms.store(0ull, std::memory_order_release);
    g_local_3p_catchup_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_mrc.store(0, std::memory_order_release);
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    clear_hero_saber_stamp_ring_locked();
}

void reset_hero_saber_visual_tqes() {
    g_hero_saber_visual_tqe_count.store(0u, std::memory_order_release);
    for (auto& t : g_hero_saber_visual_tqes) {
        t.store(0u, std::memory_order_relaxed);
    }
}

void record_hero_saber_visual_tqe(uintptr_t tqe) {
    if (tqe == 0u) {
        return;
    }
    const uint32_t cur = std::min<uint32_t>(
        g_hero_saber_visual_tqe_count.load(std::memory_order_acquire),
        static_cast<uint32_t>(kMaxHeroSaberVisualTqes));
    for (uint32_t i = 0; i < cur; ++i) {
        if (g_hero_saber_visual_tqes[i].load(std::memory_order_relaxed) == tqe) {
            return;
        }
    }
    for (size_t i = 0; i < kMaxHeroSaberVisualTqes; ++i) {
        uintptr_t expected = 0u;
        if (g_hero_saber_visual_tqes[i].compare_exchange_strong(expected, tqe, std::memory_order_acq_rel)) {
            g_hero_saber_visual_tqe_count.fetch_add(1u, std::memory_order_release);
            return;
        }
        if (expected == tqe) {
            return;
        }
    }
}

bool is_hero_saber_visual_tqe_allowed(uintptr_t tqe) {
    // Reject non-TQE callers (e.g. DiceSoundEntity audio hum queries with tl_cur_transform_query_entity == 0)
    // so audio queries never pollute the visual lightsaber stamp ring.
    if (tqe == 0u) {
        return false;
    }
    const uint32_t cnt = g_hero_saber_visual_tqe_count.load(std::memory_order_acquire);
    if (cnt == 0u) {
        return true;  // Fallback if a Hero's visual TQE does not route via ClientSimpleStateWriteEntity.
    }
    const uint32_t lim = std::min<uint32_t>(cnt, static_cast<uint32_t>(kMaxHeroSaberVisualTqes));
    for (uint32_t i = 0; i < lim; ++i) {
        if (g_hero_saber_visual_tqes[i].load(std::memory_order_acquire) == tqe) {
            return true;
        }
    }
    return false;
}

math::Quat rows_to_quat_orthonormal(const float rows[9]) {
    // Row-vector convention: rows[0..2] = rotate(q, +X), rows[3..5] = rotate(q, +Y), rows[6..8] = rotate(q, +Z).
    // Column-vector matrix M has M_ij = rows[j*3 + i].
    const float m00 = rows[0], m10 = rows[1], m20 = rows[2];
    const float m01 = rows[3], m11 = rows[4], m21 = rows[5];
    const float m02 = rows[6], m12 = rows[7], m22 = rows[8];
    const float tr = m00 + m11 + m22;
    math::Quat q{};
    if (tr > 0.0f) {
        const float s = std::sqrt(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(std::max(1e-8f, 1.0f + m00 - m11 - m22)) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const float s = std::sqrt(std::max(1e-8f, 1.0f + m11 - m00 - m22)) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        const float s = std::sqrt(std::max(1e-8f, 1.0f + m22 - m00 - m11)) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return math::normalize(q);
}

void quat_to_rows_orthonormal(const math::Quat& q_in, float out_rows[9]) {
    const math::Quat q = math::normalize(q_in);
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    out_rows[0] = 1.0f - 2.0f * (yy + zz);
    out_rows[1] = 2.0f * (xy + wz);
    out_rows[2] = 2.0f * (xz - wy);
    out_rows[3] = 2.0f * (xy - wz);
    out_rows[4] = 1.0f - 2.0f * (xx + zz);
    out_rows[5] = 2.0f * (yz + wx);
    out_rows[6] = 2.0f * (xz + wy);
    out_rows[7] = 2.0f * (yz - wx);
    out_rows[8] = 1.0f - 2.0f * (xx + yy);
}

math::Quat slerp_quat(const math::Quat& qa_in, const math::Quat& qb_in, float alpha) {
    const float t = std::clamp(alpha, 0.0f, 1.0f);
    math::Quat qa = math::normalize(qa_in);
    math::Quat qb = math::normalize(qb_in);
    float dot = qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w;
    if (dot < 0.0f) {
        qb.x = -qb.x;
        qb.y = -qb.y;
        qb.z = -qb.z;
        qb.w = -qb.w;
        dot = -dot;
    }
    if (dot > 0.9995f) {
        return math::normalize({
            qa.x + t * (qb.x - qa.x),
            qa.y + t * (qb.y - qa.y),
            qa.z + t * (qb.z - qa.z),
            qa.w + t * (qb.w - qa.w),
        });
    }
    const float theta = std::acos(std::clamp(dot, -1.0f, 1.0f));
    const float inv_sin = 1.0f / std::sin(theta);
    const float wa = std::sin((1.0f - t) * theta) * inv_sin;
    const float wb = std::sin(t * theta) * inv_sin;
    return math::normalize({
        wa * qa.x + wb * qb.x,
        wa * qa.y + wb * qb.y,
        wa * qa.z + wb * qb.z,
        wa * qa.w + wb * qb.w,
    });
}

void slerp_rows_orthonormal(const float a[9], const float b[9], float alpha, float out_rows[9]) {
    if (alpha <= 1e-5f) {
        std::memcpy(out_rows, a, sizeof(float) * 9u);
        return;
    }
    if (alpha >= 1.0f - 1e-5f) {
        std::memcpy(out_rows, b, sizeof(float) * 9u);
        return;
    }
    quat_to_rows_orthonormal(slerp_quat(rows_to_quat_orthonormal(a), rows_to_quat_orthonormal(b), alpha), out_rows);
}

void quat_to_rotvec(const math::Quat& q_in, float out_w[3]) {
    math::Quat q = math::normalize(q_in);
    if (q.w < 0.0f) {
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
        q.w = -q.w;
    }
    const float vlen = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vlen < 1e-6f) {
        out_w[0] = out_w[1] = out_w[2] = 0.0f;
        return;
    }
    const float angle = 2.0f * std::atan2(vlen, std::clamp(q.w, 0.0f, 1.0f));
    const float s = angle / vlen;
    out_w[0] = q.x * s;
    out_w[1] = q.y * s;
    out_w[2] = q.z * s;
}

bool extract_normalized_wep_rows(const float wep_tf[16], float out_rows[9]) {
    if (!wep_tf || !out_rows) {
        return false;
    }
    for (int r = 0; r < 3; ++r) {
        const float x = wep_tf[r * 4 + 0];
        const float y = wep_tf[r * 4 + 1];
        const float z = wep_tf[r * 4 + 2];
        const float len = std::sqrt(x * x + y * y + z * z);
        if (!std::isfinite(len) || len < 0.05f || len > 20.0f) {
            return false;
        }
        const float inv = 1.0f / len;
        out_rows[r * 3 + 0] = x * inv;
        out_rows[r * 3 + 1] = y * inv;
        out_rows[r * 3 + 2] = z * inv;
    }
    return true;
}

void record_hero_saber_stamp(uint64_t now_ms,
                             const float orig_hand_pos[3],
                             const float wep_world_pos[3],
                             const float hand_dst_pos[3],
                             const float hand_vr_rows[9],
                             const float wep_tf[16] = nullptr,
                             float elapsed_s = 0.0f,
                             float lead_s = 0.0f,
                             bool from_90hz_pump = false) {
    if (!wep_world_pos || !hand_dst_pos || !hand_vr_rows) {
        return;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(wep_world_pos[i]) || !std::isfinite(hand_dst_pos[i])) {
            return;
        }
    }
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(hand_vr_rows[i])) {
            return;
        }
    }
    const bool have_orig_hand = orig_hand_pos != nullptr &&
                                std::isfinite(orig_hand_pos[0]) &&
                                std::isfinite(orig_hand_pos[1]) &&
                                std::isfinite(orig_hand_pos[2]);
    float wep_rows[9]{};
    const bool have_wep_rows = extract_normalized_wep_rows(wep_tf, wep_rows);
    const uint64_t seq = g_hero_saber_stamp_seq.fetch_add(1ull, std::memory_order_relaxed) + 1ull;
    const int64_t now_qpc = qpc_now_ticks();
    const uint32_t tid = static_cast<uint32_t>(GetCurrentThreadId());
    {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        // Deduplicate ONLY exact same-tick burst queries (<=4ms, <=0.1mm, <=0.08deg) so slow hand
        // drift while standing never hits a 5mm/1.3deg deadzone (which would cause blade-tip jitter).
        for (auto& rec : g_hero_saber_stamp_ring) {
            if (!rec.valid || now_ms < rec.tick_ms || (now_ms - rec.tick_ms) > 4ull) {
                continue;
            }
            if (rec.has_orig_hand_pos != have_orig_hand) {
                continue;
            }
            if (have_orig_hand) {
                const float ox = rec.orig_hand_pos[0] - orig_hand_pos[0];
                const float oy = rec.orig_hand_pos[1] - orig_hand_pos[1];
                const float oz = rec.orig_hand_pos[2] - orig_hand_pos[2];
                if ((ox * ox + oy * oy + oz * oz) > 1e-8f) {
                    continue;
                }
            }
            const float wx = rec.wep_world_pos[0] - wep_world_pos[0];
            const float wy = rec.wep_world_pos[1] - wep_world_pos[1];
            const float wz = rec.wep_world_pos[2] - wep_world_pos[2];
            const float hx = rec.hand_dst_pos[0] - hand_dst_pos[0];
            const float hy = rec.hand_dst_pos[1] - hand_dst_pos[1];
            const float hz = rec.hand_dst_pos[2] - hand_dst_pos[2];
            if ((wx * wx + wy * wy + wz * wz) <= 1e-8f &&
                (hx * hx + hy * hy + hz * hz) <= 1e-8f) {
                const float tr =
                    (rec.hand_vr_rows[0] * hand_vr_rows[0] + rec.hand_vr_rows[1] * hand_vr_rows[1] + rec.hand_vr_rows[2] * hand_vr_rows[2]) +
                    (rec.hand_vr_rows[3] * hand_vr_rows[3] + rec.hand_vr_rows[4] * hand_vr_rows[4] + rec.hand_vr_rows[5] * hand_vr_rows[5]) +
                    (rec.hand_vr_rows[6] * hand_vr_rows[6] + rec.hand_vr_rows[7] * hand_vr_rows[7] + rec.hand_vr_rows[8] * hand_vr_rows[8]);
                if (tr >= 2.999999f) {
                    rec.tick_ms = now_ms;
                    rec.seq = seq;
                    rec.stamp_qpc = now_qpc;
                    rec.from_90hz_pump = from_90hz_pump;
                    rec.elapsed_s = elapsed_s;
                    rec.lead_s = lead_s;
                    rec.stamp_tid = tid;
                    std::memcpy(rec.wep_world_pos, wep_world_pos, sizeof(rec.wep_world_pos));
                    std::memcpy(rec.hand_dst_pos, hand_dst_pos, sizeof(rec.hand_dst_pos));
                    std::memcpy(rec.hand_vr_rows, hand_vr_rows, sizeof(rec.hand_vr_rows));
                    if (have_wep_rows) {
                        rec.has_wep_rows = true;
                        std::memcpy(rec.wep_rows, wep_rows, sizeof(rec.wep_rows));
                    }
                    g_hero_saber_stamp_x.store(wep_world_pos[0], std::memory_order_relaxed);
                    g_hero_saber_stamp_y.store(wep_world_pos[1], std::memory_order_relaxed);
                    g_hero_saber_stamp_z.store(wep_world_pos[2], std::memory_order_relaxed);
                    g_hero_saber_stamp_ms.store(now_ms, std::memory_order_release);
                    return;
                }
            }
        }
        HeroSaberStampRecord& slot = g_hero_saber_stamp_ring[g_hero_saber_stamp_cursor];
        slot.valid = true;
        slot.has_orig_hand_pos = have_orig_hand;
        slot.has_wep_rows = have_wep_rows;
        slot.from_90hz_pump = from_90hz_pump;
        slot.tick_ms = now_ms;
        slot.seq = seq;
        slot.stamp_qpc = now_qpc;
        slot.elapsed_s = elapsed_s;
        slot.lead_s = lead_s;
        slot.stamp_tid = tid;
        if (have_orig_hand) {
            std::memcpy(slot.orig_hand_pos, orig_hand_pos, sizeof(slot.orig_hand_pos));
        } else {
            slot.orig_hand_pos[0] = slot.orig_hand_pos[1] = slot.orig_hand_pos[2] = 0.0f;
        }
        std::memcpy(slot.wep_world_pos, wep_world_pos, sizeof(slot.wep_world_pos));
        if (have_wep_rows) {
            std::memcpy(slot.wep_rows, wep_rows, sizeof(slot.wep_rows));
        } else {
            std::memset(slot.wep_rows, 0, sizeof(slot.wep_rows));
        }
        std::memcpy(slot.hand_dst_pos, hand_dst_pos, sizeof(slot.hand_dst_pos));
        std::memcpy(slot.hand_vr_rows, hand_vr_rows, sizeof(slot.hand_vr_rows));
        g_hero_saber_stamp_cursor = (g_hero_saber_stamp_cursor + 1u) % kHeroSaberStampRingSize;
    }
    g_hero_saber_stamp_x.store(wep_world_pos[0], std::memory_order_relaxed);
    g_hero_saber_stamp_y.store(wep_world_pos[1], std::memory_order_relaxed);
    g_hero_saber_stamp_z.store(wep_world_pos[2], std::memory_order_relaxed);
    g_hero_saber_stamp_ms.store(now_ms, std::memory_order_release);
}

struct Hero3pMeshDeltaState {
    bool active = false;
    uint64_t tick_ms = 0;
    float world_delta[16]{};
    float prev_world_delta[16]{};
    float anchor_base_pos[3]{};
    float anchor_fwd[3]{};
    float anchor_up[3]{};
    float anchor_right_h[3]{};
    float anchor_back_h[3]{};
    float head_shift_world[3]{};
    float orig_weapon_pos[3]{};
    float prev_orig_weapon_pos[3]{};
    float target_hand_pos[3]{};
    float aabb_size[3]{};
    uint32_t wpn_pivot_src = 0u;  // 0=fallback_sph, 1=inst_aabb, 2=lod_bone_parts, 3=lod_static_aabb, 4=mesh_tf
    uint32_t lod_part_cnt = 0u;
    uint32_t lod_first_bone = 0xFFFFu;
    bool has_prev_frame = false;
    bool has_prev_orig_hand_basis = false;
    bool fist_align_active = false;
    bool has_vr_hand_rows = false;
    bool has_orig_hips_pos = false;
    bool left_handed = false;
    float prev_base_tf[16]{};
    float prev_orig_hand_basis[9]{};
    float vr_hand_rows[9]{};
    float orig_hips_pos[3]{};
    float fist_thumb_up_dot = 0.0f;
    int64_t qpc_ticks = 0ll;
    float frame_dt_s = 0.0111f;
    float cam_vel[3]{};
    math::FirstPersonWeaponDelta prev_delta{};
    float prev_world_scale = 1.0f;
};

Hero3pMeshDeltaState g_hero_3p_mesh_state{};
std::atomic<bool> g_hero_3p_mesh_active_atomic{false};
std::atomic<uint32_t> g_hero_3p_mesh_restore_countdown{0};

bool is_user_ptr(uintptr_t p) {
    return p >= 0x10000ull && p < 0x000F000000000000ull;
}

struct Hero3pTarget {
    uintptr_t mrc = 0;
    uintptr_t filter_mesh_model = 0;  // 0 = all entries in MRC; non-zero = only this exact MeshModel*
    uintptr_t mesh_inst = 0;          // 0x110-byte MeshInstance* (holds live local AABB at +0x00/+0x10)
    bool is_body_only = false;        // true = Hero 3P body MRC fallback (melee/lightsaber/Force Heroes)
};

struct Hero3pResolveDiag {
    uintptr_t last_inst = 0;
    uintptr_t last_mesh_model = 0;
    uintptr_t last_owner_model = 0;
    uint32_t last_slot_type = 0xFFFFFFFFu;
    uint32_t last_handle = 0u;
};

// Resolves a MeshInstance handle (ClientSoldierWeapon +0x120, SocketAttachment +0xD0)
// via MeshModelManager + 0x5E0 (0x80-byte chunked pool, verified in 0x140E7BB00 & 0x1408DFED0)
// -> slot + 0x58 (0x110-byte MeshInstance*) -> +0x80 (exact MeshModel*) -> +0x30 (Model*) + 0x2E0 (MRC).
Hero3pTarget resolve_mesh_instance_handle_to_target(uint32_t handle, Hero3pResolveDiag* diag = nullptr) {
    Hero3pTarget out{};
    if (diag) {
        diag->last_handle = handle;
    }
    uint32_t bucket = 0u;
    uint32_t local_idx = 0u;
    if (!math::compute_frostbite_handle_pool_slot(handle, bucket, local_idx)) {
        return out;
    }
    const uintptr_t mgr_global = engine::symbols().mesh_model_manager_ptr;
    if (mgr_global == 0) {
        return out;
    }
    uintptr_t mgr = 0;
    if (!mem::safe_read(mgr_global, &mgr, sizeof(mgr)) || !is_user_ptr(mgr)) {
        return out;
    }
    const uintptr_t pool = mgr + engine::offsets::kMeshMgrInstancePoolOffset;
    uintptr_t bucket_ptr = 0;
    if (!mem::safe_read(pool + 8ull + static_cast<uintptr_t>(bucket) * 8ull, &bucket_ptr, sizeof(bucket_ptr)) ||
        !is_user_ptr(bucket_ptr)) {
        return out;
    }
    const uintptr_t slot = bucket_ptr + static_cast<uintptr_t>(local_idx) * engine::offsets::kMeshMgrInstanceSlotSize;
    uintptr_t mesh_inst = 0;
    if (!mem::safe_read(slot + engine::offsets::kMeshMgrInstanceSlotPtrOffset, &mesh_inst, sizeof(mesh_inst)) ||
        !is_user_ptr(mesh_inst)) {
        return out;
    }
    if (diag) {
        diag->last_inst = mesh_inst;
    }
    uintptr_t mesh_model = 0;
    if (!mem::safe_read(mesh_inst + engine::offsets::kMeshInstanceOwnerMeshModelOffset, &mesh_model, sizeof(mesh_model)) ||
        !is_user_ptr(mesh_model)) {
        return out;
    }
    if (diag) {
        diag->last_mesh_model = mesh_model;
    }
    uintptr_t owner_model = 0;
    if (!mem::safe_read(mesh_model + engine::offsets::kMeshModelOwnerModelOffset, &owner_model, sizeof(owner_model)) ||
        !is_user_ptr(owner_model)) {
        return out;
    }
    if (diag) {
        diag->last_owner_model = owner_model;
    }
    const uintptr_t mrc = owner_model + engine::offsets::kModelToMrcOffset;
    if (!is_user_ptr(mrc)) {
        return out;
    }
    out.mrc = mrc;
    out.filter_mesh_model = mesh_model;
    out.mesh_inst = mesh_inst;
    return out;
}

// Resolves a Model / child MeshModel handle (SocketAttachment +0xB0, calling 0x140E550E0)
// via MeshModelManager + 0x90 (0xB0-byte chunked pool, verified in 0x140E779E0 & 0x140E74167).
Hero3pTarget resolve_model_handle_to_target(uint32_t handle, Hero3pResolveDiag* diag = nullptr) {
    Hero3pTarget out{};
    if (diag) {
        diag->last_handle = handle;
    }
    uint32_t bucket = 0u;
    uint32_t local_idx = 0u;
    if (!math::compute_frostbite_handle_pool_slot(handle, bucket, local_idx)) {
        return out;
    }
    const uintptr_t mgr_global = engine::symbols().mesh_model_manager_ptr;
    if (mgr_global == 0) {
        return out;
    }
    uintptr_t mgr = 0;
    if (!mem::safe_read(mgr_global, &mgr, sizeof(mgr)) || !is_user_ptr(mgr)) {
        return out;
    }
    const uintptr_t pool = mgr + engine::offsets::kMeshMgrHandlePoolOffset;
    uintptr_t bucket_ptr = 0;
    if (!mem::safe_read(pool + 8ull + static_cast<uintptr_t>(bucket) * 8ull, &bucket_ptr, sizeof(bucket_ptr)) ||
        !is_user_ptr(bucket_ptr)) {
        return out;
    }
    const uintptr_t slot = bucket_ptr + static_cast<uintptr_t>(local_idx) * engine::offsets::kMeshMgrHandleSlotSize;
    uint32_t slot_type = 0xFFFFFFFFu;
    uintptr_t render_entity = 0;
    if (!mem::safe_read(slot + engine::offsets::kMeshMgrHandleSlotTypeOffset, &slot_type, sizeof(slot_type))) {
        return out;
    }
    if (diag) {
        diag->last_slot_type = slot_type;
    }
    if (!mem::safe_read(slot + engine::offsets::kMeshMgrHandleSlotEntityOffset, &render_entity, sizeof(render_entity)) ||
        !is_user_ptr(render_entity)) {
        return out;
    }
    // Verified at 0x140E74167..0x140E7421C and 0x140FE5B8B:
    //   slot_type 0 = Model (0x1390), 1 = CompositeModel (0x13A0) -> render_entity = Model+0x60, MRC = +0x280.
    //   slot_type 2 = child MeshModel (0x230) -> render_entity = MeshModel*, owner_model = *(+0x30), MRC = +0x2E0.
    if (is_frostbite_model_slot_type(slot_type)) {
        const uintptr_t mrc = render_entity + engine::offsets::kRenderEntityToMrcOffset;
        if (is_user_ptr(mrc)) {
            out.mrc = mrc;
            out.filter_mesh_model = 0;
        }
        return out;
    }
    if (slot_type == 2u) {
        uintptr_t owner_model = 0;
        if (mem::safe_read(render_entity + engine::offsets::kMeshModelOwnerModelOffset,
                           &owner_model, sizeof(owner_model)) &&
            is_user_ptr(owner_model)) {
            const uintptr_t mrc = owner_model + engine::offsets::kModelToMrcOffset;
            if (is_user_ptr(mrc)) {
                out.mrc = mrc;
                out.filter_mesh_model = render_entity;
            }
        }
    }
    return out;
}

void publish_hero_3p_targets(const Hero3pTarget* targets, uint32_t count) {
    const uint32_t clamped = std::min<uint32_t>(count, static_cast<uint32_t>(kMaxHero3pWeaponMrcs));
    for (uint32_t i = 0; i < clamped; ++i) {
        g_hero_3p_mrcs[i].store(targets[i].mrc, std::memory_order_relaxed);
        g_hero_3p_mesh_filters[i].store(targets[i].filter_mesh_model, std::memory_order_relaxed);
        g_hero_3p_mesh_insts[i].store(targets[i].mesh_inst, std::memory_order_relaxed);
        g_hero_3p_body_only_flags[i].store(targets[i].is_body_only ? 1u : 0u, std::memory_order_relaxed);
    }
    for (uint32_t i = clamped; i < static_cast<uint32_t>(kMaxHero3pWeaponMrcs); ++i) {
        g_hero_3p_mrcs[i].store(0, std::memory_order_relaxed);
        g_hero_3p_mesh_filters[i].store(0, std::memory_order_relaxed);
        g_hero_3p_mesh_insts[i].store(0, std::memory_order_relaxed);
        g_hero_3p_body_only_flags[i].store(0u, std::memory_order_relaxed);
    }
    g_hero_3p_mrc_count.store(clamped, std::memory_order_release);
}

// Reads a null-terminated ASCII C-string in 1-2 page-safe chunked safe_read calls instead of
// byte-by-byte ReadProcessMemory syscalls (60+ syscalls -> 1 syscall on hot paths).
void read_cstr_chunked(uintptr_t ptr, char* out_buf, size_t out_len, bool sanitize_printable = true) {
    if (!out_buf || out_len == 0u) {
        return;
    }
    out_buf[0] = '\0';
    if (!is_user_ptr(ptr) || out_len == 1u) {
        return;
    }
    const size_t max_chars = out_len - 1u;
    size_t written = 0u;
    while (written < max_chars) {
        const uintptr_t cur = ptr + written;
        const size_t page_rem = 4096u - static_cast<size_t>(cur & 4095ull);
        const size_t want = std::min(max_chars - written, page_rem);
        char chunk[160]{};
        const size_t n = std::min(want, sizeof(chunk));
        if (!mem::safe_read(cur, chunk, n)) {
            break;
        }
        for (size_t i = 0; i < n; ++i) {
            const char ch = chunk[i];
            if (ch == '\0') {
                out_buf[written] = '\0';
                return;
            }
            out_buf[written++] = (sanitize_printable && (ch < 32 || ch >= 127)) ? '?' : ch;
        }
    }
    out_buf[written] = '\0';
}

void read_mesh_instance_asset_name(uintptr_t inst, char* out_buf, size_t out_len) {
    if (!out_buf || out_len == 0u) {
        return;
    }
    out_buf[0] = '\0';
    uintptr_t mesh_asset = 0;
    uintptr_t name_ptr = 0;
    if (!is_user_ptr(inst) ||
        !mem::safe_read(inst + engine::offsets::kMeshInstanceMeshAssetOffset, &mesh_asset, sizeof(mesh_asset)) ||
        !is_user_ptr(mesh_asset) ||
        !mem::safe_read(mesh_asset + engine::offsets::kAssetNameOffset, &name_ptr, sizeof(name_ptr)) ||
        !is_user_ptr(name_ptr)) {
        return;
    }
    read_cstr_chunked(name_ptr, out_buf, out_len, true);
}

template <size_t N>
bool try_record_bone_diag_once(std::atomic<uint32_t>& count_atom,
                               std::array<std::atomic<uint64_t>, N>& keys,
                               uint64_t key);

bool read_frostbite_type_name_readonly(uintptr_t obj, char* out_name, size_t out_len) {
    if (!out_name || out_len < 2u) {
        return false;
    }
    out_name[0] = '\0';
    if (!is_user_ptr(obj) || (obj & 7u) != 0u) {
        return false;
    }
    const uintptr_t mod_base = engine::symbols().module_base;
    uintptr_t vtbl = 0;
    if (!mem::safe_read(obj, &vtbl, sizeof(vtbl)) || !is_user_ptr(vtbl)) {
        return false;
    }
    if (mod_base != 0 && (vtbl < mod_base || (vtbl - mod_base) >= 0x10000000ull)) {
        return false;
    }
    uintptr_t vfn0 = 0;
    if (!mem::safe_read(vtbl, &vfn0, sizeof(vfn0)) || !is_user_ptr(vfn0)) {
        return false;
    }
    if (mod_base != 0 && (vfn0 < mod_base || (vfn0 - mod_base) >= 0x10000000ull)) {
        return false;
    }
    uint8_t code[8]{};
    if (!mem::safe_read(vfn0, code, sizeof(code))) {
        return false;
    }
    // Frostbite Entity::getType() / DataContainer::getType(): `48 8D 05 <rel32> C3` (lea rax, [rip+rel32]; ret)
    if (code[0] != 0x48u || code[1] != 0x8Du || code[2] != 0x05u || code[7] != 0xC3u) {
        return false;
    }
    int32_t rel = 0;
    std::memcpy(&rel, code + 3, sizeof(rel));
    const uintptr_t ti = static_cast<uintptr_t>(static_cast<intptr_t>(vfn0 + 7ull) + static_cast<intptr_t>(rel));
    uintptr_t ti_data = 0;
    uintptr_t name_ptr = 0;
    if (!is_user_ptr(ti) ||
        !mem::safe_read(ti, &ti_data, sizeof(ti_data)) || !is_user_ptr(ti_data) ||
        !mem::safe_read(ti_data, &name_ptr, sizeof(name_ptr)) || !is_user_ptr(name_ptr)) {
        return false;
    }
    char raw[64]{};
    if (!mem::safe_read(name_ptr, raw, sizeof(raw))) {
        return false;
    }
    size_t len = 0u;
    while (len + 1u < out_len && len < sizeof(raw) && raw[len] != '\0') {
        const unsigned char c = static_cast<unsigned char>(raw[len]);
        if (c < 33u || c >= 127u) {
            return false;
        }
        out_name[len++] = static_cast<char>(c);
    }
    out_name[len] = '\0';
    return len >= 3u && ((out_name[0] >= 'A' && out_name[0] <= 'Z') || (out_name[0] >= 'a' && out_name[0] <= 'z'));
}

bool prop_field_has_simple_state_writer_readonly(uintptr_t prop_field,
                                                 int depth,
                                                 std::array<uintptr_t, 24>& visited,
                                                 size_t& visited_cnt) {
    if (!is_user_ptr(prop_field) || depth > 3) {
        return false;
    }
    uintptr_t list = 0;
    if (!mem::safe_read(prop_field + engine::offsets::kPropFieldListenersOffset, &list, sizeof(list)) ||
        !is_user_ptr(list)) {
        return false;
    }
    const uintptr_t mod_base = engine::symbols().module_base;
    for (int sub = 0; sub < 2; ++sub) {
        const uintptr_t sub_base = list + static_cast<uintptr_t>(sub) * 0x18ull;
        int32_t is_heap = 0;
        uintptr_t arr_ptr = 0;
        uint32_t cnt = 0u;
        if (!mem::safe_read(sub_base + 0x10ull, &is_heap, sizeof(is_heap))) {
            continue;
        }
        if (is_heap != 0) {
            if (!mem::safe_read(sub_base + 0x00ull, &arr_ptr, sizeof(arr_ptr)) ||
                !mem::safe_read(sub_base + 0x08ull, &cnt, sizeof(cnt)) ||
                !is_user_ptr(arr_ptr) || cnt > 64u) {
                continue;
            }
        } else {
            uintptr_t inline_obj = 0;
            if (mem::safe_read(sub_base + 0x00ull, &inline_obj, sizeof(inline_obj)) && is_user_ptr(inline_obj)) {
                arr_ptr = sub_base;
                cnt = 1u;
            }
        }
        const uint32_t n = std::min<uint32_t>(cnt, 8u);
        for (uint32_t i = 0; i < n; ++i) {
            uintptr_t obj = 0;
            if (!mem::safe_read(arr_ptr + static_cast<uintptr_t>(i) * 16ull, &obj, sizeof(obj)) ||
                !is_user_ptr(obj)) {
                continue;
            }
            uintptr_t vtbl = 0;
            mem::safe_read(obj, &vtbl, sizeof(vtbl));
            const uintptr_t vrva = (mod_base != 0 && vtbl > mod_base && (vtbl - mod_base) < 0x10000000ull)
                ? (vtbl - mod_base) : vtbl;
            char tname[48]{};
            read_frostbite_type_name_readonly(obj, tname, sizeof(tname));
            if (vrva == 0x2E07028ull || std::strcmp(tname, "ClientSimpleStateWriteEntity") == 0) {
                return true;
            }
            if (depth < 3 && visited_cnt < visited.size()) {
                bool seen = false;
                for (size_t vi = 0; vi < visited_cnt; ++vi) {
                    if (visited[vi] == obj) {
                        seen = true;
                        break;
                    }
                }
                if (!seen) {
                    visited[visited_cnt++] = obj;
                    const bool is_tbe = (vrva == 0x3058718ull) || (std::strcmp(tname, "TransformBlendEntity") == 0);
                    const bool is_tme = (vrva == 0x3058648ull) || (std::strcmp(tname, "TransformMultiplierEntity") == 0);
                    if (is_tbe || is_tme) {
                        const uintptr_t out_off = is_tbe ? 0x78ull : 0x50ull;
                        uintptr_t out_pf = 0;
                        if (mem::safe_read(obj + out_off, &out_pf, sizeof(out_pf)) && is_user_ptr(out_pf) &&
                            prop_field_has_simple_state_writer_readonly(out_pf, depth + 1, visited, visited_cnt)) {
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

void discover_hero_visual_tqe_once(uintptr_t self) {
    if (!is_user_ptr(self)) {
        return;
    }
    if (!try_record_bone_diag_once(g_logged_hero_tqe_cap_count, g_logged_hero_tqe_cap_keys,
                                   static_cast<uint64_t>(self))) {
        return;
    }
    uintptr_t prop_a8 = 0;
    if (!mem::safe_read(self + engine::offsets::kTqePropLinearTfOffset, &prop_a8, sizeof(prop_a8)) ||
        !is_user_ptr(prop_a8)) {
        return;
    }
    std::array<uintptr_t, 24> visited{};
    size_t visited_cnt = 0u;
    if (prop_field_has_simple_state_writer_readonly(prop_a8, 0, visited, visited_cnt)) {
        record_hero_saber_visual_tqe(self);
    }
}

void detour_transform_query_update(uintptr_t update_info, uintptr_t self) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_transform_query_update(update_info, self);
        return;
    }
    const uintptr_t prev = tl_cur_transform_query_entity;
    tl_cur_transform_query_entity = self;
    g_orig_transform_query_update(update_info, self);
    tl_cur_transform_query_entity = prev;
}

void capture_local_3p_weapon_mrcs(uintptr_t soldier, uint64_t now_ms) {
    // Always resolve the local Hero's own 3P character ModelHandle directly from
    // ClientCharacterEntity + 0x428 (verified at 0x1416E5B6D & 0x140AF636C). This works for EVERY
    // Hero in SWBF2 (blaster, lightsaber/melee, and Force-only Heroes like Palpatine), even when
    // ClientSoldierWeaponsComponent has WeaponSlot_NotDefined or 0 ClientSoldierWeapon entries.
    uint32_t char_handle = 0u;
    Hero3pTarget char_target{};
    if (mem::safe_read(soldier + engine::offsets::kSoldierEntityCharModel3pHandleOffset,
                       &char_handle, sizeof(char_handle)) && char_handle >= 2u) {
        char_target = resolve_model_handle_to_target(char_handle);
    }
    const uintptr_t char_mrc = char_target.mrc;
    const uintptr_t char_body_mm =
        (char_mrc >= engine::offsets::kRenderEntityToMrcOffset)
            ? (char_mrc - engine::offsets::kRenderEntityToMrcOffset)
            : 0;
    const uintptr_t prev_char_mrc = g_local_3p_char_mrc.exchange(char_mrc, std::memory_order_release);
    g_local_3p_char_body_mm.store(char_body_mm, std::memory_order_release);
    uintptr_t char_pose_prov = 0;
    if (is_user_ptr(char_body_mm)) {
        mem::safe_read(char_body_mm + engine::offsets::kMeshModelPoseProviderOffset,
                       &char_pose_prov, sizeof(char_pose_prov));
        if (!is_user_ptr(char_pose_prov)) {
            char_pose_prov = 0;
        }
    }
    g_local_3p_pose_provider.store(char_pose_prov, std::memory_order_release);
    if (char_mrc != 0 && prev_char_mrc != char_mrc) {
        // New Hero character spawned: reset per-Hero bone attachment counters & diagnostic dedup caches.
        g_local_3p_extra_saber_pose_prov.store(0, std::memory_order_release);
        clear_hero_saber_stamp_ring();
        reset_hero_saber_visual_tqes();
        g_logged_hero_tqe_cap_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_hero_tqe_cap_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_hero_3p_hero_bone_attach_hits.store(0ull, std::memory_order_release);
        g_logged_tm_bone_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_tm_bone_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_subset_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_subset_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_anim_bone_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_anim_bone_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_unparented_saber_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_unparented_saber_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_saber_catchup_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_saber_catchup_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_saber_catchup_patched_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_saber_catchup_patched_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_emitter_mesh_cu_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_emitter_mesh_cu_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_emitter_graph_cu_count.store(0u, std::memory_order_relaxed);
        for (auto& k : g_logged_emitter_graph_cu_keys) {
            k.store(0u, std::memory_order_relaxed);
        }
        g_logged_local_char_entries_sig.store(0u, std::memory_order_relaxed);
        if (char_pose_prov != 0) {
            // Read-only one-shot inspection of TransformInstance child linked list (poseProv+0x48)
            // so logs immediately reveal Single/Multi/Subset/Effect child attachments for each Hero.
            uintptr_t child = 0;
            mem::safe_read(char_pose_prov + engine::offsets::kTransformInstanceChildrenOffset,
                           &child, sizeof(child));
            std::string cstr;
            uint32_t c_cnt = 0u;
            const uintptr_t mod_base = engine::symbols().module_base;
            while (is_user_ptr(child) && c_cnt < 12u) {
                uintptr_t vtbl = 0;
                uintptr_t cpar = 0;
                uintptr_t cdyn = 0;
                int32_t cbone = -1;
                uintptr_t cnext = 0;
                mem::safe_read(child, &vtbl, sizeof(vtbl));
                mem::safe_read(child + engine::offsets::kTransformInstanceParentOffset, &cpar, sizeof(cpar));
                if (mem::safe_read(child + engine::offsets::kTransformInstanceDynamicDataOffset,
                                   &cdyn, sizeof(cdyn)) && is_user_ptr(cdyn)) {
                    mem::safe_read(cdyn + 0x5Cull, &cbone, sizeof(cbone));
                }
                mem::safe_read(child + engine::offsets::kTransformInstanceNextSiblingOffset,
                               &cnext, sizeof(cnext));
                const uintptr_t vrva = (mod_base != 0 && vtbl > mod_base) ? (vtbl - mod_base) : vtbl;
                char buf[96]{};
                std::snprintf(buf, sizeof(buf), "%s%u(vt=+0x%llX b=%d pOk=%d)",
                              c_cnt ? " " : "", c_cnt,
                              static_cast<unsigned long long>(vrva),
                              cbone, (cpar == char_pose_prov) ? 1 : 0);
                cstr += buf;
                ++c_cnt;
                if (cnext == child) break;
                child = cnext;
            }
            if (c_cnt > 0u) {
                log::write("camera_hook: 3P Hero PoseProvider children poseProv=0x%llX cnt=%u [%s]",
                           static_cast<unsigned long long>(char_pose_prov), c_cnt, cstr.c_str());
            }
        }
    }

    uintptr_t weapons_comp = 0;
    const bool have_weapons_comp =
        mem::safe_read(soldier + engine::offsets::kSoldierEntityWeaponsCompOffset,
                       &weapons_comp, sizeof(weapons_comp)) &&
        is_user_ptr(weapons_comp);

    // Read the Hero's 3P ClientAntAnimatableComponent*, AntAnimatableInstance*, and SkeletonAsset*.
    // Blaster Heroes populate weapons_comp + 0xFC8; lightsaber/melee/Force Heroes (e.g. Luke,
    // Darth Maul, Vader, Rey, Kylo, Yoda) have weapons_comp == nullptr but always keep their 3P
    // ClientAntAnimatableComponent* directly at ClientCharacterEntity + 0x418.
    uintptr_t skel_asset = 0;
    uintptr_t anim_comp_3p = 0;
    uintptr_t anim_inst = 0;
    uintptr_t anim_skel = 0;
    if (have_weapons_comp) {
        mem::safe_read(weapons_comp + engine::offsets::kWeaponsCompAnim3pOffset,
                       &anim_comp_3p, sizeof(anim_comp_3p));
        if (!is_user_ptr(anim_comp_3p)) {
            anim_comp_3p = 0;
        }
    }
    if (anim_comp_3p == 0) {
        mem::safe_read(soldier + engine::offsets::kSoldierEntityAnim3pCompOffset,
                       &anim_comp_3p, sizeof(anim_comp_3p));
        if (!is_user_ptr(anim_comp_3p)) {
            anim_comp_3p = 0;
        }
    }
    if (anim_comp_3p != 0 &&
        mem::safe_read(anim_comp_3p + engine::offsets::kAnimCompInstanceOffset,
                       &anim_inst, sizeof(anim_inst)) && is_user_ptr(anim_inst)) {
        if (mem::safe_read(anim_inst + engine::offsets::kAnimInstSkeletonOffset,
                           &anim_skel, sizeof(anim_skel)) && is_user_ptr(anim_skel)) {
            uintptr_t sa = 0;
            if (mem::safe_read(anim_skel + engine::offsets::kAnimSkelAssetOffset, &sa, sizeof(sa)) &&
                is_user_ptr(sa)) {
                skel_asset = sa;
            }
        }
    } else {
        anim_inst = 0;
    }
    g_local_3p_anim_inst.store(anim_inst, std::memory_order_release);
    g_local_3p_skel_asset.store(skel_asset, std::memory_order_release);

    uint32_t active_idx = 0xFFFFFFFFu;
    size_t weapon_count = 0u;
    uintptr_t predicted_weapon = 0;
    uintptr_t active_weapon = 0;
    std::array<uintptr_t, kMaxLocal3pWeapons> local_weapons{};
    uint32_t local_weapon_cnt = 0u;
    auto push_local_weapon = [&](uintptr_t w) {
        if (!is_user_ptr(w) || local_weapon_cnt >= static_cast<uint32_t>(kMaxLocal3pWeapons)) {
            return;
        }
        for (uint32_t i = 0; i < local_weapon_cnt; ++i) {
            if (local_weapons[i] == w) return;
        }
        local_weapons[local_weapon_cnt++] = w;
    };

    if (have_weapons_comp) {
        uint8_t flags28 = 0u;
        mem::safe_read(weapons_comp + engine::offsets::kWeaponsCompFlags28Offset, &flags28, sizeof(flags28));
        const bool is_1p = (flags28 & 0x04u) != 0u;
        const size_t slot_off = is_1p ? engine::offsets::kWeaponsCompActiveSlot1pOffset
                                      : engine::offsets::kWeaponsCompActiveSlot3pOffset;
        uintptr_t slot_ptr = 0;
        if (mem::safe_read(weapons_comp + slot_off, &slot_ptr, sizeof(slot_ptr)) && is_user_ptr(slot_ptr)) {
            mem::safe_read(slot_ptr + engine::offsets::kWeaponsCompActiveSlotIdxOffset,
                           &active_idx, sizeof(active_idx));
        } else {
            active_idx = 0u;
        }

        mem::safe_read(weapons_comp + engine::offsets::kWeaponsCompPredictedWeaponOffset,
                       &predicted_weapon, sizeof(predicted_weapon));
        if (!is_user_ptr(predicted_weapon)) {
            predicted_weapon = 0;
        }

        uintptr_t list_begin = 0;
        uintptr_t list_end = 0;
        if (mem::safe_read(weapons_comp + engine::offsets::kWeaponsCompListBeginOffset, &list_begin, sizeof(list_begin)) &&
            mem::safe_read(weapons_comp + engine::offsets::kWeaponsCompListEndOffset, &list_end, sizeof(list_end)) &&
            is_user_ptr(list_begin) && list_end > list_begin) {
            const size_t list_bytes = static_cast<size_t>(list_end - list_begin);
            if ((list_bytes % sizeof(uintptr_t)) == 0u) {
                const size_t cnt = list_bytes / sizeof(uintptr_t);
                if (cnt > 0u && cnt <= 32u) {
                    weapon_count = cnt;
                    if (active_idx < weapon_count) {
                        uintptr_t aw = 0;
                        if (mem::safe_read(list_begin + static_cast<uintptr_t>(active_idx) * sizeof(uintptr_t),
                                           &aw, sizeof(aw)) && is_user_ptr(aw)) {
                            active_weapon = aw;
                            push_local_weapon(aw);
                        }
                    }
                    push_local_weapon(predicted_weapon);
                    for (size_t i = 0; i < weapon_count; ++i) {
                        uintptr_t w = 0;
                        if (mem::safe_read(list_begin + i * sizeof(uintptr_t), &w, sizeof(w)) &&
                            is_user_ptr(w)) {
                            push_local_weapon(w);
                        }
                    }
                }
            }
        }
        if (local_weapon_cnt == 0u && predicted_weapon != 0) {
            push_local_weapon(predicted_weapon);
        }
    }

    for (uint32_t i = 0; i < local_weapon_cnt; ++i) {
        g_local_3p_weapons[i].store(local_weapons[i], std::memory_order_relaxed);
    }
    for (uint32_t i = local_weapon_cnt; i < static_cast<uint32_t>(kMaxLocal3pWeapons); ++i) {
        g_local_3p_weapons[i].store(0, std::memory_order_relaxed);
    }
    g_local_3p_weapon_count.store(local_weapon_cnt, std::memory_order_release);

    std::array<Hero3pTarget, kMaxHero3pWeaponMrcs> collected{};
    uint32_t collected_cnt = 0u;
    uint32_t skipped_1p_cnt = 0u;
    uint32_t wep120_handles = 0u;
    uint32_t sock_handles = 0u;
    Hero3pResolveDiag diag{};
    auto push_unique_target = [&](Hero3pTarget t) {
        if (t.mrc == 0 || collected_cnt >= static_cast<uint32_t>(kMaxHero3pWeaponMrcs)) {
            return;
        }
        // Only track 3P models here; 1P viewmodels are handled by the 1P path in detour_mrc_draw.
        uint8_t model_is_fp = 0u;
        if (!mem::safe_read(static_cast<uintptr_t>(static_cast<intptr_t>(t.mrc) +
                                                   engine::offsets::kMrcIsFirstPersonOffset),
                            &model_is_fp, sizeof(model_is_fp)) ||
            model_is_fp != 0u) {
            ++skipped_1p_cnt;
            return;
        }
        for (uint32_t k = 0; k < collected_cnt; ++k) {
            if (collected[k].mrc == t.mrc &&
                collected[k].filter_mesh_model == t.filter_mesh_model &&
                collected[k].is_body_only == t.is_body_only) {
                return;
            }
        }
        collected[collected_cnt++] = t;
    };

    auto scan_weapon_ptr = [&](uintptr_t wpn) {
        if (!is_user_ptr(wpn)) return;
        // 1. Primary 3P weapon MeshInstances at ClientSoldierWeapon + 0x120..0x128 (stride 0x40, handle +0x28).
        uintptr_t m3p_begin = 0;
        uintptr_t m3p_end = 0;
        if (mem::safe_read(wpn + engine::offsets::kSoldierWeapon3pMeshesBeginOffset, &m3p_begin, sizeof(m3p_begin)) &&
            mem::safe_read(wpn + engine::offsets::kSoldierWeapon3pMeshesEndOffset, &m3p_end, sizeof(m3p_end)) &&
            is_user_ptr(m3p_begin) && m3p_end > m3p_begin) {
            const size_t bytes = static_cast<size_t>(m3p_end - m3p_begin);
            const size_t cnt = bytes / engine::offsets::kSoldierWeaponMeshEntrySize;
            if ((bytes % engine::offsets::kSoldierWeaponMeshEntrySize) == 0u && cnt <= 16u) {
                for (size_t i = 0; i < cnt; ++i) {
                    uint32_t h = 0u;
                    if (mem::safe_read(m3p_begin + i * engine::offsets::kSoldierWeaponMeshEntrySize +
                                           engine::offsets::kSoldierWeaponMeshEntryHandleOffset,
                                       &h, sizeof(h)) && h >= 2u) {
                        ++wep120_handles;
                        push_unique_target(resolve_mesh_instance_handle_to_target(h, &diag));
                    }
                }
            }
        }

        // 2. 3P weapon SocketAttachment models at ClientSoldierWeapon + 0x140..0x148 (stride 0x1B8).
        uintptr_t sock_begin = 0;
        uintptr_t sock_end = 0;
        if (mem::safe_read(wpn + engine::offsets::kSoldierWeaponSocketsBeginOffset, &sock_begin, sizeof(sock_begin)) &&
            mem::safe_read(wpn + engine::offsets::kSoldierWeaponSocketsEndOffset, &sock_end, sizeof(sock_end)) &&
            is_user_ptr(sock_begin) && sock_end > sock_begin) {
            const size_t bytes = static_cast<size_t>(sock_end - sock_begin);
            const size_t cnt = bytes / engine::offsets::kSocketAttachmentSize;
            if ((bytes % engine::offsets::kSocketAttachmentSize) == 0u && cnt <= 32u) {
                auto scan_model_vec = [&](uintptr_t vec_begin_addr, uintptr_t vec_end_addr, bool is_instance_pool) {
                    uintptr_t vb = 0;
                    uintptr_t ve = 0;
                    if (!mem::safe_read(vec_begin_addr, &vb, sizeof(vb)) ||
                        !mem::safe_read(vec_end_addr, &ve, sizeof(ve)) ||
                        !is_user_ptr(vb) || ve <= vb) {
                        return;
                    }
                    const size_t vbytes = static_cast<size_t>(ve - vb);
                    const size_t vcnt = vbytes / engine::offsets::kSocketModelItemSize;
                    if ((vbytes % engine::offsets::kSocketModelItemSize) != 0u || vcnt > 16u) {
                        return;
                    }
                    for (size_t j = 0; j < vcnt; ++j) {
                        uint32_t h = 0u;
                        int32_t vis_slot = -1;
                        const uintptr_t item = vb + j * engine::offsets::kSocketModelItemSize;
                        if (mem::safe_read(item, &h, sizeof(h)) &&
                            mem::safe_read(item + engine::offsets::kSocketModelItemVisSlotOffset,
                                           &vis_slot, sizeof(vis_slot)) &&
                            h >= 2u && is_frostbite_socket_3p_vis_slot(vis_slot)) {
                            ++sock_handles;
                            push_unique_target(is_instance_pool
                                                   ? resolve_mesh_instance_handle_to_target(h, &diag)
                                                   : resolve_model_handle_to_target(h, &diag));
                        }
                    }
                };
                for (int pass = 0; pass < 2; ++pass) {
                    for (size_t i = 0; i < cnt; ++i) {
                        const uintptr_t sock = sock_begin + i * engine::offsets::kSocketAttachmentSize;
                        uint8_t sflags = 0u;
                        if (!mem::safe_read(sock + engine::offsets::kSocketFlagsOffset, &sflags, sizeof(sflags))) {
                            continue;
                        }
                        const bool hidden = (sflags & 0x01u) != 0u;
                        if ((pass == 0 && hidden) || (pass == 1 && !hidden)) {
                            continue;
                        }
                        scan_model_vec(sock + engine::offsets::kSocketSkinnedModelsBeginOffset,
                                       sock + engine::offsets::kSocketSkinnedModelsEndOffset, false);
                        scan_model_vec(sock + engine::offsets::kSocketRigidModelsBeginOffset,
                                       sock + engine::offsets::kSocketRigidModelsEndOffset, true);
                    }
                }
            }
        }
    };

    const char* capture_src = "none";
    uintptr_t chosen_wpn = active_weapon;

    // Pass 1: Active weapon slot (exact Blaster Hero path: Han Solo, Leia, Lando, Boba, etc.).
    if (active_weapon != 0) {
        scan_weapon_ptr(active_weapon);
        if (collected_cnt > 0u) {
            capture_src = "active";
        }
    }

    // Pass 2: Fallback to predicted weapon (+0xC80) or any non-null ClientSoldierWeapon in the
    // component list (covers melee/lightsaber Heroes whose active_idx is WeaponSlot_NotDefined or
    // whose primary weapon sits in a different slot).
    if (collected_cnt == 0u && local_weapon_cnt > 0u) {
        for (uint32_t i = 0; i < local_weapon_cnt; ++i) {
            if (local_weapons[i] == active_weapon) continue;
            scan_weapon_ptr(local_weapons[i]);
            if (collected_cnt > 0u) {
                chosen_wpn = local_weapons[i];
                capture_src = "fallbackSlot";
                break;
            }
        }
    }

    // Pass 3: Fallback to non-body child MeshModels attached directly to the Hero's 3P character
    // Model (soldier + 0x428), e.g. lightsaber hilts or visual unlock weapons attached without a
    // ClientSoldierWeapon mesh entry.
    if (collected_cnt == 0u && is_user_ptr(char_mrc)) {
        uintptr_t eb = 0;
        uintptr_t ee = 0;
        if (mem::safe_read(char_mrc + engine::offsets::kMrcEntriesBeginOffset, &eb, sizeof(eb)) &&
            mem::safe_read(char_mrc + engine::offsets::kMrcEntriesEndOffset, &ee, sizeof(ee)) &&
            is_user_ptr(eb) && ee > eb) {
            const size_t ebytes = static_cast<size_t>(ee - eb);
            const size_t ecnt = ebytes / engine::offsets::kMrcEntrySize;
            if ((ebytes % engine::offsets::kMrcEntrySize) == 0u && ecnt > 1u && ecnt <= 32u) {
                for (size_t i = 0; i < ecnt; ++i) {
                    uintptr_t child_mm = 0;
                    if (!mem::safe_read(eb + i * engine::offsets::kMrcEntrySize + engine::offsets::kMrcEntryMeshModelOffset,
                                        &child_mm, sizeof(child_mm)) ||
                        !is_user_ptr(child_mm) || child_mm == char_body_mm) {
                        continue;
                    }
                    uint32_t c_type = 0u;
                    uint32_t c_bones = 0u;
                    mem::safe_read(child_mm + engine::offsets::kMeshModelTypeOffset, &c_type, sizeof(c_type));
                    mem::safe_read(child_mm + engine::offsets::kMeshModelBoneCountOffset, &c_bones, sizeof(c_bones));
                    if (c_type == 1u && c_bones > 64u) {
                        continue;
                    }
                    uintptr_t first_inst = 0;
                    bool matched_wpn_name = false;
                    bool rejected_non_wpn = false;
                    uintptr_t inst_arr = 0;
                    uint32_t inst_cnt = 0u;
                    if (mem::safe_read(child_mm + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
                        is_user_ptr(inst_arr) &&
                        mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
                        inst_cnt > 0u && inst_cnt <= 32u) {
                        const uint32_t check_n = std::min<uint32_t>(inst_cnt, 4u);
                        for (uint32_t k = 0; k < check_n; ++k) {
                            uintptr_t ci = 0;
                            if (!mem::safe_read(inst_arr + static_cast<uintptr_t>(k) * 8ull, &ci, sizeof(ci)) ||
                                !is_user_ptr(ci)) {
                                continue;
                            }
                            if (first_inst == 0) first_inst = ci;
                            char aname[128]{};
                            read_mesh_instance_asset_name(ci, aname, sizeof(aname));
                            if (is_hero_melee_or_weapon_mesh_name(aname)) {
                                matched_wpn_name = true;
                            } else if (aname[0] != '\0') {
                                const HeroBodyMeshClass bc = classify_hero_body_mesh_instance(aname, 0u, 0u, 0u, false);
                                if (bc == HeroBodyMeshClass::Exclude) {
                                    rejected_non_wpn = true;
                                }
                            }
                        }
                    }
                    if (matched_wpn_name || !rejected_non_wpn) {
                        push_unique_target(Hero3pTarget{char_mrc, child_mm, first_inst, false});
                    }
                }
            }
        }
        if (collected_cnt > 0u) {
            capture_src = "charChild";
        }
    }

    // Pass 4: Direct 3P Hero body-only fallback (soldier + 0x428) — enables 6DOF arm+hand reveal
    // AND exact-ownership TransformManager / GameAnimatable bone-attachment tracking for melee &
    // lightsaber Heroes (e.g. Luke Skywalker, Darth Maul, Vader, Rey, Kylo, Yoda, Palpatine).
    bool using_body_fallback = false;
    if (collected_cnt == 0u && is_user_ptr(char_mrc) && is_user_ptr(char_body_mm)) {
        push_unique_target(Hero3pTarget{char_mrc, char_body_mm, 0, true});
        if (collected_cnt > 0u) {
            capture_src = "charBodyOnly";
            using_body_fallback = true;
        }
    }
    g_hero_3p_using_body_fallback.store(using_body_fallback, std::memory_order_release);

    if (collected_cnt == 0u && !have_weapons_comp && !is_user_ptr(char_mrc)) {
        return;
    }

    g_local_3p_weapon.store(chosen_wpn, std::memory_order_release);
    g_local_3p_weapon_ms.store(now_ms, std::memory_order_release);
    publish_hero_3p_targets(collected.data(), collected_cnt);

    const uint64_t sig = (static_cast<uint64_t>(soldier) ^
                          (static_cast<uint64_t>(chosen_wpn) << 1u) ^
                          (static_cast<uint64_t>(char_mrc) << 2u) ^
                          (static_cast<uint64_t>(collected_cnt) << 48u) ^
                          (using_body_fallback ? 0x8000000000000000ull : 0ull));
    uint64_t prev_sig = g_logged_3p_capture_sig.load(std::memory_order_relaxed);
    if (collected_cnt > 0u && prev_sig != sig &&
        g_logged_3p_capture_sig.compare_exchange_strong(prev_sig, sig, std::memory_order_relaxed)) {
        g_logged_hero_3p_wpn_draw_once.store(false, std::memory_order_relaxed);
        const uintptr_t mrc0 = collected[0].mrc;
        const uintptr_t mm0 = collected[0].filter_mesh_model;
        uint32_t mm_type = 0xFFFFFFFFu;
        uint32_t mm_bones = 0u;
        size_t mrc_entries = 0u;
        uintptr_t eb = 0, ee = 0;
        if (mem::safe_read(mrc0 + engine::offsets::kMrcEntriesBeginOffset, &eb, sizeof(eb)) &&
            mem::safe_read(mrc0 + engine::offsets::kMrcEntriesEndOffset, &ee, sizeof(ee)) &&
            is_user_ptr(eb) && ee > eb) {
            mrc_entries = static_cast<size_t>(ee - eb) / engine::offsets::kMrcEntrySize;
        }
        if (mm0 != 0) {
            mem::safe_read(mm0 + engine::offsets::kMeshModelTypeOffset, &mm_type, sizeof(mm_type));
            mem::safe_read(mm0 + engine::offsets::kMeshModelBoneCountOffset, &mm_bones, sizeof(mm_bones));
        }
        const int is_root = (mm0 != 0 && mm0 == (mrc0 - engine::offsets::kRenderEntityToMrcOffset)) ? 1 : 0;
        log::write("camera_hook: 3P Hero active weapon captured src=%s wpn=0x%llX pred=0x%llX idx=%u/%zu localWpns=%u wep120=%u sock140=%u targets=%u charH=0x%X charMrc=0x%llX poseProv=0x%llX mrc0=0x%llX mm0=0x%llX type=%u bones=%u mrcEntries=%zu isRoot=%d bodyOnly=%d skel=0x%llX(anim3p=0x%llX inst=0x%llX askel=0x%llX)",
                   capture_src,
                   static_cast<unsigned long long>(chosen_wpn),
                   static_cast<unsigned long long>(predicted_weapon),
                   active_idx, weapon_count, local_weapon_cnt,
                   wep120_handles, sock_handles, collected_cnt,
                   char_handle,
                   static_cast<unsigned long long>(char_mrc),
                   static_cast<unsigned long long>(char_pose_prov),
                   static_cast<unsigned long long>(mrc0),
                   static_cast<unsigned long long>(mm0),
                   mm_type, mm_bones, mrc_entries, is_root,
                   using_body_fallback ? 1 : 0,
                   static_cast<unsigned long long>(skel_asset),
                   static_cast<unsigned long long>(anim_comp_3p),
                   static_cast<unsigned long long>(anim_inst),
                   static_cast<unsigned long long>(anim_skel));
    } else if (collected_cnt == 0u) {
        uintptr_t empty_key = (chosen_wpn != 0) ? chosen_wpn : soldier;
        uintptr_t prev_empty = g_logged_3p_weapon_empty_ptr.load(std::memory_order_relaxed);
        if (prev_empty != empty_key &&
            g_logged_3p_weapon_empty_ptr.compare_exchange_strong(prev_empty, empty_key, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero active weapon returned 0 targets soldier=0x%llX charH=0x%X charMrc=0x%llX wpn=0x%llX idx=%u/%zu localWpns=%u wep120=%u sock140=%u skip1p=%u h=0x%X inst=0x%llX mm=0x%llX model=0x%llX slotType=%u",
                       static_cast<unsigned long long>(soldier),
                       char_handle,
                       static_cast<unsigned long long>(char_mrc),
                       static_cast<unsigned long long>(chosen_wpn),
                       active_idx, weapon_count, local_weapon_cnt,
                       wep120_handles, sock_handles, skipped_1p_cnt,
                       diag.last_handle,
                       static_cast<unsigned long long>(diag.last_inst),
                       static_cast<unsigned long long>(diag.last_mesh_model),
                       static_cast<unsigned long long>(diag.last_owner_model),
                       diag.last_slot_type);
        }
    }
}

void detour_weapon_update_sockets(uintptr_t weapon, uintptr_t params) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_weapon_update_sockets(weapon, params);
        return;
    }
    bool is_local = false;
    if (weapon != 0 && g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire)) {
        if (weapon == g_local_3p_weapon.load(std::memory_order_acquire)) {
            is_local = true;
        } else {
            const uint32_t wcnt = std::min<uint32_t>(
                g_local_3p_weapon_count.load(std::memory_order_acquire),
                static_cast<uint32_t>(kMaxLocal3pWeapons));
            for (uint32_t i = 0; i < wcnt; ++i) {
                if (g_local_3p_weapons[i].load(std::memory_order_relaxed) == weapon) {
                    is_local = true;
                    break;
                }
            }
        }
    }
    const bool prev = tl_in_local_3p_weapon_sockets;
    tl_in_local_3p_weapon_sockets = is_local;
    g_orig_weapon_update_sockets(weapon, params);
    tl_in_local_3p_weapon_sockets = prev;
}

void detour_socket_update_children(uintptr_t socket,
                                   uintptr_t list,
                                   uint8_t visible,
                                   uint8_t is_1p,
                                   const float* bone_tf) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_socket_update_children(socket, list, visible, is_1p, bone_tf);
        return;
    }
    if (tl_in_local_3p_weapon_sockets && visible != 0u && is_1p == 0u &&
        bone_tf != nullptr && g_override_active.load(std::memory_order_acquire) &&
        g_force_1p_heroes.load(std::memory_order_acquire)) {
        Hero3pMeshDeltaState st{};
        {
            std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
            st = g_hero_3p_mesh_state;
        }
        const uint64_t now_ms = GetTickCount64();
        if (st.active && now_ms >= st.tick_ms && (now_ms - st.tick_ms) <= 200ull) {
            float src_tf[16]{};
            if (mem::safe_read(reinterpret_cast<uintptr_t>(bone_tf), src_tf, sizeof(src_tf)) &&
                engine::is_orthonormal_transform4x4(src_tf)) {
                const float dx = src_tf[12] - st.orig_weapon_pos[0];
                const float dy = src_tf[13] - st.orig_weapon_pos[1];
                const float dz = src_tf[14] - st.orig_weapon_pos[2];
                // Only move hand/weapon sockets (lightsaber blades incl. double-bladed Maul,
                // muzzle flashes, scopes) sitting near the active weapon — leave back/jetpack sockets untouched.
                if (dx * dx + dy * dy + dz * dz <= 1.00f) {
                    alignas(16) float patched_tf[16]{};
                    math::transform_frostbite_linear_transform(src_tf, st.world_delta, patched_tf);
                    g_hero_3p_socket_hits.fetch_add(1, std::memory_order_relaxed);
                    if (!g_logged_hero_3p_socket_once.exchange(true, std::memory_order_relaxed)) {
                        log::write("camera_hook: 3P Hero SocketAttachment 6DOF active (blade/muzzle/scope) (%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                                   src_tf[12], src_tf[13], src_tf[14],
                                   patched_tf[12], patched_tf[13], patched_tf[14]);
                    }
                    g_orig_socket_update_children(socket, list, visible, is_1p, patched_tf);
                    return;
                }
            }
        }
    }
    g_orig_socket_update_children(socket, list, visible, is_1p, bone_tf);
}

template <size_t N>
bool try_record_bone_diag_once(std::atomic<uint32_t>& count_atom,
                               std::array<std::atomic<uint64_t>, N>& keys,
                               uint64_t key) {
    const uint32_t cur = std::min<uint32_t>(
        count_atom.load(std::memory_order_acquire), static_cast<uint32_t>(keys.size()));
    for (uint32_t i = 0; i < cur; ++i) {
        if (keys[i].load(std::memory_order_relaxed) == key) {
            return false;
        }
    }
    if (cur >= static_cast<uint32_t>(keys.size())) {
        return false;
    }
    const uint32_t slot = count_atom.fetch_add(1u, std::memory_order_acq_rel);
    if (slot >= static_cast<uint32_t>(keys.size())) {
        return false;
    }
    keys[slot].store(key, std::memory_order_release);
    return true;
}

void read_gameplay_bone_name(uintptr_t skel_asset, int32_t bone_index, char* out_buf, size_t out_len) {
    if (!out_buf || out_len == 0u) return;
    out_buf[0] = '\0';
    if (!is_user_ptr(skel_asset) || bone_index < 0) return;
    uintptr_t names_arr = 0;
    uint32_t name_cnt = 0u;
    if (!mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetBoneNamesOffset, &names_arr, sizeof(names_arr)) ||
        !is_user_ptr(names_arr) ||
        !mem::safe_read(names_arr - 4ull, &name_cnt, sizeof(name_cnt)) ||
        static_cast<uint32_t>(bone_index) >= name_cnt || name_cnt > kMaxHeroBodyBones) {
        return;
    }
    uintptr_t sptr = 0;
    if (!mem::safe_read(names_arr + static_cast<uintptr_t>(bone_index) * 8ull, &sptr, sizeof(sptr)) ||
        !is_user_ptr(sptr)) {
        return;
    }
    read_cstr_chunked(sptr, out_buf, out_len, true);
}

thread_local bool tl_in_mt_pose_read = false;
thread_local bool tl_in_ant_pose_read = false;

struct HeroSamePoseBoneIndices {
    bool valid = false;
    uint32_t bone_limit = 0u;
    uint32_t forearm_idx = 0xFFFFFFFFu;
    uint32_t hand_idx = 0xFFFFFFFFu;
    uint32_t index_idx = 0xFFFFFFFFu;
    uint32_t middle_idx = 0xFFFFFFFFu;
    uint32_t pinky_idx = 0xFFFFFFFFu;
    uint32_t thumb_idx = 0xFFFFFFFFu;
    uint32_t hips_idx = 0xFFFFFFFFu;
};

template <typename ReadBonePosFn>
bool build_same_pose_hero_world_delta(const Hero3pMeshDeltaState& st,
                                      const HeroSamePoseBoneIndices& idx,
                                      ReadBonePosFn&& read_bone_pos,
                                      float out_wd[16],
                                      float out_hand_pos[3],
                                      float* out_dhand_m = nullptr,
                                      float* out_dbasis_deg = nullptr,
                                      float* out_dhips_m = nullptr,
                                      float out_dst_pos[3] = nullptr,
                                      float* out_elapsed_s = nullptr,
                                      float* out_lead_s = nullptr) {
    if (!idx.valid || !st.fist_align_active || !st.has_vr_hand_rows ||
        idx.hand_idx >= idx.bone_limit || idx.forearm_idx >= idx.bone_limit) {
        return false;
    }
    float cur_hand[3]{};
    float cur_elbow[3]{};
    if (!read_bone_pos(idx.hand_idx, cur_hand) || !read_bone_pos(idx.forearm_idx, cur_elbow)) {
        return false;
    }
    if (out_hand_pos) {
        out_hand_pos[0] = cur_hand[0];
        out_hand_pos[1] = cur_hand[1];
        out_hand_pos[2] = cur_hand[2];
    }

    auto read_opt = [&](uint32_t b, float buf[3]) -> const float* {
        if (b >= idx.bone_limit) return nullptr;
        return read_bone_pos(b, buf) ? buf : nullptr;
    };
    float w_idx[3]{}, w_mid[3]{}, w_pnk[3]{}, w_thb[3]{};
    const float* p_idx = read_opt(idx.index_idx, w_idx);
    const float* p_mid = read_opt(idx.middle_idx, w_mid);
    const float* p_pnk = read_opt(idx.pinky_idx, w_pnk);
    const float* p_thb = read_opt(idx.thumb_idx, w_thb);

    float cur_basis[9]{};
    bool have_basis = math::compute_hero_hand_fist_basis(
        cur_hand, cur_elbow, p_idx, p_mid, p_pnk, p_thb, cur_basis);
    if (!have_basis) {
        if (!st.has_prev_orig_hand_basis) {
            return false;
        }
        std::memcpy(cur_basis, st.prev_orig_hand_basis, sizeof(cur_basis));
    }

    // When 90 Hz EmitterMesh/EmitterGraph catch-up hooks are active, stamp Wep_Root at the exact
    // clean VR hand pose (zero noisy cam_vel*elapsed jitter); render-time catch-up provides exact 90 Hz motion.
    const bool use_vel_pred = (g_emitter_mesh_build_target == nullptr);
    const int64_t now_qpc = use_vel_pred ? qpc_now_ticks() : 0ll;
    const float elapsed_s = (use_vel_pred && st.qpc_ticks > 0ll && now_qpc > st.qpc_ticks)
        ? static_cast<float>(now_qpc - st.qpc_ticks) / static_cast<float>(qpc_freq_hz())
        : 0.0f;
    const float lead_s = (std::isfinite(elapsed_s) && elapsed_s > 0.0f)
        ? std::clamp(elapsed_s, 0.0f, 0.015f) : 0.0f;
    if (out_elapsed_s) *out_elapsed_s = elapsed_s;
    if (out_lead_s) *out_lead_s = lead_s;
    float dst_pos[3]{};
    float dhips_m = 0.0f;
    predict_hero_saber_hand_target(st.target_hand_pos, st.cam_vel, elapsed_s, st.frame_dt_s,
                                   dst_pos, &dhips_m);

    if (!math::compose_rigid_delta_from_bases(cur_hand, cur_basis, dst_pos, st.vr_hand_rows, out_wd)) {
        return false;
    }
    if (out_dst_pos) {
        out_dst_pos[0] = dst_pos[0];
        out_dst_pos[1] = dst_pos[1];
        out_dst_pos[2] = dst_pos[2];
    }

    if (out_dhand_m) {
        const float hx = cur_hand[0] - st.orig_weapon_pos[0];
        const float hy = cur_hand[1] - st.orig_weapon_pos[1];
        const float hz = cur_hand[2] - st.orig_weapon_pos[2];
        *out_dhand_m = std::sqrt(hx * hx + hy * hy + hz * hz);
    }
    if (out_dbasis_deg) {
        float deg = 0.0f;
        if (st.has_prev_orig_hand_basis) {
            const float tr =
                (cur_basis[0] * st.prev_orig_hand_basis[0] + cur_basis[1] * st.prev_orig_hand_basis[1] + cur_basis[2] * st.prev_orig_hand_basis[2]) +
                (cur_basis[3] * st.prev_orig_hand_basis[3] + cur_basis[4] * st.prev_orig_hand_basis[4] + cur_basis[5] * st.prev_orig_hand_basis[5]) +
                (cur_basis[6] * st.prev_orig_hand_basis[6] + cur_basis[7] * st.prev_orig_hand_basis[7] + cur_basis[8] * st.prev_orig_hand_basis[8]);
            const float c = std::clamp(0.5f * (tr - 1.0f), -1.0f, 1.0f);
            deg = std::acos(c) * (180.0f / 3.14159265f);
        }
        *out_dbasis_deg = deg;
    }
    if (out_dhips_m) {
        *out_dhips_m = dhips_m;
    }
    return true;
}

// Choke Point A1 — Render-Graph MultiTransform::getBoneTransform (0x141768AD0, vtable[6]):
// Covers BOTH direct bone-parented children (via TransformInstance::getParentBoneTransform 0x141764E16,
// e.g. Luke Skywalker hilt/blade/light on bone #184) AND grandchildren attached through a SubsetTransform
// (via SubsetTransform::getBoneTransform 0x141769092 tail-call), PLUS any unparented held lightsaber's
// own blade VFX / dynamic light children (via non-dereferenced equality tag g_local_3p_extra_saber_pose_prov).
// Runs ONLY for melee/lightsaber body-only Heroes (g_hero_3p_using_body_fallback == true).
uint8_t detour_multi_transform_get_bone(uintptr_t self, int32_t bone_index, float* out_linear_tf) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        return g_orig_multi_transform_get_bone(self, bone_index, out_linear_tf);
    }
    const uint8_t ret = g_orig_multi_transform_get_bone(self, bone_index, out_linear_tf);
    if (tl_in_mt_pose_read || ret == 0u || bone_index < 0 || out_linear_tf == nullptr ||
        !g_hero_3p_using_body_fallback.load(std::memory_order_acquire) ||
        !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire) ||
        !g_force_1p_heroes.load(std::memory_order_acquire)) {
        return ret;
    }
    const uintptr_t local_pp = g_local_3p_pose_provider.load(std::memory_order_acquire);
    const uintptr_t extra_pp = g_local_3p_extra_saber_pose_prov.load(std::memory_order_acquire);
    const bool is_local_body = (local_pp != 0 && self == local_pp);
    const bool is_extra_saber = (!is_local_body && extra_pp != 0 && self == extra_pp);
    if (!is_local_body && !is_extra_saber) {
        return ret;
    }

    Hero3pMeshDeltaState st{};
    {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        st = g_hero_3p_mesh_state;
    }
    const uint64_t now_ms = GetTickCount64();
    if (!st.active || now_ms < st.tick_ms || (now_ms - st.tick_ms) > 250ull) {
        return ret;
    }

    HeroAttachBoneClass bone_cls = is_extra_saber ? HeroAttachBoneClass::WeaponOrHand
                                                  : HeroAttachBoneClass::Unknown;
    HeroSamePoseBoneIndices pose_idx{};
    if (is_local_body) {
        std::lock_guard<std::mutex> alock(g_hero_arm_mutex);
        if (g_hero_arm_state.valid &&
            static_cast<uint32_t>(bone_index) < g_hero_arm_state.body_bone_count &&
            static_cast<uint32_t>(bone_index) < g_hero_arm_state.weapon_attach_mask.size()) {
            bone_cls = static_cast<HeroAttachBoneClass>(
                g_hero_arm_state.weapon_attach_mask[static_cast<uint32_t>(bone_index)]);
        }
        if (g_hero_arm_state.valid) {
            pose_idx.valid = true;
            pose_idx.bone_limit = g_hero_arm_state.body_bone_count;
            pose_idx.forearm_idx = g_hero_arm_state.forearm_idx;
            pose_idx.hand_idx = g_hero_arm_state.hand_idx;
            pose_idx.index_idx = g_hero_arm_state.hand_index_idx;
            pose_idx.middle_idx = g_hero_arm_state.hand_middle_idx;
            pose_idx.pinky_idx = g_hero_arm_state.hand_pinky_idx;
            pose_idx.thumb_idx = g_hero_arm_state.hand_thumb_idx;
            pose_idx.hips_idx = g_hero_arm_state.hips_idx;
        }
    }

    float src_tf[16]{};
    if (!mem::safe_read(reinterpret_cast<uintptr_t>(out_linear_tf), src_tf, sizeof(src_tf))) {
        return ret;
    }

    float effective_wd[16]{};
    std::memcpy(effective_wd, st.world_delta, sizeof(effective_wd));
    float check_hand_pos[3] = {st.orig_weapon_pos[0], st.orig_weapon_pos[1], st.orig_weapon_pos[2]};
    float used_dst_pos[3] = {st.target_hand_pos[0], st.target_hand_pos[1], st.target_hand_pos[2]};
    bool used_same_pose = false;
    float dhand_m = 0.0f, dbasis_deg = 0.0f, dhips_m = 0.0f;
    if (is_local_body && bone_cls != HeroAttachBoneClass::ExcludedBody &&
        pose_idx.valid && st.fist_align_active && st.has_vr_hand_rows) {
        tl_in_mt_pose_read = true;
        auto read_mt_bone_pos = [&](uint32_t b, float out_p[3]) -> bool {
            alignas(16) float tf[16]{};
            if (g_orig_multi_transform_get_bone(self, static_cast<int32_t>(b), tf) == 0u) {
                return false;
            }
            if (!std::isfinite(tf[12]) || !std::isfinite(tf[13]) || !std::isfinite(tf[14])) {
                return false;
            }
            out_p[0] = tf[12];
            out_p[1] = tf[13];
            out_p[2] = tf[14];
            return true;
        };
        used_same_pose = build_same_pose_hero_world_delta(
            st, pose_idx, read_mt_bone_pos, effective_wd, check_hand_pos,
            &dhand_m, &dbasis_deg, &dhips_m, used_dst_pos);
        tl_in_mt_pose_read = false;
    }

    const bool apply = should_transform_hero_attached_bone_transform(bone_cls, src_tf, check_hand_pos);
    alignas(16) float patched_tf[16]{};
    if (apply) {
        math::transform_frostbite_linear_transform(src_tf, effective_wd, patched_tf);
        std::memcpy(out_linear_tf, patched_tf, sizeof(patched_tf));
        g_hero_3p_bone_attach_hits.fetch_add(1, std::memory_order_relaxed);
        if (is_local_body) {
            g_hero_3p_hero_bone_attach_hits.fetch_add(1, std::memory_order_release);
            if (used_same_pose && st.has_vr_hand_rows) {
                record_hero_saber_stamp(now_ms, check_hand_pos, patched_tf + 12, used_dst_pos, st.vr_hand_rows, patched_tf);
            }
        }
    }

    const uint64_t diag_key = (static_cast<uint64_t>(static_cast<uint32_t>(bone_index)) << 2u) |
                              (is_extra_saber ? 2ull : 0ull) | (apply ? 1ull : 0ull);
    if (try_record_bone_diag_once(g_logged_tm_bone_count, g_logged_tm_bone_keys, diag_key)) {
        const float dx = src_tf[12] - check_hand_pos[0];
        const float dy = src_tf[13] - check_hand_pos[1];
        const float dz = src_tf[14] - check_hand_pos[2];
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        log::write("camera_hook: 3P Hero MultiTransform bone attach [%s/%s]: pp=0x%llX bone=#%d cls=%u dist=%.2fm samePose=%d(dH=%.2f dB=%.1f dHip=%.2f) (%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                   apply ? "PATCHED" : "SKIPPED",
                   is_extra_saber ? "extraSaber" : "heroBody",
                   static_cast<unsigned long long>(self),
                   bone_index,
                   static_cast<unsigned>(bone_cls),
                   dist,
                   used_same_pose ? 1 : 0, dhand_m, dbasis_deg, dhips_m,
                   src_tf[12], src_tf[13], src_tf[14],
                   apply ? patched_tf[12] : src_tf[12],
                   apply ? patched_tf[13] : src_tf[13],
                   apply ? patched_tf[14] : src_tf[14]);
    }
    return ret;
}

// Choke Point A2 — Render-Graph SubsetTransform::update (0x14176F5D0):
// Moves skinned multi-bone sub-models (e.g. double-bladed lightsabers / hilt+emitter sub-skeletons)
// that read parent bone matrices directly via MultiTransform::getTransformState (+0x48) instead of
// calling MultiTransform::getBoneTransform (+0x30). Exact pointer check *(self+0x18) == local_pp.
void detour_subset_transform_update(uintptr_t self) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_subset_transform_update(self);
        return;
    }
    g_orig_subset_transform_update(self);
    if (!is_user_ptr(self) ||
        !g_hero_3p_using_body_fallback.load(std::memory_order_acquire) ||
        !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire) ||
        !g_force_1p_heroes.load(std::memory_order_acquire)) {
        return;
    }
    const uintptr_t local_pp = g_local_3p_pose_provider.load(std::memory_order_acquire);
    uintptr_t parent = 0;
    if (local_pp == 0 ||
        !mem::safe_read(self + engine::offsets::kTransformInstanceParentOffset, &parent, sizeof(parent)) ||
        parent != local_pp) {
        return;
    }

    uintptr_t static_st = 0;
    uintptr_t mapping = 0;
    uintptr_t out_bones = 0;
    uint32_t map_cnt = 0u;
    uint32_t out_cnt = 0u;
    uint8_t has_origin = 0u;
    if (!mem::safe_read(self + engine::offsets::kTransformInstanceStaticStateOffset, &static_st, sizeof(static_st)) ||
        !is_user_ptr(static_st) ||
        !mem::safe_read(static_st + 0x08ull, &mapping, sizeof(mapping)) || !is_user_ptr(mapping) ||
        !mem::safe_read(mapping + 0x04ull, &map_cnt, sizeof(map_cnt)) ||
        !mem::safe_read(self + engine::offsets::kSubsetTransformOutBonesOffset, &out_bones, sizeof(out_bones)) ||
        !is_user_ptr(out_bones) ||
        !mem::safe_read(self + engine::offsets::kSubsetTransformOutBoneCountOffset, &out_cnt, sizeof(out_cnt)) ||
        !mem::safe_read(self + engine::offsets::kSubsetTransformHasOriginOffset, &has_origin, sizeof(has_origin))) {
        return;
    }
    const uint32_t bone_cnt = std::min<uint32_t>(std::min<uint32_t>(map_cnt, out_cnt), 64u);
    if (bone_cnt == 0u) {
        return;
    }

    Hero3pMeshDeltaState st{};
    {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        st = g_hero_3p_mesh_state;
    }
    const uint64_t now_ms = GetTickCount64();
    if (!st.active || now_ms < st.tick_ms || (now_ms - st.tick_ms) > 250ull) {
        return;
    }

    float origin[4]{};
    float ox = 0.0f, oy = 0.0f, oz = 0.0f;
    if (has_origin != 0u &&
        mem::safe_read(self + engine::offsets::kSubsetTransformOriginOffset, origin, sizeof(origin)) &&
        std::isfinite(origin[0]) && std::isfinite(origin[1]) && std::isfinite(origin[2])) {
        ox = origin[0];
        oy = origin[1];
        oz = origin[2];
    }

    std::array<uint8_t, kMaxHeroBodyBones> attach_mask{};
    uint32_t body_bone_cnt = 0u;
    HeroSamePoseBoneIndices pose_idx{};
    {
        std::lock_guard<std::mutex> alock(g_hero_arm_mutex);
        if (g_hero_arm_state.valid) {
            body_bone_cnt = std::min<uint32_t>(g_hero_arm_state.body_bone_count,
                                               static_cast<uint32_t>(attach_mask.size()));
            attach_mask = g_hero_arm_state.weapon_attach_mask;
            pose_idx.valid = true;
            pose_idx.bone_limit = g_hero_arm_state.body_bone_count;
            pose_idx.forearm_idx = g_hero_arm_state.forearm_idx;
            pose_idx.hand_idx = g_hero_arm_state.hand_idx;
            pose_idx.index_idx = g_hero_arm_state.hand_index_idx;
            pose_idx.middle_idx = g_hero_arm_state.hand_middle_idx;
            pose_idx.pinky_idx = g_hero_arm_state.hand_pinky_idx;
            pose_idx.thumb_idx = g_hero_arm_state.hand_thumb_idx;
            pose_idx.hips_idx = g_hero_arm_state.hips_idx;
        }
    }

    float effective_wd[16]{};
    std::memcpy(effective_wd, st.world_delta, sizeof(effective_wd));
    float check_hand_pos[3] = {st.orig_weapon_pos[0], st.orig_weapon_pos[1], st.orig_weapon_pos[2]};
    if (!tl_in_mt_pose_read && pose_idx.valid && st.fist_align_active && st.has_vr_hand_rows &&
        g_orig_multi_transform_get_bone != nullptr) {
        tl_in_mt_pose_read = true;
        auto read_mt_bone_pos = [&](uint32_t b, float out_p[3]) -> bool {
            alignas(16) float tf[16]{};
            if (g_orig_multi_transform_get_bone(parent, static_cast<int32_t>(b), tf) == 0u) {
                return false;
            }
            if (!std::isfinite(tf[12]) || !std::isfinite(tf[13]) || !std::isfinite(tf[14])) {
                return false;
            }
            out_p[0] = tf[12];
            out_p[1] = tf[13];
            out_p[2] = tf[14];
            return true;
        };
        build_same_pose_hero_world_delta(st, pose_idx, read_mt_bone_pos, effective_wd, check_hand_pos);
        tl_in_mt_pose_read = false;
    }

    const uintptr_t parent_idx_base = mapping + 0x10ull + static_cast<uintptr_t>(map_cnt) * 0x40ull;
    const float rx = effective_wd[0], ry = effective_wd[1], rz = effective_wd[2];
    const float ux = effective_wd[4], uy = effective_wd[5], uz = effective_wd[6];
    const float fx = effective_wd[8], fy = effective_wd[9], fz = effective_wd[10];
    const float tx = effective_wd[12], ty = effective_wd[13], tz = effective_wd[14];

    uint32_t patched_cnt = 0u;
    int32_t first_pbone = -1;
    for (uint32_t i = 0; i < bone_cnt; ++i) {
        uint32_t pbone = 0xFFFFFFFFu;
        if (!mem::safe_read(parent_idx_base + static_cast<uintptr_t>(i) * 4ull, &pbone, sizeof(pbone))) {
            continue;
        }
        if (first_pbone < 0) first_pbone = static_cast<int32_t>(pbone);
        const HeroAttachBoneClass cls = (pbone < body_bone_cnt)
            ? static_cast<HeroAttachBoneClass>(attach_mask[pbone])
            : HeroAttachBoneClass::Unknown;
        float sb[12]{};
        if (!mem::safe_read(out_bones + static_cast<uintptr_t>(i) * 48ull, sb, sizeof(sb))) {
            continue;
        }
        const float wx = sb[3] + ox;
        const float wy = sb[7] + oy;
        const float wz = sb[11] + oz;
        const float src_tf[16] = {
            sb[0], sb[4], sb[8],  0.0f,
            sb[1], sb[5], sb[9],  0.0f,
            sb[2], sb[6], sb[10], 0.0f,
            wx,    wy,    wz,     1.0f,
        };
        if (!should_transform_hero_attached_bone_transform(cls, src_tf, check_hand_pos)) {
            continue;
        }
        float db[12]{};
        for (int col = 0; col < 3; ++col) {
            const float bx = sb[0 + col];
            const float by = sb[4 + col];
            const float bz = sb[8 + col];
            db[0 + col] = bx * rx + by * ux + bz * fx;
            db[4 + col] = bx * ry + by * uy + bz * fy;
            db[8 + col] = bx * rz + by * uz + bz * fz;
        }
        db[3]  = wx * rx + wy * ux + wz * fx + tx - ox;
        db[7]  = wx * ry + wy * uy + wz * fy + ty - oy;
        db[11] = wx * rz + wy * uz + wz * fz + tz - oz;
        std::memcpy(reinterpret_cast<void*>(out_bones + static_cast<uintptr_t>(i) * 48ull), db, sizeof(db));
        ++patched_cnt;
    }

    if (patched_cnt > 0u) {
        g_hero_3p_bone_attach_hits.fetch_add(1, std::memory_order_relaxed);
        g_hero_3p_hero_bone_attach_hits.fetch_add(1, std::memory_order_release);
    }

    const uint64_t skey = (static_cast<uint64_t>(self) & ~1ull) | (patched_cnt > 0u ? 1ull : 0ull);
    if (try_record_bone_diag_once(g_logged_subset_count, g_logged_subset_keys, skey)) {
        log::write("camera_hook: 3P Hero SubsetTransform [%s]: self=0x%llX parent=0x%llX bones=%u patched=%u firstPbone=#%d hasOrg=%u",
                   patched_cnt > 0u ? "PATCHED" : "SKIPPED",
                   static_cast<unsigned long long>(self),
                   static_cast<unsigned long long>(parent),
                   bone_cnt, patched_cnt, first_pbone, static_cast<unsigned>(has_origin));
    }
}

// Choke Point B — Component / Blueprint Bone Outputs (0x140D0AA30, 0x140D09880 & 0x140D04D00 -> 0x1408477E0):
// Intercepts world-space AntAnimatableInstance::getBoneTransform on the local melee/lightsaber Hero.
// Inside GameAnimatable::updateBoneOutputs/updateBoundEntity accepts WeaponOrHand & near-hand Unknown;
// outside those scopes (e.g. GameAnimatable::getBoneTransform 0x140D04D00 / ClientBoneComponent /
// WeaponWorldTransformEntity) strictly restricts to explicit WeaponOrHand bones so physics/camera/AI
// queries (Head/Spine/Hips/Root/Trajectory/Legs) are never affected.
void detour_game_anim_update_bone_outputs(uintptr_t bone_outputs) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_game_anim_bone_outputs(bone_outputs);
        return;
    }
    const bool prev = tl_in_hero_anim_bone_output;
    tl_in_hero_anim_bone_output = true;
    g_orig_game_anim_bone_outputs(bone_outputs);
    tl_in_hero_anim_bone_output = prev;
}

void detour_game_anim_update_bound_entity(uintptr_t bound_obj, uintptr_t game_anim, uintptr_t prop_ctx) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_game_anim_bound_entity(bound_obj, game_anim, prop_ctx);
        return;
    }
    const bool prev = tl_in_hero_anim_bone_output;
    tl_in_hero_anim_bone_output = true;
    g_orig_game_anim_bound_entity(bound_obj, game_anim, prop_ctx);
    tl_in_hero_anim_bone_output = prev;
}

void detour_ant_get_bone_transform(uintptr_t anim_inst,
                                   int32_t bone_index,
                                   float* out_linear_tf,
                                   uint8_t world_space) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_ant_get_bone_transform(anim_inst, bone_index, out_linear_tf, world_space);
        return;
    }
    g_orig_ant_get_bone_transform(anim_inst, bone_index, out_linear_tf, world_space);
    if (tl_in_ant_pose_read || world_space == 0u || bone_index < 0 || out_linear_tf == nullptr ||
        !g_hero_3p_using_body_fallback.load(std::memory_order_acquire) ||
        !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire) ||
        !g_force_1p_heroes.load(std::memory_order_acquire)) {
        return;
    }
    const uintptr_t local_anim = g_local_3p_anim_inst.load(std::memory_order_acquire);
    if (local_anim == 0 || anim_inst != local_anim) {
        return;
    }

    Hero3pMeshDeltaState st{};
    {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        st = g_hero_3p_mesh_state;
    }
    const uint64_t now_ms = GetTickCount64();
    if (!st.active || now_ms < st.tick_ms || (now_ms - st.tick_ms) > 250ull) {
        return;
    }

    bool use_left_arm = false;
    bool have_precomputed_cls = false;
    HeroAttachBoneClass bone_cls = HeroAttachBoneClass::Unknown;
    HeroSamePoseBoneIndices pose_idx{};
    {
        std::lock_guard<std::mutex> alock(g_hero_arm_mutex);
        if (g_hero_arm_state.valid) {
            use_left_arm = g_hero_arm_state.use_left_arm;
            pose_idx.valid = true;
            pose_idx.bone_limit = g_hero_arm_state.gp_bone_count;
            pose_idx.forearm_idx = g_hero_arm_state.gp_forearm_idx;
            pose_idx.hand_idx = g_hero_arm_state.gp_hand_idx;
            pose_idx.index_idx = g_hero_arm_state.gp_index_idx;
            pose_idx.middle_idx = g_hero_arm_state.gp_middle_idx;
            pose_idx.pinky_idx = g_hero_arm_state.gp_pinky_idx;
            pose_idx.thumb_idx = g_hero_arm_state.gp_thumb_idx;
            pose_idx.hips_idx = g_hero_arm_state.gp_hips_idx;
            if (g_hero_arm_state.has_gp_attach_mask &&
                static_cast<uint32_t>(bone_index) < g_hero_arm_state.gp_bone_count &&
                static_cast<uint32_t>(bone_index) < g_hero_arm_state.gp_weapon_attach_mask.size()) {
                bone_cls = static_cast<HeroAttachBoneClass>(
                    g_hero_arm_state.gp_weapon_attach_mask[static_cast<uint32_t>(bone_index)]);
                have_precomputed_cls = true;
            }
        }
    }
    char bone_name[64]{};
    if (!have_precomputed_cls) {
        read_gameplay_bone_name(g_local_3p_skel_asset.load(std::memory_order_acquire),
                                bone_index, bone_name, sizeof(bone_name));
        bone_cls = classify_hero_attached_bone_name(bone_name, use_left_arm);
    }

    float src_tf[16]{};
    if (!mem::safe_read(reinterpret_cast<uintptr_t>(out_linear_tf), src_tf, sizeof(src_tf))) {
        return;
    }

    const bool in_scope = tl_in_hero_anim_bone_output;
    float effective_wd[16]{};
    std::memcpy(effective_wd, st.world_delta, sizeof(effective_wd));
    float check_hand_pos[3] = {st.orig_weapon_pos[0], st.orig_weapon_pos[1], st.orig_weapon_pos[2]};
    float used_dst_pos[3] = {st.target_hand_pos[0], st.target_hand_pos[1], st.target_hand_pos[2]};
    bool used_same_pose = false;
    float dhand_m = 0.0f, dbasis_deg = 0.0f, dhips_m = 0.0f, stamp_el = 0.0f, stamp_ld = 0.0f;
    if ((in_scope || bone_cls == HeroAttachBoneClass::WeaponOrHand) &&
        bone_cls != HeroAttachBoneClass::ExcludedBody &&
        pose_idx.valid && st.fist_align_active && st.has_vr_hand_rows) {
        tl_in_ant_pose_read = true;
        auto read_ant_bone_pos = [&](uint32_t b, float out_p[3]) -> bool {
            alignas(16) float tf[16]{};
            g_orig_ant_get_bone_transform(anim_inst, static_cast<int32_t>(b), tf, 1u);
            if (!std::isfinite(tf[12]) || !std::isfinite(tf[13]) || !std::isfinite(tf[14])) {
                return false;
            }
            out_p[0] = tf[12];
            out_p[1] = tf[13];
            out_p[2] = tf[14];
            return true;
        };
        used_same_pose = build_same_pose_hero_world_delta(
            st, pose_idx, read_ant_bone_pos, effective_wd, check_hand_pos,
            &dhand_m, &dbasis_deg, &dhips_m, used_dst_pos, &stamp_el, &stamp_ld);
        tl_in_ant_pose_read = false;
    }

    const bool apply = should_transform_hero_anim_bone_output(bone_cls, in_scope, src_tf, check_hand_pos);
    alignas(16) float patched_tf[16]{};
    if (apply) {
        math::transform_frostbite_linear_transform(src_tf, effective_wd, patched_tf);
        std::memcpy(out_linear_tf, patched_tf, sizeof(patched_tf));
        g_hero_3p_bone_attach_hits.fetch_add(1, std::memory_order_relaxed);
        g_hero_3p_hero_bone_attach_hits.fetch_add(1, std::memory_order_release);
        if (tl_cur_transform_query_entity != 0) {
            discover_hero_visual_tqe_once(tl_cur_transform_query_entity);
        }
        if (used_same_pose && st.has_vr_hand_rows &&
            is_hero_saber_visual_tqe_allowed(tl_cur_transform_query_entity)) {
            record_hero_saber_stamp(now_ms, check_hand_pos, patched_tf + 12, used_dst_pos, st.vr_hand_rows,
                                    patched_tf, stamp_el, stamp_ld, false);
        }
    }

    const uintptr_t ret_addr = reinterpret_cast<uintptr_t>(__builtin_return_address(0));
    const uintptr_t mod_base = engine::symbols().module_base;
    const uintptr_t ret_rva = (mod_base != 0 && ret_addr > mod_base) ? (ret_addr - mod_base) : ret_addr;
    const uint64_t diag_key = ((static_cast<uint64_t>(ret_rva) << 20u) ^
                               (static_cast<uint64_t>(static_cast<uint32_t>(bone_index)) << 2u)) |
                              (in_scope ? 2ull : 0ull) | (apply ? 1ull : 0ull);
    if (try_record_bone_diag_once(g_logged_anim_bone_count, g_logged_anim_bone_keys, diag_key)) {
        if (bone_name[0] == '\0') {
            read_gameplay_bone_name(g_local_3p_skel_asset.load(std::memory_order_acquire),
                                    bone_index, bone_name, sizeof(bone_name));
        }
        const float dx = src_tf[12] - check_hand_pos[0];
        const float dy = src_tf[13] - check_hand_pos[1];
        const float dz = src_tf[14] - check_hand_pos[2];
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        log::write("camera_hook: 3P Hero AnimBoneOutput [%s/sc=%d]: inst=0x%llX bone=#%d(%s) cls=%u ret=+0x%llX dist=%.2fm samePose=%d(dH=%.2f dB=%.1f dHip=%.2f) (%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                   apply ? "PATCHED" : "SKIPPED",
                   in_scope ? 1 : 0,
                   static_cast<unsigned long long>(anim_inst),
                   bone_index,
                   bone_name[0] ? bone_name : "?",
                   static_cast<unsigned>(bone_cls),
                   static_cast<unsigned long long>(ret_rva),
                   dist,
                   used_same_pose ? 1 : 0, dhand_m, dbasis_deg, dhips_m,
                   src_tf[12], src_tf[13], src_tf[14],
                   apply ? patched_tf[12] : src_tf[12],
                   apply ? patched_tf[13] : src_tf[13],
                   apply ? patched_tf[14] : src_tf[14]);
    }
}

void mark_mrc_entries_dirty(uintptr_t mrc) {
    uintptr_t entries_begin = 0;
    uintptr_t entries_end = 0;
    if (!mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &entries_begin, sizeof(entries_begin)) ||
        !mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &entries_end, sizeof(entries_end)) ||
        !is_user_ptr(entries_begin) || entries_end <= entries_begin) {
        return;
    }
    const size_t bytes = static_cast<size_t>(entries_end - entries_begin);
    const size_t count = bytes / engine::offsets::kMrcEntrySize;
    if ((bytes % engine::offsets::kMrcEntrySize) != 0u || count == 0u || count > 32u) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        auto* ef = reinterpret_cast<uint8_t*>(
            entries_begin + i * engine::offsets::kMrcEntrySize + engine::offsets::kMrcEntryFlagsOffset);
        *ef |= engine::offsets::kMrcEntryDirtyTransformFlag;
    }
}

void detour_mrc_apply_view_filter(uintptr_t filter_ctx, uintptr_t mesh_model) {
    if (g_process_exiting.load(std::memory_order_acquire) ||
        !tl_hero_view_unexclude.active || !is_user_ptr(filter_ctx) || !is_user_ptr(mesh_model)) {
        g_orig_mrc_apply_view_filter(filter_ctx, mesh_model);
        return;
    }
    uintptr_t ctx_mrc = 0;
    if (!mem::safe_read(filter_ctx, &ctx_mrc, sizeof(ctx_mrc))) {
        g_orig_mrc_apply_view_filter(filter_ctx, mesh_model);
        return;
    }

    // Selective arm/hand MeshInstance un-exclude on the Hero's root body MeshModel (entry 0):
    // un-excludes ONLY skinned MeshInstances that reference the kept weapon forearm/hand bones
    // (or hides ALL body instances when body_arm_inst_count == 0, e.g. Left-Handed Hero mode),
    // while unconditionally masking Main Eye View bits (Root0/Root1) off every excluded MeshInstance
    // (Head/Hair/Helmet/Cape/Cloak/Skirt/Hood) so GPU cloth capes can never leak into either VR eye.
    if (tl_hero_view_unexclude.body_mm != 0 &&
        ctx_mrc == tl_hero_view_unexclude.mrc &&
        mesh_model == tl_hero_view_unexclude.body_mm &&
        (tl_hero_view_unexclude.body_arm_inst_count > 0u || tl_hero_view_unexclude.main_eye_view_bits != 0ull)) {
        uintptr_t orig_a8 = 0;
        uintptr_t orig_b0 = 0;
        const bool have_a8 = mem::safe_read(mesh_model + engine::offsets::kMeshModelIncludeViewOffset,
                                            &orig_a8, sizeof(orig_a8));
        const bool have_b0 = mem::safe_read(mesh_model + engine::offsets::kMeshModelExcludeViewOffset,
                                            &orig_b0, sizeof(orig_b0));
        const uint64_t main_eye_bits = tl_hero_view_unexclude.main_eye_view_bits;
        if ((have_a8 && orig_a8 != 0) || (have_b0 && orig_b0 != 0) || main_eye_bits != 0ull) {
            struct SavedBodyInst {
                uintptr_t inst = 0;
                uintptr_t orig_d0 = 0;
                uintptr_t orig_d8 = 0;
                uint16_t orig_e2 = 0;
                bool is_arm = false;
                bool modified = false;
            };
            std::array<SavedBodyInst, kMaxHeroBodyInsts> saved_bi{};
            size_t saved_bi_cnt = 0u;
            uintptr_t inst_arr = 0;
            uint32_t inst_cnt = 0u;
            if (mem::safe_read(mesh_model + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
                is_user_ptr(inst_arr) &&
                mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
                inst_cnt > 0u && inst_cnt <= 64u) {
                const size_t n = std::min<size_t>(inst_cnt, kMaxHeroBodyInsts);
                const uintptr_t zero = 0;
                for (size_t i = 0; i < n; ++i) {
                    uintptr_t inst = 0;
                    if (!mem::safe_read(inst_arr + i * 8ull, &inst, sizeof(inst)) || !is_user_ptr(inst)) {
                        continue;
                    }
                    bool is_arm_inst = false;
                    for (size_t k = 0; k < tl_hero_view_unexclude.body_arm_inst_count; ++k) {
                        if (tl_hero_view_unexclude.body_arm_insts[k] == inst) {
                            is_arm_inst = true;
                            break;
                        }
                    }
                    uintptr_t d0 = 0;
                    uintptr_t d8 = 0;
                    uint16_t e2 = 0u;
                    if (!mem::safe_read(inst + engine::offsets::kMeshInstanceIncludeViewOffset, &d0, sizeof(d0)) ||
                        !mem::safe_read(inst + engine::offsets::kMeshInstanceExcludeViewOffset, &d8, sizeof(d8)) ||
                        !mem::safe_read(inst + engine::offsets::kMeshInstanceFlagsE2Offset, &e2, sizeof(e2))) {
                        continue;
                    }
                    saved_bi[saved_bi_cnt] = {inst, d0, d8, e2, is_arm_inst, true};
                    ++saved_bi_cnt;
                    if (is_arm_inst) {
                        if (d0 != 0) {
                            std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceIncludeViewOffset),
                                        &zero, sizeof(zero));
                        }
                        if (d8 != 0) {
                            std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceExcludeViewOffset),
                                        &zero, sizeof(zero));
                        }
                    } else {
                        // Keep Head/Hair/Helmet/Cape MeshInstances camera-culled by pinning orig_a8/orig_b0
                        // and clearing the inherit bit (0x20) during this filter pass.
                        if (have_a8 && orig_a8 != 0 && d0 != orig_a8) {
                            std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceIncludeViewOffset),
                                        &orig_a8, sizeof(orig_a8));
                        }
                        if (have_b0 && orig_b0 != 0 && d8 != orig_b0) {
                            std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceExcludeViewOffset),
                                        &orig_b0, sizeof(orig_b0));
                        }
                        const uint16_t no_inherit = static_cast<uint16_t>(e2 & ~engine::offsets::kMeshInstanceInheritViewFlag);
                        if (no_inherit != e2) {
                            std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceFlagsE2Offset),
                                        &no_inherit, sizeof(no_inherit));
                        }
                    }
                }
            }
            const uintptr_t zero = 0;
            if (have_a8 && orig_a8 != 0) {
                std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelIncludeViewOffset),
                            &zero, sizeof(zero));
            }
            if (have_b0 && orig_b0 != 0) {
                std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelExcludeViewOffset),
                            &zero, sizeof(zero));
            }

            g_orig_mrc_apply_view_filter(filter_ctx, mesh_model);

            // Unconditionally clear Main Eye View bits (Root0 + Root1) from subEntry->visibleViewsMask
            // (+0x150) on every excluded MeshInstance (Cape, Head, Hair, Helmet, Skirt, Hood) while
            // leaving all Shadow Cascade bits (viewType != 0) intact. Verified at 0x140F5818C:
            // ModelRenderCache::draw tests subEntry+0x150 unconditionally before rendering each view.
            if (main_eye_bits != 0ull) {
                for (size_t i = 0; i < saved_bi_cnt; ++i) {
                    const auto& sb = saved_bi[i];
                    if (sb.is_arm) continue;
                    uintptr_t sub_ptr = 0;
                    uint64_t vis_mask = 0u;
                    if (mem::safe_read(sb.inst + engine::offsets::kMeshInstanceSubEntryPtrOffset,
                                       &sub_ptr, sizeof(sub_ptr)) &&
                        is_user_ptr(sub_ptr) &&
                        mem::safe_read(sub_ptr + engine::offsets::kSubEntryVisibleViewsMaskOffset,
                                       &vis_mask, sizeof(vis_mask))) {
                        const uint64_t masked_vis = mask_hero_excluded_mesh_views(vis_mask, main_eye_bits);
                        if (masked_vis != vis_mask) {
                            std::memcpy(reinterpret_cast<void*>(sub_ptr + engine::offsets::kSubEntryVisibleViewsMaskOffset),
                                        &masked_vis, sizeof(masked_vis));
                        }
                    }
                }
            }

            uintptr_t prev_flt_log = g_logged_hero_body_filter_mm.load(std::memory_order_relaxed);
            if (prev_flt_log != mesh_model &&
                g_logged_hero_body_filter_mm.compare_exchange_strong(prev_flt_log, mesh_model, std::memory_order_relaxed)) {
                std::string fdiag;
                for (size_t i = 0; i < saved_bi_cnt; ++i) {
                    const auto& sb = saved_bi[i];
                    uintptr_t def_ptr = 0;
                    uintptr_t sub_ptr = 0;
                    uint64_t vis_mask = 0u;
                    uint8_t sf0 = 0u;
                    mem::safe_read(sb.inst + engine::offsets::kMeshInstanceDeformerOffset, &def_ptr, sizeof(def_ptr));
                    if (mem::safe_read(sb.inst + engine::offsets::kMeshInstanceSubEntryPtrOffset, &sub_ptr, sizeof(sub_ptr)) &&
                        is_user_ptr(sub_ptr)) {
                        mem::safe_read(sub_ptr, &sf0, sizeof(sf0));
                        mem::safe_read(sub_ptr + engine::offsets::kSubEntryVisibleViewsMaskOffset, &vis_mask, sizeof(vis_mask));
                    }
                    char seg[96]{};
                    std::snprintf(seg, sizeof(seg), "%s%zu(a=%d d8=0x%llX e2=0x%X def=%d sf=0x%02X vis=0x%llX)",
                                  fdiag.empty() ? "" : " ", i, sb.is_arm ? 1 : 0,
                                  static_cast<unsigned long long>(sb.orig_d8),
                                  static_cast<unsigned>(sb.orig_e2),
                                  def_ptr != 0 ? 1 : 0,
                                  static_cast<unsigned>(sf0),
                                  static_cast<unsigned long long>(vis_mask));
                    fdiag += seg;
                }
                log::write("camera_hook: 3P Hero body arm-inst view-filter active: mrc=0x%llX body_mm=0x%llX origA8=0x%llX origB0=0x%llX mainEyeBits=0x%llX [%s]",
                           static_cast<unsigned long long>(ctx_mrc),
                           static_cast<unsigned long long>(mesh_model),
                           static_cast<unsigned long long>(orig_a8),
                           static_cast<unsigned long long>(orig_b0),
                           static_cast<unsigned long long>(main_eye_bits),
                           fdiag.c_str());
            }

            // Restore body_mm & all MeshInstances immediately so 0x140F547DF still propagates
            // orig_b0 to non-weapon children and Frostbite CPU state stays untouched.
            if (have_a8 && orig_a8 != 0) {
                std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelIncludeViewOffset),
                            &orig_a8, sizeof(orig_a8));
            }
            if (have_b0 && orig_b0 != 0) {
                std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelExcludeViewOffset),
                            &orig_b0, sizeof(orig_b0));
            }
            auto* mrc_f = reinterpret_cast<uint8_t*>(ctx_mrc + engine::offsets::kMrcFlagsOffset);
            *mrc_f |= engine::offsets::kMrcHasViewFilterFlag;
            for (size_t i = 0; i < saved_bi_cnt; ++i) {
                const auto& sb = saved_bi[i];
                if (!sb.modified) continue;
                std::memcpy(reinterpret_cast<void*>(sb.inst + engine::offsets::kMeshInstanceIncludeViewOffset),
                            &sb.orig_d0, sizeof(sb.orig_d0));
                std::memcpy(reinterpret_cast<void*>(sb.inst + engine::offsets::kMeshInstanceExcludeViewOffset),
                            &sb.orig_d8, sizeof(sb.orig_d8));
                std::memcpy(reinterpret_cast<void*>(sb.inst + engine::offsets::kMeshInstanceFlagsE2Offset),
                            &sb.orig_e2, sizeof(sb.orig_e2));
            }
            return;
        }
    }

    uintptr_t parent_mm = 0;
    mem::safe_read(mesh_model + engine::offsets::kMeshModelParentOffset, &parent_mm, sizeof(parent_mm));
    if (!should_unexclude_hero_3p_weapon_mesh_model(
            tl_hero_view_unexclude.mrc, ctx_mrc, mesh_model, parent_mm,
            tl_hero_view_unexclude.weapon_mms.data(), tl_hero_view_unexclude.count)) {
        g_orig_mrc_apply_view_filter(filter_ctx, mesh_model);
        return;
    }

    // Track matched weapon descendants so multi-level weapon attachments also stay visible.
    bool already_listed = false;
    for (size_t i = 0; i < tl_hero_view_unexclude.count; ++i) {
        if (tl_hero_view_unexclude.weapon_mms[i] == mesh_model) {
            already_listed = true;
            break;
        }
    }
    if (!already_listed && tl_hero_view_unexclude.count < tl_hero_view_unexclude.weapon_mms.size()) {
        tl_hero_view_unexclude.weapon_mms[tl_hero_view_unexclude.count++] = mesh_model;
    }

    // When the Hero 1P camera enters SoldierCameraComponentData::CameraCullSphereRadius,
    // ClientSoldierEntity::applyCameraCullToModel (0x1416E5B10) sets excludeViewHandle (+0xB0)
    // on the Hero's root 3P Model, and 0x140F547DF propagates it to all child MeshModels —
    // hiding the 3P weapon in Root0/Root1 while leaving its shadow active. Temporarily clear
    // include/exclude view handles ONLY for the active weapon MeshModel and its MeshInstances
    // so the 6DOF weapon renders in both eyes while the Hero's body/head stays camera-culled.
    uintptr_t orig_a8 = 0;
    uintptr_t orig_b0 = 0;
    const bool have_a8 = mem::safe_read(mesh_model + engine::offsets::kMeshModelIncludeViewOffset,
                                        &orig_a8, sizeof(orig_a8));
    const bool have_b0 = mem::safe_read(mesh_model + engine::offsets::kMeshModelExcludeViewOffset,
                                        &orig_b0, sizeof(orig_b0));

    struct SavedInstFilter {
        uintptr_t inst = 0;
        uintptr_t orig_d0 = 0;
        uintptr_t orig_d8 = 0;
    };
    constexpr size_t kMaxInstFilters = 16u;
    std::array<SavedInstFilter, kMaxInstFilters> saved_insts{};
    size_t saved_inst_cnt = 0u;
    uintptr_t sample_orig_d8 = 0;

    uintptr_t inst_arr = 0;
    uint32_t inst_cnt = 0u;
    if (mem::safe_read(mesh_model + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
        is_user_ptr(inst_arr) &&
        mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
        inst_cnt > 0u && inst_cnt <= 64u) {
        const size_t n = std::min<size_t>(inst_cnt, kMaxInstFilters);
        const uintptr_t zero = 0;
        for (size_t i = 0; i < n; ++i) {
            uintptr_t inst = 0;
            if (!mem::safe_read(inst_arr + i * 8ull, &inst, sizeof(inst)) || !is_user_ptr(inst)) {
                continue;
            }
            uintptr_t d0 = 0;
            uintptr_t d8 = 0;
            if (!mem::safe_read(inst + engine::offsets::kMeshInstanceIncludeViewOffset, &d0, sizeof(d0)) ||
                !mem::safe_read(inst + engine::offsets::kMeshInstanceExcludeViewOffset, &d8, sizeof(d8))) {
                continue;
            }
            if (d0 != 0 || d8 != 0) {
                if (sample_orig_d8 == 0 && d8 != 0) {
                    sample_orig_d8 = d8;
                }
                saved_insts[saved_inst_cnt++] = {inst, d0, d8};
                if (d0 != 0) {
                    std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceIncludeViewOffset),
                                &zero, sizeof(zero));
                }
                if (d8 != 0) {
                    std::memcpy(reinterpret_cast<void*>(inst + engine::offsets::kMeshInstanceExcludeViewOffset),
                                &zero, sizeof(zero));
                }
            }
        }
    }

    const bool cleared_mm = (have_a8 && orig_a8 != 0) || (have_b0 && orig_b0 != 0);
    const uintptr_t zero = 0;
    if (have_a8 && orig_a8 != 0) {
        std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelIncludeViewOffset),
                    &zero, sizeof(zero));
    }
    if (have_b0 && orig_b0 != 0) {
        std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelExcludeViewOffset),
                    &zero, sizeof(zero));
    }

    g_orig_mrc_apply_view_filter(filter_ctx, mesh_model);

    // Restore original view handles immediately so Frostbite persistent CPU state stays untouched.
    if (have_a8 && orig_a8 != 0) {
        std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelIncludeViewOffset),
                    &orig_a8, sizeof(orig_a8));
    }
    if (have_b0 && orig_b0 != 0) {
        std::memcpy(reinterpret_cast<void*>(mesh_model + engine::offsets::kMeshModelExcludeViewOffset),
                    &orig_b0, sizeof(orig_b0));
    }
    for (size_t i = 0; i < saved_inst_cnt; ++i) {
        if (saved_insts[i].orig_d0 != 0) {
            std::memcpy(reinterpret_cast<void*>(saved_insts[i].inst + engine::offsets::kMeshInstanceIncludeViewOffset),
                        &saved_insts[i].orig_d0, sizeof(saved_insts[i].orig_d0));
        }
        if (saved_insts[i].orig_d8 != 0) {
            std::memcpy(reinterpret_cast<void*>(saved_insts[i].inst + engine::offsets::kMeshInstanceExcludeViewOffset),
                        &saved_insts[i].orig_d8, sizeof(saved_insts[i].orig_d8));
        }
    }

    if (cleared_mm || saved_inst_cnt > 0u) {
        auto* mrc_f = reinterpret_cast<uint8_t*>(ctx_mrc + engine::offsets::kMrcFlagsOffset);
        *mrc_f |= engine::offsets::kMrcHasViewFilterFlag;
        g_hero_3p_weapon_unexclude_hits.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_hero_3p_unexclude_once.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero weapon main-view un-exclude active: mrc=0x%llX mm=0x%llX origA8=0x%llX origB0=0x%llX origD8=0x%llX instCleared=%zu (Hero body stays camera-culled)",
                       static_cast<unsigned long long>(ctx_mrc),
                       static_cast<unsigned long long>(mesh_model),
                       static_cast<unsigned long long>(orig_a8),
                       static_cast<unsigned long long>(orig_b0),
                       static_cast<unsigned long long>(sample_orig_d8),
                       saved_inst_cnt);
        }
    }
}

bool upload_hero_bone_override_slot(uintptr_t mrc,
                                    const HeroBoneOverrideItem& item,
                                    uint64_t frame_gen,
                                    bool vd_exact,
                                    uint32_t& out_slot_off,
                                    uint32_t& out_prev_off,
                                    uintptr_t* out_cur_table = nullptr,
                                    uint32_t* out_bone_handle = nullptr) {
    const uintptr_t target_mm = item.mm;
    if (target_mm == 0 || item.entry == 0 || item.bones == nullptr) {
        return false;
    }

    HeroArmSkinningUploadCacheEntry* cache_slot = nullptr;
    for (auto& ce : g_hero_bone_upload_cache) {
        if (ce.mm == target_mm) {
            cache_slot = &ce;
            break;
        }
    }
    if (cache_slot == nullptr) {
        for (auto& ce : g_hero_bone_upload_cache) {
            if (ce.mm == 0) {
                cache_slot = &ce;
                break;
            }
        }
        if (cache_slot == nullptr) {
            cache_slot = &g_hero_bone_upload_cache[0];
        }
    }

    const uintptr_t skin_mgr_global = engine::symbols().skinning_buffer_mgr_ptr;
    uintptr_t skin_mgr = 0;
    uintptr_t cur_table = 0;
    uintptr_t prev_table = 0;
    uint32_t bone_handle = 0xFFFFFFFFu;
    if (skin_mgr_global != 0 &&
        mem::safe_read(skin_mgr_global, &skin_mgr, sizeof(skin_mgr)) && is_user_ptr(skin_mgr)) {
        mem::safe_read(skin_mgr + engine::offsets::kSkinningMgrCurTableOffset, &cur_table, sizeof(cur_table));
        mem::safe_read(skin_mgr + engine::offsets::kSkinningMgrPrevTableOffset, &prev_table, sizeof(prev_table));
    }
    mem::safe_read(target_mm + engine::offsets::kMeshModelBoneBufferHandleOffset, &bone_handle, sizeof(bone_handle));
    if (out_cur_table != nullptr) *out_cur_table = cur_table;
    if (out_bone_handle != nullptr) *out_bone_handle = bone_handle;

    if (cache_slot->mm == target_mm &&
        cache_slot->frame_gen == frame_gen &&
        cache_slot->cur_off < engine::offsets::kSkinningSlotNotUploaded) {
        // Right Eye (Root1) and ClothWrappingGPU reuse the exact 6DOF GPU skinning slot uploaded for this frame.
        out_slot_off = cache_slot->cur_off;
        out_prev_off = cache_slot->cur_prev_off;
        return true;
    }

    // Allocate a separate GPU skinning bump-buffer slot for Main Eye Views without overwriting
    // SkinningBufferManager::curFrameOffsetTable[handle] (verified at 0x141517140), so Shadow
    // Cascades always keep their own full-body + hand-held weapon skinning slots.
    uintptr_t orig_bones_ptr = 0;
    if (!is_user_ptr(cur_table) ||
        bone_handle >= 0x100000u ||
        !mem::safe_read(target_mm + engine::offsets::kMeshModelBoneMatricesOffset, &orig_bones_ptr, sizeof(orig_bones_ptr)) ||
        !is_user_ptr(orig_bones_ptr)) {
        return false;
    }

    uint32_t saved_slot = engine::offsets::kSkinningSlotNotUploaded;
    const uintptr_t slot_addr = cur_table + static_cast<uintptr_t>(bone_handle) * 4ull;
    if (!mem::safe_read(slot_addr, &saved_slot, sizeof(saved_slot))) {
        return false;
    }

    uint32_t prev_off = 0xFFFFFFFFu;
    if (cache_slot->mm == target_mm &&
        cache_slot->frame_gen + 1u == frame_gen &&
        is_user_ptr(prev_table) &&
        cache_slot->cur_table_ptr == prev_table &&
        cache_slot->cur_off < engine::offsets::kSkinningSlotNotUploaded) {
        prev_off = cache_slot->cur_off;
    }

    const uint32_t not_uploaded = engine::offsets::kSkinningSlotNotUploaded;
    const uintptr_t custom_ptr = reinterpret_cast<uintptr_t>(item.bones);
    uint32_t uploaded_off = engine::offsets::kSkinningSlotNotUploaded;
    uint32_t uploaded_id = 0xFFFFFFFFu;
    std::memcpy(reinterpret_cast<void*>(slot_addr), &not_uploaded, sizeof(not_uploaded));
    std::memcpy(reinterpret_cast<void*>(target_mm + engine::offsets::kMeshModelBoneMatricesOffset),
                &custom_ptr, sizeof(custom_ptr));

    g_orig_mrc_upload_bones(mrc, item.entry, &uploaded_off, &uploaded_id);

    std::memcpy(reinterpret_cast<void*>(target_mm + engine::offsets::kMeshModelBoneMatricesOffset),
                &orig_bones_ptr, sizeof(orig_bones_ptr));
    std::memcpy(reinterpret_cast<void*>(slot_addr), &saved_slot, sizeof(saved_slot));

    if (uploaded_off >= engine::offsets::kSkinningSlotNotUploaded) {
        return false;
    }

    cache_slot->mm = target_mm;
    cache_slot->frame_gen = frame_gen;
    cache_slot->cur_table_ptr = cur_table;
    cache_slot->cur_off = uploaded_off;
    cache_slot->cur_prev_off = prev_off;
    out_slot_off = uploaded_off;
    out_prev_off = prev_off;
    if (item.is_body) {
        if (!g_logged_hero_arm_upload_once.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero per-view arm bone upload active (handle=%u armOff=%u prevOff=0x%X savedShadowSlot=0x%X vdExact=%d)",
                       bone_handle, uploaded_off, prev_off, saved_slot, vd_exact ? 1 : 0);
        }
    } else if (!g_logged_hero_wpn_upload_once.exchange(true, std::memory_order_relaxed)) {
        log::write("camera_hook: 3P Hero per-view weapon bone upload active (handle=%u wpnOff=%u prevOff=0x%X savedShadowSlot=0x%X vdExact=%d; weapon shadow stays locked to 3P hand)",
                   bone_handle, uploaded_off, prev_off, saved_slot, vd_exact ? 1 : 0);
    }
    return true;
}

void detour_mrc_upload_bones(uintptr_t mrc, uintptr_t entry, uint32_t* out_off, uint32_t* out_id) {
    if (g_process_exiting.load(std::memory_order_acquire) ||
        !tl_hero_arm_upload.active ||
        mrc != tl_hero_arm_upload.mrc ||
        tl_hero_arm_upload.item_count == 0u) {
        g_orig_mrc_upload_bones(mrc, entry, out_off, out_id);
        return;
    }

    HeroBoneOverrideItem* item = nullptr;
    for (size_t i = 0; i < tl_hero_arm_upload.item_count; ++i) {
        if (tl_hero_arm_upload.items[i].entry == entry &&
            tl_hero_arm_upload.items[i].mm != 0 &&
            tl_hero_arm_upload.items[i].bones != nullptr) {
            item = &tl_hero_arm_upload.items[i];
            break;
        }
    }
    if (item == nullptr) {
        g_orig_mrc_upload_bones(mrc, entry, out_off, out_id);
        return;
    }

    // Distinguish Main Eye Views (viewType == 0: Root0/Root1) from Shadow Cascades (viewType != 0)
    // so Main Views get 6DOF arm+weapon bones while Shadow Cascades keep the Hero's full body + weapon
    // together in the original 3P hand (eliminating any floating weapon shadow over the hand shadow).
    // Verified at 0x140F57FAC (-0x40(%rbp) = ViewDesc*) and 0x140F58640 (-0x48(%rbp) = out_off).
    bool is_main_view = (item->call_index == 0u && tl_hero_arm_upload.first_view_is_main);
    bool vd_exact = false;
    ++item->call_index;
    if (out_off != nullptr &&
        tl_hero_arm_upload.view_descs_base != 0 &&
        tl_hero_arm_upload.view_descs_end > tl_hero_arm_upload.view_descs_base) {
        uintptr_t cand_vd = 0;
        if (mem::safe_read(reinterpret_cast<uintptr_t>(out_off) + 8ull, &cand_vd, sizeof(cand_vd)) &&
            cand_vd >= tl_hero_arm_upload.view_descs_base &&
            cand_vd < tl_hero_arm_upload.view_descs_end &&
            ((cand_vd - tl_hero_arm_upload.view_descs_base) % engine::offsets::kMrcViewDescSize) == 0u) {
            uint16_t raw_key = 0u;
            if (mem::safe_read(cand_vd, &raw_key, sizeof(raw_key))) {
                is_main_view = ((raw_key & 0x1Fu) == 0u);
                vd_exact = true;
            }
        }
    }

    tl_hero_arm_upload.cur_view_is_main = is_main_view;
    if (!is_main_view) {
        g_orig_mrc_upload_bones(mrc, entry, out_off, out_id);
        return;
    }

    uint32_t slot_off = 0xFFFFFFFFu;
    uint32_t prev_off = 0xFFFFFFFFu;
    if (upload_hero_bone_override_slot(mrc, *item, tl_hero_arm_upload.frame_gen, vd_exact,
                                       slot_off, prev_off)) {
        if (out_off != nullptr) *out_off = slot_off;
        if (out_id != nullptr) *out_id = prev_off;
        if (item->is_body) {
            g_hero_3p_arm_reveal_hits.fetch_add(1, std::memory_order_relaxed);
        }
        return;
    }
    g_orig_mrc_upload_bones(mrc, entry, out_off, out_id);
}

bool patch_recent_cloth_gpu_job_bone_offset(uint32_t queue_idx,
                                            uintptr_t gpu_lod_data,
                                            uint32_t new_bone_off,
                                            uint32_t& out_orig_bone_off) {
    out_orig_bone_off = 0xFFFFFFFFu;
    const uintptr_t mgr_global = engine::symbols().cloth_gpu_mgr_ptr;
    if (mgr_global == 0 || queue_idx >= 6u || !is_user_ptr(gpu_lod_data)) {
        return false;
    }
    uintptr_t mgr = 0;
    if (!mem::safe_read(mgr_global, &mgr, sizeof(mgr)) || !is_user_ptr(mgr)) {
        return false;
    }
    const uintptr_t q_base = mgr + static_cast<uintptr_t>(queue_idx) * engine::offsets::kClothGpuQueueStride;
    uint32_t q_count = 0u;
    if (!mem::safe_read(q_base + engine::offsets::kClothGpuQueueCountOffset, &q_count, sizeof(q_count)) ||
        q_count == 0u || q_count > 32768u) {
        return false;
    }
    const uint32_t start_i = q_count - 1u;
    const uint32_t min_i = (q_count > 32u) ? (q_count - 32u) : 0u;
    for (uint32_t i = start_i;; --i) {
        const uint32_t chunk_idx = i >> 6u;
        const uint32_t local_idx = i & 63u;
        uintptr_t chunk_ptr = 0;
        if (chunk_idx < 512u &&
            mem::safe_read(q_base + engine::offsets::kClothGpuQueueChunksOffset +
                               static_cast<uintptr_t>(chunk_idx) * 8ull,
                           &chunk_ptr, sizeof(chunk_ptr)) &&
            is_user_ptr(chunk_ptr)) {
            const uintptr_t entry = chunk_ptr + static_cast<uintptr_t>(local_idx) * engine::offsets::kClothGpuJobSize;
            uintptr_t job_lod = 0;
            if (mem::safe_read(entry, &job_lod, sizeof(job_lod)) && job_lod == gpu_lod_data) {
                mem::safe_read(entry + engine::offsets::kClothGpuJobBoneOffset,
                               &out_orig_bone_off, sizeof(out_orig_bone_off));
                std::memcpy(reinterpret_cast<void*>(entry + engine::offsets::kClothGpuJobBoneOffset),
                            &new_bone_off, sizeof(new_bone_off));
                return true;
            }
        }
        if (i == min_i) {
            break;
        }
    }
    return false;
}

uintptr_t detour_cloth_get_stream(uintptr_t cloth_mod, uintptr_t out_job, uintptr_t params) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        return g_orig_cloth_get_stream(cloth_mod, out_job, params);
    }
    // For arm-bearing Hero cloth meshes (e.g. hansolo_01_jacket_mesh, whose sleeves & torso live
    // in a 6-LOD GpuWrappedClothState with NO non-cloth LOD), zeroing outStream makes the entire
    // jacket+sleeves invisible. Instead, on the first dispatch of the frame (clothMod+0x290 == 0),
    // route ClothWrappingGPU::submitCS (0x1408E3910) into EAClothWrappingCS's native skinning-only
    // permutation (gpuLodData+0x90 bit 0 = 1 -> queue 3+mode, skipping 3P cloth sim) with our
    // 2-bone IK armOff bone palette (torso collapses to 0-area; upper/lower sleeves follow hand!).
    if (tl_hero_arm_upload.active &&
        tl_hero_view_unexclude.active &&
        tl_hero_view_unexclude.body_arm_inst_count > 0u &&
        is_user_ptr(cloth_mod) &&
        is_user_ptr(params)) {
        uintptr_t mesh_inst = 0;
        if (mem::safe_read(params + engine::offsets::kClothParamsMeshInstanceOffset, &mesh_inst, sizeof(mesh_inst)) &&
            is_user_ptr(mesh_inst)) {
            bool is_hero_inst = false;
            for (size_t i = 0; i < tl_hero_view_unexclude.body_arm_inst_count; ++i) {
                if (tl_hero_view_unexclude.body_arm_insts[i] == mesh_inst) {
                    is_hero_inst = true;
                    break;
                }
            }
            if (is_hero_inst) {
                const HeroBoneOverrideItem* body_item = nullptr;
                for (size_t i = 0; i < tl_hero_arm_upload.item_count; ++i) {
                    if (tl_hero_arm_upload.items[i].is_body) {
                        body_item = &tl_hero_arm_upload.items[i];
                        break;
                    }
                }
                uintptr_t vtbl = 0;
                uintptr_t vtbl_fn38 = 0;
                uint8_t dispatched_before = 1u;
                uintptr_t cloth_obj_pp = 0;
                uintptr_t cloth_obj = 0;
                uint8_t cloth_mode = 0xFFu;
                uint8_t cloth_has_bones = 0u;
                uintptr_t gpu_lod_data = 0;
                uint8_t orig_gpu_flags = 0u;
                if (mem::safe_read(cloth_mod, &vtbl, sizeof(vtbl)) && is_user_ptr(vtbl)) {
                    mem::safe_read(vtbl + 0x38ull, &vtbl_fn38, sizeof(vtbl_fn38));
                }
                const bool is_gpu_cloth_vtbl =
                    (engine::symbols().cloth_gpu_submit_cs_fn != 0 &&
                     vtbl_fn38 == engine::symbols().cloth_gpu_submit_cs_fn);
                mem::safe_read(cloth_mod + engine::offsets::kClothModDispatchedOffset,
                               &dispatched_before, sizeof(dispatched_before));
                if (mem::safe_read(cloth_mod + engine::offsets::kClothModObjPtrPtrOffset,
                                   &cloth_obj_pp, sizeof(cloth_obj_pp)) &&
                    is_user_ptr(cloth_obj_pp) &&
                    mem::safe_read(cloth_obj_pp, &cloth_obj, sizeof(cloth_obj)) &&
                    is_user_ptr(cloth_obj)) {
                    mem::safe_read(cloth_obj + engine::offsets::kClothObjModeOffset,
                                   &cloth_mode, sizeof(cloth_mode));
                    mem::safe_read(cloth_obj + engine::offsets::kClothObjHasBonesOffset,
                                   &cloth_has_bones, sizeof(cloth_has_bones));
                }
                if (is_gpu_cloth_vtbl &&
                    mem::safe_read(cloth_mod + engine::offsets::kClothModGpuLodDataOffset,
                                   &gpu_lod_data, sizeof(gpu_lod_data)) &&
                    is_user_ptr(gpu_lod_data)) {
                    mem::safe_read(gpu_lod_data + engine::offsets::kClothGpuLodFlagsOffset,
                                   &orig_gpu_flags, sizeof(orig_gpu_flags));
                }

                uint32_t arm_off = 0xFFFFFFFFu;
                uint32_t arm_prev_off = 0xFFFFFFFFu;
                uintptr_t cur_table = 0;
                uint32_t body_handle = 0xFFFFFFFFu;
                const bool have_arm_slot = (body_item != nullptr) &&
                    upload_hero_bone_override_slot(tl_hero_arm_upload.mrc, *body_item,
                                                   tl_hero_arm_upload.frame_gen, false,
                                                   arm_off, arm_prev_off, &cur_table, &body_handle);
                const HeroClothGpuOverrideDecision dec = decide_hero_cloth_gpu_override(
                    is_gpu_cloth_vtbl, cloth_mode, cloth_has_bones, have_arm_slot);

                if (dec.use_gpu_arm_skinning && dispatched_before == 0u && is_user_ptr(gpu_lod_data)) {
                    bool swapped_table = false;
                    uintptr_t slot_addr = 0;
                    uint32_t saved_slot = engine::offsets::kSkinningSlotNotUploaded;
                    if (is_user_ptr(cur_table) && body_handle < 0x100000u) {
                        slot_addr = cur_table + static_cast<uintptr_t>(body_handle) * 4ull;
                        if (mem::safe_read(slot_addr, &saved_slot, sizeof(saved_slot))) {
                            std::memcpy(reinterpret_cast<void*>(slot_addr), &arm_off, sizeof(arm_off));
                            swapped_table = true;
                        }
                    }
                    const uint8_t skin_only_flags =
                        static_cast<uint8_t>(orig_gpu_flags | engine::offsets::kClothGpuSkipSimFlag);
                    std::memcpy(reinterpret_cast<void*>(gpu_lod_data + engine::offsets::kClothGpuLodFlagsOffset),
                                &skin_only_flags, sizeof(skin_only_flags));

                    const uintptr_t ret = g_orig_cloth_get_stream(cloth_mod, out_job, params);

                    std::memcpy(reinterpret_cast<void*>(gpu_lod_data + engine::offsets::kClothGpuLodFlagsOffset),
                                &orig_gpu_flags, sizeof(orig_gpu_flags));
                    if (swapped_table) {
                        std::memcpy(reinterpret_cast<void*>(slot_addr), &saved_slot, sizeof(saved_slot));
                    }

                    uint32_t orig_job_bone_off = 0xFFFFFFFFu;
                    const bool job_patched = patch_recent_cloth_gpu_job_bone_offset(
                        dec.target_queue_index, gpu_lod_data, arm_off, orig_job_bone_off);

                    uintptr_t prev_inst = g_logged_hero_cloth_suppress_inst.load(std::memory_order_relaxed);
                    if (prev_inst != mesh_inst &&
                        g_logged_hero_cloth_suppress_inst.compare_exchange_strong(prev_inst, mesh_inst, std::memory_order_relaxed)) {
                        uintptr_t out_stream = 0;
                        int8_t out_lod = -1;
                        mem::safe_read(params + engine::offsets::kClothParamsOutStreamOffset, &out_stream, sizeof(out_stream));
                        mem::safe_read(params + engine::offsets::kClothParamsOutLodOffset, &out_lod, sizeof(out_lod));
                        log::write("camera_hook: 3P Hero cloth GPU skinning-only 6DOF arm active (inst=0x%llX clothMod=0x%llX mode=%u hasBones=%u origFlags=0x%02X -> q=%u handle=%u armOff=%u origJobOff=%u jobPatched=%d savedSlot=0x%X stream=0x%llX lod=%d)",
                                   static_cast<unsigned long long>(mesh_inst),
                                   static_cast<unsigned long long>(cloth_mod),
                                   static_cast<unsigned>(cloth_mode),
                                   static_cast<unsigned>(cloth_has_bones),
                                   static_cast<unsigned>(orig_gpu_flags),
                                   dec.target_queue_index,
                                   body_handle, arm_off, orig_job_bone_off,
                                   job_patched ? 1 : 0, saved_slot,
                                   static_cast<unsigned long long>(out_stream),
                                   static_cast<int>(out_lod));
                    }
                    return ret;
                }

                const uintptr_t ret = g_orig_cloth_get_stream(cloth_mod, out_job, params);
                if (!dec.use_gpu_arm_skinning) {
                    uintptr_t prev_inst = g_logged_hero_cloth_suppress_inst.load(std::memory_order_relaxed);
                    if (prev_inst != mesh_inst &&
                        g_logged_hero_cloth_suppress_inst.compare_exchange_strong(prev_inst, mesh_inst, std::memory_order_relaxed)) {
                        log::write("camera_hook: 3P Hero cloth pass-through (inst=0x%llX clothMod=0x%llX isGpu=%d disp=%u mode=%u hasBones=%u haveArm=%d fn38=0x%llX)",
                                   static_cast<unsigned long long>(mesh_inst),
                                   static_cast<unsigned long long>(cloth_mod),
                                   is_gpu_cloth_vtbl ? 1 : 0,
                                   static_cast<unsigned>(dispatched_before),
                                   static_cast<unsigned>(cloth_mode),
                                   static_cast<unsigned>(cloth_has_bones),
                                   have_arm_slot ? 1 : 0,
                                   static_cast<unsigned long long>(vtbl_fn38));
                    }
                }
                return ret;
            }
        }
    }
    return g_orig_cloth_get_stream(cloth_mod, out_job, params);
}

// Resolves the exact render SkeletonEntry (e.g. 248-bone visual skeleton including facial/hair bones)
// directly from body_mm->poseProvider(+0x18)->poseData(+0x28)->poseBuf(+0x40)->skelHandle(+0x24)
// via SkeletonManager(+0x80) chunked pool (0xC0 stride; verified at 0x141764CC9..0x141764D06,
// 0x1417616C0, 0x1408467C2..0x14084683C, 0x140A998EE).
struct ResolvedBodyRenderSkeleton {
    bool valid = false;
    uint32_t skel_handle = 0u;
    uintptr_t skel_entry = 0;
    uint32_t bone_count = 0u;
    uintptr_t hierarchy_ptr = 0;
    uintptr_t inv_model_pose_ptr = 0;
    uintptr_t bone_name_hashes_ptr = 0;
    uintptr_t asset_ptr = 0;
};

ResolvedBodyRenderSkeleton resolve_body_render_skeleton(uintptr_t body_mm, uint32_t expected_bone_count) {
    ResolvedBodyRenderSkeleton out{};
    const uintptr_t mgr_global = engine::symbols().skeleton_manager_ptr;
    if (mgr_global == 0 || !is_user_ptr(body_mm) || expected_bone_count < 32u || expected_bone_count > kMaxHeroBodyBones) {
        return out;
    }
    uintptr_t pose_prov = 0;
    uintptr_t pose_data = 0;
    uintptr_t pose_buf = 0;
    uint32_t skel_handle = 0u;
    if (!mem::safe_read(body_mm + engine::offsets::kMeshModelPoseProviderOffset, &pose_prov, sizeof(pose_prov)) ||
        !is_user_ptr(pose_prov) ||
        !mem::safe_read(pose_prov + engine::offsets::kPoseProviderPoseDataOffset, &pose_data, sizeof(pose_data)) ||
        !is_user_ptr(pose_data) ||
        !mem::safe_read(pose_data + engine::offsets::kPoseDataPoseBufOffset, &pose_buf, sizeof(pose_buf)) ||
        !is_user_ptr(pose_buf) ||
        !mem::safe_read(pose_buf + engine::offsets::kPoseBufSkeletonHandleOffset, &skel_handle, sizeof(skel_handle)) ||
        skel_handle < 2u) {
        return out;
    }
    uint32_t bucket = 0u;
    uint32_t local_idx = 0u;
    if (!math::compute_frostbite_handle_pool_slot(skel_handle, bucket, local_idx)) {
        return out;
    }
    uintptr_t skel_mgr = 0;
    if (!mem::safe_read(mgr_global, &skel_mgr, sizeof(skel_mgr)) || !is_user_ptr(skel_mgr)) {
        return out;
    }
    const uintptr_t pool = skel_mgr + engine::offsets::kSkeletonMgrPoolOffset;
    uintptr_t bucket_ptr = 0;
    if (!mem::safe_read(pool + 8ull + static_cast<uintptr_t>(bucket) * 8ull, &bucket_ptr, sizeof(bucket_ptr)) ||
        !is_user_ptr(bucket_ptr)) {
        return out;
    }
    const uintptr_t entry = bucket_ptr + static_cast<uintptr_t>(local_idx) * engine::offsets::kSkeletonEntrySize;
    uint32_t entry_bones = 0u;
    uintptr_t hier_ptr = 0;
    uintptr_t inv_pose_ptr = 0;
    uintptr_t hashes_ptr = 0;
    uintptr_t asset_ptr = 0;
    if (!mem::safe_read(entry + engine::offsets::kSkeletonEntryBoneCountOffset, &entry_bones, sizeof(entry_bones)) ||
        entry_bones != expected_bone_count ||
        !mem::safe_read(entry + engine::offsets::kSkeletonEntryHierarchyOffset, &hier_ptr, sizeof(hier_ptr)) ||
        !mem::safe_read(entry + engine::offsets::kSkeletonEntryInvModelPoseOffset, &inv_pose_ptr, sizeof(inv_pose_ptr)) ||
        !is_user_ptr(hier_ptr) || !is_user_ptr(inv_pose_ptr)) {
        return out;
    }
    mem::safe_read(entry + engine::offsets::kSkeletonEntryBoneNameHashesOffset, &hashes_ptr, sizeof(hashes_ptr));
    mem::safe_read(entry + engine::offsets::kSkeletonEntryAssetPtrOffset, &asset_ptr, sizeof(asset_ptr));
    if (!is_user_ptr(hashes_ptr) && is_user_ptr(asset_ptr)) {
        // 0x140A998D0 SkeletonEntry path stores SkeletonAsset* at +0x68 instead of copying hashes to +0x30.
        uintptr_t asset_hashes = 0;
        uint32_t asset_hash_cnt = 0u;
        if (mem::safe_read(asset_ptr + engine::offsets::kSkeletonAssetBoneNameHashesOffset,
                           &asset_hashes, sizeof(asset_hashes)) &&
            is_user_ptr(asset_hashes) &&
            mem::safe_read(asset_hashes - 4ull, &asset_hash_cnt, sizeof(asset_hash_cnt)) &&
            asset_hash_cnt == expected_bone_count) {
            hashes_ptr = asset_hashes;
        }
    }
    if (!is_user_ptr(hashes_ptr)) {
        return out;
    }
    out.valid = true;
    out.skel_handle = skel_handle;
    out.skel_entry = entry;
    out.bone_count = entry_bones;
    out.hierarchy_ptr = hier_ptr;
    out.inv_model_pose_ptr = inv_pose_ptr;
    out.bone_name_hashes_ptr = hashes_ptr;
    out.asset_ptr = asset_ptr;
    return out;
}

// Lazily resolves & caches the Hero's 3P character body forearm+hand bone mask and arm MeshInstances
// directly on body_mm's exact render skeleton (e.g. 248-bone visual SkeletonEntry), guided by the
// gameplay SkeletonAsset's BoneNames/BoneNameHashes and self-verified against orig_wpn_pos.
bool ensure_hero_arm_skeleton_cached(uintptr_t mrc,
                                     uintptr_t body_mm,
                                     uint32_t body_bone_count,
                                     uintptr_t orig_bones_ptr,
                                     const float* bone_origin_opt,
                                     const float orig_wpn_pos[3],
                                     HeroArmSkeletonState& out_state) {
    const uintptr_t skel_asset = g_local_3p_skel_asset.load(std::memory_order_acquire);
    auto log_skip_once = [&](const char* reason, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        uintptr_t prev_fail = g_logged_hero_arm_fail_mm.load(std::memory_order_relaxed);
        if (prev_fail != body_mm &&
            g_logged_hero_arm_fail_mm.compare_exchange_strong(prev_fail, body_mm, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero arm reveal skipped (%s: body_mm=0x%llX skel=0x%llX bodyBones=%u a=%u b=%u c=%u d=%u)",
                       reason, static_cast<unsigned long long>(body_mm),
                       static_cast<unsigned long long>(skel_asset),
                       body_bone_count, a, b, c, d);
        }
    };
    if (!is_user_ptr(mrc) || !is_user_ptr(body_mm) ||
        !is_user_ptr(orig_bones_ptr) || body_bone_count < 32u || body_bone_count > kMaxHeroBodyBones) {
        log_skip_once("invalid_ptr_or_bones",
                      is_user_ptr(skel_asset) ? 1u : 0u,
                      is_user_ptr(orig_bones_ptr) ? 1u : 0u,
                      body_bone_count, static_cast<uint32_t>(kMaxHeroBodyBones));
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(g_hero_arm_mutex);
        if (g_hero_arm_state.valid &&
            g_hero_arm_state.mrc == mrc &&
            g_hero_arm_state.body_mm == body_mm &&
            g_hero_arm_state.body_bone_count == body_bone_count &&
            (g_hero_arm_state.render_skel_handle >= 2u || g_hero_arm_state.skel_asset == skel_asset)) {
            out_state = g_hero_arm_state;
            return true;
        }
    }

    // Step 1: Resolve body_mm's exact render SkeletonEntry (matches body_bone_count 1:1, e.g. 248 == 248).
    const ResolvedBodyRenderSkeleton render_skel = resolve_body_render_skeleton(body_mm, body_bone_count);

    // Step 2: Optionally read the gameplay SkeletonAsset (e.g. 141 bones) to harvest exact engine
    // BoneNameHashes + human-readable bone names (covers custom Hero/Alien bone names too).
    std::vector<std::array<char, 64>> gp_name_bufs;
    std::vector<const char*> gp_name_ptrs;
    std::vector<uint32_t> gp_hashes;
    std::vector<int32_t> gp_hier;
    uintptr_t gp_pose_arr = 0;
    uintptr_t gp_inv_pose_arr = 0;
    uint32_t gp_name_cnt = 0u;
    uint32_t gp_pose_cnt = 0u;
    uint32_t gp_inv_pose_cnt = 0u;
    bool have_gp_skel = false;
    if (is_user_ptr(skel_asset)) {
        uintptr_t names_arr = 0;
        uintptr_t hashes_arr = 0;
        uintptr_t hier_arr = 0;
        uint32_t hier_cnt = 0u;
        uint32_t hash_cnt = 0u;
        mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetBoneNamesOffset, &names_arr, sizeof(names_arr));
        mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetBoneNameHashesOffset, &hashes_arr, sizeof(hashes_arr));
        mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetHierarchyOffset, &hier_arr, sizeof(hier_arr));
        mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetModelPoseOffset, &gp_pose_arr, sizeof(gp_pose_arr));
        mem::safe_read(skel_asset + engine::offsets::kSkeletonAssetInvModelPoseOffset, &gp_inv_pose_arr, sizeof(gp_inv_pose_arr));
        if (is_user_ptr(names_arr)) mem::safe_read(names_arr - 4ull, &gp_name_cnt, sizeof(gp_name_cnt));
        if (is_user_ptr(hashes_arr)) mem::safe_read(hashes_arr - 4ull, &hash_cnt, sizeof(hash_cnt));
        if (is_user_ptr(hier_arr)) mem::safe_read(hier_arr - 4ull, &hier_cnt, sizeof(hier_cnt));
        if (is_user_ptr(gp_pose_arr)) mem::safe_read(gp_pose_arr - 4ull, &gp_pose_cnt, sizeof(gp_pose_cnt));
        if (is_user_ptr(gp_inv_pose_arr)) mem::safe_read(gp_inv_pose_arr - 4ull, &gp_inv_pose_cnt, sizeof(gp_inv_pose_cnt));

        if (is_user_ptr(names_arr) && is_user_ptr(hier_arr) &&
            gp_name_cnt >= 32u && gp_name_cnt <= kMaxHeroBodyBones && hier_cnt == gp_name_cnt) {
            gp_name_bufs.resize(gp_name_cnt);
            gp_name_ptrs.assign(gp_name_cnt, "");
            gp_hier.assign(gp_name_cnt, -1);
            gp_hashes.assign(gp_name_cnt, 0u);
            if (mem::safe_read(hier_arr, gp_hier.data(), static_cast<size_t>(gp_name_cnt) * sizeof(int32_t))) {
                const bool have_stored_hashes = is_user_ptr(hashes_arr) && (hash_cnt == gp_name_cnt) &&
                    mem::safe_read(hashes_arr, gp_hashes.data(), static_cast<size_t>(gp_name_cnt) * sizeof(uint32_t));
                for (uint32_t i = 0; i < gp_name_cnt; ++i) {
                    uintptr_t sptr = 0;
                    if (mem::safe_read(names_arr + static_cast<uintptr_t>(i) * 8ull, &sptr, sizeof(sptr)) &&
                        is_user_ptr(sptr)) {
                        char tmp[64]{};
                        read_cstr_chunked(sptr, tmp, sizeof(tmp), false);
                        std::memcpy(gp_name_bufs[i].data(), tmp, sizeof(tmp));
                        gp_name_ptrs[i] = gp_name_bufs[i].data();
                    } else {
                        gp_name_bufs[i][0] = '\0';
                        gp_name_ptrs[i] = gp_name_bufs[i].data();
                    }
                    if (!have_stored_hashes && gp_name_bufs[i][0] != '\0') {
                        gp_hashes[i] = frostbite_bone_name_hash(gp_name_bufs[i].data());
                    }
                }
                have_gp_skel = true;
            }
        }
    }

    auto find_gp_name_for_hash = [&](uint32_t h) -> const char* {
        if (have_gp_skel && h != 0u) {
            for (uint32_t i = 0; i < gp_name_cnt; ++i) {
                if (gp_hashes[i] == h && gp_name_bufs[i][0] != '\0') {
                    return gp_name_bufs[i].data();
                }
            }
        }
        return "?";
    };

    // Never index a body_bone_count MeshModel with unmapped indices from a different-sized gameplay skeleton!
    const bool use_render_skel = render_skel.valid;
    const bool use_gp_exact = !use_render_skel && have_gp_skel && (gp_name_cnt == body_bone_count) &&
        ((is_user_ptr(gp_pose_arr) && gp_pose_cnt == body_bone_count) ||
         (is_user_ptr(gp_inv_pose_arr) && gp_inv_pose_cnt == body_bone_count));
    if (!use_render_skel && !use_gp_exact) {
        log_skip_once("render_skel_unavailable_or_mismatch",
                      render_skel.skel_handle, render_skel.bone_count, gp_name_cnt,
                      engine::symbols().skeleton_manager_ptr != 0 ? 1u : 0u);
        return false;
    }

    std::vector<int32_t> active_hier(body_bone_count, -1);
    std::vector<uint32_t> active_hashes(body_bone_count, 0u);
    uintptr_t active_pose_arr = 0;
    uintptr_t active_inv_pose_arr = 0;
    bool use_inv_pose = true;

    std::array<uint8_t, kMaxHeroBodyBones> mask_r{};
    std::array<uint8_t, kMaxHeroBodyBones> mask_l{};
    HeroArmMaskResult res_r{};
    HeroArmMaskResult res_l{};

    if (use_render_skel) {
        if (!mem::safe_read(render_skel.hierarchy_ptr, active_hier.data(),
                            static_cast<size_t>(body_bone_count) * sizeof(int32_t)) ||
            !mem::safe_read(render_skel.bone_name_hashes_ptr, active_hashes.data(),
                            static_cast<size_t>(body_bone_count) * sizeof(uint32_t))) {
            log_skip_once("render_skel_read_failed", render_skel.skel_handle, body_bone_count, gp_name_cnt, 0u);
            return false;
        }
        active_inv_pose_arr = render_skel.inv_model_pose_ptr;
        use_inv_pose = true;

        uint32_t hint_r_upper = 0u, hint_r_fore = 0u, hint_r_hand = 0u;
        uint32_t hint_l_upper = 0u, hint_l_fore = 0u, hint_l_hand = 0u;
        std::vector<uint32_t> hint_r_upper_extra;
        std::vector<uint32_t> hint_l_upper_extra;
        std::vector<uint32_t> hint_r_extra;
        std::vector<uint32_t> hint_l_extra;
        if (have_gp_skel) {
            std::array<uint8_t, kMaxHeroBodyBones> gp_mask_r{};
            std::array<uint8_t, kMaxHeroBodyBones> gp_mask_l{};
            const HeroArmMaskResult gp_r = build_hero_arm_bone_mask(
                gp_name_ptrs.data(), gp_hier.data(), gp_name_cnt, false, gp_mask_r.data(), gp_mask_r.size());
            const HeroArmMaskResult gp_l = build_hero_arm_bone_mask(
                gp_name_ptrs.data(), gp_hier.data(), gp_name_cnt, true, gp_mask_l.data(), gp_mask_l.size());
            if (gp_r.valid) {
                if (gp_r.upper_arm_idx < gp_name_cnt) {
                    hint_r_upper = gp_hashes[gp_r.upper_arm_idx];
                }
                hint_r_fore = gp_hashes[gp_r.forearm_idx];
                hint_r_hand = gp_hashes[gp_r.hand_idx];
                for (uint32_t i = 0; i < gp_name_cnt; ++i) {
                    if (gp_hashes[i] == 0u) continue;
                    if (gp_mask_r[i] == math::kHeroBoneUpperArm) {
                        hint_r_upper_extra.push_back(gp_hashes[i]);
                    } else if (gp_mask_r[i] != math::kHeroBoneCollapse) {
                        hint_r_extra.push_back(gp_hashes[i]);
                    }
                }
            }
            if (gp_l.valid) {
                if (gp_l.upper_arm_idx < gp_name_cnt) {
                    hint_l_upper = gp_hashes[gp_l.upper_arm_idx];
                }
                hint_l_fore = gp_hashes[gp_l.forearm_idx];
                hint_l_hand = gp_hashes[gp_l.hand_idx];
                for (uint32_t i = 0; i < gp_name_cnt; ++i) {
                    if (gp_hashes[i] == 0u) continue;
                    if (gp_mask_l[i] == math::kHeroBoneUpperArm) {
                        hint_l_upper_extra.push_back(gp_hashes[i]);
                    } else if (gp_mask_l[i] != math::kHeroBoneCollapse) {
                        hint_l_extra.push_back(gp_hashes[i]);
                    }
                }
            }
        }

        res_r = build_hero_arm_bone_mask_by_hashes(
            active_hashes.data(), active_hier.data(), body_bone_count, false,
            hint_r_fore, hint_r_hand, hint_r_extra.data(), hint_r_extra.size(),
            mask_r.data(), mask_r.size(),
            hint_r_upper, hint_r_upper_extra.data(), hint_r_upper_extra.size());
        res_l = build_hero_arm_bone_mask_by_hashes(
            active_hashes.data(), active_hier.data(), body_bone_count, true,
            hint_l_fore, hint_l_hand, hint_l_extra.data(), hint_l_extra.size(),
            mask_l.data(), mask_l.size(),
            hint_l_upper, hint_l_upper_extra.data(), hint_l_upper_extra.size());
    } else {
        active_hier = gp_hier;
        active_hashes = gp_hashes;
        use_inv_pose = !(is_user_ptr(gp_pose_arr) && gp_pose_cnt == body_bone_count);
        active_pose_arr = gp_pose_arr;
        active_inv_pose_arr = gp_inv_pose_arr;
        res_r = build_hero_arm_bone_mask(
            gp_name_ptrs.data(), active_hier.data(), body_bone_count, false, mask_r.data(), mask_r.size());
        res_l = build_hero_arm_bone_mask(
            gp_name_ptrs.data(), active_hier.data(), body_bone_count, true, mask_l.data(), mask_l.size());
    }

    auto read_bind_pos = [&](uint32_t bone_idx, float out_pos[3]) -> bool {
        float tf[16]{};
        if (!use_inv_pose) {
            if (!mem::safe_read(active_pose_arr + static_cast<uintptr_t>(bone_idx) * 64ull, tf, sizeof(tf))) {
                return false;
            }
            out_pos[0] = tf[12];
            out_pos[1] = tf[13];
            out_pos[2] = tf[14];
            return std::isfinite(out_pos[0]) && std::isfinite(out_pos[1]) && std::isfinite(out_pos[2]);
        }
        if (!mem::safe_read(active_inv_pose_arr + static_cast<uintptr_t>(bone_idx) * 64ull, tf, sizeof(tf))) {
            return false;
        }
        // Inverse of Frostbite row-major rigid LinearTransform: p_bind = -(t * R^T)
        out_pos[0] = -(tf[12] * tf[0] + tf[13] * tf[1] + tf[14] * tf[2]);
        out_pos[1] = -(tf[12] * tf[4] + tf[13] * tf[5] + tf[14] * tf[6]);
        out_pos[2] = -(tf[12] * tf[8] + tf[13] * tf[9] + tf[14] * tf[10]);
        return std::isfinite(out_pos[0]) && std::isfinite(out_pos[1]) && std::isfinite(out_pos[2]);
    };

    auto eval_arm_side = [&](const HeroArmMaskResult& r,
                             float out_shoulder_bind[3], float out_elbow_bind[3], float out_hand_bind[3],
                             bool& out_has_upper, float& out_upper_len,
                             float& out_forearm_len, float& out_dist_wpn) -> bool {
        out_has_upper = false;
        out_upper_len = 0.0f;
        if (!r.valid || r.forearm_idx >= body_bone_count || r.hand_idx >= body_bone_count) {
            return false;
        }
        if (!read_bind_pos(r.forearm_idx, out_elbow_bind) || !read_bind_pos(r.hand_idx, out_hand_bind)) {
            return false;
        }

        float bone_e[12]{};
        float bone_h[12]{};
        if (!mem::safe_read(orig_bones_ptr + static_cast<uintptr_t>(r.forearm_idx) * 48ull, bone_e, sizeof(bone_e)) ||
            !mem::safe_read(orig_bones_ptr + static_cast<uintptr_t>(r.hand_idx) * 48ull, bone_h, sizeof(bone_h))) {
            return false;
        }
        float w_elbow[3]{};
        float w_hand[3]{};
        if (!math::transform_point_by_frostbite_bone_3x4(out_elbow_bind, bone_e, bone_origin_opt, w_elbow) ||
            !math::transform_point_by_frostbite_bone_3x4(out_hand_bind, bone_h, bone_origin_opt, w_hand)) {
            return false;
        }
        out_forearm_len = std::sqrt(
            (w_hand[0] - w_elbow[0]) * (w_hand[0] - w_elbow[0]) +
            (w_hand[1] - w_elbow[1]) * (w_hand[1] - w_elbow[1]) +
            (w_hand[2] - w_elbow[2]) * (w_hand[2] - w_elbow[2]));
        if (orig_wpn_pos != nullptr) {
            out_dist_wpn = std::sqrt(
                (w_hand[0] - orig_wpn_pos[0]) * (w_hand[0] - orig_wpn_pos[0]) +
                (w_hand[1] - orig_wpn_pos[1]) * (w_hand[1] - orig_wpn_pos[1]) +
                (w_hand[2] - orig_wpn_pos[2]) * (w_hand[2] - orig_wpn_pos[2]));
        } else {
            out_dist_wpn = 0.0f;
        }

        if (r.upper_arm_idx < body_bone_count && read_bind_pos(r.upper_arm_idx, out_shoulder_bind)) {
            float bone_s[12]{};
            float w_sh[3]{};
            if (mem::safe_read(orig_bones_ptr + static_cast<uintptr_t>(r.upper_arm_idx) * 48ull, bone_s, sizeof(bone_s)) &&
                math::transform_point_by_frostbite_bone_3x4(out_shoulder_bind, bone_s, bone_origin_opt, w_sh)) {
                const float ulen = std::sqrt(
                    (w_elbow[0] - w_sh[0]) * (w_elbow[0] - w_sh[0]) +
                    (w_elbow[1] - w_sh[1]) * (w_elbow[1] - w_sh[1]) +
                    (w_elbow[2] - w_sh[2]) * (w_elbow[2] - w_sh[2]));
                if (std::isfinite(ulen) && ulen >= 0.07f && ulen <= 0.65f) {
                    out_has_upper = true;
                    out_upper_len = ulen;
                }
            }
        }
        return std::isfinite(out_forearm_len) && std::isfinite(out_dist_wpn) &&
               out_forearm_len >= 0.06f && out_forearm_len <= 0.65f &&
               (orig_wpn_pos == nullptr || out_dist_wpn <= 1.10f);
    };

    float sb_r[3]{}, eb_r[3]{}, hb_r[3]{}, ulen_r = 0.0f, len_r = 0.0f, dwpn_r = 99.0f;
    float sb_l[3]{}, eb_l[3]{}, hb_l[3]{}, ulen_l = 0.0f, len_l = 0.0f, dwpn_l = 99.0f;
    bool has_u_r = false, has_u_l = false;
    const bool ok_r = eval_arm_side(res_r, sb_r, eb_r, hb_r, has_u_r, ulen_r, len_r, dwpn_r);
    const bool ok_l = eval_arm_side(res_l, sb_l, eb_l, hb_l, has_u_l, ulen_l, len_l, dwpn_l);
    if (!ok_r && !ok_l) {
        uintptr_t prev_fail = g_logged_hero_arm_fail_mm.load(std::memory_order_relaxed);
        if (prev_fail != body_mm &&
            g_logged_hero_arm_fail_mm.compare_exchange_strong(prev_fail, body_mm, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero arm reveal skipped (geom: src=%s h=%u body_mm=0x%llX gpBones=%u bodyBones=%u invPose=%d R(v=%d fi=#%u hi=#%u len=%.2f dWpn=%.2f) L(v=%d fi=#%u hi=#%u len=%.2f dWpn=%.2f))",
                       use_render_skel ? "skelEntry" : "gpExact",
                       render_skel.skel_handle,
                       static_cast<unsigned long long>(body_mm), gp_name_cnt, body_bone_count,
                       use_inv_pose ? 1 : 0,
                       res_r.valid ? 1 : 0, res_r.forearm_idx, res_r.hand_idx, len_r, dwpn_r,
                       res_l.valid ? 1 : 0, res_l.forearm_idx, res_l.hand_idx, len_l, dwpn_l);
        }
        return false;
    }

    const bool pick_left = (orig_wpn_pos == nullptr)
        ? (!ok_r && ok_l)
        : should_prefer_hero_left_arm(ok_r, dwpn_r, ok_l, dwpn_l);
    const HeroArmMaskResult& chosen = pick_left ? res_l : res_r;
    const auto& chosen_mask = pick_left ? mask_l : mask_r;

    // Build Head/Neck subtree mask on the render skeleton for strict diagnostics & Hair/Head guard.
    std::array<uint8_t, kMaxHeroBodyBones> head_mask{};
    const uint32_t h_head = frostbite_bone_name_hash("Head");
    const uint32_t h_neck = frostbite_bone_name_hash("Neck");
    const uint32_t h_hair = frostbite_bone_name_hash("Hair");
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        if (active_hashes[i] == h_head || active_hashes[i] == h_neck || active_hashes[i] == h_hair) {
            head_mask[i] = 1u;
        }
    }
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        if (head_mask[i] != 0u) continue;
        int32_t p = active_hier[i];
        for (int hop = 0; hop < 64 && p >= 0 && static_cast<uint32_t>(p) < body_bone_count; ++hop) {
            if (head_mask[static_cast<uint32_t>(p)] != 0u) {
                head_mask[i] = 1u;
                break;
            }
            const int32_t next_p = active_hier[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
    }

    HeroArmSkeletonState st{};
    st.valid = true;
    st.has_upper_arm = pick_left ? has_u_l : has_u_r;
    st.mrc = mrc;
    st.body_mm = body_mm;
    st.skel_asset = skel_asset;
    st.render_skel_handle = render_skel.skel_handle;
    st.body_bone_count = body_bone_count;
    st.upper_arm_idx = st.has_upper_arm ? chosen.upper_arm_idx : 0xFFFFFFFFu;
    st.forearm_idx = chosen.forearm_idx;
    st.hand_idx = chosen.hand_idx;
    st.upper_kept_count = st.has_upper_arm ? chosen.upper_kept_count : 0u;
    st.fore_kept_count = chosen.fore_kept_count;
    st.hand_kept_count = chosen.hand_kept_count;
    st.kept_count = chosen.kept_count;
    st.use_left_arm = pick_left;
    st.upper_arm_len = pick_left ? ulen_l : ulen_r;
    std::memcpy(st.shoulder_bind_pos, pick_left ? sb_l : sb_r, sizeof(st.shoulder_bind_pos));
    std::memcpy(st.elbow_bind_pos, pick_left ? eb_l : eb_r, sizeof(st.elbow_bind_pos));
    std::memcpy(st.hand_bind_pos, pick_left ? hb_l : hb_r, sizeof(st.hand_bind_pos));
    st.keep_mask = chosen_mask;
    if (!st.has_upper_arm) {
        // Fallback safety: if upper arm failed anatomical check, collapse UpperArm role bones cleanly.
        for (uint32_t i = 0; i < body_bone_count; ++i) {
            if (st.keep_mask[i] == math::kHeroBoneUpperArm) {
                st.keep_mask[i] = math::kHeroBoneCollapse;
            }
        }
    } else {
        // Refine forearm/upper-arm helper bone roles by exact bind-pose geometry along the arm:
        // 1) Any extra child of UpperArm whose bind-pose lies past the elbow along E->H moves to ForeArm.
        // 2) Any distal ForeArm roll/wrist bone sitting in the distal 45% of E->H (t >= 0.55) becomes
        //    kHeroBoneForeArmDistal (half-angle swing bridge to eliminate loose cuff/wrist gaps & LBS pinch).
        const float fx = st.hand_bind_pos[0] - st.elbow_bind_pos[0];
        const float fy = st.hand_bind_pos[1] - st.elbow_bind_pos[1];
        const float fz = st.hand_bind_pos[2] - st.elbow_bind_pos[2];
        const float flen_sq = fx * fx + fy * fy + fz * fz;
        const float ux = st.elbow_bind_pos[0] - st.shoulder_bind_pos[0];
        const float uy = st.elbow_bind_pos[1] - st.shoulder_bind_pos[1];
        const float uz = st.elbow_bind_pos[2] - st.shoulder_bind_pos[2];
        const float ulen_sq = ux * ux + uy * uy + uz * uz;
        if (flen_sq > 0.005f) {
            for (uint32_t i = 0; i < body_bone_count; ++i) {
                const uint8_t r = st.keep_mask[i];
                if (i == st.upper_arm_idx || i == st.forearm_idx || i == st.hand_idx) {
                    continue;
                }
                if (r != math::kHeroBoneUpperArm && r != math::kHeroBoneForeArm) {
                    continue;
                }
                float bp[3]{};
                if (!read_bind_pos(i, bp)) {
                    continue;
                }
                const float dfx = bp[0] - st.elbow_bind_pos[0];
                const float dfy = bp[1] - st.elbow_bind_pos[1];
                const float dfz = bp[2] - st.elbow_bind_pos[2];
                const float t_fore = (dfx * fx + dfy * fy + dfz * fz) / flen_sq;
                if (r == math::kHeroBoneUpperArm && ulen_sq > 0.005f &&
                    t_fore >= 0.10f && t_fore <= 1.15f) {
                    const float pf_x = st.elbow_bind_pos[0] + t_fore * fx;
                    const float pf_y = st.elbow_bind_pos[1] + t_fore * fy;
                    const float pf_z = st.elbow_bind_pos[2] + t_fore * fz;
                    const float dist_f_sq = (bp[0] - pf_x) * (bp[0] - pf_x) +
                                            (bp[1] - pf_y) * (bp[1] - pf_y) +
                                            (bp[2] - pf_z) * (bp[2] - pf_z);
                    const float dux = bp[0] - st.shoulder_bind_pos[0];
                    const float duy = bp[1] - st.shoulder_bind_pos[1];
                    const float duz = bp[2] - st.shoulder_bind_pos[2];
                    const float t_up = std::clamp((dux * ux + duy * uy + duz * uz) / ulen_sq, 0.0f, 1.0f);
                    const float pu_x = st.shoulder_bind_pos[0] + t_up * ux;
                    const float pu_y = st.shoulder_bind_pos[1] + t_up * uy;
                    const float pu_z = st.shoulder_bind_pos[2] + t_up * uz;
                    const float dist_u_sq = (bp[0] - pu_x) * (bp[0] - pu_x) +
                                            (bp[1] - pu_y) * (bp[1] - pu_y) +
                                            (bp[2] - pu_z) * (bp[2] - pu_z);
                    if (dist_f_sq < 0.0144f && dist_f_sq < dist_u_sq) {
                        st.keep_mask[i] = (t_fore >= 0.55f) ? math::kHeroBoneForeArmDistal : math::kHeroBoneForeArm;
                    }
                } else if (r == math::kHeroBoneForeArm && t_fore >= 0.55f && t_fore <= 1.25f) {
                    st.keep_mask[i] = math::kHeroBoneForeArmDistal;
                }
            }
        }
    }
    uint32_t distal_kept_count = 0u;
    st.upper_kept_count = 0u;
    st.fore_kept_count = 0u;
    st.hand_kept_count = 0u;
    st.kept_count = 0u;
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        const uint8_t r = st.keep_mask[i];
        if (r == math::kHeroBoneUpperArm) {
            ++st.upper_kept_count;
            ++st.kept_count;
        } else if (r == math::kHeroBoneForeArm) {
            ++st.fore_kept_count;
            ++st.kept_count;
        } else if (r == math::kHeroBoneForeArmDistal) {
            ++distal_kept_count;
            ++st.kept_count;
        } else if (r == math::kHeroBoneHand) {
            ++st.hand_kept_count;
            ++st.kept_count;
        }
    }

    // Resolve primary MCP knuckle & thumb bone indices on the active hand for exact 3P fist
    // orientation recovery (used on melee/lightsaber/Force Heroes so fist + saber align with VR
    // thumb-up grip regardless of awkward downward/sideways 3P stances).
    auto find_hand_finger_bone = [&](const char* const* exact_names, size_t n_exact,
                                     const char* substr_primary, const char* substr_fallback,
                                     float out_bind[3]) -> uint32_t {
        for (size_t k = 0; k < n_exact; ++k) {
            const uint32_t h = frostbite_bone_name_hash(exact_names[k]);
            for (uint32_t i = 0; i < body_bone_count; ++i) {
                if (st.keep_mask[i] == math::kHeroBoneHand && active_hashes[i] == h &&
                    read_bind_pos(i, out_bind)) {
                    return i;
                }
            }
        }
        if (have_gp_skel) {
            auto match_substr = [&](const char* needle) -> uint32_t {
                if (!needle || needle[0] == '\0') return 0xFFFFFFFFu;
                for (uint32_t i = 0; i < body_bone_count; ++i) {
                    if (st.keep_mask[i] != math::kHeroBoneHand) continue;
                    const char* nm = find_gp_name_for_hash(active_hashes[i]);
                    if (!nm || nm[0] == '\0' || std::strcmp(nm, "?") == 0) continue;
                    std::string low(nm);
                    for (char& ch : low) {
                        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                    }
                    if (low.find(needle) != std::string::npos && read_bind_pos(i, out_bind)) {
                        return i;
                    }
                }
                return 0xFFFFFFFFu;
            };
            uint32_t found = match_substr(substr_primary);
            if (found != 0xFFFFFFFFu) return found;
            found = match_substr(substr_fallback);
            if (found != 0xFFFFFFFFu) return found;
        }
        return 0xFFFFFFFFu;
    };
    if (st.use_left_arm) {
        static constexpr const char* kLIndex[]  = {"LeftHandIndex1", "LeftHandIndex0", "LeftHandIndex2", "LeftIndex1", "L_HandIndex1"};
        static constexpr const char* kLMiddle[] = {"LeftHandMiddle1", "LeftHandMiddle2", "LeftHandMiddle0", "LeftMiddle1", "L_HandMiddle1"};
        static constexpr const char* kLPinky[]  = {"LeftHandPinky1", "LeftHandPinky0", "LeftHandPinky2", "LeftPinky1", "LeftHandRing1", "LeftHandRing0"};
        static constexpr const char* kLThumb[]  = {"LeftHandThumb2", "LeftHandThumb1", "LeftHandThumb0", "LeftThumb2", "LeftThumb1"};
        st.hand_index_idx  = find_hand_finger_bone(kLIndex,  std::size(kLIndex),  "index1",  "index",  st.index_bind_pos);
        st.hand_middle_idx = find_hand_finger_bone(kLMiddle, std::size(kLMiddle), "middle1", "middle", st.middle_bind_pos);
        st.hand_pinky_idx  = find_hand_finger_bone(kLPinky,  std::size(kLPinky),  "pinky1",  "ring1",  st.pinky_bind_pos);
        st.hand_thumb_idx  = find_hand_finger_bone(kLThumb,  std::size(kLThumb),  "thumb2",  "thumb1", st.thumb_bind_pos);
    } else {
        static constexpr const char* kRIndex[]  = {"RightHandIndex1", "RightHandIndex0", "RightHandIndex2", "RightIndex1", "R_HandIndex1"};
        static constexpr const char* kRMiddle[] = {"RightHandMiddle1", "RightHandMiddle2", "RightHandMiddle0", "RightMiddle1", "R_HandMiddle1"};
        static constexpr const char* kRPinky[]  = {"RightHandPinky1", "RightHandPinky0", "RightHandPinky2", "RightPinky1", "RightHandRing1", "RightHandRing0"};
        static constexpr const char* kRThumb[]  = {"RightHandThumb2", "RightHandThumb1", "RightHandThumb0", "RightThumb2", "RightThumb1"};
        st.hand_index_idx  = find_hand_finger_bone(kRIndex,  std::size(kRIndex),  "index1",  "index",  st.index_bind_pos);
        st.hand_middle_idx = find_hand_finger_bone(kRMiddle, std::size(kRMiddle), "middle1", "middle", st.middle_bind_pos);
        st.hand_pinky_idx  = find_hand_finger_bone(kRPinky,  std::size(kRPinky),  "pinky1",  "ring1",  st.pinky_bind_pos);
        st.hand_thumb_idx  = find_hand_finger_bone(kRThumb,  std::size(kRThumb),  "thumb2",  "thumb1", st.thumb_bind_pos);
    }

    // Resolve smooth Trajectory / AITrajectory locomotion root (preferred over Hips to avoid
    // injecting 3P running footstep bob & lateral hip sway into Wep_Root), falling back to Hips/Pelvis.
    static constexpr const char* kHipsNames[] = {
        "Trajectory", "AITrajectory", "Hips", "Pelvis", "Spine", "Spine1", "Spine2"
    };
    for (const char* hn : kHipsNames) {
        const uint32_t hh = frostbite_bone_name_hash(hn);
        for (uint32_t i = 0; i < body_bone_count; ++i) {
            if (active_hashes[i] == hh && read_bind_pos(i, st.hips_bind_pos)) {
                st.hips_idx = i;
                break;
            }
        }
        if (st.hips_idx < body_bone_count) break;
    }
    auto map_render_to_gp = [&](uint32_t ridx) -> uint32_t {
        if (ridx >= body_bone_count) return 0xFFFFFFFFu;
        if (!have_gp_skel) return ridx;
        if (gp_name_cnt == body_bone_count && gp_hashes[ridx] == active_hashes[ridx]) {
            return ridx;
        }
        const uint32_t rh = active_hashes[ridx];
        if (rh != 0u) {
            for (uint32_t g = 0; g < gp_name_cnt; ++g) {
                if (gp_hashes[g] == rh) return g;
            }
        }
        return 0xFFFFFFFFu;
    };
    st.gp_bone_count  = have_gp_skel ? gp_name_cnt : body_bone_count;
    st.gp_forearm_idx = map_render_to_gp(st.forearm_idx);
    st.gp_hand_idx    = map_render_to_gp(st.hand_idx);
    st.gp_index_idx   = map_render_to_gp(st.hand_index_idx);
    st.gp_middle_idx  = map_render_to_gp(st.hand_middle_idx);
    st.gp_pinky_idx   = map_render_to_gp(st.hand_pinky_idx);
    st.gp_thumb_idx   = map_render_to_gp(st.hand_thumb_idx);
    st.gp_hips_idx    = map_render_to_gp(st.hips_idx);
    st.gp_weapon_attach_mask.fill(static_cast<uint8_t>(HeroAttachBoneClass::Unknown));
    st.has_gp_attach_mask = false;
    if (have_gp_skel && gp_name_cnt <= st.gp_weapon_attach_mask.size()) {
        for (uint32_t g = 0; g < gp_name_cnt; ++g) {
            st.gp_weapon_attach_mask[g] = static_cast<uint8_t>(
                classify_hero_attached_bone_name(gp_name_bufs[g].data(), st.use_left_arm));
        }
        st.has_gp_attach_mask = true;
    }

    // Build per-render-bone weapon_attach_mask (HeroAttachBoneClass: 0=Unknown, 1=WeaponOrHand,
    // 2=ExcludedBody) so TransformInstance::getParentBoneTransform moves lightsaber hilts, blades,
    // and dynamic saber lights attached to hand/weapon bones without touching torso/head/cape/legs.
    st.weapon_attach_mask.fill(static_cast<uint8_t>(HeroAttachBoneClass::Unknown));
    static constexpr const char* kRenderExcludeRoots[] = {
        "LeftUpLeg", "RightUpLeg", "LeftLeg", "RightLeg", "LeftFoot", "RightFoot",
        "Cape", "Cloak", "Skirt", "Holster", "BackPack", "JetPack"
    };
    static constexpr const char* kRenderExcludeSingles[] = {
        "Trajectory", "Hips", "Pelvis", "Spine", "Spine1", "Spine2", "Chest",
        "LeftShoulder", "RightShoulder", "LeftArm", "RightArm", "LeftForeArm", "RightForeArm"
    };
    const char* opp_arm_root_name = st.use_left_arm ? "RightArm" : "LeftArm";
    const char* opp_hand_root_name = st.use_left_arm ? "RightHand" : "LeftHand";
    const uint32_t h_opp_arm = frostbite_bone_name_hash(opp_arm_root_name);
    const uint32_t h_opp_hand = frostbite_bone_name_hash(opp_hand_root_name);
    static constexpr const char* kRenderIncludeWeapons[] = {
        "Wep_Root", "WeaponRoot", "Weapon_Root", "Weapon", "Lightsaber", "Saber",
        "RightHandAttach", "RightHandWeapon", "LeftHandAttach", "LeftHandWeapon"
    };
    std::array<uint8_t, kMaxHeroBodyBones> excl_subtree_seed{};
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        const uint32_t bh = active_hashes[i];
        if (bh == h_opp_arm || bh == h_opp_hand) {
            excl_subtree_seed[i] = 1u;
            continue;
        }
        for (const char* rn : kRenderExcludeRoots) {
            if (bh == frostbite_bone_name_hash(rn)) {
                excl_subtree_seed[i] = 1u;
                break;
            }
        }
    }
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        if (excl_subtree_seed[i] != 0u) continue;
        int32_t p = active_hier[i];
        for (int hop = 0; hop < 64 && p >= 0 && static_cast<uint32_t>(p) < body_bone_count; ++hop) {
            if (excl_subtree_seed[static_cast<uint32_t>(p)] != 0u) {
                excl_subtree_seed[i] = 1u;
                break;
            }
            const int32_t next_p = active_hier[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
    }
    for (uint32_t i = 0; i < body_bone_count; ++i) {
        const uint8_t r = st.keep_mask[i];
        if (head_mask[i] != 0u || excl_subtree_seed[i] != 0u ||
            r == math::kHeroBoneUpperArm || r == math::kHeroBoneForeArm || r == math::kHeroBoneForeArmDistal) {
            st.weapon_attach_mask[i] = static_cast<uint8_t>(HeroAttachBoneClass::ExcludedBody);
        } else if (r == math::kHeroBoneHand) {
            st.weapon_attach_mask[i] = static_cast<uint8_t>(HeroAttachBoneClass::WeaponOrHand);
        } else {
            const uint32_t bh = active_hashes[i];
            for (const char* sn : kRenderExcludeSingles) {
                if (bh == frostbite_bone_name_hash(sn)) {
                    st.weapon_attach_mask[i] = static_cast<uint8_t>(HeroAttachBoneClass::ExcludedBody);
                    break;
                }
            }
            for (const char* wn : kRenderIncludeWeapons) {
                if (bh == frostbite_bone_name_hash(wn)) {
                    const HeroAttachBoneClass wcls = classify_hero_attached_bone_name(wn, st.use_left_arm);
                    if (wcls != HeroAttachBoneClass::Unknown) {
                        st.weapon_attach_mask[i] = static_cast<uint8_t>(wcls);
                    }
                    break;
                }
            }
        }
        const char* gp_nm = find_gp_name_for_hash(active_hashes[i]);
        if (gp_nm != nullptr && gp_nm[0] != '\0' && std::strcmp(gp_nm, "?") != 0) {
            const HeroAttachBoneClass ncls = classify_hero_attached_bone_name(gp_nm, st.use_left_arm);
            if (ncls == HeroAttachBoneClass::WeaponOrHand) {
                st.weapon_attach_mask[i] = static_cast<uint8_t>(HeroAttachBoneClass::WeaponOrHand);
            } else if (ncls == HeroAttachBoneClass::ExcludedBody && r != math::kHeroBoneHand) {
                st.weapon_attach_mask[i] = static_cast<uint8_t>(HeroAttachBoneClass::ExcludedBody);
            }
        }
    }

    // Identify ONLY the skinned Body/Arm/Hand/Glove MeshInstances on body_mm using both
    // MeshAsset::Name (MeshInstance+0x20 -> Asset+0x18) and MeshSetLod::bonePartIndices
    // (excludes Head, Hair, Eyes, Teeth, Helmet, Cape, Cloak, and rigid gear completely, while
    //  properly including Body meshes whose per-bone culling AABB table has bonePartCount == 0).
    uintptr_t inst_arr = 0;
    uint32_t inst_cnt = 0u;
    uint32_t total_insts = 0u;
    std::string inst_diag;
    if (mem::safe_read(body_mm + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
        is_user_ptr(inst_arr) &&
        mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
        inst_cnt > 0u && inst_cnt <= 64u) {
        total_insts = inst_cnt;
        const size_t n = std::min<size_t>(inst_cnt, kMaxHeroBodyInsts);
        struct InstCand {
            uintptr_t inst = 0;
            HeroBodyMeshClass cls = HeroBodyMeshClass::Exclude;
        };
        std::array<InstCand, kMaxHeroBodyInsts> cands{};
        size_t cand_cnt = 0u;

        for (size_t i = 0; i < n; ++i) {
            uintptr_t inst = 0;
            uintptr_t mesh_asset = 0;
            uintptr_t mesh_set = 0;
            uintptr_t lod0 = 0;
            uint32_t lod_type = 0xFFFFFFFFu;
            if (!mem::safe_read(inst_arr + i * 8ull, &inst, sizeof(inst)) || !is_user_ptr(inst) ||
                !mem::safe_read(inst + engine::offsets::kMeshInstanceMeshSetOffset, &mesh_set, sizeof(mesh_set)) ||
                !is_user_ptr(mesh_set) ||
                !mem::safe_read(mesh_set + engine::offsets::kMeshSetLod0Offset, &lod0, sizeof(lod0)) ||
                !is_user_ptr(lod0) ||
                !mem::safe_read(lod0 + engine::offsets::kMeshSetLodMeshTypeOffset, &lod_type, sizeof(lod_type))) {
                continue;
            }
            char asset_name[128]{};
            if (mem::safe_read(inst + engine::offsets::kMeshInstanceMeshAssetOffset, &mesh_asset, sizeof(mesh_asset)) &&
                is_user_ptr(mesh_asset)) {
                uintptr_t name_ptr = 0;
                if (mem::safe_read(mesh_asset + engine::offsets::kAssetNameOffset, &name_ptr, sizeof(name_ptr)) &&
                    is_user_ptr(name_ptr)) {
                    read_cstr_chunked(name_ptr, asset_name, sizeof(asset_name), true);
                }
            }
            const char* base_name = asset_name;
            for (const char* p = asset_name; *p != '\0'; ++p) {
                if (*p == '/' || *p == '\\') {
                    base_name = p + 1;
                }
            }
            if (lod_type != 1u) {
                char seg[96]{};
                std::snprintf(seg, sizeof(seg), "%s%zu:%s(t%u)",
                              inst_diag.empty() ? "" : " ", i,
                              base_name[0] ? base_name : "?", lod_type);
                inst_diag += seg;
                continue;
            }
            uint16_t part_cnt = 0u;
            uintptr_t part_idx_ptr = 0;
            uint32_t arm_parts = 0u;
            uint32_t head_parts = 0u;
            bool direct_arm = false;
            if (mem::safe_read(lod0 + engine::offsets::kMeshSetLodBonePartCountOffset, &part_cnt, sizeof(part_cnt)) &&
                part_cnt > 0u && part_cnt <= kMaxHeroBodyBones &&
                mem::safe_read(lod0 + engine::offsets::kMeshSetLodBonePartIndicesOffset, &part_idx_ptr, sizeof(part_idx_ptr)) &&
                is_user_ptr(part_idx_ptr)) {
                std::array<uint16_t, kMaxHeroBodyBones> part_idx{};
                if (mem::safe_read(part_idx_ptr, part_idx.data(), static_cast<size_t>(part_cnt) * sizeof(uint16_t))) {
                    for (uint16_t p = 0; p < part_cnt; ++p) {
                        const uint16_t bi = part_idx[p];
                        if (bi < body_bone_count) {
                            if (st.keep_mask[bi] != 0u) {
                                ++arm_parts;
                                if (bi == st.hand_idx || bi == st.forearm_idx) {
                                    direct_arm = true;
                                }
                            }
                            if (head_mask[bi] != 0u) {
                                ++head_parts;
                            }
                        }
                    }
                }
            }
            const HeroBodyMeshClass cls = classify_hero_body_mesh_instance(
                asset_name, part_cnt, arm_parts, head_parts, direct_arm);
            const char cls_ch = (cls == HeroBodyMeshClass::IncludeArm) ? 'A'
                              : (cls == HeroBodyMeshClass::IncludeFallback) ? 'F' : 'X';
            uintptr_t def_ptr = 0;
            uintptr_t cloth_ptr = 0;
            mem::safe_read(inst + engine::offsets::kMeshInstanceDeformerOffset, &def_ptr, sizeof(def_ptr));
            mem::safe_read(inst + engine::offsets::kMeshInstanceClothModifierOffset, &cloth_ptr, sizeof(cloth_ptr));
            char seg[144]{};
            std::snprintf(seg, sizeof(seg), "%s%zu:%s(p%u/a%u/h%u/d%u/def%d/cl%d/%c)",
                          inst_diag.empty() ? "" : " ", i,
                          base_name[0] ? base_name : "?",
                          static_cast<unsigned>(part_cnt), arm_parts, head_parts,
                          direct_arm ? 1u : 0u, def_ptr != 0 ? 1 : 0, cloth_ptr != 0 ? 1 : 0, cls_ch);
            inst_diag += seg;
            if (cls != HeroBodyMeshClass::Exclude && cand_cnt < cands.size()) {
                cands[cand_cnt++] = {inst, cls};
            }
        }
        for (size_t i = 0; i < cand_cnt; ++i) {
            if (st.arm_inst_count < st.arm_insts.size()) {
                st.arm_insts[st.arm_inst_count++] = cands[i].inst;
            }
        }
    }

    if (st.arm_inst_count == 0u) {
        uintptr_t prev_fail = g_logged_hero_arm_fail_mm.load(std::memory_order_relaxed);
        if (prev_fail != body_mm &&
            g_logged_hero_arm_fail_mm.compare_exchange_strong(prev_fail, body_mm, std::memory_order_relaxed)) {
            log::write("camera_hook: 3P Hero arm reveal skipped (no_arm_mesh_inst: body_mm=0x%llX bodyBones=%u fi=#%u hi=#%u insts=%u [%s])",
                       static_cast<unsigned long long>(body_mm), body_bone_count,
                       chosen.forearm_idx, chosen.hand_idx, total_insts, inst_diag.c_str());
        }
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(g_hero_arm_mutex);
        g_hero_arm_state = st;
    }
    g_hero_arm_valid_atomic.store(true, std::memory_order_release);
    out_state = st;

    uintptr_t prev_log = g_logged_hero_arm_body_mm.load(std::memory_order_relaxed);
    if (prev_log != body_mm &&
        g_logged_hero_arm_body_mm.compare_exchange_strong(prev_log, body_mm, std::memory_order_relaxed)) {
        const char* u_name = (st.has_upper_arm && st.upper_arm_idx < body_bone_count)
            ? find_gp_name_for_hash(active_hashes[st.upper_arm_idx])
            : "none";
        const char* f_name = find_gp_name_for_hash(active_hashes[st.forearm_idx]);
        const char* h_name = find_gp_name_for_hash(active_hashes[st.hand_idx]);
        std::string chain_diag;
        const float cfx = st.hand_bind_pos[0] - st.elbow_bind_pos[0];
        const float cfy = st.hand_bind_pos[1] - st.elbow_bind_pos[1];
        const float cfz = st.hand_bind_pos[2] - st.elbow_bind_pos[2];
        const float cflen_sq = std::max(cfx * cfx + cfy * cfy + cfz * cfz, 1e-4f);
        const uint32_t range_lo = (st.upper_arm_idx < body_bone_count) ? st.upper_arm_idx : st.forearm_idx;
        const uint32_t range_hi = std::min(body_bone_count - 1u, st.hand_idx + 1u);
        for (uint32_t bi = 0; bi < body_bone_count && chain_diag.size() < 420u; ++bi) {
            const uint8_t r = st.keep_mask[bi];
            const bool in_span = (bi >= range_lo && bi <= range_hi);
            const bool is_arm_non_hand = (r == math::kHeroBoneUpperArm ||
                                          r == math::kHeroBoneForeArm ||
                                          r == math::kHeroBoneForeArmDistal);
            if (!in_span && !is_arm_non_hand) {
                continue;
            }
            float bp[3]{};
            float t_f = 0.0f;
            if (read_bind_pos(bi, bp)) {
                t_f = ((bp[0] - st.elbow_bind_pos[0]) * cfx +
                       (bp[1] - st.elbow_bind_pos[1]) * cfy +
                       (bp[2] - st.elbow_bind_pos[2]) * cfz) / cflen_sq;
            }
            char bseg[80]{};
            std::snprintf(bseg, sizeof(bseg), "%s#%u:%s(p%d,r%u,t%.2f)",
                          chain_diag.empty() ? "" : " ", bi,
                          find_gp_name_for_hash(active_hashes[bi]),
                          active_hier[bi], static_cast<unsigned>(r), t_f);
            chain_diag += bseg;
        }
        const char* traj_name = (st.hips_idx < body_bone_count)
            ? find_gp_name_for_hash(active_hashes[st.hips_idx])
            : "none";
        log::write("camera_hook: 3P Hero arm+hand 6DOF active: src=%s(h=%u) body_mm=0x%llX gpBones=%u bodyBones=%u side=%c traj=#%d(%s) upperArm=#%u(%s,len=%.2f) foreArm=#%u(%s) hand=#%u(%s) fingers(i=%d m=%d p=%d t=%d) kept=%u(u=%u/f=%u/d=%u/h=%u) R(ok=%d fi=#%u hi=#%u len=%.2f dWpn=%.2f) L(ok=%d fi=#%u hi=#%u len=%.2f dWpn=%.2f) armInsts=%zu/%u [%s] chain=[%s]",
                   use_render_skel ? "skelEntry" : "gpExact",
                   render_skel.skel_handle,
                   static_cast<unsigned long long>(body_mm), gp_name_cnt, body_bone_count,
                   pick_left ? 'L' : 'R',
                   st.hips_idx < body_bone_count ? static_cast<int>(st.hips_idx) : -1, traj_name,
                   st.upper_arm_idx, u_name, st.upper_arm_len,
                   st.forearm_idx, f_name,
                   st.hand_idx, h_name,
                   st.hand_index_idx < body_bone_count ? static_cast<int>(st.hand_index_idx) : -1,
                   st.hand_middle_idx < body_bone_count ? static_cast<int>(st.hand_middle_idx) : -1,
                   st.hand_pinky_idx < body_bone_count ? static_cast<int>(st.hand_pinky_idx) : -1,
                   st.hand_thumb_idx < body_bone_count ? static_cast<int>(st.hand_thumb_idx) : -1,
                   st.kept_count, st.upper_kept_count, st.fore_kept_count, distal_kept_count, st.hand_kept_count,
                   ok_r ? 1 : 0, res_r.forearm_idx, res_r.hand_idx, len_r, dwpn_r,
                   ok_l ? 1 : 0, res_l.forearm_idx, res_l.hand_idx, len_l, dwpn_l,
                   st.arm_inst_count, total_insts,
                   inst_diag.c_str(),
                   chain_diag.c_str());
    }
    return true;
}

// Reads the local Hero's live 3P primary hand joint position (and optionally its orthonormal 3P
// fist orientation basis [right, up=thumb-up, back=-palm_fwd]) directly from their root character
// body MeshModel (used as the exact grip pivot & fist alignment for melee/lightsaber/Force Heroes).
bool read_hero_body_hand_world_pos(uintptr_t char_mrc,
                                   uintptr_t body_mm,
                                   const float base_transform[16],
                                   float out_hand_world[3],
                                   float out_hand_basis[9] = nullptr,
                                   bool* out_have_hand_basis = nullptr,
                                   float out_hips_world[3] = nullptr,
                                   bool* out_have_hips = nullptr) {
    if (out_have_hand_basis) {
        *out_have_hand_basis = false;
    }
    if (out_have_hips) {
        *out_have_hips = false;
    }
    if (!is_user_ptr(char_mrc) || !is_user_ptr(body_mm) || !base_transform || !out_hand_world) {
        return false;
    }
    uint32_t mtype = 0u;
    uint32_t bone_cnt = 0u;
    uint8_t bones_local = 0u;
    uintptr_t bones_ptr = 0;
    uintptr_t org_ptr = 0;
    if (!mem::safe_read(body_mm + engine::offsets::kMeshModelTypeOffset, &mtype, sizeof(mtype)) ||
        mtype != 1u ||
        !mem::safe_read(body_mm + engine::offsets::kMeshModelBoneCountOffset, &bone_cnt, sizeof(bone_cnt)) ||
        bone_cnt < 32u || bone_cnt > kMaxHeroBodyBones ||
        !mem::safe_read(body_mm + engine::offsets::kMeshModelBonesAreLocalOffset, &bones_local, sizeof(bones_local)) ||
        bones_local != 0u ||
        !mem::safe_read(body_mm + engine::offsets::kMeshModelBoneMatricesOffset, &bones_ptr, sizeof(bones_ptr)) ||
        !is_user_ptr(bones_ptr)) {
        return false;
    }
    mem::safe_read(body_mm + engine::offsets::kMeshModelBoneOriginPtrOffset, &org_ptr, sizeof(org_ptr));
    float org[4]{};
    const float* org_opt = nullptr;
    if (is_user_ptr(org_ptr) && mem::safe_read(org_ptr, org, sizeof(org)) &&
        std::isfinite(org[0]) && std::isfinite(org[1]) && std::isfinite(org[2])) {
        org_opt = org;
    }
    HeroArmSkeletonState st{};
    if (!ensure_hero_arm_skeleton_cached(char_mrc, body_mm, bone_cnt, bones_ptr, org_opt, nullptr, st) ||
        st.hand_idx >= bone_cnt) {
        return false;
    }
    float hand_bone[12]{};
    float w_hand[3]{};
    if (!mem::safe_read(bones_ptr + static_cast<uintptr_t>(st.hand_idx) * 48ull, hand_bone, sizeof(hand_bone)) ||
        !math::transform_point_by_frostbite_bone_3x4(st.hand_bind_pos, hand_bone, org_opt, w_hand)) {
        return false;
    }
    const float dx = w_hand[0] - base_transform[12];
    const float dy = w_hand[1] - base_transform[13];
    const float dz = w_hand[2] - base_transform[14];
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
        (dx * dx + dy * dy + dz * dz) > 16.0f) {
        return false;
    }
    out_hand_world[0] = w_hand[0];
    out_hand_world[1] = w_hand[1];
    out_hand_world[2] = w_hand[2];

    if (out_hand_basis != nullptr && st.forearm_idx < bone_cnt) {
        float fore_bone[12]{};
        float w_elbow[3]{};
        if (mem::safe_read(bones_ptr + static_cast<uintptr_t>(st.forearm_idx) * 48ull, fore_bone, sizeof(fore_bone)) &&
            math::transform_point_by_frostbite_bone_3x4(st.elbow_bind_pos, fore_bone, org_opt, w_elbow)) {
            auto read_joint_world = [&](uint32_t idx, const float bind_pos[3], float out_w[3]) -> const float* {
                if (idx >= bone_cnt) return nullptr;
                float bm[12]{};
                if (!mem::safe_read(bones_ptr + static_cast<uintptr_t>(idx) * 48ull, bm, sizeof(bm))) {
                    return nullptr;
                }
                return math::transform_point_by_frostbite_bone_3x4(bind_pos, bm, org_opt, out_w) ? out_w : nullptr;
            };
            float w_index[3]{}, w_middle[3]{}, w_pinky[3]{}, w_thumb[3]{};
            const float* p_index  = read_joint_world(st.hand_index_idx,  st.index_bind_pos,  w_index);
            const float* p_middle = read_joint_world(st.hand_middle_idx, st.middle_bind_pos, w_middle);
            const float* p_pinky  = read_joint_world(st.hand_pinky_idx,  st.pinky_bind_pos,  w_pinky);
            const float* p_thumb  = read_joint_world(st.hand_thumb_idx,  st.thumb_bind_pos,  w_thumb);
            if (math::compute_hero_hand_fist_basis(
                    w_hand, w_elbow, p_index, p_middle, p_pinky, p_thumb, out_hand_basis)) {
                if (out_have_hand_basis) {
                    *out_have_hand_basis = true;
                }
            }
        }
    }
    if (out_hips_world != nullptr && st.hips_idx < bone_cnt) {
        float hips_bone[12]{};
        if (mem::safe_read(bones_ptr + static_cast<uintptr_t>(st.hips_idx) * 48ull, hips_bone, sizeof(hips_bone)) &&
            math::transform_point_by_frostbite_bone_3x4(st.hips_bind_pos, hips_bone, org_opt, out_hips_world)) {
            if (out_have_hips) {
                *out_have_hips = true;
            }
        }
    }
    return true;
}

void detour_mrc_draw(uintptr_t mrc, uintptr_t draw_ctx) {
    if (g_process_exiting.load(std::memory_order_acquire) || !is_user_ptr(mrc)) {
        g_orig_mrc_draw(mrc, draw_ctx);
        return;
    }

    // Fast path for the 99.5% of world meshes that are neither first-person weapon models nor
    // the local player's active 3P Hero/Reinforcement weapon:
    // ModelRenderCache sits at model+0x2E0, so isFirstPerson is at mrc-0x14 (model+0x2CC).
    const uint8_t is_fp = *reinterpret_cast<const uint8_t*>(
        static_cast<uintptr_t>(static_cast<intptr_t>(mrc) + engine::offsets::kMrcIsFirstPersonOffset));
    bool is_hero_3p_weapon = false;
    bool hero_3p_match_all = false;
    bool hero_3p_body_only_match = false;
    bool is_hero_saber_catchup = false;
    float catchup_world_delta[16]{};
    std::array<uintptr_t, kMaxHero3pWeaponMrcs> hero_3p_filters{};
    size_t hero_3p_filter_cnt = 0u;
    if (is_fp == 0u) {
        if (g_hero_3p_mrc_watch_active.load(std::memory_order_acquire)) {
            const uint32_t cnt = std::min<uint32_t>(
                g_hero_3p_mrc_count.load(std::memory_order_acquire),
                static_cast<uint32_t>(kMaxHero3pWeaponMrcs));
            for (uint32_t i = 0; i < cnt; ++i) {
                if (g_hero_3p_mrcs[i].load(std::memory_order_relaxed) == mrc) {
                    is_hero_3p_weapon = true;
                    if (g_hero_3p_body_only_flags[i].load(std::memory_order_relaxed) != 0u) {
                        hero_3p_body_only_match = true;
                    } else {
                        const uintptr_t flt = g_hero_3p_mesh_filters[i].load(std::memory_order_relaxed);
                        if (flt == 0) {
                            hero_3p_match_all = true;
                        } else if (hero_3p_filter_cnt < hero_3p_filters.size()) {
                            hero_3p_filters[hero_3p_filter_cnt++] = flt;
                        }
                    }
                }
            }
        }
        if (!is_hero_3p_weapon) {
            // Pipeline C — Stateless draw-time held lightsaber matcher (e.g. Darth Maul / Vader
            // throwable/independent sabers not bone-parented in TransformManager): ZERO pointer
            // caching, ZERO SpatialCullTree calls, immediate post-draw restore, dormant whenever
            // Pipelines A1/A2/B already track the Hero's saber (g_hero_3p_hero_bone_attach_hits > 0).
            const bool body_fb = g_hero_3p_using_body_fallback.load(std::memory_order_acquire);
            const uint64_t hero_bone_hits = g_hero_3p_hero_bone_attach_hits.load(std::memory_order_acquire);
            const uintptr_t local_char_mrc = g_local_3p_char_mrc.load(std::memory_order_acquire);
            if (body_fb && hero_bone_hits == 0ull && mrc != local_char_mrc &&
                g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) &&
                g_override_active.load(std::memory_order_acquire)) {
                float sph[4]{};
                const uintptr_t sph_va = static_cast<uintptr_t>(
                    static_cast<intptr_t>(mrc) + engine::offsets::kMrcBoundingSphereOffset);
                if (mem::safe_read(sph_va, sph, sizeof(sph)) &&
                    std::isfinite(sph[0]) && std::isfinite(sph[1]) && std::isfinite(sph[2])) {
                    const float hx = g_hero_3p_hand_orig_x.load(std::memory_order_relaxed);
                    const float hy = g_hero_3p_hand_orig_y.load(std::memory_order_relaxed);
                    const float hz = g_hero_3p_hand_orig_z.load(std::memory_order_relaxed);
                    const float ddx = sph[0] - hx;
                    const float ddy = sph[1] - hy;
                    const float ddz = sph[2] - hz;
                    const float dsq = ddx * ddx + ddy * ddy + ddz * ddz;
                    if (dsq <= 1.8225f) {  // <= 1.35m from local Hero's live 3P hand
                        uintptr_t eb = 0, ee = 0;
                        if (mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &eb, sizeof(eb)) &&
                            mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &ee, sizeof(ee)) &&
                            is_user_ptr(eb) && ee > eb) {
                            const size_t ebytes = static_cast<size_t>(ee - eb);
                            const size_t ecnt = ebytes / engine::offsets::kMrcEntrySize;
                            if ((ebytes % engine::offsets::kMrcEntrySize) == 0u && ecnt > 0u && ecnt <= 8u) {
                                uint32_t max_bones = 0u;
                                uint32_t first_type = 0u;
                                uintptr_t first_ti = 0;
                                uintptr_t ti_parent = 0;
                                int32_t ti_bone = -1;
                                bool saber_name_ok = false;
                                char first_asset[96]{};
                                for (size_t ei = 0; ei < ecnt; ++ei) {
                                    uintptr_t mm = 0;
                                    if (!mem::safe_read(eb + ei * engine::offsets::kMrcEntrySize +
                                                            engine::offsets::kMrcEntryMeshModelOffset,
                                                        &mm, sizeof(mm)) || !is_user_ptr(mm)) {
                                        continue;
                                    }
                                    uint32_t mtype = 0u, mbones = 0u;
                                    mem::safe_read(mm + engine::offsets::kMeshModelTypeOffset, &mtype, sizeof(mtype));
                                    if (mtype == 1u) {
                                        mem::safe_read(mm + engine::offsets::kMeshModelBoneCountOffset, &mbones, sizeof(mbones));
                                        if (mbones > max_bones) max_bones = mbones;
                                    }
                                    if (first_ti == 0) {
                                        first_type = mtype;
                                        if (mem::safe_read(mm + engine::offsets::kMeshModelPoseProviderOffset,
                                                           &first_ti, sizeof(first_ti)) && is_user_ptr(first_ti)) {
                                            mem::safe_read(first_ti + engine::offsets::kTransformInstanceParentOffset,
                                                           &ti_parent, sizeof(ti_parent));
                                            if (!is_user_ptr(ti_parent)) ti_parent = 0;
                                            if (ti_parent != 0) {
                                                uintptr_t dyn = 0;
                                                if (mem::safe_read(first_ti + engine::offsets::kTransformInstanceDynamicDataOffset,
                                                                   &dyn, sizeof(dyn)) && is_user_ptr(dyn)) {
                                                    mem::safe_read(dyn + 0x5Cull, &ti_bone, sizeof(ti_bone));
                                                }
                                            }
                                        } else {
                                            first_ti = 0;
                                        }
                                    }
                                    uintptr_t inst_arr = 0;
                                    uint32_t inst_cnt = 0u;
                                    if (mem::safe_read(mm + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
                                        is_user_ptr(inst_arr) &&
                                        mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
                                        inst_cnt > 0u && inst_cnt <= 32u) {
                                        const uint32_t chk = std::min<uint32_t>(inst_cnt, 4u);
                                        for (uint32_t k = 0; k < chk; ++k) {
                                            uintptr_t ci = 0;
                                            if (!mem::safe_read(inst_arr + static_cast<uintptr_t>(k) * 8ull, &ci, sizeof(ci)) ||
                                                !is_user_ptr(ci)) {
                                                continue;
                                            }
                                            char aname[96]{};
                                            read_mesh_instance_asset_name(ci, aname, sizeof(aname));
                                            if (first_asset[0] == '\0' && aname[0] != '\0') {
                                                std::memcpy(first_asset, aname, sizeof(first_asset));
                                            }
                                            if (is_hero_melee_saber_strict_mesh_name(aname)) {
                                                saber_name_ok = true;
                                            }
                                        }
                                    }
                                }
                                const uintptr_t local_pp = g_local_3p_pose_provider.load(std::memory_order_acquire);
                                const float dist_m = std::sqrt(dsq);
                                const bool accept = should_accept_unparented_hero_saber_mrc(
                                    body_fb, hero_bone_hits, mrc, local_char_mrc, local_pp,
                                    ti_parent, ti_bone, max_bones, saber_name_ok, dist_m);
                                if (accept) {
                                    is_hero_3p_weapon = true;
                                    hero_3p_match_all = true;
                                    if (first_ti != 0 && first_ti != local_pp) {
                                        // Publish equality tag only (never dereferenced) so child
                                        // glowing blades & dynamic lights follow the saber hilt 1:1.
                                        g_local_3p_extra_saber_pose_prov.store(first_ti, std::memory_order_release);
                                    }
                                }
                                if (max_bones <= 64u) {
                                    const uint64_t ukey = (static_cast<uint64_t>(mrc) & ~1ull) | (accept ? 1ull : 0ull);
                                    if (try_record_bone_diag_once(g_logged_unparented_saber_count,
                                                                  g_logged_unparented_saber_keys, ukey)) {
                                        log::write("camera_hook: 3P Hero unparented saber probe [%s]: mrc=0x%llX asset='%s' type=%u bones=%u ti=0x%llX par=0x%llX(local=%d) bone=%d dist=%.2fm",
                                                   accept ? "PATCHED" : "SKIPPED",
                                                   static_cast<unsigned long long>(mrc),
                                                   first_asset[0] ? first_asset : "?",
                                                   first_type, max_bones,
                                                   static_cast<unsigned long long>(first_ti),
                                                   static_cast<unsigned long long>(ti_parent),
                                                   (ti_parent != 0 && ti_parent == local_pp) ? 1 : 0,
                                                   ti_bone, dist_m);
                                    }
                                }
                            }
                        }
                    }
                }
            } else if (body_fb && hero_bone_hits > 0ull && mrc != local_char_mrc &&
                       g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) &&
                       g_override_active.load(std::memory_order_acquire)) {
                // 90 Hz Render-Time Saber Catch-Up (Darth Vader / Luke / Kylo):
                // AnimBoneOutput (Sim thread) and MultiTransform stamp Wep_Root 1-2 frames before
                // Render Frame N draws the Hero's hand. Apply exact incremental M_catchup from the
                // matched stamp's (hand_dst_pos, hand_vr_rows) to Render Frame N's live VR hand so
                // the saber stays millimeter-locked during rapid swings, while auto-releasing on throw.
                // Note: SWBF2 2017 weapon rigs (mtype==1, local==0) have up to 64 bones (e.g. 44 bones),
                // while humanoid characters have 141..248 bones.
                const uint64_t now_ms = GetTickCount64();
                const uint64_t stamp_ms = g_hero_saber_stamp_ms.load(std::memory_order_acquire);
                if (stamp_ms != 0ull && now_ms >= stamp_ms && (now_ms - stamp_ms) <= 150ull) {
                    const uintptr_t cached_catchup_mrc = g_local_3p_catchup_saber_mrc.load(std::memory_order_acquire);
                    const bool is_cached_catchup = (cached_catchup_mrc != 0 && mrc == cached_catchup_mrc);

                    float sph[4]{};
                    const uintptr_t sph_va = static_cast<uintptr_t>(
                        static_cast<intptr_t>(mrc) + engine::offsets::kMrcBoundingSphereOffset);
                    const bool have_sph = mem::safe_read(sph_va, sph, sizeof(sph)) &&
                        std::isfinite(sph[0]) && std::isfinite(sph[1]) && std::isfinite(sph[2]);
                    if (have_sph) {
                        const float sx = g_hero_saber_stamp_x.load(std::memory_order_relaxed);
                        const float sy = g_hero_saber_stamp_y.load(std::memory_order_relaxed);
                        const float sz = g_hero_saber_stamp_z.load(std::memory_order_relaxed);
                        const float ddx = sph[0] - sx;
                        const float ddy = sph[1] - sy;
                        const float ddz = sph[2] - sz;
                        const float sph_dsq = ddx * ddx + ddy * ddy + ddz * ddz;
                        if (sph_dsq <= 6.25f || is_cached_catchup) {  // <= 2.50m fast reject (bypassed for cached stale-sphere saber)
                            uintptr_t eb = 0, ee = 0;
                            const bool have_entries_vec =
                                mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &eb, sizeof(eb)) &&
                                mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &ee, sizeof(ee)) &&
                                is_user_ptr(eb) && ee >= eb;
                            const size_t ebytes = have_entries_vec ? static_cast<size_t>(ee - eb) : 0u;
                            const size_t ecnt = ((ebytes % engine::offsets::kMrcEntrySize) == 0u)
                                ? (ebytes / engine::offsets::kMrcEntrySize) : 0u;
                            const size_t max_ecnt = is_cached_catchup ? 64u : 8u;
                            if (ecnt > 0u && ecnt <= max_ecnt) {
                                    uint32_t max_bones = 0u;
                                    uint32_t first_type = 0u;
                                    uintptr_t first_ti = 0;
                                    uintptr_t ti_parent = 0;
                                    int32_t ti_bone = -1;
                                    bool have_cur_pos = false;
                                    float first_cur_pos[3]{};
                                    float best_cur_dsq = 1e30f;
                                    bool saber_name_ok = false;
                                    bool blocked_prop_name = false;
                                    char first_asset[96]{};
                                    auto is_non_saber_world_prop = [](const char* nm) -> bool {
                                        if (!nm || nm[0] == '\0') return false;
                                        char low_buf[160]{};
                                        size_t low_len = 0u;
                                        for (; nm[low_len] != '\0' && low_len < sizeof(low_buf); ++low_len) {
                                            const char c = nm[low_len];
                                            low_buf[low_len] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
                                        }
                                        const std::string_view low(low_buf, low_len);
                                        static constexpr std::string_view kBad[] = {
                                            "objects/props/", "objects/architecture/", "terrain", "foliage",
                                            "worktable", "floorboard", "catwalk", "hangar", "crate", "rock",
                                            "tree", "wall", "door", "grenade", "detonator", "turret",
                                            "trooper", "droid", "blaster", "rifle", "pistol", "heads_",
                                            "hair_", "cape", "cloak", "skirt", "helmet",
                                            "projectile", "saberthrow", "throw_"
                                        };
                                        for (std::string_view b : kBad) {
                                            if (low.find(b) != std::string_view::npos) return true;
                                        }
                                        return false;
                                    };
                                    auto consider_cur_pos = [&](float px, float py, float pz) {
                                        if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                                            return;
                                        }
                                        const float cdx = px - sx;
                                        const float cdy = py - sy;
                                        const float cdz = pz - sz;
                                        const float cdsq = cdx * cdx + cdy * cdy + cdz * cdz;
                                        if (!have_cur_pos || cdsq < best_cur_dsq) {
                                            first_cur_pos[0] = px;
                                            first_cur_pos[1] = py;
                                            first_cur_pos[2] = pz;
                                            best_cur_dsq = cdsq;
                                            have_cur_pos = true;
                                        }
                                    };
                                    for (size_t ei = 0; ei < ecnt; ++ei) {
                                        uintptr_t mm = 0;
                                        if (!mem::safe_read(eb + ei * engine::offsets::kMrcEntrySize +
                                                                engine::offsets::kMrcEntryMeshModelOffset,
                                                            &mm, sizeof(mm)) || !is_user_ptr(mm)) {
                                            continue;
                                        }
                                        uint32_t mtype = 0u, mbones = 0u;
                                        mem::safe_read(mm + engine::offsets::kMeshModelTypeOffset, &mtype, sizeof(mtype));
                                        if (mtype == 1u) {
                                            mem::safe_read(mm + engine::offsets::kMeshModelBoneCountOffset, &mbones, sizeof(mbones));
                                            if (mbones > max_bones) max_bones = mbones;
                                        }
                                        float cur_tf[16]{};
                                        if (mem::safe_read(mm + engine::offsets::kMeshModelCurTransformOffset,
                                                           cur_tf, sizeof(cur_tf))) {
                                            consider_cur_pos(cur_tf[12], cur_tf[13], cur_tf[14]);
                                        }
                                        if (mtype == 1u && mbones > 0u && mbones <= 64u) {
                                            // World-skinned weapon models (e.g. 44-bone Hero weapons with local==0)
                                            // may leave CurTransform at origin/feet while bone[0] sits right at Wep_Root.
                                            uint8_t b_local = 1u;
                                            uintptr_t b_ptr = 0;
                                            uintptr_t org_ptr = 0;
                                            if (mem::safe_read(mm + engine::offsets::kMeshModelBonesAreLocalOffset, &b_local, sizeof(b_local)) &&
                                                b_local == 0u &&
                                                mem::safe_read(mm + engine::offsets::kMeshModelBoneMatricesOffset, &b_ptr, sizeof(b_ptr)) &&
                                                is_user_ptr(b_ptr)) {
                                                float b0[12]{};
                                                if (mem::safe_read(b_ptr, b0, sizeof(b0))) {
                                                    float ox = 0.0f, oy = 0.0f, oz = 0.0f;
                                                    if (mem::safe_read(mm + engine::offsets::kMeshModelBoneOriginPtrOffset, &org_ptr, sizeof(org_ptr)) &&
                                                        is_user_ptr(org_ptr)) {
                                                        float org4[4]{};
                                                        if (mem::safe_read(org_ptr, org4, sizeof(org4)) &&
                                                            std::isfinite(org4[0]) && std::isfinite(org4[1]) && std::isfinite(org4[2])) {
                                                            ox = org4[0];
                                                            oy = org4[1];
                                                            oz = org4[2];
                                                        }
                                                    }
                                                    consider_cur_pos(b0[3] + ox, b0[7] + oy, b0[11] + oz);
                                                }
                                            }
                                        }
                                        if (first_ti == 0) {
                                            first_type = mtype;
                                            if (mem::safe_read(mm + engine::offsets::kMeshModelPoseProviderOffset,
                                                               &first_ti, sizeof(first_ti)) && is_user_ptr(first_ti)) {
                                                mem::safe_read(first_ti + engine::offsets::kTransformInstanceParentOffset,
                                                               &ti_parent, sizeof(ti_parent));
                                                if (!is_user_ptr(ti_parent)) ti_parent = 0;
                                                if (ti_parent != 0) {
                                                    uintptr_t dyn = 0;
                                                    if (mem::safe_read(first_ti + engine::offsets::kTransformInstanceDynamicDataOffset,
                                                                       &dyn, sizeof(dyn)) && is_user_ptr(dyn)) {
                                                        mem::safe_read(dyn + 0x5Cull, &ti_bone, sizeof(ti_bone));
                                                    }
                                                }
                                            } else {
                                                first_ti = 0;
                                            }
                                        }
                                        uintptr_t inst_arr = 0;
                                        uint32_t inst_cnt = 0u;
                                        if (mem::safe_read(mm + engine::offsets::kMeshModelInstancesPtrOffset, &inst_arr, sizeof(inst_arr)) &&
                                            is_user_ptr(inst_arr) &&
                                            mem::safe_read(inst_arr - 4ull, &inst_cnt, sizeof(inst_cnt)) &&
                                            inst_cnt > 0u && inst_cnt <= 32u) {
                                            const uint32_t chk = std::min<uint32_t>(inst_cnt, 4u);
                                            for (uint32_t k = 0; k < chk; ++k) {
                                                uintptr_t ci = 0;
                                                if (!mem::safe_read(inst_arr + static_cast<uintptr_t>(k) * 8ull, &ci, sizeof(ci)) ||
                                                    !is_user_ptr(ci)) {
                                                    continue;
                                                }
                                                char aname[96]{};
                                                read_mesh_instance_asset_name(ci, aname, sizeof(aname));
                                                if (first_asset[0] == '\0' && aname[0] != '\0') {
                                                    std::memcpy(first_asset, aname, sizeof(first_asset));
                                                }
                                                if (is_hero_melee_saber_strict_mesh_name(aname)) {
                                                    saber_name_ok = true;
                                                } else if (is_non_saber_world_prop(aname)) {
                                                    blocked_prop_name = true;
                                                }
                                            }
                                        }
                                    }

                                    const uintptr_t local_pp = g_local_3p_pose_provider.load(std::memory_order_acquire);
                                    const uintptr_t catchup_pp = g_local_3p_catchup_saber_pose_prov.load(std::memory_order_acquire);
                                    bool excluded_local_bone = false;
                                    if (ti_parent != 0 && ti_parent == local_pp && ti_bone >= 0) {
                                        std::lock_guard<std::mutex> alock(g_hero_arm_mutex);
                                        if (g_hero_arm_state.valid &&
                                            static_cast<uint32_t>(ti_bone) < g_hero_arm_state.body_bone_count &&
                                            static_cast<uint32_t>(ti_bone) < g_hero_arm_state.weapon_attach_mask.size() &&
                                            g_hero_arm_state.weapon_attach_mask[static_cast<uint32_t>(ti_bone)] ==
                                                static_cast<uint8_t>(HeroAttachBoneClass::ExcludedBody)) {
                                            excluded_local_bone = true;
                                        }
                                    }

                                    const bool prop_blocked = (!saber_name_ok && blocked_prop_name);
                                    if (!excluded_local_bone && !prop_blocked &&
                                        (max_bones <= 64u || saber_name_ok)) {
                                        std::array<HeroSaberStampRecord, kHeroSaberStampRingSize> ring_snap{};
                                        bool cur_hand_ready = false;
                                        float cur_tgt[3]{};
                                        float cur_vr_rows[9]{};
                                        {
                                            std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
                                            if (g_hero_3p_mesh_state.active &&
                                                g_hero_3p_mesh_state.fist_align_active &&
                                                g_hero_3p_mesh_state.has_vr_hand_rows) {
                                                ring_snap = g_hero_saber_stamp_ring;
                                                std::memcpy(cur_tgt, g_hero_3p_mesh_state.target_hand_pos, sizeof(cur_tgt));
                                                std::memcpy(cur_vr_rows, g_hero_3p_mesh_state.vr_hand_rows, sizeof(cur_vr_rows));
                                                cur_hand_ready = true;
                                            }
                                        }
                                        float match_err_m = 999.0f;
                                        const bool accept = cur_hand_ready && compute_hero_saber_catchup_delta(
                                            ring_snap.data(), ring_snap.size(), now_ms,
                                            mrc, local_char_mrc, local_pp, catchup_pp,
                                            ti_parent, ti_bone, max_bones, saber_name_ok,
                                            have_cur_pos ? first_cur_pos : nullptr, sph,
                                            cur_tgt, cur_vr_rows, catchup_world_delta, &match_err_m);
                                        if (accept) {
                                            is_hero_3p_weapon = true;
                                            hero_3p_match_all = true;
                                            is_hero_saber_catchup = true;
                                            if (sph_dsq > 6.25f || ecnt > 8u) {
                                                // Equality tag only (never dereferenced): lets stale-sphere
                                                // sabers bypass the 2.5m sphere fast-reject on future frames
                                                // while still re-validating CurTransform every frame.
                                                g_local_3p_catchup_saber_mrc.store(mrc, std::memory_order_release);
                                            }
                                            if (first_ti != 0 && first_ti != local_pp &&
                                                (catchup_pp == 0 || ti_parent != catchup_pp)) {
                                                // Publish separate equality tag (never g_local_3p_extra_saber_pose_prov)
                                                // so glowing blade children follow the hilt's M_catchup cleanly.
                                                g_local_3p_catchup_saber_pose_prov.store(first_ti, std::memory_order_release);
                                            }
                                        }
                                        const uint64_t ckey = (static_cast<uint64_t>(mrc) & ~1ull) | (accept ? 1ull : 0ull);
                                        const bool interesting_skip =
                                            (saber_name_ok || ti_parent == 0 || ti_parent == local_pp ||
                                             (catchup_pp != 0 && ti_parent == catchup_pp) ||
                                             (have_cur_pos && best_cur_dsq <= 0.16f));
                                        const bool should_log = accept
                                            ? try_record_bone_diag_once(g_logged_saber_catchup_patched_count,
                                                                        g_logged_saber_catchup_patched_keys, ckey)
                                            : (interesting_skip &&
                                               try_record_bone_diag_once(g_logged_saber_catchup_count,
                                                                         g_logged_saber_catchup_keys, ckey));
                                        if (should_log) {
                                            const float dpos = accept
                                                ? std::sqrt(catchup_world_delta[12] * catchup_world_delta[12] +
                                                            catchup_world_delta[13] * catchup_world_delta[13] +
                                                            catchup_world_delta[14] * catchup_world_delta[14])
                                                : 0.0f;
                                            log::write("camera_hook: 3P Hero saber catchup [%s]: mrc=0x%llX asset='%s' type=%u bones=%u ti=0x%llX par=0x%llX bone=%d nameOk=%d err=%.3fm dT=%.3fm",
                                                       accept ? "PATCHED" : "SKIPPED",
                                                       static_cast<unsigned long long>(mrc),
                                                       first_asset[0] ? first_asset : "?",
                                                       first_type, max_bones,
                                                       static_cast<unsigned long long>(first_ti),
                                                       static_cast<unsigned long long>(ti_parent),
                                                       ti_bone, saber_name_ok ? 1 : 0, match_err_m, dpos);
                                        }
                                    }
                            }
                        }
                    }
                }
            }
            if (!is_hero_3p_weapon) {
                g_orig_mrc_draw(mrc, draw_ctx);
                return;
            }
        }
    }

    crash::Scope crash_scope(crash::Step::MrcDraw);
    // Lock strictly around local player weapon models (~1-3 per view) so concurrent render worker
    // threads never double-transform MeshModel or capture a sibling thread's stack temp_origin pointer.
    std::lock_guard<std::mutex> mrc_1p_lock(g_mrc_1p_draw_mutex);
    const bool vr_active = g_override_active.load(std::memory_order_acquire);
    auto* mrc_flags_ptr = reinterpret_cast<uint8_t*>(mrc + engine::offsets::kMrcFlagsOffset);
    const uint8_t mrc_flags_before = *mrc_flags_ptr;

    auto* fov_ptr = reinterpret_cast<float*>(
        static_cast<uintptr_t>(static_cast<intptr_t>(mrc) + engine::offsets::kMrcWeaponFovOffset));
    const float orig_fov = *fov_ptr;

    MrcFpCacheAction act{};
    if (!is_hero_3p_weapon) {
        uintptr_t params_begin = 0;
        uintptr_t params_end = 0;
        bool has_entries = false;
        bool has_non_null_fp_proj = false;
        bool has_null_fp_proj = false;
        if (mem::safe_read(mrc + engine::offsets::kMrcParamsBeginOffset, &params_begin, sizeof(params_begin)) &&
            mem::safe_read(mrc + engine::offsets::kMrcParamsEndOffset, &params_end, sizeof(params_end)) &&
            is_user_ptr(params_begin) && params_end > params_begin) {
            const size_t bytes = static_cast<size_t>(params_end - params_begin);
            const size_t count = bytes / engine::offsets::kMrcParamsEntrySize;
            if ((bytes % engine::offsets::kMrcParamsEntrySize) == 0u && count <= 64u) {
                has_entries = (count > 0u);
                for (size_t i = 0; i < count; ++i) {
                    uintptr_t fp_proj_cb = 0;
                    if (mem::safe_read(params_begin + i * engine::offsets::kMrcParamsEntrySize +
                                           engine::offsets::kMrcParamsFpProjOffset,
                                       &fp_proj_cb, sizeof(fp_proj_cb))) {
                        if (fp_proj_cb != 0u) {
                            has_non_null_fp_proj = true;
                        } else {
                            has_null_fp_proj = true;
                        }
                    }
                }
            }
        }

        act = decide_mrc_fp_cache_action(
            vr_active, true, orig_fov, has_entries, has_non_null_fp_proj, has_null_fp_proj);

        if (act.invalidate_cache) {
            // Bit 0x10 tells ModelRenderCache::draw (0x140F57D1A) to safely destroy & rebuild both
            // ViewState (+0x8D0) and fpProjParams (+0x1080) caches on this frame.
            *mrc_flags_ptr |= engine::offsets::kMrcDirtyCacheFlag;
            g_fp_cache_invalidations.fetch_add(1, std::memory_order_relaxed);
            if (!g_logged_mrc_cache_inv.exchange(true, std::memory_order_relaxed)) {
                log::write("camera_hook: invalidated cached 1P ModelRenderCache ViewState (vr=%d orig_fov=%.3f non_null=%d null=%d)",
                           vr_active ? 1 : 0, orig_fov,
                           has_non_null_fp_proj ? 1 : 0, has_null_fp_proj ? 1 : 0);
            }
        }
    }

    // Snapshot the world-space weapon mesh delta published by WorldRenderModule::setupViews:
    // either the 1P trooper weapon delta (is_fp != 0) or the exact pointer-matched 3P Hero
    // weapon delta (is_hero_3p_weapon == true).
    FpMeshDeltaState fp_mesh{};
    float dbg_anchor_fwd[3]{};
    float dbg_anchor_up[3]{};
    float dbg_anchor_right_h[3] = {1.0f, 0.0f, 0.0f};
    float dbg_anchor_back_h[3] = {0.0f, 0.0f, 1.0f};
    float dbg_head_shift_w[3]{};
    float dbg_target_pos[3]{};
    float dbg_orig_wpn_pos[3]{};
    float dbg_aabb_size[3]{};
    uint32_t dbg_pivot_src = 0u;
    uint32_t dbg_lod_parts = 0u;
    uint32_t dbg_lod_b0 = 0xFFFFu;
    bool dbg_fist_align = false;
    bool dbg_has_vr_hand_rows = false;
    bool dbg_left_handed = false;
    float dbg_vr_hand_rows[9]{};
    float dbg_fist_thumb_dot = 0.0f;
    if (is_hero_3p_weapon) {
        if (vr_active && g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) &&
            (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
            Hero3pMeshDeltaState hst{};
            {
                std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
                hst = g_hero_3p_mesh_state;
            }
            if (hst.active) {
                fp_mesh.active = true;
                if (is_hero_saber_catchup) {
                    std::memcpy(fp_mesh.world_delta, catchup_world_delta, sizeof(fp_mesh.world_delta));
                    std::memcpy(fp_mesh.prev_world_delta, catchup_world_delta, sizeof(fp_mesh.prev_world_delta));
                } else {
                    std::memcpy(fp_mesh.world_delta, hst.world_delta, sizeof(fp_mesh.world_delta));
                    std::memcpy(fp_mesh.prev_world_delta, hst.prev_world_delta, sizeof(fp_mesh.prev_world_delta));
                }
                std::memcpy(fp_mesh.anchor_base_pos, hst.anchor_base_pos, sizeof(fp_mesh.anchor_base_pos));
                std::memcpy(dbg_anchor_fwd, hst.anchor_fwd, sizeof(dbg_anchor_fwd));
                std::memcpy(dbg_anchor_up, hst.anchor_up, sizeof(dbg_anchor_up));
                std::memcpy(dbg_anchor_right_h, hst.anchor_right_h, sizeof(dbg_anchor_right_h));
                std::memcpy(dbg_anchor_back_h, hst.anchor_back_h, sizeof(dbg_anchor_back_h));
                std::memcpy(dbg_head_shift_w, hst.head_shift_world, sizeof(dbg_head_shift_w));
                std::memcpy(dbg_target_pos, hst.target_hand_pos, sizeof(dbg_target_pos));
                std::memcpy(dbg_orig_wpn_pos, hst.orig_weapon_pos, sizeof(dbg_orig_wpn_pos));
                std::memcpy(dbg_aabb_size, hst.aabb_size, sizeof(dbg_aabb_size));
                dbg_pivot_src = hst.wpn_pivot_src;
                dbg_lod_parts = hst.lod_part_cnt;
                dbg_lod_b0 = hst.lod_first_bone;
                dbg_fist_align = hst.fist_align_active;
                dbg_has_vr_hand_rows = hst.has_vr_hand_rows;
                dbg_left_handed = hst.left_handed;
                std::memcpy(dbg_vr_hand_rows, hst.vr_hand_rows, sizeof(dbg_vr_hand_rows));
                dbg_fist_thumb_dot = hst.fist_thumb_up_dot;
            }
        }
    } else if (vr_active && g_fp_mesh_active_atomic.load(std::memory_order_acquire) &&
               (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        fp_mesh = g_fp_mesh_state;
    }

    constexpr size_t kMaxMeshEntries = 64u;
    struct SavedMeshState {
        uintptr_t entry_addr = 0;
        uintptr_t mesh_addr = 0;
        uint32_t mesh_type = 0;
        uint32_t bone_count = 0;
        uint8_t bones_are_local = 0;
        bool saved_transforms = false;
        bool swapped_origin_ptr = false;
        bool swapped_bones_ptr = false;
        float orig_cur_tf[16]{};
        float orig_prev_tf[16]{};
        uintptr_t orig_bone_origin_ptr = 0;
        uintptr_t orig_bones_ptr = 0;
        alignas(16) float temp_origin[4]{};
    };

    std::array<SavedMeshState, kMaxMeshEntries> saved_meshes{};
    size_t saved_mesh_count = 0u;
    bool saved_sphere = false;
    float orig_sphere[4]{};
    float new_sphere[4]{};
    const uintptr_t sphere_addr = static_cast<uintptr_t>(
        static_cast<intptr_t>(mrc) + engine::offsets::kMrcBoundingSphereOffset);
    uintptr_t hero_body_entry = 0;
    uintptr_t hero_body_mm = 0;
    uint32_t hero_body_bone_count = 0u;
    uintptr_t hero_body_orig_bones = 0;
    uintptr_t hero_body_orig_origin = 0;
    uint8_t hero_body_bones_local = 0u;
    bool hero_arm_reveal_ready = false;
    bool hero_body_hide_only = false;
    bool hero_arm_ik_used = false;
    math::HeroTwoBoneIkDebug hero_arm_ik_dbg{};
    HeroArmSkeletonState hero_arm_st{};
    std::array<HeroBoneOverrideItem, kMaxHeroBoneOverrides> pending_bone_overrides{};
    size_t pending_bone_override_cnt = 0u;
    uintptr_t hero_arm_view_descs_base = 0;
    uintptr_t hero_arm_view_descs_end = 0;
    bool hero_arm_first_view_is_main = true;
    uint64_t hero_main_eye_view_bits = 0ull;

    thread_local std::vector<float> tl_bone_scratch;
    thread_local std::vector<float> tl_src_bone_buf;
    thread_local std::vector<float> tl_src_body_bone_buf;

    // Frostbite sets isFirstPerson (model+0x2CC) independently of weaponFov (model+0x2C8,
    // 0x140E7CC2D..0x140E7CC5C). Non-weapon 1P meshes such as the player's 1P lower body/legs
    // carry weaponFov == -1.0f; only real 1P weapon/arm viewmodels carry weaponFov >= 0.0002f.
    // Exact pointer-matched local 3P Hero weapons bypass the 1P weaponFov check.
    const bool apply_6dof_mesh = is_hero_3p_weapon
        ? fp_mesh.active
        : should_apply_1p_weapon_mesh_6dof(fp_mesh.active, is_fp, orig_fov);
    if (!is_hero_3p_weapon && fp_mesh.active && !apply_6dof_mesh) {
        g_fp_non_weapon_skipped.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_mrc_non_wpn_skip.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: skipped 6DOF shift on non-weapon 1P mesh (orig_fov=%.3f rad < %.4f; prevents lower-body separation)",
                       orig_fov, engine::offsets::kMrcMinWeaponFovRad);
        }
    }

    if (apply_6dof_mesh) {
        if (mem::safe_read(sphere_addr, orig_sphere, sizeof(orig_sphere)) &&
            std::isfinite(orig_sphere[0]) && std::isfinite(orig_sphere[1]) &&
            std::isfinite(orig_sphere[2]) && std::isfinite(orig_sphere[3])) {
            const float dx = orig_sphere[0] - fp_mesh.anchor_base_pos[0];
            const float dy = orig_sphere[1] - fp_mesh.anchor_base_pos[1];
            const float dz = orig_sphere[2] - fp_mesh.anchor_base_pos[2];
            const float dist_sq = dx * dx + dy * dy + dz * dz;
            const float max_dist_sq = is_hero_3p_weapon ? 16.0f : 9.0f;
            uintptr_t entries_begin = 0;
            uintptr_t entries_end = 0;
            if ((is_hero_saber_catchup || dist_sq <= max_dist_sq) &&
                mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &entries_begin, sizeof(entries_begin)) &&
                mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &entries_end, sizeof(entries_end)) &&
                is_user_ptr(entries_begin) && entries_end > entries_begin) {
                const size_t bytes = static_cast<size_t>(entries_end - entries_begin);
                const size_t count = bytes / engine::offsets::kMrcEntrySize;
                if ((bytes % engine::offsets::kMrcEntrySize) == 0u && count > 0u && count <= kMaxMeshEntries) {
                    // One-shot diagnostic if local Hero's root body MRC gains additional child entries
                    // (e.g. an ignited lightsaber MeshModel attached inside the character CompositeModel).
                    if (hero_3p_body_only_match && count > 1u) {
                        const uint32_t sig = static_cast<uint32_t>((mrc & 0xFFFFFFu) ^ (count << 24u));
                        uint32_t prev_sig = g_logged_local_char_entries_sig.load(std::memory_order_relaxed);
                        if (prev_sig != sig &&
                            g_logged_local_char_entries_sig.compare_exchange_strong(prev_sig, sig, std::memory_order_relaxed)) {
                            std::string ediag;
                            for (size_t di = 0; di < count && di < 8u; ++di) {
                                uintptr_t dmm = 0;
                                if (!mem::safe_read(entries_begin + di * engine::offsets::kMrcEntrySize +
                                                        engine::offsets::kMrcEntryMeshModelOffset,
                                                    &dmm, sizeof(dmm)) || !is_user_ptr(dmm)) {
                                    continue;
                                }
                                uint32_t dt = 0u, db = 0u;
                                mem::safe_read(dmm + engine::offsets::kMeshModelTypeOffset, &dt, sizeof(dt));
                                if (dt == 1u) mem::safe_read(dmm + engine::offsets::kMeshModelBoneCountOffset, &db, sizeof(db));
                                char dname[64]{};
                                uintptr_t darr = 0;
                                uint32_t dcnt = 0u;
                                if (mem::safe_read(dmm + engine::offsets::kMeshModelInstancesPtrOffset, &darr, sizeof(darr)) &&
                                    is_user_ptr(darr) && mem::safe_read(darr - 4ull, &dcnt, sizeof(dcnt)) &&
                                    dcnt > 0u && dcnt <= 32u) {
                                    uintptr_t di0 = 0;
                                    if (mem::safe_read(darr, &di0, sizeof(di0)) && is_user_ptr(di0)) {
                                        read_mesh_instance_asset_name(di0, dname, sizeof(dname));
                                    }
                                }
                                char seg[112]{};
                                std::snprintf(seg, sizeof(seg), "%s%zu(t%u/b%u/i%u:'%s')",
                                              ediag.empty() ? "" : " ", di, dt, db, dcnt,
                                              dname[0] ? dname : "?");
                                ediag += seg;
                            }
                            log::write("camera_hook: 3P Hero local_char_mrc multi-entry detected: mrc=0x%llX count=%zu [%s]",
                                       static_cast<unsigned long long>(mrc), count, ediag.c_str());
                        }
                    }
                    // Pass 1: validate entries & tally world-space skinned bones so tl_bone_scratch never reallocates.
                    size_t total_world_bones = 0u;
                    for (size_t i = 0; i < count; ++i) {
                        const uintptr_t entry_addr = entries_begin + i * engine::offsets::kMrcEntrySize;
                        uintptr_t mesh_addr = 0;
                        if (!mem::safe_read(entry_addr + engine::offsets::kMrcEntryMeshModelOffset,
                                            &mesh_addr, sizeof(mesh_addr)) ||
                            !is_user_ptr(mesh_addr)) {
                            continue;
                        }
                        auto& st = saved_meshes[saved_mesh_count];
                        st = SavedMeshState{};
                        st.entry_addr = entry_addr;
                        st.mesh_addr = mesh_addr;
                        if (!mem::safe_read(mesh_addr + engine::offsets::kMeshModelTypeOffset,
                                            &st.mesh_type, sizeof(st.mesh_type)) ||
                            !mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset,
                                            st.orig_cur_tf, sizeof(st.orig_cur_tf)) ||
                            !mem::safe_read(mesh_addr + engine::offsets::kMeshModelPrevTransformOffset,
                                            st.orig_prev_tf, sizeof(st.orig_prev_tf))) {
                            continue;
                        }
                        st.saved_transforms = true;
                        if (st.mesh_type == 1u) {
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset,
                                           &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBonesAreLocalOffset,
                                           &st.bones_are_local, sizeof(st.bones_are_local));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset,
                                           &st.orig_bones_ptr, sizeof(st.orig_bones_ptr));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneCountOffset,
                                           &st.bone_count, sizeof(st.bone_count));
                        }
                        const bool is_weapon_entry = !is_hero_3p_weapon ||
                            should_transform_hero_3p_mesh_entry(mrc, mesh_addr, count, st.mesh_type, st.bone_count,
                                                                hero_3p_match_all, hero_3p_filters.data(),
                                                                hero_3p_filter_cnt);
                        if (!is_weapon_entry) {
                            if (is_hero_3p_weapon && (count > 1u || hero_3p_body_only_match) &&
                                st.mesh_type == 1u && st.bones_are_local == 0u &&
                                st.bone_count >= 32u && st.bone_count <= kMaxHeroBodyBones &&
                                is_user_ptr(st.orig_bones_ptr)) {
                                const bool is_root_mm = (mrc >= engine::offsets::kRenderEntityToMrcOffset) &&
                                                        (mesh_addr == (mrc - engine::offsets::kRenderEntityToMrcOffset));
                                const bool cur_is_root = (hero_body_mm != 0 &&
                                                          mrc >= engine::offsets::kRenderEntityToMrcOffset &&
                                                          hero_body_mm == (mrc - engine::offsets::kRenderEntityToMrcOffset));
                                if (hero_body_entry == 0 ||
                                    (is_root_mm && !cur_is_root) ||
                                    (is_root_mm == cur_is_root && st.bone_count > hero_body_bone_count)) {
                                    hero_body_entry = entry_addr;
                                    hero_body_mm = mesh_addr;
                                    hero_body_bone_count = st.bone_count;
                                    hero_body_orig_bones = st.orig_bones_ptr;
                                    hero_body_orig_origin = st.orig_bone_origin_ptr;
                                    hero_body_bones_local = st.bones_are_local;
                                }
                            }
                            continue;
                        }
                        if (st.mesh_type == 1u && st.bones_are_local == 0u && is_user_ptr(st.orig_bones_ptr) &&
                            st.bone_count > 0u && st.bone_count <= kMaxHeroBodyBones) {
                            total_world_bones += st.bone_count;
                        }
                        ++saved_mesh_count;
                    }

                    if (saved_mesh_count > 0u || (is_hero_3p_weapon && hero_body_mm != 0)) {
                        if (total_world_bones > 0u) {
                            tl_bone_scratch.resize(total_world_bones * 12u);
                        }
                        const bool can_per_view_bones =
                            is_hero_3p_weapon && g_orig_mrc_upload_bones != nullptr &&
                            engine::symbols().skinning_buffer_mgr_ptr != 0;
                        size_t bone_cursor = 0u;
                        for (size_t i = 0; i < saved_mesh_count; ++i) {
                            auto& st = saved_meshes[i];
                            const bool use_per_view_wpn_bones =
                                can_per_view_bones && st.mesh_type == 1u && st.bones_are_local == 0u &&
                                is_user_ptr(st.orig_bones_ptr) && st.bone_count > 0u &&
                                st.bone_count <= kMaxHeroBodyBones &&
                                (bone_cursor + st.bone_count) * 12u <= tl_bone_scratch.size() &&
                                pending_bone_override_cnt < pending_bone_overrides.size();
                            if (use_per_view_wpn_bones) {
                                // Transform skinned 3P weapon bones ONLY for Main Eye Views (via detour_mrc_upload_bones)
                                // with exact boneOrigin compensation while leaving CurTransform & boneOriginPtr untouched,
                                // so Shadow Cascades keep the weapon shadow locked in the Hero's 3P hand shadow.
                                float orig_org[4]{};
                                const float* org_opt = nullptr;
                                if (is_user_ptr(st.orig_bone_origin_ptr) &&
                                    mem::safe_read(st.orig_bone_origin_ptr, orig_org, sizeof(orig_org)) &&
                                    std::isfinite(orig_org[0]) && std::isfinite(orig_org[1]) &&
                                    std::isfinite(orig_org[2])) {
                                    org_opt = orig_org;
                                }
                                tl_src_bone_buf.resize(static_cast<size_t>(st.bone_count) * 12u);
                                if (!mem::safe_read(st.orig_bones_ptr, tl_src_bone_buf.data(),
                                                    static_cast<size_t>(st.bone_count) * 48ull)) {
                                    st.saved_transforms = false;
                                    continue;
                                }
                                const float* src_bones = tl_src_bone_buf.data();
                                float* dst_bones = tl_bone_scratch.data() + bone_cursor * 12u;
                                const float ox = org_opt ? org_opt[0] : 0.0f;
                                const float oy = org_opt ? org_opt[1] : 0.0f;
                                const float oz = org_opt ? org_opt[2] : 0.0f;
                                const float rx = fp_mesh.world_delta[0], ry = fp_mesh.world_delta[1], rz = fp_mesh.world_delta[2];
                                const float ux = fp_mesh.world_delta[4], uy = fp_mesh.world_delta[5], uz = fp_mesh.world_delta[6];
                                const float fx = fp_mesh.world_delta[8], fy = fp_mesh.world_delta[9], fz = fp_mesh.world_delta[10];
                                const float tx = fp_mesh.world_delta[12], ty = fp_mesh.world_delta[13], tz = fp_mesh.world_delta[14];
                                for (uint32_t b = 0; b < st.bone_count; ++b) {
                                    const float* sb = src_bones + b * 12u;
                                    float* db = dst_bones + b * 12u;
                                    for (int col = 0; col < 3; ++col) {
                                        const float bx = sb[0 + col];
                                        const float by = sb[4 + col];
                                        const float bz = sb[8 + col];
                                        db[0 + col] = bx * rx + by * ux + bz * fx;
                                        db[4 + col] = bx * ry + by * uy + bz * fy;
                                        db[8 + col] = bx * rz + by * uz + bz * fz;
                                    }
                                    const float wx = sb[3] + ox;
                                    const float wy = sb[7] + oy;
                                    const float wz = sb[11] + oz;
                                    db[3]  = wx * rx + wy * ux + wz * fx + tx - ox;
                                    db[7]  = wx * ry + wy * uy + wz * fy + ty - oy;
                                    db[11] = wx * rz + wy * uz + wz * fz + tz - oz;
                                }
                                pending_bone_overrides[pending_bone_override_cnt++] =
                                    {st.entry_addr, st.mesh_addr, dst_bones, st.bone_count, false, 0u};
                                bone_cursor += st.bone_count;
                                st.saved_transforms = false;
                                continue;
                            }

                            float new_cur[16]{};
                            float new_prev[16]{};
                            math::transform_frostbite_linear_transform(st.orig_cur_tf, fp_mesh.world_delta, new_cur);
                            math::transform_frostbite_linear_transform(st.orig_prev_tf, fp_mesh.prev_world_delta, new_prev);
                            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelCurTransformOffset),
                                        new_cur, sizeof(new_cur));
                            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelPrevTransformOffset),
                                        new_prev, sizeof(new_prev));

                            if (st.mesh_type == 1u) {
                                const bool has_origin_ptr = is_user_ptr(st.orig_bone_origin_ptr);
                                if (has_origin_ptr) {
                                    float orig_org[4]{};
                                    if (mem::safe_read(st.orig_bone_origin_ptr, orig_org, sizeof(orig_org)) &&
                                        std::isfinite(orig_org[0]) && std::isfinite(orig_org[1]) && std::isfinite(orig_org[2])) {
                                        math::transform_frostbite_point3(orig_org, fp_mesh.world_delta, st.temp_origin);
                                        st.temp_origin[3] = orig_org[3];
                                        const uintptr_t tmp_ptr = reinterpret_cast<uintptr_t>(st.temp_origin);
                                        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset),
                                                    &tmp_ptr, sizeof(tmp_ptr));
                                        st.swapped_origin_ptr = true;
                                    }
                                }
                                if (st.bones_are_local == 0u && is_user_ptr(st.orig_bones_ptr) &&
                                    st.bone_count > 0u && st.bone_count <= kMaxHeroBodyBones &&
                                    (bone_cursor + st.bone_count) * 12u <= tl_bone_scratch.size()) {
                                    tl_src_bone_buf.resize(static_cast<size_t>(st.bone_count) * 12u);
                                    if (mem::safe_read(st.orig_bones_ptr, tl_src_bone_buf.data(),
                                                       static_cast<size_t>(st.bone_count) * 48ull)) {
                                        const float* src_bones = tl_src_bone_buf.data();
                                        float* dst_bones = tl_bone_scratch.data() + bone_cursor * 12u;
                                        const bool add_trans = !st.swapped_origin_ptr;
                                        for (uint32_t b = 0; b < st.bone_count; ++b) {
                                            math::transform_frostbite_bone_3x4(
                                                src_bones + b * 12u, fp_mesh.world_delta, add_trans, dst_bones + b * 12u);
                                        }
                                        const uintptr_t tmp_bones_ptr = reinterpret_cast<uintptr_t>(dst_bones);
                                        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset),
                                                    &tmp_bones_ptr, sizeof(tmp_bones_ptr));
                                        st.swapped_bones_ptr = true;
                                        bone_cursor += st.bone_count;
                                    }
                                }
                            }

                            auto* ef = reinterpret_cast<uint8_t*>(st.entry_addr + engine::offsets::kMrcEntryFlagsOffset);
                            *ef |= engine::offsets::kMrcEntryDirtyTransformFlag;
                        }

                        if (is_hero_3p_weapon && (saved_mesh_count < count || hero_body_mm != 0)) {
                            // Shared character+weapon ModelRenderCache (or body-only melee/lightsaber
                            // Hero MRC): keep original center and expand radius to enclose both the
                            // character body and the lifted 6DOF hand/weapon.
                            const float sdx = dbg_target_pos[0] - orig_sphere[0];
                            const float sdy = dbg_target_pos[1] - orig_sphere[1];
                            const float sdz = dbg_target_pos[2] - orig_sphere[2];
                            const float dist_to_hand = std::sqrt(sdx * sdx + sdy * sdy + sdz * sdz);
                            new_sphere[0] = orig_sphere[0];
                            new_sphere[1] = orig_sphere[1];
                            new_sphere[2] = orig_sphere[2];
                            new_sphere[3] = std::max(orig_sphere[3], dist_to_hand + 1.20f);

                            // Prepare per-view arm-only 6DOF skinning matrices for the Hero's 3P character body
                            // so the real forearm + hand + fingers grip the 6DOF weapon in Main Eye Views
                            // while Head/Hair/Torso/Legs stay hidden and Shadow Cascades keep full-body shadows.
                            if (hero_body_entry != 0 && hero_body_mm != 0 && can_per_view_bones &&
                                pending_bone_override_cnt < pending_bone_overrides.size()) {
                                float body_org[4]{};
                                const float* body_org_opt = nullptr;
                                if (is_user_ptr(hero_body_orig_origin) &&
                                    mem::safe_read(hero_body_orig_origin, body_org, sizeof(body_org)) &&
                                    std::isfinite(body_org[0]) && std::isfinite(body_org[1]) &&
                                    std::isfinite(body_org[2])) {
                                    body_org_opt = body_org;
                                }
                                if (ensure_hero_arm_skeleton_cached(
                                        mrc, hero_body_mm, hero_body_bone_count, hero_body_orig_bones,
                                        body_org_opt, dbg_orig_wpn_pos, hero_arm_st)) {
                                    if (dbg_left_handed && !hero_arm_st.use_left_arm) {
                                        // Left-handed mode with a right-handed 3P Hero rig: hide the right
                                        // Hero arm instead of stretching it across the chest to the left hand
                                        // while still masking Head/Hair/Cape cleanly out of Main Eye Views.
                                        hero_body_hide_only = true;
                                    } else {
                                        tl_src_body_bone_buf.resize(static_cast<size_t>(hero_body_bone_count) * 12u);
                                        float elbow_world_orig[3]{};
                                        if (mem::safe_read(hero_body_orig_bones, tl_src_body_bone_buf.data(),
                                                           static_cast<size_t>(hero_body_bone_count) * 48ull) &&
                                            math::transform_point_by_frostbite_bone_3x4(
                                                hero_arm_st.elbow_bind_pos,
                                                tl_src_body_bone_buf.data() + static_cast<size_t>(hero_arm_st.forearm_idx) * 12u,
                                                body_org_opt, elbow_world_orig)) {
                                            tl_hero_arm_bone_scratch.resize(static_cast<size_t>(hero_body_bone_count) * 12u);
                                            const float* src_body_bones = tl_src_body_bone_buf.data();
                                            bool built_arm = false;
                                            if (hero_arm_st.has_upper_arm &&
                                                hero_arm_st.upper_arm_idx < hero_body_bone_count &&
                                                hero_arm_st.hand_idx < hero_body_bone_count) {
                                                float shoulder_world_orig[3]{};
                                                float hand_world_orig[3]{};
                                                if (math::transform_point_by_frostbite_bone_3x4(
                                                        hero_arm_st.shoulder_bind_pos,
                                                        src_body_bones + static_cast<size_t>(hero_arm_st.upper_arm_idx) * 12u,
                                                        body_org_opt, shoulder_world_orig) &&
                                                    math::transform_point_by_frostbite_bone_3x4(
                                                        hero_arm_st.hand_bind_pos,
                                                        src_body_bones + static_cast<size_t>(hero_arm_st.hand_idx) * 12u,
                                                        body_org_opt, hand_world_orig)) {
                                                    const float eye_world[3] = {
                                                        fp_mesh.anchor_base_pos[0] + dbg_head_shift_w[0],
                                                        fp_mesh.anchor_base_pos[1] + dbg_head_shift_w[1],
                                                        fp_mesh.anchor_base_pos[2] + dbg_head_shift_w[2],
                                                    };
                                                    float shoulder_vr[3]{};
                                                    math::compute_hero_shoulder_anchor_vr(
                                                        shoulder_world_orig, eye_world,
                                                        dbg_anchor_right_h, dbg_anchor_back_h, dbg_head_shift_w,
                                                        hero_arm_st.upper_arm_len, hero_arm_st.use_left_arm,
                                                        shoulder_vr);
                                                    const float side_sign = hero_arm_st.use_left_arm ? -1.0f : 1.0f;
                                                    const float pole_hint[3] = {
                                                        0.18f * side_sign * dbg_anchor_right_h[0] + 0.30f * dbg_anchor_back_h[0],
                                                        -0.94f,
                                                        0.18f * side_sign * dbg_anchor_right_h[2] + 0.30f * dbg_anchor_back_h[2],
                                                    };
                                                    float arm_world_delta[16]{};
                                                    std::memcpy(arm_world_delta, fp_mesh.world_delta, sizeof(arm_world_delta));
                                                    if (dbg_fist_align && dbg_has_vr_hand_rows) {
                                                        auto read_body_joint = [&](uint32_t b, const float bp[3], float out_w[3]) -> const float* {
                                                            if (b >= hero_body_bone_count) return nullptr;
                                                            return math::transform_point_by_frostbite_bone_3x4(
                                                                bp, src_body_bones + static_cast<size_t>(b) * 12u,
                                                                body_org_opt, out_w) ? out_w : nullptr;
                                                        };
                                                        float wi[3]{}, wm[3]{}, wp[3]{}, wt[3]{}, live_basis[9]{}, live_wd[16]{};
                                                        if (math::compute_hero_hand_fist_basis(
                                                                hand_world_orig, elbow_world_orig,
                                                                read_body_joint(hero_arm_st.hand_index_idx,  hero_arm_st.index_bind_pos,  wi),
                                                                read_body_joint(hero_arm_st.hand_middle_idx, hero_arm_st.middle_bind_pos, wm),
                                                                read_body_joint(hero_arm_st.hand_pinky_idx,  hero_arm_st.pinky_bind_pos,  wp),
                                                                read_body_joint(hero_arm_st.hand_thumb_idx,  hero_arm_st.thumb_bind_pos,  wt),
                                                                live_basis) &&
                                                            math::compose_rigid_delta_from_bases(
                                                                hand_world_orig, live_basis, dbg_target_pos, dbg_vr_hand_rows, live_wd)) {
                                                            std::memcpy(arm_world_delta, live_wd, sizeof(arm_world_delta));
                                                        }
                                                    }
                                                    built_arm = math::build_hero_two_bone_ik_arm_skinning_matrices(
                                                        src_body_bones, hero_body_bone_count, hero_arm_st.keep_mask.data(),
                                                        arm_world_delta,
                                                        shoulder_world_orig, elbow_world_orig, hand_world_orig,
                                                        shoulder_vr, pole_hint, body_org_opt,
                                                        tl_hero_arm_bone_scratch.data(), &hero_arm_ik_dbg);
                                                    hero_arm_ik_used = built_arm;
                                                }
                                            }
                                            if (!built_arm) {
                                                built_arm = math::build_hero_arm_only_skinning_matrices(
                                                    src_body_bones, hero_body_bone_count, hero_arm_st.keep_mask.data(),
                                                    fp_mesh.world_delta, elbow_world_orig, body_org_opt,
                                                    tl_hero_arm_bone_scratch.data());
                                            }
                                            if (built_arm) {
                                                pending_bone_overrides[pending_bone_override_cnt++] =
                                                    {hero_body_entry, hero_body_mm, tl_hero_arm_bone_scratch.data(),
                                                     hero_body_bone_count, true, 0u};
                                                hero_arm_reveal_ready = true;
                                            }
                                        }
                                    }
                                }
                            }
                        } else {
                            math::transform_frostbite_point3(orig_sphere, fp_mesh.world_delta, new_sphere);
                            new_sphere[3] = std::max(orig_sphere[3], orig_sphere[3] + 0.60f);
                        }
                        if (pending_bone_override_cnt > 0u || hero_body_hide_only) {
                            uint64_t mask_a = 0u, mask_b = 0u;
                            uintptr_t starts_ptr = 0, ends_ptr = 0, descs_base = 0;
                            if (is_user_ptr(draw_ctx) &&
                                mem::safe_read(draw_ctx + engine::offsets::kMrcDrawCtxMaskAOffset, &mask_a, sizeof(mask_a)) &&
                                mem::safe_read(draw_ctx + engine::offsets::kMrcDrawCtxMaskBOffset, &mask_b, sizeof(mask_b)) &&
                                mem::safe_read(draw_ctx + engine::offsets::kMrcDrawCtxViewStartsOffset, &starts_ptr, sizeof(starts_ptr)) &&
                                mem::safe_read(draw_ctx + engine::offsets::kMrcDrawCtxViewEndsOffset, &ends_ptr, sizeof(ends_ptr)) &&
                                mem::safe_read(draw_ctx + engine::offsets::kMrcDrawCtxViewDescsOffset, &descs_base, sizeof(descs_base)) &&
                                is_user_ptr(starts_ptr) && is_user_ptr(ends_ptr) && is_user_ptr(descs_base)) {
                                const uint64_t vm = mask_a | mask_b;
                                uint16_t max_end = 0u;
                                bool have_first = false;
                                for (uint32_t bit = 0; bit < 64u; ++bit) {
                                    if (((vm >> bit) & 1ull) == 0ull) continue;
                                    uint16_t vst = 0u, ven = 0u;
                                    if (!mem::safe_read(starts_ptr + static_cast<uintptr_t>(bit) * 2ull, &vst, sizeof(vst)) ||
                                        !mem::safe_read(ends_ptr + static_cast<uintptr_t>(bit) * 2ull, &ven, sizeof(ven)) ||
                                        ven <= vst || ven > 256u) {
                                        continue;
                                    }
                                    if (ven > max_end) max_end = ven;
                                    uint16_t raw_key = 0u;
                                    if (mem::safe_read(descs_base + static_cast<uintptr_t>(vst) * engine::offsets::kMrcViewDescSize,
                                                       &raw_key, sizeof(raw_key))) {
                                        const bool is_main_bit = ((raw_key & 0x1Fu) == 0u);
                                        if (is_main_bit) {
                                            hero_main_eye_view_bits |= (1ull << bit);
                                        }
                                        if (!have_first) {
                                            hero_arm_first_view_is_main = is_main_bit;
                                            have_first = true;
                                        }
                                    }
                                }
                                if (max_end > 0u) {
                                    hero_arm_view_descs_base = descs_base;
                                    hero_arm_view_descs_end =
                                        descs_base + static_cast<uintptr_t>(max_end) * engine::offsets::kMrcViewDescSize;
                                }
                            }
                        }
                        std::memcpy(reinterpret_cast<void*>(sphere_addr), new_sphere, sizeof(new_sphere));
                        saved_sphere = true;
                        if (is_hero_3p_weapon) {
                            g_hero_3p_weapon_mesh_hits.fetch_add(1, std::memory_order_relaxed);
                            if (!is_hero_saber_catchup) {
                                g_hero_3p_mesh_restore_countdown.store(8u, std::memory_order_relaxed);
                            }
                            if (!is_hero_saber_catchup &&
                                !g_logged_hero_3p_wpn_draw_once.exchange(true, std::memory_order_relaxed)) {
                                const SavedMeshState empty_mesh{};
                                const auto& s0 = (saved_mesh_count > 0u) ? saved_meshes[0] : empty_mesh;
                                uint16_t cull_h = 0xFFFFu;
                                mem::safe_read(static_cast<uintptr_t>(static_cast<intptr_t>(mrc) +
                                                                      engine::offsets::kMrcCullHandleOffset),
                                               &cull_h, sizeof(cull_h));
                                float new_wpn_p[3]{};
                                math::transform_frostbite_point3(dbg_orig_wpn_pos, fp_mesh.world_delta, new_wpn_p);
                                uint32_t mm_inst_cnt = 0u;
                                uintptr_t inst_arr = 0;
                                if (s0.mesh_addr != 0 &&
                                    mem::safe_read(s0.mesh_addr + engine::offsets::kMeshModelInstancesPtrOffset,
                                                   &inst_arr, sizeof(inst_arr)) &&
                                    is_user_ptr(inst_arr)) {
                                    mem::safe_read(inst_arr - 4ull, &mm_inst_cnt, sizeof(mm_inst_cnt));
                                }
                                const float dy_wpn_eye = dbg_orig_wpn_pos[1] - fp_mesh.anchor_base_pos[1];
                                const float dy_tgt_eye = dbg_target_pos[1] - fp_mesh.anchor_base_pos[1];
                                const float dfwd_tgt = (dbg_target_pos[0] - fp_mesh.anchor_base_pos[0]) * dbg_anchor_fwd[0] +
                                                       (dbg_target_pos[1] - fp_mesh.anchor_base_pos[1]) * dbg_anchor_fwd[1] +
                                                       (dbg_target_pos[2] - fp_mesh.anchor_base_pos[2]) * dbg_anchor_fwd[2];
                                float sh_dy_eye = 0.0f;
                                float sh_fwd = 0.0f;
                                float hand_dy_eye = 0.0f;
                                float hand_fwd = 0.0f;
                                float elbow_dy_eye = 0.0f;
                                float elbow_fwd = 0.0f;
                                if (hero_arm_ik_used) {
                                    const float eye_w[3] = {
                                        fp_mesh.anchor_base_pos[0] + dbg_head_shift_w[0],
                                        fp_mesh.anchor_base_pos[1] + dbg_head_shift_w[1],
                                        fp_mesh.anchor_base_pos[2] + dbg_head_shift_w[2],
                                    };
                                    auto rel_eye = [&](const float p[3], float& out_dy, float& out_fwd) {
                                        out_dy = p[1] - eye_w[1];
                                        out_fwd = (p[0] - eye_w[0]) * dbg_anchor_fwd[0] +
                                                  (p[1] - eye_w[1]) * dbg_anchor_fwd[1] +
                                                  (p[2] - eye_w[2]) * dbg_anchor_fwd[2];
                                    };
                                    rel_eye(hero_arm_ik_dbg.shoulder_eff, sh_dy_eye, sh_fwd);
                                    rel_eye(hero_arm_ik_dbg.elbow_ik, elbow_dy_eye, elbow_fwd);
                                    rel_eye(hero_arm_ik_dbg.hand_new, hand_dy_eye, hand_fwd);
                                } else if (hero_arm_reveal_ready && is_user_ptr(hero_body_orig_bones)) {
                                    float body_org_dbg[4]{};
                                    const float* borg_dbg = nullptr;
                                    if (is_user_ptr(hero_body_orig_origin) &&
                                        mem::safe_read(hero_body_orig_origin, body_org_dbg, sizeof(body_org_dbg))) {
                                        borg_dbg = body_org_dbg;
                                    }
                                    float b_f[12]{}, b_h[12]{}, w_e[3]{}, w_h[3]{}, n_e[3]{}, n_h[3]{};
                                    if (mem::safe_read(hero_body_orig_bones + static_cast<uintptr_t>(hero_arm_st.forearm_idx) * 48ull, b_f, sizeof(b_f)) &&
                                        mem::safe_read(hero_body_orig_bones + static_cast<uintptr_t>(hero_arm_st.hand_idx) * 48ull, b_h, sizeof(b_h)) &&
                                        math::transform_point_by_frostbite_bone_3x4(hero_arm_st.elbow_bind_pos, b_f, borg_dbg, w_e) &&
                                        math::transform_point_by_frostbite_bone_3x4(hero_arm_st.hand_bind_pos, b_h, borg_dbg, w_h)) {
                                        math::transform_frostbite_point3(w_e, fp_mesh.world_delta, n_e);
                                        math::transform_frostbite_point3(w_h, fp_mesh.world_delta, n_h);
                                        hand_dy_eye = n_h[1] - fp_mesh.anchor_base_pos[1];
                                        hand_fwd = (n_h[0] - fp_mesh.anchor_base_pos[0]) * dbg_anchor_fwd[0] +
                                                   (n_h[1] - fp_mesh.anchor_base_pos[1]) * dbg_anchor_fwd[1] +
                                                   (n_h[2] - fp_mesh.anchor_base_pos[2]) * dbg_anchor_fwd[2];
                                        elbow_dy_eye = n_e[1] - fp_mesh.anchor_base_pos[1];
                                        elbow_fwd = (n_e[0] - fp_mesh.anchor_base_pos[0]) * dbg_anchor_fwd[0] +
                                                    (n_e[1] - fp_mesh.anchor_base_pos[1]) * dbg_anchor_fwd[1] +
                                                    (n_e[2] - fp_mesh.anchor_base_pos[2]) * dbg_anchor_fwd[2];
                                    }
                                }
                                log::write("camera_hook: 3P Hero weapon 6DOF active: mrc=0x%llX mrcFlags=0x%02X entries=%zu/%zu e0(mm=0x%llX instCnt=%u type=%u bones=%u local=%u) body(mm=0x%llX bones=%u local=%u armReady=%d ik=%d ovr=%zu) pivSrc=%u(parts=%u b0=%u) fistAlign=%d(tUp=%+.2f) aabbSz=(%.2f,%.2f,%.2f) origWpn=(%.2f,%.2f,%.2f dyE=%+.2f) -> newWpn=(%.2f,%.2f,%.2f dyE=%+.2f fwd=%+.2f) armPose(sh dyE=%+.2f fwd=%+.2f | el dyE=%+.2f fwd=%+.2f | hand dyE=%+.2f fwd=%+.2f | sc=%.2f/%.2f wSwing=%.1fdeg) cullH=0x%04X",
                                           static_cast<unsigned long long>(mrc),
                                           static_cast<unsigned>(mrc_flags_before),
                                           saved_mesh_count, count,
                                           static_cast<unsigned long long>(s0.mesh_addr), mm_inst_cnt,
                                           s0.mesh_type, s0.bone_count, static_cast<unsigned>(s0.bones_are_local),
                                           static_cast<unsigned long long>(hero_body_mm), hero_body_bone_count,
                                           static_cast<unsigned>(hero_body_bones_local),
                                           hero_arm_reveal_ready ? 1 : 0, hero_arm_ik_used ? 1 : 0, pending_bone_override_cnt,
                                           dbg_pivot_src, dbg_lod_parts, dbg_lod_b0,
                                           dbg_fist_align ? 1 : 0, dbg_fist_thumb_dot,
                                           dbg_aabb_size[0], dbg_aabb_size[1], dbg_aabb_size[2],
                                           dbg_orig_wpn_pos[0], dbg_orig_wpn_pos[1], dbg_orig_wpn_pos[2], dy_wpn_eye,
                                           new_wpn_p[0], new_wpn_p[1], new_wpn_p[2], dy_tgt_eye, dfwd_tgt,
                                           sh_dy_eye, sh_fwd, elbow_dy_eye, elbow_fwd, hand_dy_eye, hand_fwd,
                                           hero_arm_ik_dbg.scale_upper, hero_arm_ik_dbg.scale_fore,
                                           hero_arm_ik_dbg.wrist_swing_deg,
                                           static_cast<unsigned>(cull_h));
                            }
                        } else {
                            g_fp_mesh_transforms.fetch_add(1, std::memory_order_relaxed);
                            g_fp_mesh_restore_countdown.store(8u, std::memory_order_relaxed);
                            if (!g_logged_mrc_mesh_6dof.exchange(true, std::memory_order_relaxed)) {
                                const auto& s0 = saved_meshes[0];
                                if (saved_mesh_count >= 2u) {
                                    const auto& s1 = saved_meshes[1];
                                    log::write("camera_hook: 1P mesh 6DOF active: entries=%zu e0(type=%u bones=%u local=%u orgPtr=%d) e1(type=%u bones=%u local=%u orgPtr=%d) sphere=(%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                                               saved_mesh_count,
                                               s0.mesh_type, s0.bone_count, static_cast<unsigned>(s0.bones_are_local), s0.swapped_origin_ptr ? 1 : 0,
                                               s1.mesh_type, s1.bone_count, static_cast<unsigned>(s1.bones_are_local), s1.swapped_origin_ptr ? 1 : 0,
                                               orig_sphere[0], orig_sphere[1], orig_sphere[2],
                                               new_sphere[0], new_sphere[1], new_sphere[2]);
                                } else {
                                    log::write("camera_hook: 1P mesh 6DOF active: entries=%zu type0=%u bones0=%u local0=%u orgPtr0=%d sphere=(%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                                               saved_mesh_count, s0.mesh_type, s0.bone_count,
                                               static_cast<unsigned>(s0.bones_are_local),
                                               s0.swapped_origin_ptr ? 1 : 0,
                                               orig_sphere[0], orig_sphere[1], orig_sphere[2],
                                               new_sphere[0], new_sphere[1], new_sphere[2]);
                                }
                            }
                        }
                    }
                }
            }
        }
    } else if (is_hero_3p_weapon && !fp_mesh.active &&
               (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
        uint32_t rem = g_hero_3p_mesh_restore_countdown.load(std::memory_order_relaxed);
        if (rem > 0u && g_hero_3p_mesh_restore_countdown.compare_exchange_weak(rem, rem - 1u, std::memory_order_relaxed)) {
            mark_mrc_entries_dirty(mrc);
            // Force updateViewFilter on Theater exit so excluded Hero body meshes (e.g. cape/head)
            // immediately rebuild subEntry->visibleViewsMask back to full visibility.
            *mrc_flags_ptr |= (engine::offsets::kMrcHasViewFilterFlag | engine::offsets::kMrcDirtyViewFilterFlag);
            if (rem == 1u && !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire)) {
                g_hero_3p_mrc_watch_active.store(false, std::memory_order_release);
            }
        }
    } else if (!is_hero_3p_weapon && !fp_mesh.active &&
               orig_fov >= engine::offsets::kMrcMinWeaponFovRad &&
               (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
        uint32_t rem = g_fp_mesh_restore_countdown.load(std::memory_order_relaxed);
        if (rem > 0u && g_fp_mesh_restore_countdown.compare_exchange_weak(rem, rem - 1u, std::memory_order_relaxed)) {
            mark_mrc_entries_dirty(mrc);
        }
    }

    if (act.suppress_weapon_fov) {
        // Temporarily zero weaponFov (<0.0002f at 0x140F5C84E) so rebuildViewState skips creating
        // the single-eye shared fpProjParams override CB. Both Root0 (Left Eye, ox=+0.2679) and
        // Root1 (Right Eye, ox=-0.2679) then render 1P weapons with each eye's own ViewConstants.
        *fov_ptr = 0.0f;
    }

    const bool arm_hero_unexclude =
        is_hero_3p_weapon && (saved_mesh_count > 0u || hero_arm_reveal_ready || hero_body_hide_only) &&
        g_orig_mrc_apply_view_filter != nullptr;
    HeroViewUnexcludeScope prev_unexclude{};
    HeroArmBoneUploadScope prev_arm_upload{};
    if (arm_hero_unexclude) {
        prev_unexclude = tl_hero_view_unexclude;
        tl_hero_view_unexclude = HeroViewUnexcludeScope{};
        tl_hero_view_unexclude.active = true;
        tl_hero_view_unexclude.mrc = mrc;
        tl_hero_view_unexclude.count = std::min(saved_mesh_count, tl_hero_view_unexclude.weapon_mms.size());
        for (size_t i = 0; i < tl_hero_view_unexclude.count; ++i) {
            tl_hero_view_unexclude.weapon_mms[i] = saved_meshes[i].mesh_addr;
        }
        if (hero_arm_reveal_ready) {
            tl_hero_view_unexclude.body_mm = hero_body_mm;
            tl_hero_view_unexclude.body_arm_inst_count =
                std::min(hero_arm_st.arm_inst_count, tl_hero_view_unexclude.body_arm_insts.size());
            for (size_t i = 0; i < tl_hero_view_unexclude.body_arm_inst_count; ++i) {
                tl_hero_view_unexclude.body_arm_insts[i] = hero_arm_st.arm_insts[i];
            }
            tl_hero_view_unexclude.main_eye_view_bits = hero_main_eye_view_bits;
        } else if (hero_body_hide_only && hero_body_mm != 0) {
            tl_hero_view_unexclude.body_mm = hero_body_mm;
            tl_hero_view_unexclude.body_arm_inst_count = 0u;
            tl_hero_view_unexclude.main_eye_view_bits = hero_main_eye_view_bits;
        }
        if ((hero_arm_reveal_ready || hero_body_hide_only) && hero_main_eye_view_bits != 0ull) {
            // Unconditionally trigger 0x140F54570 -> detour_mrc_apply_view_filter every VR frame
            // (even if Frostbite cleared kMrcHasViewFilterFlag during roomscale leaning) so excluded
            // Hero body meshes (Cape/Head/Hair/Helmet) always mask out Root0 + Root1.
            *mrc_flags_ptr |= (engine::offsets::kMrcHasViewFilterFlag | engine::offsets::kMrcDirtyViewFilterFlag);
        } else if ((*mrc_flags_ptr & engine::offsets::kMrcHasViewFilterFlag) != 0u) {
            // Force 0x140F54570 -> detour_mrc_apply_view_filter so weapon & arm sub_entry+0x150
            // never reuse a cached camera-culled mask from before Hero 1P weapon tracking.
            *mrc_flags_ptr |= engine::offsets::kMrcDirtyViewFilterFlag;
        }
    }
    const bool arm_per_view_bones = (pending_bone_override_cnt > 0u);
    if (arm_per_view_bones) {
        prev_arm_upload = tl_hero_arm_upload;
        tl_hero_arm_upload = HeroArmBoneUploadScope{};
        tl_hero_arm_upload.active = true;
        tl_hero_arm_upload.mrc = mrc;
        tl_hero_arm_upload.frame_gen = g_hero_3p_frame_gen.load(std::memory_order_acquire);
        tl_hero_arm_upload.view_descs_base = hero_arm_view_descs_base;
        tl_hero_arm_upload.view_descs_end = hero_arm_view_descs_end;
        tl_hero_arm_upload.first_view_is_main = hero_arm_first_view_is_main;
        tl_hero_arm_upload.item_count = pending_bone_override_cnt;
        for (size_t i = 0; i < pending_bone_override_cnt; ++i) {
            tl_hero_arm_upload.items[i] = pending_bone_overrides[i];
        }
    }

    g_orig_mrc_draw(mrc, draw_ctx);

    if (arm_per_view_bones) {
        tl_hero_arm_upload = prev_arm_upload;
    }
    if (arm_hero_unexclude) {
        tl_hero_view_unexclude = prev_unexclude;
    }

    if (act.suppress_weapon_fov) {
        *fov_ptr = orig_fov;
        g_fp_proj_fixes.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_mrc_fp_fix.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: 1P weapon per-eye stereo projection active via ModelRenderCache::draw (skipped shared single-eye fpProjParams, orig_fov=%.3f rad)",
                       orig_fov);
        }
    }

    // Restore original MeshModel CPU state & bounding sphere immediately after draw so game
    // simulation, next-frame animation, and Theater exit see untouched Frostbite memory.
    if (saved_sphere) {
        std::memcpy(reinterpret_cast<void*>(sphere_addr), orig_sphere, sizeof(orig_sphere));
    }
    for (size_t i = 0; i < saved_mesh_count; ++i) {
        const auto& st = saved_meshes[i];
        if (!st.saved_transforms) {
            continue;
        }
        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelCurTransformOffset),
                    st.orig_cur_tf, sizeof(st.orig_cur_tf));
        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelPrevTransformOffset),
                    st.orig_prev_tf, sizeof(st.orig_prev_tf));
        if (st.swapped_origin_ptr) {
            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset),
                        &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
            // Also ensure MeshModelEntry::cachedOriginPtr (+0x40) never retains a stack pointer.
            uintptr_t cached_ptr = 0;
            const uintptr_t tmp_ptr = reinterpret_cast<uintptr_t>(st.temp_origin);
            if (mem::safe_read(st.entry_addr + engine::offsets::kMrcEntryCachedOriginPtrOffset,
                               &cached_ptr, sizeof(cached_ptr)) &&
                cached_ptr == tmp_ptr) {
                std::memcpy(reinterpret_cast<void*>(st.entry_addr + engine::offsets::kMrcEntryCachedOriginPtrOffset),
                            &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
            }
        }
        if (st.swapped_bones_ptr) {
            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset),
                        &st.orig_bones_ptr, sizeof(st.orig_bones_ptr));
        }
    }
}

std::mutex g_trace_mutex;
std::array<uintptr_t, 16> g_recent_rvs{};
size_t g_recent_count = 0;
std::atomic<size_t> g_recent_count_atomic{0};
int g_last_eye = 0;
float g_last_pos[3]{};
float g_last_sx = 0.0f;
float g_last_sy = 0.0f;
float g_last_ox = 0.0f;
float g_last_oy = 0.0f;

struct CameraPatchEntry {
    float base_game_tf[16]{};
    float patched_out[16]{};
    xr::HeadAimTracking aim{};
    uint64_t timestamp_ms = 0;
    bool valid = false;
};

constexpr size_t kPatchRingSize = 16;

std::mutex g_patch_mutex;
bool g_has_patched = false;
uint64_t g_base_game_transform_ms = 0;
uintptr_t g_last_patched_rv = 0;
float g_base_game_transform[16]{};       // Raw unpatched game camera (for aim_hook switching)
float g_stabilized_base_transform[16]{}; // Comfort-stabilized base camera (for VR eyes & repeats)
float g_last_patched_out[16]{};
std::array<CameraPatchEntry, kPatchRingSize> g_patch_ring{};
size_t g_patch_ring_head = 0;
size_t g_patch_ring_count = 0;
math::VrCameraComfortStabilizer g_comfort_stabilizer{};
uint64_t g_last_comfort_tick_ms = 0;
bool g_prev_comfort_active = false;
std::atomic<bool> g_comfort_active_flag{false};
std::atomic<bool> g_comfort_aim_lock_active{false};
std::atomic<float> g_comfort_aim_lock_yaw{0.0f};
std::atomic<float> g_comfort_aim_lock_pitch{0.0f};
std::atomic<float> g_comfort_vignette{0.0f};
std::atomic<uint64_t> g_death_stabilize_events{0};
std::atomic<uint64_t> g_match_hits{0};
std::atomic<uint64_t> g_match_aged_hits{0};
std::atomic<uint64_t> g_match_misses{0};

void push_patch_ring_locked(const float raw_base_tf[16],
                            const float stabilized_base_tf[16],
                            const float patched_tf[16],
                            const xr::HeadAimTracking& aim,
                            uint64_t now_ms,
                            bool update_latest_in_place) {
    const bool can_update_in_place =
        update_latest_in_place && g_patch_ring_count > 0 &&
        engine::transforms_nearly_equal(patched_tf, g_patch_ring[g_patch_ring_head].patched_out, 1e-5f);
    if (can_update_in_place) {
        auto& entry = g_patch_ring[g_patch_ring_head];
        std::memcpy(entry.base_game_tf, stabilized_base_tf, sizeof(entry.base_game_tf));
        std::memcpy(entry.patched_out, patched_tf, sizeof(entry.patched_out));
        entry.aim = aim;
        entry.timestamp_ms = now_ms;
        entry.valid = true;
    } else {
        if (g_patch_ring_count > 0) {
            g_patch_ring_head = (g_patch_ring_head + 1u) % kPatchRingSize;
        } else {
            g_patch_ring_head = 0;
        }
        auto& entry = g_patch_ring[g_patch_ring_head];
        std::memcpy(entry.base_game_tf, stabilized_base_tf, sizeof(entry.base_game_tf));
        std::memcpy(entry.patched_out, patched_tf, sizeof(entry.patched_out));
        entry.aim = aim;
        entry.timestamp_ms = now_ms;
        entry.valid = true;
        if (g_patch_ring_count < kPatchRingSize) {
            ++g_patch_ring_count;
        }
    }
    std::memcpy(g_base_game_transform, raw_base_tf, sizeof(g_base_game_transform));
    std::memcpy(g_stabilized_base_transform, stabilized_base_tf, sizeof(g_stabilized_base_transform));
    std::memcpy(g_last_patched_out, patched_tf, sizeof(g_last_patched_out));
    g_base_game_transform_ms = now_ms;
    g_has_patched = true;
}

void record_rv(uintptr_t rv) {
    if (g_recent_count_atomic.load(std::memory_order_relaxed) >= g_recent_rvs.size()) {
        return;
    }
    std::lock_guard<std::mutex> lock(g_trace_mutex);
    for (size_t i = 0; i < g_recent_count; ++i) {
        if (g_recent_rvs[i] == rv) return;
    }
    if (g_recent_count < g_recent_rvs.size()) {
        g_recent_rvs[g_recent_count++] = rv;
        g_recent_count_atomic.store(g_recent_count, std::memory_order_relaxed);
    }
}

void invoke_rv_update_with_asym_frustum(uintptr_t rv, const char* debug_name, uint32_t mask) {
    if (rv == 0) {
        return;
    }
    RenderViewUpdateFn orig_fn = g_orig_rv_update
        ? g_orig_rv_update
        : reinterpret_cast<RenderViewUpdateFn>(engine::symbols().render_view_update_fn);
    if (!orig_fn) {
        return;
    }

    uint32_t dirty = 0;
    uint32_t proj_mode = 1;
    uint8_t inf_far = 0;
    uint8_t custom_proj = 0;
    float near_p = 0.0f;
    float far_p = 0.0f;
    float vp_off[2]{};

    const bool apply_asym_fix =
        ((mask & 0x8u) != 0) &&
        mem::safe_read(rv + engine::offsets::kRvDirtyFlags, &dirty, sizeof(dirty)) &&
        ((dirty & 0x8u) != 0) &&
        mem::safe_read(rv + engine::offsets::kRvProjectionMode, &proj_mode, sizeof(proj_mode)) &&
        (proj_mode == 0) &&
        mem::safe_read(rv + engine::offsets::kRvInfiniteFarPlane, &inf_far, sizeof(inf_far)) &&
        (inf_far != 0) &&
        mem::safe_read(rv + engine::offsets::kRvUseCustomProj, &custom_proj, sizeof(custom_proj)) &&
        mem::safe_read(rv + engine::offsets::kRvNearPlane, &near_p, sizeof(near_p)) &&
        mem::safe_read(rv + engine::offsets::kRvFarPlane, &far_p, sizeof(far_p)) &&
        std::isfinite(near_p) && std::isfinite(far_p) && near_p > 0.0f && far_p > near_p * 2.0f &&
        mem::safe_read(rv + engine::offsets::kRvViewportOffset, vp_off, sizeof(vp_off)) &&
        (std::fabs(vp_off[0]) > 1e-5f || std::fabs(vp_off[1]) > 1e-5f);

    if (!apply_asym_fix) {
        orig_fn(rv, debug_name, mask);
        return;
    }

    // Run projection/viewProj/fovScale updates with the real infinite-far state first and ensure
    // dirty bit 0x1 is cleared so the finite asymmetric frustum pass doesn't overwrite proj matrices.
    const uint32_t pre_mask = (mask & ~0x8u) | (dirty & 0x1u);
    if (pre_mask != 0) {
        orig_fn(rv, debug_name, pre_mask);
    }

    const uint8_t zero = 0u;
    const uint8_t one = 1u;
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvInfiniteFarPlane), &zero, sizeof(zero));
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvUseCustomProj), &one, sizeof(one));
    orig_fn(rv, debug_name, 0x8u);
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvInfiniteFarPlane), &inf_far, sizeof(inf_far));
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvUseCustomProj), &custom_proj, sizeof(custom_proj));

    g_asym_frustum_fixes.fetch_add(1, std::memory_order_relaxed);
    if (!g_logged_asym_frustum.exchange(true, std::memory_order_relaxed)) {
        log::write("camera_hook: asymmetric frustum fix active (inf_far=%u cust_proj=%u near=%.3f far=%.1f off=(%.4f,%.4f))",
                   static_cast<unsigned>(inf_far), static_cast<unsigned>(custom_proj),
                   near_p, far_p, vp_off[0], vp_off[1]);
    }
}

void detour_rv_update(uintptr_t rv, const char* debug_name, uint32_t mask) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }
    g_total_calls.fetch_add(1, std::memory_order_relaxed);
    record_rv(rv);

    if (rv == 0) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    const uintptr_t main_rv = engine::get_render_view_fast();
    if (!g_override_active.load(std::memory_order_relaxed)) {
        if (main_rv != 0 && rv == main_rv) {
            float pos[3]{};
            if (mem::safe_read(rv + engine::offsets::kRvTransform + 48u, pos, sizeof(pos)) &&
                std::isfinite(pos[0]) && std::isfinite(pos[1]) && std::isfinite(pos[2])) {
                g_obs_cam_x.store(pos[0], std::memory_order_relaxed);
                g_obs_cam_y.store(pos[1], std::memory_order_relaxed);
                g_obs_cam_z.store(pos[2], std::memory_order_relaxed);
                g_obs_cam_ms.store(GetTickCount64(), std::memory_order_release);
            }
        }
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    if (main_rv == 0 || rv != main_rv) {
        // ModelRenderCache::rebuildViewState copies WVD[eye]->mainView (which already holds our
        // exact VR eye projectionMatrix at +0x330), overwrites fovY with the weapon asset's narrow
        // flat-screen FOV (~45-55 deg), and calls RenderView::update(&fpView, "...isFirstPerson)", 1).
        // Rebuilding the projection at ~50 deg doubles binocular IPD disparity on close 1P weapons,
        // producing un-fuseable double weapons in StereoSBS. Preserve WVD[eye]->mainView's projection.
        if (mask == 1u && debug_name != nullptr) {
            const char* cached = g_cached_fp_debug_name.load(std::memory_order_acquire);
            bool is_fp_rebuild = (cached != nullptr && debug_name == cached);
            if (!is_fp_rebuild) {
                const uintptr_t name_va = reinterpret_cast<uintptr_t>(debug_name);
                if (name_va >= 0x10000ull && name_va < 0x000F000000000000ull &&
                    should_skip_first_person_fov_rebuild(debug_name, mask)) {
                    g_cached_fp_debug_name.store(debug_name, std::memory_order_release);
                    is_fp_rebuild = true;
                }
            }
            if (is_fp_rebuild) {
                float existing_proj[16]{};
                if (mem::safe_read(rv + engine::offsets::kRvProjectionMatrix, existing_proj, sizeof(existing_proj)) &&
                    is_valid_projection_matrix4x4(existing_proj)) {
                    uint32_t dirty = 0;
                    if (mem::safe_read(rv + engine::offsets::kRvDirtyFlags, &dirty, sizeof(dirty))) {
                        const uint32_t cleared = dirty & ~mask;
                        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvDirtyFlags),
                                    &cleared, sizeof(cleared));
                    }
                    g_fp_proj_fixes.fetch_add(1, std::memory_order_relaxed);
                    if (!g_logged_fp_proj_fix.exchange(true, std::memory_order_relaxed)) {
                        float skipped_fov = 0.0f;
                        mem::safe_read(rv + engine::offsets::kRvFovY, &skipped_fov, sizeof(skipped_fov));
                        log::write("camera_hook: 1P weapon stereo projection fix active (kept VR eye proj sx=%.3f sy=%.3f ox=%.4f, skipped flat 1P fov=%.3f rad)",
                                   existing_proj[0], existing_proj[5], existing_proj[8], skipped_fov);
                    }
                    return;
                }
            }
        }
        invoke_rv_update_with_asym_frustum(rv, debug_name, mask);
        return;
    }

    crash::Scope crash_scope(crash::Step::RvUpdateMain);
    float cur_tf[16]{};
    if (!mem::safe_read(rv + engine::offsets::kRvTransform, cur_tf, sizeof(cur_tf))) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    float game_transform[16]{};
    float stabilized_transform[16]{};
    bool is_repeat = false;
    {
        std::lock_guard<std::mutex> lock(g_patch_mutex);
        is_repeat = (g_has_patched && g_last_patched_rv == rv &&
                     engine::transforms_nearly_equal(cur_tf, g_last_patched_out, 1e-5f));
        if (is_repeat) {
            std::memcpy(game_transform, g_base_game_transform, sizeof(game_transform));
            std::memcpy(stabilized_transform, g_stabilized_base_transform, sizeof(stabilized_transform));
        } else {
            std::memcpy(game_transform, cur_tf, sizeof(game_transform));
            std::memcpy(stabilized_transform, cur_tf, sizeof(stabilized_transform));
        }
    }

    if (!engine::is_orthonormal_transform4x4(game_transform)) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    xr::EyeRenderTargetPose eye{};
    xr::HeadAimTracking aim_at_patch{};
    float world_scale = 1.0f;
    int eye_idx = 0;
    bool have_pose = false;
    bool aim_matched = false;
    bool aim_coupled = false;
    CameraPoseProvider provider_copy;
    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        provider_copy = g_provider;
    }
    if (provider_copy) {
        CameraAimScope aim_scope(game_transform);
        aim_matched = aim_scope.matched();
        aim_coupled = aim_scope.camera_coupled();
        have_pose = provider_copy(!is_repeat, eye_idx, eye, world_scale, aim_at_patch);
    }
    if (!have_pose || !eye.valid) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    const uint64_t now_ms = GetTickCount64();
    if (!is_repeat) {
        bool log_engage = false;
        bool log_release = false;
        const char* dbg_why = "none";
        float dbg_roll = 0.0f;
        float dbg_up_y = 1.0f;
        float dbg_raw_y = 0.0f;
        float dbg_stab_y = 0.0f;
        {
            std::lock_guard<std::mutex> lock(g_patch_mutex);
            const float dt_s = (g_last_comfort_tick_ms > 0 && now_ms > g_last_comfort_tick_ms)
                ? std::clamp(static_cast<float>(now_ms - g_last_comfort_tick_ms) * 0.001f, 0.001f, 0.10f)
                : 0.0111f;
            g_last_comfort_tick_ms = now_ms;
            const math::CameraComfortOutput c_out = g_comfort_stabilizer.update(
                game_transform, dt_s, aim_at_patch.live, aim_coupled, stabilized_transform);
            g_comfort_active_flag.store(c_out.active, std::memory_order_relaxed);
            g_comfort_vignette.store(c_out.vignette_strength, std::memory_order_relaxed);
            if (c_out.locked) {
                if (!g_comfort_aim_lock_active.load(std::memory_order_relaxed)) {
                    g_comfort_aim_lock_yaw.store(aim_at_patch.applied_yaw, std::memory_order_relaxed);
                    g_comfort_aim_lock_pitch.store(
                        c_out.hard_cut ? 0.0f : aim_at_patch.applied_pitch, std::memory_order_relaxed);
                    g_comfort_aim_lock_active.store(true, std::memory_order_release);
                } else if (c_out.hard_cut) {
                    g_comfort_aim_lock_pitch.store(0.0f, std::memory_order_relaxed);
                }
            } else {
                g_comfort_aim_lock_active.store(false, std::memory_order_release);
            }
            if (c_out.active && !g_prev_comfort_active) {
                g_death_stabilize_events.fetch_add(1, std::memory_order_relaxed);
                log_engage = true;
                dbg_why = c_out.trigger_reason ? c_out.trigger_reason : "none";
                dbg_roll = game_transform[1];
                dbg_up_y = game_transform[5];
                dbg_raw_y = game_transform[13];
                dbg_stab_y = stabilized_transform[13];
            } else if (!c_out.active && g_prev_comfort_active) {
                log_release = true;
            }
            g_prev_comfort_active = c_out.active;
        }
        if (log_engage) {
            log::write("camera_hook: VR death/ragdoll comfort stabilization ENGAGED (why=%s roll=%.3f upY=%.3f rawY=%.2f->holdY=%.2f aim_live=%d coupled=%d match=%d)",
                       dbg_why, dbg_roll, dbg_up_y, dbg_raw_y, dbg_stab_y,
                       aim_at_patch.live ? 1 : 0, aim_coupled ? 1 : 0, aim_matched ? 1 : 0);
        } else if (log_release) {
            log::write("camera_hook: VR death/ragdoll comfort stabilization released (normal camera resumed)");
        }
    }

    const uint64_t hit_count = g_main_hits.fetch_add(1, std::memory_order_relaxed) + 1;
    if (eye_idx == 0) {
        g_eye0_hits.fetch_add(1, std::memory_order_relaxed);
    } else {
        g_eye1_hits.fetch_add(1, std::memory_order_relaxed);
    }

    float patched[16]{};
    math::compose_vr_camera_transform(stabilized_transform, eye.rel_pos, eye.rel_orient, world_scale, patched);
    {
        std::lock_guard<std::mutex> lock(g_patch_mutex);
        g_last_patched_rv = rv;
        push_patch_ring_locked(game_transform, stabilized_transform, patched, aim_at_patch, now_ms, is_repeat);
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
        float cur_near = 0.0f;
        uint8_t rev_z = 0u;
        if (mem::safe_read(rv + engine::offsets::kRvNearPlane, &cur_near, sizeof(cur_near)) &&
            mem::safe_read(rv + engine::offsets::kRvReversedZ, &rev_z, sizeof(rev_z))) {
            const bool hero_1p_now = is_hero_1p_active_recently(now_ms);
            const float target_near = compute_vr_near_plane(cur_near, rev_z != 0u, hero_1p_now);
            if (std::fabs(target_near - cur_near) > 1e-4f) {
                std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvNearPlane),
                            &target_near, sizeof(target_near));
                if (hero_1p_now && !g_logged_hero_near_clip.exchange(true, std::memory_order_relaxed)) {
                    log::write("camera_hook: Hero/3P 1P near-plane head clip active (%.3fm -> %.3fm)",
                               cur_near, target_near);
                }
            }
        }
    }

    auto* dirty_flags = reinterpret_cast<uint32_t*>(rv + engine::offsets::kRvDirtyFlags);
    *dirty_flags |= 0xFu;

    invoke_rv_update_with_asym_frustum(rv, debug_name, mask | 0xFu);

    math::Mat4 actual_proj{};
    const bool have_proj = mem::safe_read(
        rv + engine::offsets::kRvProjectionMatrix, actual_proj.m.data(), sizeof(actual_proj.m));

    if (hit_count > 0) {
        std::lock_guard<std::mutex> lock(g_trace_mutex);
        g_last_eye = eye_idx;
        g_last_pos[0] = patched[12];
        g_last_pos[1] = patched[13];
        g_last_pos[2] = patched[14];
        if (have_proj) {
            g_last_sx = actual_proj.m[0];
            g_last_sy = actual_proj.m[5];
            g_last_ox = actual_proj.m[8];
            g_last_oy = actual_proj.m[9];
        }
    }
}

void detour_3p_fill_sim_state(uintptr_t camera_comp, uintptr_t sim_state) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_3p_fill_sim_state(camera_comp, sim_state);
        return;
    }
    g_orig_3p_fill_sim_state(camera_comp, sim_state);

    if (!g_force_1p_heroes.load(std::memory_order_acquire) ||
        !is_user_ptr(camera_comp) || !is_user_ptr(sim_state)) {
        return;
    }

    uintptr_t soldier = 0;
    uintptr_t aim_sim = 0;
    if (!mem::safe_read(camera_comp + engine::offsets::kSoldierCamCompEntityOffset, &soldier, sizeof(soldier)) ||
        !is_user_ptr(soldier)) {
        return;
    }

    const uint64_t now_ms = GetTickCount64();
    capture_local_3p_weapon_mrcs(soldier, now_ms);

    if (!mem::safe_read(soldier + engine::offsets::kSoldierEntityAimSimOffset, &aim_sim, sizeof(aim_sim)) ||
        !is_user_ptr(aim_sim)) {
        return;
    }

    float base_center[4]{};
    float pivot_460[4]{};
    float sim_yaw = 0.0f;
    if (!mem::safe_read(aim_sim + engine::offsets::kAimSimBaseCenterOffset, base_center, sizeof(base_center)) ||
        !mem::safe_read(sim_state + engine::offsets::kCam3pSimStatePivotOffset, pivot_460, sizeof(pivot_460)) ||
        !mem::safe_read(sim_state + engine::offsets::kCam3pSimStateYawOffset, &sim_yaw, sizeof(sim_yaw))) {
        return;
    }
    if (!std::isfinite(base_center[0]) || !std::isfinite(base_center[1]) || !std::isfinite(base_center[2]) ||
        !std::isfinite(pivot_460[0]) || !std::isfinite(pivot_460[1]) || !std::isfinite(pivot_460[2]) ||
        !std::isfinite(sim_yaw)) {
        return;
    }
    if ((std::fabs(base_center[0]) + std::fabs(base_center[2])) < 0.01f || base_center[1] < -400.0f) {
        return;
    }

    const float dx = pivot_460[0] - base_center[0];
    const float dz = pivot_460[2] - base_center[2];
    const float dist_xz = std::hypot(dx, dz);
    if (!std::isfinite(dist_xz) || dist_xz > 1.5f) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(g_3p_shoulder_mutex);
        g_3p_shoulder.valid = true;
        g_3p_shoulder.tick_ms = now_ms;
        g_3p_shoulder.shift_x = dx;
        g_3p_shoulder.shift_z = dz;
        g_3p_shoulder.sim_yaw = sim_yaw;
    }

    const uint64_t cap_n = g_3p_shoulder_calls.fetch_add(1, std::memory_order_relaxed) + 1;
    if ((dist_xz > 0.05f || cap_n >= 60) &&
        !g_logged_3p_shoulder_once.exchange(true, std::memory_order_relaxed)) {
        float local_off[4]{};
        float follow_pos[4]{};
        float eye_318[4]{};
        mem::safe_read(aim_sim + engine::offsets::kAimSimLocalOffset, local_off, sizeof(local_off));
        mem::safe_read(aim_sim + engine::offsets::kAimSimFollowPosOffset, follow_pos, sizeof(follow_pos));
        mem::safe_read(aim_sim + engine::offsets::kAimSimEye318Offset, eye_318, sizeof(eye_318));
        log::write("camera_hook: 3P AimSim shoulder shift captured base230=(%.2f,%.2f,%.2f) pivot=(%.2f,%.2f,%.2f) deltaXZ=(%+.3f,%+.3f |%.3fm|) local240=(%+.3f,%+.3f,%+.3f) follow250=(%.2f,%.2f,%.2f) eye260=(%.2f,%.2f,%.2f) yaw=%.3f",
                   base_center[0], base_center[1], base_center[2],
                   pivot_460[0], pivot_460[1], pivot_460[2],
                   dx, dz, dist_xz,
                   local_off[0], local_off[1], local_off[2],
                   follow_pos[0], follow_pos[1], follow_pos[2],
                   eye_318[0], eye_318[1], eye_318[2],
                   sim_yaw);
    }
}

void detour_3p_cam_compute(uintptr_t ctx,
                           float dt,
                           uintptr_t sim_state,
                           uintptr_t render_state,
                           float* out_transform,
                           uintptr_t extra) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_3p_cam_compute(ctx, dt, sim_state, render_state, out_transform, extra);
        return;
    }
    g_orig_3p_cam_compute(ctx, dt, sim_state, render_state, out_transform, extra);
    g_hero_1p_raw_calls.fetch_add(1, std::memory_order_relaxed);

    const bool vr_active = g_override_active.load(std::memory_order_relaxed);
    const bool force_1p = g_force_1p_heroes.load(std::memory_order_relaxed);
    const bool comfort_active = g_comfort_active_flag.load(std::memory_order_relaxed);
    const bool gameplay_active = hooks::is_gameplay_aim_active(200ull);
    const bool need_first_log = !g_logged_hero_1p_seen_once.load(std::memory_order_relaxed);
    if ((!vr_active || !force_1p || comfort_active || !gameplay_active) && !need_first_log) {
        return;
    }
    if (!is_user_ptr(render_state) || out_transform == nullptr) {
        return;
    }

    float target_pos[4]{};
    float arm_len = 0.0f;
    float render_yaw = 0.0f;
    float cam_tf[16]{};
    if (!mem::safe_read(render_state + 0x00, target_pos, sizeof(target_pos)) ||
        !mem::safe_read(render_state + 0x28, &arm_len, sizeof(arm_len)) ||
        !mem::safe_read(reinterpret_cast<uintptr_t>(out_transform), cam_tf, sizeof(cam_tf))) {
        return;
    }
    const bool have_render_yaw = mem::safe_read(
        render_state + engine::offsets::kCam3pRenderStateYawOffset, &render_yaw, sizeof(render_yaw));
    if (need_first_log && !g_logged_hero_1p_seen_once.exchange(true, std::memory_order_relaxed)) {
        log::write("camera_hook: SoldierThirdPersonCamera::computeTransform seen (vr=%d force1p=%d gaim=%d arm=%.2fm target=(%.2f,%.2f,%.2f) orig=(%.2f,%.2f,%.2f))",
                   vr_active ? 1 : 0, force_1p ? 1 : 0, gameplay_active ? 1 : 0, arm_len,
                   target_pos[0], target_pos[1], target_pos[2],
                   cam_tf[12], cam_tf[13], cam_tf[14]);
    }
    // Guard against Victory/Defeat/Pre-Spawn/Pause screens (!gameplay_active), uninitialized (0,0,0)
    // pivots, Main Menu diorama (y < -400), and degenerate/non-chase states.
    const bool ortho = engine::is_orthonormal_transform4x4(cam_tf);
    if (!should_activate_hero_1p_camera(vr_active, force_1p, comfort_active, gameplay_active,
                                        target_pos, arm_len, ortho)) {
        if (vr_active && force_1p && !comfort_active && gameplay_active &&
            !g_logged_hero_1p_skip_once.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: 1P Hero/3P skipped guard (targetY=%.2f arm=%.2f ortho=%d)",
                       target_pos[1], arm_len, ortho ? 1 : 0);
        }
        return;
    }

    const uint64_t now_ms = GetTickCount64();
    float centered_pos[3] = {target_pos[0], target_pos[1], target_pos[2]};
    bool removed_shoulder = false;
    {
        ThirdPersonShoulderSnapshot snap{};
        {
            std::lock_guard<std::mutex> lock(g_3p_shoulder_mutex);
            snap = g_3p_shoulder;
        }
        if (snap.valid && now_ms >= snap.tick_ms && (now_ms - snap.tick_ms) <= 250ull) {
            math::remove_third_person_shoulder_offset(
                target_pos, snap.shift_x, snap.shift_z,
                snap.sim_yaw, have_render_yaw ? render_yaw : snap.sim_yaw,
                centered_pos);
            removed_shoulder = (std::hypot(centered_pos[0] - target_pos[0],
                                           centered_pos[2] - target_pos[2]) > 1e-4f);
        }
    }

    const float fwd_m = g_hero_1p_fwd_m.load(std::memory_order_relaxed);
    const float up_m = g_hero_1p_up_m.load(std::memory_order_relaxed);
    float new_pos[3]{};
    if (!math::compute_third_person_to_first_person_pos(cam_tf, centered_pos, fwd_m, up_m, new_pos)) {
        return;
    }

    const float orig_x = cam_tf[12];
    const float orig_y = cam_tf[13];
    const float orig_z = cam_tf[14];
    out_transform[12] = new_pos[0];
    out_transform[13] = new_pos[1];
    out_transform[14] = new_pos[2];

    g_hero_1p_active_ms.store(now_ms, std::memory_order_release);
    g_hero_1p_hits.fetch_add(1, std::memory_order_relaxed);
    if (!g_logged_hero_1p_once.exchange(true, std::memory_order_relaxed)) {
        log::write("camera_hook: 1P Hero/3P camera active orig=(%.2f,%.2f,%.2f) shoulderTarget=(%.2f,%.2f,%.2f) centered=(%.2f,%.2f,%.2f) [shoulderFix=%d] -> eye=(%.2f,%.2f,%.2f) arm=%.2fm (fwd=%+.2fm up=%+.2fm)",
                   orig_x, orig_y, orig_z,
                   target_pos[0], target_pos[1], target_pos[2],
                   centered_pos[0], centered_pos[1], centered_pos[2],
                   removed_shoulder ? 1 : 0,
                   new_pos[0], new_pos[1], new_pos[2],
                   arm_len, fwd_m, up_m);
    }
}

bool snapshot_hero_emitter_catchup_context(
    uint64_t now_ms,
    std::array<HeroSaberStampRecord, kHeroSaberStampRingSize>& out_ring,
    float out_cur_tgt[3],
    float out_cur_vr_rows[9]) {
    if (!g_hero_3p_using_body_fallback.load(std::memory_order_acquire) ||
        !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire) ||
        !g_force_1p_heroes.load(std::memory_order_acquire) ||
        g_hero_3p_hero_bone_attach_hits.load(std::memory_order_acquire) == 0ull) {
        return false;
    }
    const uint64_t stamp_ms = g_hero_saber_stamp_ms.load(std::memory_order_acquire);
    if (stamp_ms == 0ull || now_ms < stamp_ms || (now_ms - stamp_ms) > 85ull) {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    if (!g_hero_3p_mesh_state.active ||
        !g_hero_3p_mesh_state.fist_align_active ||
        !g_hero_3p_mesh_state.has_vr_hand_rows ||
        now_ms < g_hero_3p_mesh_state.tick_ms ||
        (now_ms - g_hero_3p_mesh_state.tick_ms) > 250ull) {
        return false;
    }
    out_ring = g_hero_saber_stamp_ring;
    std::memcpy(out_cur_tgt, g_hero_3p_mesh_state.target_hand_pos, sizeof(float) * 3u);
    std::memcpy(out_cur_vr_rows, g_hero_3p_mesh_state.vr_hand_rows, sizeof(float) * 9u);
    return true;
}

bool is_local_space_emitter_mesh(uintptr_t e) {
    uint8_t flg = 0u;
    uintptr_t tpl = 0;
    uintptr_t tpl_data = 0;
    uint8_t loc14b = 0u;
    uint8_t cam14d = 0u;
    if (!mem::safe_read(e + engine::offsets::kEmitterMeshFlagsOffset, &flg, sizeof(flg)) ||
        (flg & 0x04u) != 0u) {
        return false;
    }
    if (!mem::safe_read(e + engine::offsets::kEmitterMeshTemplateOffset, &tpl, sizeof(tpl)) ||
        !is_user_ptr(tpl) ||
        !mem::safe_read(tpl, &tpl_data, sizeof(tpl_data)) ||
        !is_user_ptr(tpl_data)) {
        return false;
    }
    if (!mem::safe_read(tpl_data + engine::offsets::kEmitterTemplateCameraSpaceOffset, &cam14d, sizeof(cam14d)) ||
        cam14d != 0u) {
        return false;
    }
    if (!mem::safe_read(tpl_data + engine::offsets::kEmitterTemplateIsLocalOffset, &loc14b, sizeof(loc14b)) ||
        loc14b == 0u) {
        return false;
    }
    return true;
}

// 90 Hz per-eye EmitterMesh::build (0x14092EA60):
// Temporarily catches up local-space lightsaber hilt/core EmitterMesh transforms (+0x20..+0x5F
// and culling AABB +0x60..+0x7F) from their 30 Hz Sim Wep_Root stamp to Render Frame N's live
// VR hand pose, then restores immediately after build (Frostbite's per-view double buffer inside
// EmitterMesh::build automatically produces exact 90 Hz PrevEmitterMeshTransforms for TAA).
void detour_emitter_mesh_build(uintptr_t emitter_renderer, uintptr_t view_job_data) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_emitter_mesh_build(emitter_renderer, view_job_data);
        return;
    }
    const uint64_t now_ms = GetTickCount64();
    std::array<HeroSaberStampRecord, kHeroSaberStampRingSize> ring_snap{};
    float cur_tgt[3]{};
    float cur_vr_rows[9]{};
    if (!snapshot_hero_emitter_catchup_context(now_ms, ring_snap, cur_tgt, cur_vr_rows)) {
        g_orig_emitter_mesh_build(emitter_renderer, view_job_data);
        return;
    }

    const uintptr_t mgr_global = engine::symbols().emitter_manager_ptr;
    uintptr_t em_mgr = 0;
    if (!is_user_ptr(mgr_global) ||
        !mem::safe_read(mgr_global, &em_mgr, sizeof(em_mgr)) ||
        !is_user_ptr(em_mgr)) {
        g_orig_emitter_mesh_build(emitter_renderer, view_job_data);
        return;
    }

    struct SavedEmitterMeshPatch {
        uintptr_t emitter = 0;
        float orig_tf[16]{};
        float patched_tf[16]{};
        float orig_aabb[8]{};
        float patched_aabb[8]{};
        bool has_aabb = false;
    };
    std::array<SavedEmitterMeshPatch, 8> saved{};
    size_t saved_cnt = 0u;

    // Serialize across parallel Left/Right eye worker threads while patching/restoring EmitterMesh*.
    std::lock_guard<std::mutex> build_lock(g_emitter_mesh_build_mutex);
    const uint64_t rot_cache_gen = g_hero_saber_graph_cache_gen.load(std::memory_order_acquire);
    if (rot_cache_gen != g_hero_saber_mesh_rot_seen_gen) {
        for (auto& re : g_hero_saber_mesh_rot_cache) {
            re = HeroSaberEmitterMeshRotEntry{};
        }
        g_hero_saber_mesh_rot_seen_gen = rot_cache_gen;
    }

    auto find_mesh_local_rot = [&](uintptr_t em) -> const float* {
        for (const auto& re : g_hero_saber_mesh_rot_cache) {
            if (re.emitter == em && re.has_local_rot) {
                return re.local_rot;
            }
        }
        return nullptr;
    };

    uintptr_t mb = 0, me = 0;
    if (mem::safe_read(em_mgr + engine::offsets::kEmitterMgrMeshEmittersBeginOffset, &mb, sizeof(mb)) &&
        mem::safe_read(em_mgr + engine::offsets::kEmitterMgrMeshEmittersEndOffset, &me, sizeof(me)) &&
        is_user_ptr(mb) && me > mb && ((me - mb) % 8u) == 0u) {
        const size_t cnt = std::min<size_t>((me - mb) / 8u, 256u);
        for (size_t i = 0; i < cnt && saved_cnt < saved.size(); ++i) {
            uintptr_t e = 0;
            if (!mem::safe_read(mb + i * 8ull, &e, sizeof(e)) || !is_user_ptr(e)) {
                continue;
            }
            if (!is_local_space_emitter_mesh(e)) {
                continue;
            }
            float orig_tf[16]{};
            if (!mem::safe_read(e + engine::offsets::kEmitterMeshTransformOffset, orig_tf, sizeof(orig_tf))) {
                continue;
            }
            float patched_tf[16]{};
            uint64_t matched_seq = 0ull;
            uint64_t matched_seq_b = 0ull;
            float matched_alpha = 0.0f;
            float match_err = 999.0f;
            float shift_m = 0.0f;
            const float* local_rot = find_mesh_local_rot(e);
            if (!compute_hero_emitter_saber_catchup_transform(
                    ring_snap.data(), ring_snap.size(), now_ms, orig_tf,
                    0.15f, 0.035f, 0ull, cur_tgt, cur_vr_rows,
                    patched_tf, &matched_seq, &match_err, &shift_m,
                    nullptr, 0ull, 0.0f, &matched_seq_b, &matched_alpha, local_rot)) {
                continue;
            }
            // Learn constant rigid local rotation R_local = R_orig * R_wep^T when orig_tf sits right on
            // an endpoint stamp (enables pure in-place wrist-rotation interpolation when translation is ~0).
            if (local_rot == nullptr && match_err <= 0.005f &&
                (matched_seq_b == 0ull || matched_alpha <= 0.05f || matched_alpha >= 0.95f)) {
                const uint64_t ref_seq = (matched_seq_b != 0ull && matched_alpha >= 0.95f) ? matched_seq_b : matched_seq;
                float orig_rows[9]{};
                if (extract_normalized_wep_rows(orig_tf, orig_rows)) {
                    for (const auto& r : ring_snap) {
                        if (r.valid && r.seq == ref_seq && r.has_wep_rows) {
                            float lrot[9]{};
                            for (int ri = 0; ri < 3; ++ri) {
                                for (int ci = 0; ci < 3; ++ci) {
                                    lrot[ri * 3 + ci] =
                                        orig_rows[ri * 3 + 0] * r.wep_rows[ci * 3 + 0] +
                                        orig_rows[ri * 3 + 1] * r.wep_rows[ci * 3 + 1] +
                                        orig_rows[ri * 3 + 2] * r.wep_rows[ci * 3 + 2];
                                }
                            }
                            const float det =
                                lrot[0] * (lrot[4] * lrot[8] - lrot[5] * lrot[7]) -
                                lrot[1] * (lrot[3] * lrot[8] - lrot[5] * lrot[6]) +
                                lrot[2] * (lrot[3] * lrot[7] - lrot[4] * lrot[6]);
                            if (std::isfinite(det) && det > 0.90f) {
                                size_t slot_idx = g_hero_saber_mesh_rot_cache.size();
                                for (size_t ci = 0; ci < g_hero_saber_mesh_rot_cache.size(); ++ci) {
                                    if (g_hero_saber_mesh_rot_cache[ci].emitter == e) {
                                        slot_idx = ci;
                                        break;
                                    }
                                    if (slot_idx == g_hero_saber_mesh_rot_cache.size() &&
                                        g_hero_saber_mesh_rot_cache[ci].emitter == 0u) {
                                        slot_idx = ci;
                                    }
                                }
                                if (slot_idx == g_hero_saber_mesh_rot_cache.size()) {
                                    slot_idx = 0u;
                                    for (size_t ci = 1; ci < g_hero_saber_mesh_rot_cache.size(); ++ci) {
                                        if (g_hero_saber_mesh_rot_cache[ci].last_seen_ms <
                                            g_hero_saber_mesh_rot_cache[slot_idx].last_seen_ms) {
                                            slot_idx = ci;
                                        }
                                    }
                                }
                                auto& re = g_hero_saber_mesh_rot_cache[slot_idx];
                                re.emitter = e;
                                std::memcpy(re.local_rot, lrot, sizeof(lrot));
                                re.has_local_rot = true;
                                re.last_seen_ms = now_ms;
                            }
                            break;
                        }
                    }
                }
            }

            if (!mem::safe_write(e + engine::offsets::kEmitterMeshTransformOffset, patched_tf, sizeof(patched_tf))) {
                continue;
            }
            auto& slot = saved[saved_cnt++];
            slot.emitter = e;
            std::memcpy(slot.orig_tf, orig_tf, sizeof(orig_tf));
            std::memcpy(slot.patched_tf, patched_tf, sizeof(patched_tf));
            if (mem::safe_read(e + engine::offsets::kEmitterAabbMinOffset, slot.orig_aabb, sizeof(slot.orig_aabb))) {
                bool aabb_ok = true;
                for (int k = 0; k < 3; ++k) {
                    if (!std::isfinite(slot.orig_aabb[k]) || !std::isfinite(slot.orig_aabb[4 + k])) {
                        aabb_ok = false;
                        break;
                    }
                }
                if (aabb_ok) {
                    std::memcpy(slot.patched_aabb, slot.orig_aabb, sizeof(slot.patched_aabb));
                    for (int k = 0; k < 3; ++k) {
                        const float dp = patched_tf[12 + k] - orig_tf[12 + k];
                        slot.patched_aabb[k] += dp;
                        slot.patched_aabb[4 + k] += dp;
                    }
                    if (mem::safe_write(e + engine::offsets::kEmitterAabbMinOffset,
                                        slot.patched_aabb, sizeof(slot.patched_aabb))) {
                        slot.has_aabb = true;
                    }
                }
            }

            if (try_record_bone_diag_once(g_logged_emitter_mesh_cu_count, g_logged_emitter_mesh_cu_keys,
                                          static_cast<uint64_t>(e))) {
                uintptr_t vt = 0;
                mem::safe_read(e, &vt, sizeof(vt));
                const uintptr_t mb_base = engine::symbols().module_base;
                const uintptr_t vt_rva = (mb_base != 0 && vt >= mb_base) ? (vt - mb_base) : vt;
                log::write("camera_hook: 3P Hero EmitterMesh 90Hz catchup [PATCHED]: e=0x%llX vt=+0x%llX seq=%llu->%llu(a=%.2f) err=%.3fm dT=%.3fm (%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                           static_cast<unsigned long long>(e),
                           static_cast<unsigned long long>(vt_rva),
                           static_cast<unsigned long long>(matched_seq),
                           static_cast<unsigned long long>(matched_seq_b),
                           matched_alpha,
                           match_err, shift_m,
                           orig_tf[12], orig_tf[13], orig_tf[14],
                           patched_tf[12], patched_tf[13], patched_tf[14]);
            }
        }
    }

    g_orig_emitter_mesh_build(emitter_renderer, view_job_data);

    // Restore original Sim-thread transforms iff no concurrent Sim write updated the emitter in between.
    for (size_t i = 0; i < saved_cnt; ++i) {
        const auto& slot = saved[i];
        float cur_tf[16]{};
        if (mem::safe_read(slot.emitter + engine::offsets::kEmitterMeshTransformOffset, cur_tf, sizeof(cur_tf)) &&
            std::memcmp(cur_tf, slot.patched_tf, sizeof(cur_tf)) == 0) {
            mem::safe_write(slot.emitter + engine::offsets::kEmitterMeshTransformOffset,
                            slot.orig_tf, sizeof(slot.orig_tf));
        }
        if (slot.has_aabb) {
            float cur_aabb[8]{};
            if (mem::safe_read(slot.emitter + engine::offsets::kEmitterAabbMinOffset, cur_aabb, sizeof(cur_aabb)) &&
                std::memcmp(cur_aabb, slot.patched_aabb, sizeof(cur_aabb)) == 0) {
                mem::safe_write(slot.emitter + engine::offsets::kEmitterAabbMinOffset,
                                slot.orig_aabb, sizeof(slot.orig_aabb));
            }
        }
    }
}

// 90 Hz single-threaded EmitterGraph::packGpuData (0x140964F30, called once per frame inside
// emitterPreBuild 0x140940120 right after 0x140969730 shifts +0x20->+0x2410(prev) and +0x2450(sim)->+0x20(cur)):
// Catches up EmitterGraph/GpuEmitter saber blade/glow (+0xA90) at +0x20..+0x5F to Render Frame N's
// live VR hand pose without touching Sim-owned +0x2450. Pairs tightly with the Hero's companion
// EmitterMesh (<=10cm any direction for single/crossguard blades; <=38cm along hilt axis for
// Darth Maul's double-bladed staff) and learns the rigid local shroud offset in Wep_Root space
// while rejecting >98% of world/spark emitters lock-free in ~20 ns.
void detour_emitter_graph_pack_gpu(uintptr_t emitter_graph, uintptr_t gpu_slot, uint32_t data_offset) {
    if (g_process_exiting.load(std::memory_order_acquire) || !is_user_ptr(emitter_graph) ||
        !g_hero_3p_using_body_fallback.load(std::memory_order_acquire) ||
        !g_hero_3p_mesh_active_atomic.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire) ||
        !g_force_1p_heroes.load(std::memory_order_acquire) ||
        g_hero_3p_hero_bone_attach_hits.load(std::memory_order_acquire) == 0ull) {
        g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
        return;
    }
    const uint64_t now_ms = GetTickCount64();
    const uint64_t stamp_ms = g_hero_saber_stamp_ms.load(std::memory_order_acquire);
    if (stamp_ms == 0ull || now_ms < stamp_ms || (now_ms - stamp_ms) > 85ull) {
        g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
        return;
    }

    float orig_tf[16]{};
    if (!mem::safe_read(emitter_graph + engine::offsets::kEmitterMeshTransformOffset, orig_tf, sizeof(orig_tf)) ||
        !std::isfinite(orig_tf[12]) || !std::isfinite(orig_tf[13]) || !std::isfinite(orig_tf[14])) {
        g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
        return;
    }
    // Lock-free 20ns spatial fast-reject: skip >98% of world sparks/smoke/impacts >1.0m from
    // the Hero's latest Wep_Root stamp BEFORE locking g_fp_mesh_mutex or g_emitter_mesh_build_mutex.
    {
        const float dx = orig_tf[12] - g_hero_saber_stamp_x.load(std::memory_order_relaxed);
        const float dy = orig_tf[13] - g_hero_saber_stamp_y.load(std::memory_order_relaxed);
        const float dz = orig_tf[14] - g_hero_saber_stamp_z.load(std::memory_order_relaxed);
        const float dsq = dx * dx + dy * dy + dz * dz;
        if (!std::isfinite(dsq) || dsq > 1.00f) {
            g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
            return;
        }
    }

    std::array<HeroSaberStampRecord, kHeroSaberStampRingSize> ring_snap{};
    float cur_tgt[3]{};
    float cur_vr_rows[9]{};
    if (!snapshot_hero_emitter_catchup_context(now_ms, ring_snap, cur_tgt, cur_vr_rows)) {
        g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
        return;
    }

    {
        uint64_t preferred_seq = 0ull;
        uint64_t preferred_seq_b = 0ull;
        float preferred_alpha = 0.0f;
        bool use_calibrated_offset = false;
        float calibrated_offset[3]{};
        bool allow_patch = false;

        const uintptr_t mgr_global = engine::symbols().emitter_manager_ptr;
        uintptr_t em_mgr = 0;
        if (is_user_ptr(mgr_global) &&
            mem::safe_read(mgr_global, &em_mgr, sizeof(em_mgr)) &&
            is_user_ptr(em_mgr)) {
            std::lock_guard<std::mutex> peek_lock(g_emitter_mesh_build_mutex);
            const uint64_t cache_gen = g_hero_saber_graph_cache_gen.load(std::memory_order_acquire);
            if (cache_gen != g_hero_saber_graph_cache_seen_gen) {
                for (auto& ce : g_hero_saber_graph_cache) {
                    ce = HeroSaberEmitterGraphCacheEntry{};
                }
                g_hero_saber_graph_cache_seen_gen = cache_gen;
            }
            if (cache_gen != g_hero_saber_mesh_rot_seen_gen) {
                for (auto& re : g_hero_saber_mesh_rot_cache) {
                    re = HeroSaberEmitterMeshRotEntry{};
                }
                g_hero_saber_mesh_rot_seen_gen = cache_gen;
            }

            size_t local_mesh_cnt = 0u;
            // Allow <= 10cm in any direction (single blades & Kylo Ren crossguard vents ~6.5cm)
            // and up to 38cm along a hilt principal axis (Darth Maul double-bladed staff ~25-30cm)
            // while still rejecting off-axis world sparks/impacts.
            float best_pair_d2 = 0.1444f;  // 0.38m^2
            uintptr_t mb = 0, me = 0;
            if (mem::safe_read(em_mgr + engine::offsets::kEmitterMgrMeshEmittersBeginOffset, &mb, sizeof(mb)) &&
                mem::safe_read(em_mgr + engine::offsets::kEmitterMgrMeshEmittersEndOffset, &me, sizeof(me)) &&
                is_user_ptr(mb) && me > mb && ((me - mb) % 8u) == 0u) {
                const size_t cnt = std::min<size_t>((me - mb) / 8u, 64u);
                for (size_t i = 0; i < cnt; ++i) {
                    uintptr_t m = 0;
                    if (!mem::safe_read(mb + i * 8ull, &m, sizeof(m)) || !is_user_ptr(m)) {
                        continue;
                    }
                    if (!is_local_space_emitter_mesh(m)) {
                        continue;
                    }
                    ++local_mesh_cnt;
                    float mtf[16]{};
                    if (!mem::safe_read(m + engine::offsets::kEmitterMeshTransformOffset, mtf, sizeof(mtf))) {
                        continue;
                    }
                    const float dx = mtf[12] - orig_tf[12];
                    const float dy = mtf[13] - orig_tf[13];
                    const float dz = mtf[14] - orig_tf[14];
                    const float d2 = dx * dx + dy * dy + dz * dz;
                    if (!std::isfinite(d2) || d2 > best_pair_d2) {
                        continue;
                    }
                    if (d2 > 0.0100f) {  // > 10cm: require alignment with a hilt principal axis (double-bladed saber)
                        float m_rows[9]{};
                        bool axis_aligned = false;
                        if (extract_normalized_wep_rows(mtf, m_rows)) {
                            for (int axis = 0; axis < 3; ++axis) {
                                const float ax = m_rows[axis * 3 + 0];
                                const float ay = m_rows[axis * 3 + 1];
                                const float az = m_rows[axis * 3 + 2];
                                const float proj = dx * ax + dy * ay + dz * az;
                                const float perp_d2 = std::max(0.0f, d2 - proj * proj);
                                if (perp_d2 <= 0.0100f) {  // <= 10cm radial distance from hilt shaft axis
                                    axis_aligned = true;
                                    break;
                                }
                            }
                        }
                        if (!axis_aligned) {
                            continue;
                        }
                    }
                    const float* m_local_rot = nullptr;
                    for (const auto& re : g_hero_saber_mesh_rot_cache) {
                        if (re.emitter == m && re.has_local_rot) {
                            m_local_rot = re.local_rot;
                            break;
                        }
                    }
                    float dummy_out[16]{};
                    uint64_t mseq = 0ull, mseq_b = 0ull;
                    float malpha = 0.0f;
                    if (compute_hero_emitter_saber_catchup_transform(
                            ring_snap.data(), ring_snap.size(), now_ms, mtf,
                            0.15f, 0.035f, 0ull, cur_tgt, cur_vr_rows,
                            dummy_out, &mseq, nullptr, nullptr,
                            nullptr, 0ull, 0.0f, &mseq_b, &malpha, m_local_rot) &&
                        mseq != 0ull) {
                        best_pair_d2 = d2;
                        preferred_seq = mseq;
                        preferred_seq_b = mseq_b;
                        preferred_alpha = malpha;
                    }
                }
            }

            if (preferred_seq != 0ull) {
                allow_patch = true;
                // Learn/refresh this blade EmitterGraph's rigid local offset in interpolated Wep_Root space
                // so a 1-tick Sim skew while sprinting still nails the exact Sim segment to <2mm.
                const HeroSaberStampRecord* rec_a = nullptr;
                const HeroSaberStampRecord* rec_b = nullptr;
                for (const auto& r : ring_snap) {
                    if (!r.valid) continue;
                    if (r.seq == preferred_seq) rec_a = &r;
                    if (preferred_seq_b != 0ull && r.seq == preferred_seq_b) rec_b = &r;
                }
                if (rec_a && rec_a->has_wep_rows) {
                    float iw_pos[3] = {rec_a->wep_world_pos[0], rec_a->wep_world_pos[1], rec_a->wep_world_pos[2]};
                    float iw_rows[9]{};
                    std::memcpy(iw_rows, rec_a->wep_rows, sizeof(iw_rows));
                    if (rec_b && rec_b->has_wep_rows && preferred_alpha > 1e-4f) {
                        const float a = std::clamp(preferred_alpha, 0.0f, 1.0f);
                        for (int k = 0; k < 3; ++k) {
                            iw_pos[k] = rec_a->wep_world_pos[k] + a * (rec_b->wep_world_pos[k] - rec_a->wep_world_pos[k]);
                        }
                        slerp_rows_orthonormal(rec_a->wep_rows, rec_b->wep_rows, a, iw_rows);
                    }
                    const float dx = orig_tf[12] - iw_pos[0];
                    const float dy = orig_tf[13] - iw_pos[1];
                    const float dz = orig_tf[14] - iw_pos[2];
                    if (std::isfinite(dx) && std::isfinite(dy) && std::isfinite(dz) &&
                        (dx * dx + dy * dy + dz * dz) <= 0.1600f) {  // <= 40cm (supports Darth Maul double-bladed staff)
                        const float ox = dx * iw_rows[0] + dy * iw_rows[1] + dz * iw_rows[2];
                        const float oy = dx * iw_rows[3] + dy * iw_rows[4] + dz * iw_rows[5];
                        const float oz = dx * iw_rows[6] + dy * iw_rows[7] + dz * iw_rows[8];
                        size_t target_slot = g_hero_saber_graph_cache.size();
                        for (size_t ci = 0; ci < g_hero_saber_graph_cache.size(); ++ci) {
                            if (g_hero_saber_graph_cache[ci].emitter == emitter_graph) {
                                target_slot = ci;
                                break;
                            }
                            if (target_slot == g_hero_saber_graph_cache.size() &&
                                g_hero_saber_graph_cache[ci].emitter == 0u) {
                                target_slot = ci;
                            }
                        }
                        if (target_slot == g_hero_saber_graph_cache.size()) {
                            target_slot = 0u;
                            for (size_t ci = 1; ci < g_hero_saber_graph_cache.size(); ++ci) {
                                if (g_hero_saber_graph_cache[ci].last_seen_ms <
                                    g_hero_saber_graph_cache[target_slot].last_seen_ms) {
                                    target_slot = ci;
                                }
                            }
                        }
                        auto& ce = g_hero_saber_graph_cache[target_slot];
                        ce.emitter = emitter_graph;
                        ce.local_off[0] = ox;
                        ce.local_off[1] = oy;
                        ce.local_off[2] = oz;
                        ce.has_local_off = true;
                        ce.last_seen_ms = now_ms;
                    }
                }
            } else {
                // Not paired with a matched EmitterMesh right now: either a 1-tick Sim skew
                // during high-speed sprinting (match via learned local offset <=4.5cm) OR an
                // unrelated world/spark EmitterGraph (strictly rejected when local_mesh_cnt > 0).
                for (auto& ce : g_hero_saber_graph_cache) {
                    if (ce.emitter == emitter_graph && ce.has_local_off &&
                        now_ms >= ce.last_seen_ms && (now_ms - ce.last_seen_ms) <= 250ull) {
                        std::memcpy(calibrated_offset, ce.local_off, sizeof(calibrated_offset));
                        use_calibrated_offset = true;
                        allow_patch = true;
                        break;
                    }
                }
                if (!allow_patch && local_mesh_cnt == 0u) {
                    allow_patch = true;
                }
            }
        }

        if (allow_patch) {
            float patched_tf[16]{};
            uint64_t matched_seq = 0ull, matched_seq_b = 0ull;
            float matched_alpha = 0.0f;
            float match_err = 999.0f;
            float shift_m = 0.0f;
            const float match_lim = use_calibrated_offset ? 0.045f : (preferred_seq != 0ull ? 0.45f : 0.10f);
            const float tight_lim = (preferred_seq != 0ull) ? 0.0f : 0.035f;
            const float* off_ptr = use_calibrated_offset ? calibrated_offset : nullptr;
            if (compute_hero_emitter_saber_catchup_transform(
                    ring_snap.data(), ring_snap.size(), now_ms, orig_tf,
                    match_lim, tight_lim, preferred_seq, cur_tgt, cur_vr_rows,
                    patched_tf, &matched_seq, &match_err, &shift_m, off_ptr,
                    preferred_seq_b, preferred_alpha, &matched_seq_b, &matched_alpha)) {
                mem::safe_write(emitter_graph + engine::offsets::kEmitterMeshTransformOffset,
                                patched_tf, sizeof(patched_tf));
                if (try_record_bone_diag_once(g_logged_emitter_graph_cu_count, g_logged_emitter_graph_cu_keys,
                                              static_cast<uint64_t>(emitter_graph))) {
                    uintptr_t vt = 0;
                    mem::safe_read(emitter_graph, &vt, sizeof(vt));
                    const uintptr_t mb_base = engine::symbols().module_base;
                    const uintptr_t vt_rva = (mb_base != 0 && vt >= mb_base) ? (vt - mb_base) : vt;
                    log::write("camera_hook: 3P Hero EmitterGraph 90Hz catchup [PATCHED]: e=0x%llX vt=+0x%llX seq=%llu->%llu(a=%.2f pref=%llu cal=%d) err=%.3fm dT=%.3fm (%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                               static_cast<unsigned long long>(emitter_graph),
                               static_cast<unsigned long long>(vt_rva),
                               static_cast<unsigned long long>(matched_seq),
                               static_cast<unsigned long long>(matched_seq_b),
                               matched_alpha,
                               static_cast<unsigned long long>(preferred_seq),
                               use_calibrated_offset ? 1 : 0,
                               match_err, shift_m,
                               orig_tf[12], orig_tf[13], orig_tf[14],
                               patched_tf[12], patched_tf[13], patched_tf[14]);
                }
            }
        }
    }

    g_orig_emitter_graph_pack_gpu(emitter_graph, gpu_slot, data_offset);
}

}  // namespace

bool install_camera_hook(CameraPoseProvider provider) {
    if (g_installed) {
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        g_provider = std::move(provider);
    }

    const uintptr_t target_va = engine::symbols().render_view_update_fn;
    if (target_va == 0) {
        log::write("camera_hook: skipped (RenderView::update AOB not resolved)");
        return false;
    }

    g_rv_target = reinterpret_cast<void*>(target_va);
    const MH_STATUS st_c = MH_CreateHook(g_rv_target, reinterpret_cast<void*>(&detour_rv_update),
                                         reinterpret_cast<void**>(&g_orig_rv_update));
    const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(g_rv_target) : st_c;
    if (st_c != MH_OK || st_e != MH_OK) {
        log::write("camera_hook: MinHook failed at %p (create=%s enable=%s)",
                   g_rv_target, MH_StatusToString(st_c), MH_StatusToString(st_e));
        return false;
    }

    g_installed = true;
    log::write("camera_hook: installed RenderView::update hook at %p", g_rv_target);

    const uintptr_t mrc_va = engine::symbols().model_render_cache_draw_fn;
    if (mrc_va != 0) {
        void* mrc_tgt = reinterpret_cast<void*>(mrc_va);
        if (MH_CreateHook(mrc_tgt, reinterpret_cast<void*>(&detour_mrc_draw),
                          reinterpret_cast<void**>(&g_orig_mrc_draw)) == MH_OK &&
            MH_EnableHook(mrc_tgt) == MH_OK) {
            g_mrc_draw_target = mrc_tgt;
            log::write("camera_hook: installed ModelRenderCache::draw hook at %p (per-eye 1P stereo fix)",
                       g_mrc_draw_target);
        } else {
            log::write("camera_hook: ModelRenderCache::draw MinHook failed at %p (using RenderView fallback)",
                       mrc_tgt);
        }
    } else {
        log::write("camera_hook: ModelRenderCache::draw AOB not resolved (using RenderView fallback)");
    }

    const uintptr_t mrc_filter_va = engine::symbols().model_render_cache_apply_view_filter_fn;
    if (mrc_filter_va != 0) {
        void* flt_tgt = reinterpret_cast<void*>(mrc_filter_va);
        if (MH_CreateHook(flt_tgt, reinterpret_cast<void*>(&detour_mrc_apply_view_filter),
                          reinterpret_cast<void**>(&g_orig_mrc_apply_view_filter)) == MH_OK &&
            MH_EnableHook(flt_tgt) == MH_OK) {
            g_mrc_apply_view_filter_target = flt_tgt;
            log::write("camera_hook: installed ModelRenderCache::applyViewFilterToMeshModel hook at %p (3P Hero weapon/arm main-view un-exclude)",
                       g_mrc_apply_view_filter_target);
        } else {
            log::write("camera_hook: ModelRenderCache::applyViewFilterToMeshModel MinHook failed at %p", flt_tgt);
        }
    } else {
        log::write("camera_hook: ModelRenderCache::applyViewFilterToMeshModel AOB not resolved");
    }

    const uintptr_t mrc_bones_va = engine::symbols().model_render_cache_upload_bones_fn;
    if (mrc_bones_va != 0) {
        void* bones_tgt = reinterpret_cast<void*>(mrc_bones_va);
        if (MH_CreateHook(bones_tgt, reinterpret_cast<void*>(&detour_mrc_upload_bones),
                          reinterpret_cast<void**>(&g_orig_mrc_upload_bones)) == MH_OK &&
            MH_EnableHook(bones_tgt) == MH_OK) {
            g_mrc_upload_bones_target = bones_tgt;
            log::write("camera_hook: installed ModelRenderCache::uploadSkinningBones hook at %p (3P Hero per-view 6DOF arm+hand reveal)",
                       g_mrc_upload_bones_target);
        } else {
            log::write("camera_hook: ModelRenderCache::uploadSkinningBones MinHook failed at %p", bones_tgt);
        }
    } else {
        log::write("camera_hook: ModelRenderCache::uploadSkinningBones AOB not resolved");
    }

    const uintptr_t cloth_stream_va = engine::symbols().cloth_get_render_stream_fn;
    if (cloth_stream_va != 0) {
        void* cloth_tgt = reinterpret_cast<void*>(cloth_stream_va);
        if (MH_CreateHook(cloth_tgt, reinterpret_cast<void*>(&detour_cloth_get_stream),
                          reinterpret_cast<void**>(&g_orig_cloth_get_stream)) == MH_OK &&
            MH_EnableHook(cloth_tgt) == MH_OK) {
            g_cloth_stream_target = cloth_tgt;
            log::write("camera_hook: installed Cloth::getRenderStream hook at %p (3P Hero main-view cloth fallback to GPU skinning)",
                       g_cloth_stream_target);
        } else {
            log::write("camera_hook: Cloth::getRenderStream MinHook failed at %p", cloth_tgt);
        }
    } else {
        log::write("camera_hook: Cloth::getRenderStream AOB not resolved");
    }

    const uintptr_t cam3p_va = engine::symbols().soldier_3p_cam_compute_fn;
    if (cam3p_va != 0) {
        void* cam3p_tgt = reinterpret_cast<void*>(cam3p_va);
        if (MH_CreateHook(cam3p_tgt, reinterpret_cast<void*>(&detour_3p_cam_compute),
                          reinterpret_cast<void**>(&g_orig_3p_cam_compute)) == MH_OK &&
            MH_EnableHook(cam3p_tgt) == MH_OK) {
            g_3p_cam_target = cam3p_tgt;
            log::write("camera_hook: installed SoldierThirdPersonCamera::computeTransform hook at %p (1P heroes/reinforcements)",
                       g_3p_cam_target);
        } else {
            log::write("camera_hook: SoldierThirdPersonCamera::computeTransform MinHook failed at %p",
                       cam3p_tgt);
        }
    } else {
        log::write("camera_hook: SoldierThirdPersonCamera::computeTransform AOB not resolved");
    }

    const uintptr_t fill3p_va = engine::symbols().soldier_3p_fill_sim_state_fn;
    if (fill3p_va != 0) {
        void* fill3p_tgt = reinterpret_cast<void*>(fill3p_va);
        if (MH_CreateHook(fill3p_tgt, reinterpret_cast<void*>(&detour_3p_fill_sim_state),
                          reinterpret_cast<void**>(&g_orig_3p_fill_sim_state)) == MH_OK &&
            MH_EnableHook(fill3p_tgt) == MH_OK) {
            g_3p_fill_sim_target = fill3p_tgt;
            log::write("camera_hook: installed SoldierCameraComponent::fillThirdPersonSimState hook at %p (exact hero eye-center & 3P weapon tracker)",
                       g_3p_fill_sim_target);
        } else {
            log::write("camera_hook: SoldierCameraComponent::fillThirdPersonSimState MinHook failed at %p",
                       fill3p_tgt);
        }
    } else {
        log::write("camera_hook: SoldierCameraComponent::fillThirdPersonSimState AOB not resolved");
    }

    const uintptr_t wpn_sock_va = engine::symbols().soldier_weapon_update_sockets_fn;
    const uintptr_t sock_ch_va = engine::symbols().socket_attach_update_children_fn;
    if (wpn_sock_va != 0 && sock_ch_va != 0) {
        void* wpn_tgt = reinterpret_cast<void*>(wpn_sock_va);
        void* ch_tgt = reinterpret_cast<void*>(sock_ch_va);
        if (MH_CreateHook(wpn_tgt, reinterpret_cast<void*>(&detour_weapon_update_sockets),
                          reinterpret_cast<void**>(&g_orig_weapon_update_sockets)) == MH_OK &&
            MH_EnableHook(wpn_tgt) == MH_OK &&
            MH_CreateHook(ch_tgt, reinterpret_cast<void*>(&detour_socket_update_children),
                          reinterpret_cast<void**>(&g_orig_socket_update_children)) == MH_OK &&
            MH_EnableHook(ch_tgt) == MH_OK) {
            g_weapon_sockets_target = wpn_tgt;
            g_socket_children_target = ch_tgt;
            log::write("camera_hook: installed 3P Hero weapon socket hooks (updateSockets=%p updateChildren=%p)",
                       g_weapon_sockets_target, g_socket_children_target);
        } else {
            if (g_orig_weapon_update_sockets) {
                MH_DisableHook(wpn_tgt);
                MH_RemoveHook(wpn_tgt);
                g_orig_weapon_update_sockets = nullptr;
            }
            log::write("camera_hook: 3P Hero weapon socket MinHook failed");
        }
    }

    const uintptr_t mt_bone_va = engine::symbols().multi_transform_get_bone_fn;
    if (mt_bone_va != 0) {
        void* mt_tgt = reinterpret_cast<void*>(mt_bone_va);
        if (MH_CreateHook(mt_tgt, reinterpret_cast<void*>(&detour_multi_transform_get_bone),
                          reinterpret_cast<void**>(&g_orig_multi_transform_get_bone)) == MH_OK &&
            MH_EnableHook(mt_tgt) == MH_OK) {
            g_multi_transform_get_bone_target = mt_tgt;
            log::write("camera_hook: installed MultiTransform::getBoneTransform hook at %p (3P Hero lightsaber/melee 6DOF attachments)",
                       g_multi_transform_get_bone_target);
        } else {
            log::write("camera_hook: MultiTransform::getBoneTransform MinHook failed at %p", mt_tgt);
        }
    } else {
        log::write("camera_hook: MultiTransform::getBoneTransform AOB not resolved");
    }

    const uintptr_t sub_upd_va = engine::symbols().subset_transform_update_fn;
    if (sub_upd_va != 0) {
        void* sub_tgt = reinterpret_cast<void*>(sub_upd_va);
        if (MH_CreateHook(sub_tgt, reinterpret_cast<void*>(&detour_subset_transform_update),
                          reinterpret_cast<void**>(&g_orig_subset_transform_update)) == MH_OK &&
            MH_EnableHook(sub_tgt) == MH_OK) {
            g_subset_transform_update_target = sub_tgt;
            log::write("camera_hook: installed SubsetTransform::update hook at %p (3P Hero skinned sub-model attachments)",
                       g_subset_transform_update_target);
        } else {
            log::write("camera_hook: SubsetTransform::update MinHook failed at %p", sub_tgt);
        }
    } else {
        log::write("camera_hook: SubsetTransform::update AOB not resolved");
    }

    const uintptr_t ant_bone_va = engine::symbols().ant_get_bone_transform_fn;
    const uintptr_t ga_out_va = engine::symbols().game_anim_update_bone_outputs_fn;
    const uintptr_t ga_bnd_va = engine::symbols().game_anim_update_bound_entity_fn;
    if (ant_bone_va != 0 && ga_out_va != 0 && ga_bnd_va != 0) {
        void* ant_tgt = reinterpret_cast<void*>(ant_bone_va);
        void* out_tgt = reinterpret_cast<void*>(ga_out_va);
        void* bnd_tgt = reinterpret_cast<void*>(ga_bnd_va);
        const bool ok_ant = MH_CreateHook(ant_tgt, reinterpret_cast<void*>(&detour_ant_get_bone_transform),
                                          reinterpret_cast<void**>(&g_orig_ant_get_bone_transform)) == MH_OK &&
                            MH_EnableHook(ant_tgt) == MH_OK;
        const bool ok_out = ok_ant &&
                            MH_CreateHook(out_tgt, reinterpret_cast<void*>(&detour_game_anim_update_bone_outputs),
                                          reinterpret_cast<void**>(&g_orig_game_anim_bone_outputs)) == MH_OK &&
                            MH_EnableHook(out_tgt) == MH_OK;
        const bool ok_bnd = ok_out &&
                            MH_CreateHook(bnd_tgt, reinterpret_cast<void*>(&detour_game_anim_update_bound_entity),
                                          reinterpret_cast<void**>(&g_orig_game_anim_bound_entity)) == MH_OK &&
                            MH_EnableHook(bnd_tgt) == MH_OK;
        if (ok_bnd) {
            g_ant_get_bone_target = ant_tgt;
            g_game_anim_bone_outputs_target = out_tgt;
            g_game_anim_bound_entity_target = bnd_tgt;
            log::write("camera_hook: installed 3P Hero GameAnimatable bone-output hooks (getBone=%p outputs=%p bound=%p)",
                       g_ant_get_bone_target, g_game_anim_bone_outputs_target, g_game_anim_bound_entity_target);
        } else {
            if (ok_out) {
                MH_DisableHook(out_tgt);
                MH_RemoveHook(out_tgt);
                g_orig_game_anim_bone_outputs = nullptr;
            }
            if (ok_ant) {
                MH_DisableHook(ant_tgt);
                MH_RemoveHook(ant_tgt);
                g_orig_ant_get_bone_transform = nullptr;
            }
            log::write("camera_hook: 3P Hero GameAnimatable bone-output MinHook failed");
        }
    }

    const uintptr_t tqe_upd_va = engine::symbols().transform_query_update_fn;
    if (tqe_upd_va != 0) {
        void* upd_tgt = reinterpret_cast<void*>(tqe_upd_va);
        if (MH_CreateHook(upd_tgt, reinterpret_cast<void*>(&detour_transform_query_update),
                          reinterpret_cast<void**>(&g_orig_transform_query_update)) == MH_OK &&
            MH_EnableHook(upd_tgt) == MH_OK) {
            g_transform_query_update_target = upd_tgt;
            log::write("camera_hook: installed 3P Hero TransformQueryEntity observer hook (upd=%p)",
                       g_transform_query_update_target);
        } else {
            log::write("camera_hook: 3P Hero TransformQueryEntity MinHook failed");
        }
    }

    const uintptr_t em_mesh_va = engine::symbols().emitter_mesh_build_fn;
    if (em_mesh_va != 0) {
        void* em_tgt = reinterpret_cast<void*>(em_mesh_va);
        if (MH_CreateHook(em_tgt, reinterpret_cast<void*>(&detour_emitter_mesh_build),
                          reinterpret_cast<void**>(&g_orig_emitter_mesh_build)) == MH_OK &&
            MH_EnableHook(em_tgt) == MH_OK) {
            g_emitter_mesh_build_target = em_tgt;
            log::write("camera_hook: installed EmitterMesh::build hook at %p (90Hz 3P Hero saber mesh catch-up)",
                       g_emitter_mesh_build_target);
        } else {
            log::write("camera_hook: EmitterMesh::build MinHook failed at %p", em_tgt);
        }
    } else {
        log::write("camera_hook: EmitterMesh::build AOB not resolved");
    }

    const uintptr_t em_gpu_va = engine::symbols().emitter_graph_pack_gpu_fn;
    if (em_gpu_va != 0) {
        void* eg_tgt = reinterpret_cast<void*>(em_gpu_va);
        if (MH_CreateHook(eg_tgt, reinterpret_cast<void*>(&detour_emitter_graph_pack_gpu),
                          reinterpret_cast<void**>(&g_orig_emitter_graph_pack_gpu)) == MH_OK &&
            MH_EnableHook(eg_tgt) == MH_OK) {
            g_emitter_graph_pack_gpu_target = eg_tgt;
            log::write("camera_hook: installed EmitterGraph::packGpuData hook at %p (90Hz 3P Hero saber blade/glow catch-up)",
                       g_emitter_graph_pack_gpu_target);
        } else {
            log::write("camera_hook: EmitterGraph::packGpuData MinHook failed at %p", eg_tgt);
        }
    } else {
        log::write("camera_hook: EmitterGraph::packGpuData AOB not resolved");
    }
    return true;
}

void remove_camera_hook() {
    if (!g_installed) return;
    if (g_emitter_graph_pack_gpu_target) {
        MH_DisableHook(g_emitter_graph_pack_gpu_target);
        MH_RemoveHook(g_emitter_graph_pack_gpu_target);
        g_emitter_graph_pack_gpu_target = nullptr;
    }
    if (g_emitter_mesh_build_target) {
        MH_DisableHook(g_emitter_mesh_build_target);
        MH_RemoveHook(g_emitter_mesh_build_target);
        g_emitter_mesh_build_target = nullptr;
    }
    if (g_transform_query_update_target) {
        MH_DisableHook(g_transform_query_update_target);
        MH_RemoveHook(g_transform_query_update_target);
        g_transform_query_update_target = nullptr;
    }
    if (g_game_anim_bound_entity_target) {
        MH_DisableHook(g_game_anim_bound_entity_target);
        MH_RemoveHook(g_game_anim_bound_entity_target);
        g_game_anim_bound_entity_target = nullptr;
    }
    if (g_game_anim_bone_outputs_target) {
        MH_DisableHook(g_game_anim_bone_outputs_target);
        MH_RemoveHook(g_game_anim_bone_outputs_target);
        g_game_anim_bone_outputs_target = nullptr;
    }
    if (g_ant_get_bone_target) {
        MH_DisableHook(g_ant_get_bone_target);
        MH_RemoveHook(g_ant_get_bone_target);
        g_ant_get_bone_target = nullptr;
    }
    if (g_subset_transform_update_target) {
        MH_DisableHook(g_subset_transform_update_target);
        MH_RemoveHook(g_subset_transform_update_target);
        g_subset_transform_update_target = nullptr;
    }
    if (g_multi_transform_get_bone_target) {
        MH_DisableHook(g_multi_transform_get_bone_target);
        MH_RemoveHook(g_multi_transform_get_bone_target);
        g_multi_transform_get_bone_target = nullptr;
    }
    if (g_socket_children_target) {
        MH_DisableHook(g_socket_children_target);
        MH_RemoveHook(g_socket_children_target);
        g_socket_children_target = nullptr;
    }
    if (g_weapon_sockets_target) {
        MH_DisableHook(g_weapon_sockets_target);
        MH_RemoveHook(g_weapon_sockets_target);
        g_weapon_sockets_target = nullptr;
    }
    if (g_3p_fill_sim_target) {
        MH_DisableHook(g_3p_fill_sim_target);
        MH_RemoveHook(g_3p_fill_sim_target);
        g_3p_fill_sim_target = nullptr;
    }
    if (g_3p_cam_target) {
        MH_DisableHook(g_3p_cam_target);
        MH_RemoveHook(g_3p_cam_target);
        g_3p_cam_target = nullptr;
    }
    if (g_cloth_stream_target) {
        MH_DisableHook(g_cloth_stream_target);
        MH_RemoveHook(g_cloth_stream_target);
        g_cloth_stream_target = nullptr;
    }
    if (g_mrc_upload_bones_target) {
        MH_DisableHook(g_mrc_upload_bones_target);
        MH_RemoveHook(g_mrc_upload_bones_target);
        g_mrc_upload_bones_target = nullptr;
    }
    if (g_mrc_apply_view_filter_target) {
        MH_DisableHook(g_mrc_apply_view_filter_target);
        MH_RemoveHook(g_mrc_apply_view_filter_target);
        g_mrc_apply_view_filter_target = nullptr;
    }
    if (g_mrc_draw_target) {
        MH_DisableHook(g_mrc_draw_target);
        MH_RemoveHook(g_mrc_draw_target);
        g_mrc_draw_target = nullptr;
    }
    if (g_rv_target) {
        MH_DisableHook(g_rv_target);
        MH_RemoveHook(g_rv_target);
        g_rv_target = nullptr;
    }
    g_installed = false;
}

void set_camera_override_active(bool active) {
    g_override_active.store(active, std::memory_order_relaxed);
    if (!active) {
        g_hero_1p_active_ms.store(0, std::memory_order_relaxed);
        clear_hero_3p_weapon_mesh_delta();
        reset_camera_patch_history();
    }
}

void set_force_1p_heroes(bool enabled) {
    g_force_1p_heroes.store(enabled, std::memory_order_relaxed);
    if (!enabled) {
        g_hero_1p_active_ms.store(0, std::memory_order_relaxed);
        g_hero_3p_mesh_restore_countdown.store(0u, std::memory_order_relaxed);
        publish_hero_3p_targets(nullptr, 0u);
        clear_hero_3p_weapon_mesh_delta();
        g_hero_3p_mrc_watch_active.store(false, std::memory_order_release);
        g_local_3p_char_mrc.store(0, std::memory_order_release);
        g_local_3p_char_body_mm.store(0, std::memory_order_release);
        g_local_3p_pose_provider.store(0, std::memory_order_release);
        g_local_3p_extra_saber_pose_prov.store(0, std::memory_order_release);
        clear_hero_saber_stamp_ring();
        reset_hero_saber_visual_tqes();
        g_hero_3p_hero_bone_attach_hits.store(0ull, std::memory_order_release);
        g_local_3p_anim_inst.store(0, std::memory_order_release);
        g_local_3p_weapon.store(0, std::memory_order_release);
        g_local_3p_weapon_count.store(0u, std::memory_order_release);
        for (auto& w : g_local_3p_weapons) {
            w.store(0, std::memory_order_relaxed);
        }
        g_hero_3p_using_body_fallback.store(false, std::memory_order_release);
        g_local_3p_weapon_ms.store(0, std::memory_order_release);
        g_local_3p_skel_asset.store(0, std::memory_order_release);
        {
            std::lock_guard<std::mutex> mlock(g_mrc_1p_draw_mutex);
            for (auto& ce : g_hero_bone_upload_cache) {
                ce = HeroArmSkinningUploadCacheEntry{};
            }
        }
        std::lock_guard<std::mutex> lock(g_3p_shoulder_mutex);
        g_3p_shoulder.valid = false;
    }
    log::write("camera_hook: vr_force_1p_heroes -> %d", enabled ? 1 : 0);
}

void set_hero_1p_offsets(float fwd_m, float up_m) {
    const float f = std::clamp(fwd_m, -0.20f, 0.60f);
    const float u = std::clamp(up_m, -0.30f, 0.50f);
    g_hero_1p_fwd_m.store(f, std::memory_order_relaxed);
    g_hero_1p_up_m.store(u, std::memory_order_relaxed);
}

uint64_t get_hero_1p_hits() {
    return g_hero_1p_hits.load(std::memory_order_relaxed);
}

uint64_t get_hero_1p_raw_calls() {
    return g_hero_1p_raw_calls.load(std::memory_order_relaxed);
}

bool is_hero_1p_active_recently(uint64_t now_ms) {
    if (!g_force_1p_heroes.load(std::memory_order_relaxed)) {
        return false;
    }
    const uint64_t ts = g_hero_1p_active_ms.load(std::memory_order_acquire);
    if (ts == 0) {
        return false;
    }
    const uint64_t now = (now_ms != 0) ? now_ms : GetTickCount64();
    return now >= ts && (now - ts) <= 150ull;
}

bool is_hero_3p_body_fallback_active() {
    return g_hero_3p_using_body_fallback.load(std::memory_order_acquire);
}

bool should_activate_hero_1p_camera(bool vr_active,
                                    bool force_1p,
                                    bool comfort_active,
                                    bool gameplay_active,
                                    const float target_pos[3],
                                    float arm_len,
                                    bool ortho) {
    if (!vr_active || !force_1p || comfort_active || !gameplay_active || !target_pos || !ortho) {
        return false;
    }
    if (!std::isfinite(target_pos[0]) || !std::isfinite(target_pos[1]) || !std::isfinite(target_pos[2]) ||
        target_pos[1] < -400.0f ||
        (std::fabs(target_pos[0]) + std::fabs(target_pos[2])) < 0.01f) {
        return false;
    }
    return std::isfinite(arm_len) && arm_len >= 0.15f && arm_len <= 8.0f;
}

float compute_vr_near_plane(float cur_near, bool reversed_z, bool hero_1p_active) {
    if (!reversed_z || !std::isfinite(cur_near) || cur_near <= 0.001f || cur_near > 0.25f) {
        return cur_near;
    }
    if (hero_1p_active) {
        return std::max(cur_near, 0.12f);
    }
    return std::min(cur_near, 0.040f);
}

bool get_observed_main_camera_pos(math::Vec3& out_pos) {
    const uint64_t ts = g_obs_cam_ms.load(std::memory_order_acquire);
    if (ts == 0) {
        return false;
    }
    const uint64_t now = GetTickCount64();
    if (now < ts || (now - ts) > 500ull) {
        return false;
    }
    const float x = g_obs_cam_x.load(std::memory_order_relaxed);
    const float y = g_obs_cam_y.load(std::memory_order_relaxed);
    const float z = g_obs_cam_z.load(std::memory_order_relaxed);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return false;
    }
    out_pos = {x, y, z};
    return true;
}

void disable_camera_for_process_exit_lockfree() {
    g_process_exiting.store(true, std::memory_order_release);
    g_override_active.store(false, std::memory_order_release);
    g_force_1p_heroes.store(false, std::memory_order_release);
    g_hero_1p_active_ms.store(0, std::memory_order_relaxed);
    g_fp_mesh_active_atomic.store(false, std::memory_order_release);
    g_fp_mesh_restore_countdown.store(0u, std::memory_order_relaxed);
    g_hero_3p_mesh_active_atomic.store(false, std::memory_order_release);
    g_hero_3p_mesh_restore_countdown.store(0u, std::memory_order_relaxed);
    g_hero_3p_mrc_watch_active.store(false, std::memory_order_release);
    g_hero_3p_mrc_count.store(0u, std::memory_order_release);
    g_local_3p_char_mrc.store(0, std::memory_order_release);
    g_local_3p_char_body_mm.store(0, std::memory_order_release);
    g_local_3p_pose_provider.store(0, std::memory_order_release);
    g_local_3p_extra_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_mrc.store(0, std::memory_order_release);
    g_hero_saber_stamp_ms.store(0ull, std::memory_order_release);
    g_hero_3p_hero_bone_attach_hits.store(0ull, std::memory_order_release);
    g_local_3p_anim_inst.store(0, std::memory_order_release);
    g_local_3p_weapon.store(0, std::memory_order_release);
    g_local_3p_weapon_count.store(0u, std::memory_order_release);
    g_hero_3p_using_body_fallback.store(false, std::memory_order_release);
    g_local_3p_weapon_ms.store(0, std::memory_order_release);
    g_local_3p_skel_asset.store(0, std::memory_order_release);
    g_hero_arm_valid_atomic.store(false, std::memory_order_release);
    g_obs_cam_ms.store(0, std::memory_order_relaxed);
}

void call_original_rv_update(uintptr_t rv, uint32_t mask, const char* debug_name) {
    invoke_rv_update_with_asym_frustum(rv, debug_name ? debug_name : "SWBF2VR", mask);
}

void record_camera_patch(const float base_tf[16],
                         const float patched_tf[16],
                         const xr::HeadAimTracking& aim,
                         uint64_t now_ms) {
    if (!base_tf || !patched_tf) return;
    const uint64_t ts = (now_ms != 0) ? now_ms : GetTickCount64();
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    push_patch_ring_locked(base_tf, base_tf, patched_tf, aim, ts, false);
}

void reset_camera_patch_history() {
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    g_has_patched = false;
    g_base_game_transform_ms = 0;
    g_last_patched_rv = 0;
    g_patch_ring_head = 0;
    g_patch_ring_count = 0;
    g_comfort_stabilizer.reset();
    g_last_comfort_tick_ms = 0;
    g_prev_comfort_active = false;
    g_comfort_active_flag.store(false, std::memory_order_relaxed);
    g_comfort_aim_lock_active.store(false, std::memory_order_release);
    g_comfort_vignette.store(0.0f, std::memory_order_relaxed);
    for (auto& e : g_patch_ring) {
        e = CameraPatchEntry{};
    }
    g_match_hits.store(0, std::memory_order_relaxed);
    g_match_aged_hits.store(0, std::memory_order_relaxed);
    g_match_misses.store(0, std::memory_order_relaxed);
}

void notify_camera_respawn() {
    g_hero_1p_active_ms.store(0, std::memory_order_relaxed);
    g_hero_3p_mesh_restore_countdown.store(0u, std::memory_order_relaxed);
    publish_hero_3p_targets(nullptr, 0u);
    clear_hero_3p_weapon_mesh_delta();
    g_hero_3p_mrc_watch_active.store(false, std::memory_order_release);
    g_local_3p_char_mrc.store(0, std::memory_order_release);
    g_local_3p_char_body_mm.store(0, std::memory_order_release);
    g_local_3p_pose_provider.store(0, std::memory_order_release);
    g_local_3p_extra_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_mrc.store(0, std::memory_order_release);
    g_hero_saber_stamp_ms.store(0ull, std::memory_order_release);
    reset_hero_saber_visual_tqes();
    g_logged_hero_tqe_cap_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_hero_tqe_cap_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_hero_3p_hero_bone_attach_hits.store(0ull, std::memory_order_release);
    g_local_3p_anim_inst.store(0, std::memory_order_release);
    g_local_3p_weapon.store(0, std::memory_order_release);
    g_local_3p_weapon_count.store(0u, std::memory_order_release);
    for (auto& w : g_local_3p_weapons) {
        w.store(0, std::memory_order_relaxed);
    }
    g_hero_3p_using_body_fallback.store(false, std::memory_order_release);
    g_local_3p_weapon_ms.store(0, std::memory_order_release);
    g_local_3p_skel_asset.store(0, std::memory_order_release);
    g_logged_3p_weapon_empty_ptr.store(0, std::memory_order_relaxed);
    g_logged_3p_capture_sig.store(0, std::memory_order_relaxed);
    g_logged_tm_bone_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_tm_bone_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_subset_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_subset_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_anim_bone_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_anim_bone_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_unparented_saber_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_unparented_saber_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_saber_catchup_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_saber_catchup_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_saber_catchup_patched_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_saber_catchup_patched_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_emitter_mesh_cu_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_emitter_mesh_cu_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_emitter_graph_cu_count.store(0u, std::memory_order_relaxed);
    for (auto& k : g_logged_emitter_graph_cu_keys) {
        k.store(0u, std::memory_order_relaxed);
    }
    g_logged_local_char_entries_sig.store(0u, std::memory_order_relaxed);
    g_logged_hero_3p_wpn_draw_once.store(false, std::memory_order_relaxed);
    g_logged_hero_3p_socket_once.store(false, std::memory_order_relaxed);
    g_logged_hero_3p_cull_once.store(false, std::memory_order_relaxed);
    g_logged_hero_3p_unexclude_once.store(false, std::memory_order_relaxed);
    g_logged_hero_arm_upload_once.store(false, std::memory_order_relaxed);
    g_logged_hero_wpn_upload_once.store(false, std::memory_order_relaxed);
    g_logged_hero_arm_body_mm.store(0, std::memory_order_relaxed);
    g_logged_hero_arm_fail_mm.store(0, std::memory_order_relaxed);
    g_logged_hero_body_filter_mm.store(0, std::memory_order_relaxed);
    g_logged_hero_cloth_suppress_inst.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> mlock(g_mrc_1p_draw_mutex);
        for (auto& ce : g_hero_bone_upload_cache) {
            ce = HeroArmSkinningUploadCacheEntry{};
        }
    }
    {
        std::lock_guard<std::mutex> lock(g_3p_shoulder_mutex);
        g_3p_shoulder.valid = false;
    }
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    g_has_patched = false;
    g_base_game_transform_ms = 0;
    g_comfort_stabilizer.notify_respawn();
    g_prev_comfort_active = false;
    g_comfort_active_flag.store(false, std::memory_order_relaxed);
    g_comfort_aim_lock_active.store(false, std::memory_order_release);
    g_comfort_vignette.store(0.0f, std::memory_order_relaxed);
}

bool is_death_camera_stabilized() {
    return g_comfort_active_flag.load(std::memory_order_relaxed);
}

bool get_camera_comfort_aim_lock(float& out_yaw, float& out_pitch) {
    if (!g_comfort_aim_lock_active.load(std::memory_order_acquire)) {
        return false;
    }
    out_yaw = g_comfort_aim_lock_yaw.load(std::memory_order_relaxed);
    out_pitch = g_comfort_aim_lock_pitch.load(std::memory_order_relaxed);
    return true;
}

float get_camera_comfort_vignette() {
    return g_comfort_vignette.load(std::memory_order_relaxed);
}

uint64_t get_death_stabilize_count() {
    return g_death_stabilize_events.load(std::memory_order_relaxed);
}

bool get_base_game_transform(float out_tf[16], uint64_t max_age_ms) {
    if (!out_tf) return false;
    const uint64_t now = GetTickCount64();
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    if (!g_has_patched) return false;
    if (max_age_ms > 0ull &&
        (g_base_game_transform_ms == 0ull || now < g_base_game_transform_ms ||
         (now - g_base_game_transform_ms) > max_age_ms)) {
        return false;
    }
    std::memcpy(out_tf, g_base_game_transform, sizeof(g_base_game_transform));
    return true;
}

bool match_camera_patch(const float cur_tf[16],
                        CameraPatchMatch& out_match,
                        uint64_t now_ms) {
    if (!cur_tf) return false;
    const uint64_t now = (now_ms != 0) ? now_ms : GetTickCount64();

    std::lock_guard<std::mutex> lock(g_patch_mutex);
    if (g_patch_ring_count == 0) {
        g_match_misses.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    bool found = false;
    size_t best_slot = 0;
    uint32_t best_age = 0;
    float best_diff = 1e9f;

    for (size_t age = 0; age < g_patch_ring_count; ++age) {
        const size_t slot = (g_patch_ring_head + kPatchRingSize - age) % kPatchRingSize;
        const auto& entry = g_patch_ring[slot];
        if (!entry.valid || now < entry.timestamp_ms || (now - entry.timestamp_ms) > 500ull) {
            continue;
        }
        static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
        float max_diff = 0.0f;
        bool valid_cmp = true;
        for (int idx : kActiveIdx) {
            if (!std::isfinite(cur_tf[idx]) || !std::isfinite(entry.patched_out[idx])) {
                valid_cmp = false;
                break;
            }
            const float d = std::fabs(cur_tf[idx] - entry.patched_out[idx]);
            if (d > max_diff) {
                max_diff = d;
            }
        }
        if (!valid_cmp) {
            continue;
        }
        if (max_diff == 0.0f) {
            found = true;
            best_slot = slot;
            best_age = static_cast<uint32_t>(age);
            best_diff = 0.0f;
            break;
        }
        if (max_diff < best_diff) {
            found = true;
            best_slot = slot;
            best_age = static_cast<uint32_t>(age);
            best_diff = max_diff;
        }
    }

    if (!found || best_diff > 1e-2f) {
        g_match_misses.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    const auto& winner = g_patch_ring[best_slot];
    std::memcpy(out_match.base_transform, winner.base_game_tf, sizeof(out_match.base_transform));
    out_match.aim = winner.aim;
    out_match.age = best_age;
    g_match_hits.fetch_add(1, std::memory_order_relaxed);
    if (best_age > 0) {
        g_match_aged_hits.fetch_add(1, std::memory_order_relaxed);
    }
    return true;
}

bool get_base_game_transform_if_matching(const float cur_tf[16], float out_tf[16]) {
    if (!cur_tf || !out_tf) return false;
    CameraPatchMatch m{};
    if (!match_camera_patch(cur_tf, m)) {
        return false;
    }
    std::memcpy(out_tf, m.base_transform, sizeof(m.base_transform));
    return true;
}

CameraMatchStats get_camera_match_stats() {
    CameraMatchStats s{};
    s.hits = g_match_hits.load(std::memory_order_relaxed);
    s.aged_hits = g_match_aged_hits.load(std::memory_order_relaxed);
    s.misses = g_match_misses.load(std::memory_order_relaxed);
    return s;
}

uint64_t get_camera_hook_hits() {
    return g_main_hits.load(std::memory_order_relaxed);
}

uint64_t get_fp_proj_fix_count() {
    return g_fp_proj_fixes.load(std::memory_order_relaxed);
}

uint64_t get_fp_cache_invalidations() {
    return g_fp_cache_invalidations.load(std::memory_order_relaxed);
}

uint64_t get_fp_mesh_transform_count() {
    return g_fp_mesh_transforms.load(std::memory_order_relaxed);
}

uint64_t get_fp_non_weapon_skipped_count() {
    return g_fp_non_weapon_skipped.load(std::memory_order_relaxed);
}

uint64_t get_hero_3p_weapon_mesh_count() {
    return g_hero_3p_weapon_mesh_hits.load(std::memory_order_relaxed);
}

uint64_t get_hero_3p_socket_transform_count() {
    return g_hero_3p_socket_hits.load(std::memory_order_relaxed);
}

uint64_t get_hero_3p_bone_attach_count() {
    return g_hero_3p_bone_attach_hits.load(std::memory_order_relaxed);
}

uint64_t get_hero_3p_weapon_unexclude_count() {
    return g_hero_3p_weapon_unexclude_hits.load(std::memory_order_relaxed);
}

uint64_t get_hero_3p_arm_reveal_count() {
    return g_hero_3p_arm_reveal_hits.load(std::memory_order_relaxed);
}

void update_hero_3p_weapon_mesh_delta(const float base_transform[16],
                                      const math::FirstPersonWeaponDelta& delta,
                                      float world_scale) {
    if (!base_transform || !g_force_1p_heroes.load(std::memory_order_acquire) ||
        !g_override_active.load(std::memory_order_acquire)) {
        clear_hero_3p_weapon_mesh_delta();
        return;
    }

    const uint64_t now_ms = GetTickCount64();
    const uint64_t wpn_ts = g_local_3p_weapon_ms.load(std::memory_order_acquire);
    const uint32_t mrc_cnt = g_hero_3p_mrc_count.load(std::memory_order_acquire);
    if (wpn_ts == 0 || now_ms < wpn_ts || (now_ms - wpn_ts) > 100ull || mrc_cnt == 0u) {
        clear_hero_3p_weapon_mesh_delta();
        return;
    }

    std::array<Hero3pTarget, kMaxHero3pWeaponMrcs> targets{};
    const uint32_t safe_cnt = std::min<uint32_t>(mrc_cnt, static_cast<uint32_t>(kMaxHero3pWeaponMrcs));
    bool any_body_only = false;
    for (uint32_t i = 0; i < safe_cnt; ++i) {
        targets[i].mrc = g_hero_3p_mrcs[i].load(std::memory_order_relaxed);
        targets[i].filter_mesh_model = g_hero_3p_mesh_filters[i].load(std::memory_order_relaxed);
        targets[i].mesh_inst = g_hero_3p_mesh_insts[i].load(std::memory_order_relaxed);
        targets[i].is_body_only = (g_hero_3p_body_only_flags[i].load(std::memory_order_relaxed) != 0u);
        if (targets[i].is_body_only) {
            any_body_only = true;
        }
    }
    const uintptr_t char_mrc = g_local_3p_char_mrc.load(std::memory_order_acquire);
    const uintptr_t char_body_mm = g_local_3p_char_body_mm.load(std::memory_order_acquire);

    // Read the primary 3P weapon's untouched Frostbite world pivot under g_mrc_1p_draw_mutex
    // (preserving lock order g_mrc_1p_draw_mutex -> g_fp_mesh_mutex, and avoiding any race with
    // temporary in-place transforms inside detour_mrc_draw).
    // CRITICAL: Skinned 3P weapon MeshModels (e.g. Leia's 44-bone weapon MeshModel) keep
    // CurTransform (+0x130) & bone[0] at the character's FEET while vertices are skinned to
    // hand bones ~1.2m higher! Frostbite computes each MeshInstance's exact live local AABB
    // (mesh_inst+0x00 min, +0x10 max, verified at 0x140E6A2EC) in CurTransform space every frame.
    bool have_orig_pos = false;
    bool have_orig_hand_basis = false;
    bool have_orig_hips = false;
    uint32_t wpn_pivot_src = 0u;
    uint32_t lod_part_cnt = 0u;
    uint32_t lod_first_bone = 0xFFFFu;
    float orig_pos[3]{};
    float prev_orig_pos[3]{};
    float orig_hand_basis[9]{};
    float orig_hips_pos[3]{};
    float aabb_size[3]{};
    // Exact Frostbite 0x140E69FEE skinning-bounds computation directly from MeshSetLod's
    // bonePartIndices (+0x98) & bonePartAABBs (+0xA0) multiplied by MeshModel::boneMatrices (+0x1B0).
    // Works on EVERY frame even when Frostbite has not refreshed MeshInstance +0x00/+0x10.
    auto try_read_lod_skinned_aabb_pos = [&](uintptr_t inst_addr, uintptr_t mesh_addr,
                                             float out_cur[3], float out_sz[3],
                                             uint32_t& out_src, uint32_t& out_parts, uint32_t& out_b0) -> bool {
        if (!is_user_ptr(inst_addr) || !is_user_ptr(mesh_addr)) {
            return false;
        }
        uintptr_t mesh_set = 0;
        uintptr_t lod0 = 0;
        if (!mem::safe_read(inst_addr + engine::offsets::kMeshInstanceMeshSetOffset, &mesh_set, sizeof(mesh_set)) ||
            !is_user_ptr(mesh_set) ||
            !mem::safe_read(mesh_set + engine::offsets::kMeshSetLod0Offset, &lod0, sizeof(lod0)) ||
            !is_user_ptr(lod0)) {
            return false;
        }
        uint16_t part_cnt = 0u;
        uintptr_t idx_ptr = 0;
        uintptr_t aabb_ptr = 0;
        mem::safe_read(lod0 + engine::offsets::kMeshSetLodBonePartCountOffset, &part_cnt, sizeof(part_cnt));
        mem::safe_read(lod0 + engine::offsets::kMeshSetLodBonePartIndicesOffset, &idx_ptr, sizeof(idx_ptr));
        mem::safe_read(lod0 + engine::offsets::kMeshSetLodBonePartAabbsOffset, &aabb_ptr, sizeof(aabb_ptr));

        uintptr_t bones_ptr = 0;
        uint32_t bone_cnt = 0u;
        uintptr_t org_ptr = 0;
        uint8_t bones_local = 0u;
        mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset, &bones_ptr, sizeof(bones_ptr));
        mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneCountOffset, &bone_cnt, sizeof(bone_cnt));
        mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset, &org_ptr, sizeof(org_ptr));
        mem::safe_read(mesh_addr + engine::offsets::kMeshModelBonesAreLocalOffset, &bones_local, sizeof(bones_local));

        if (part_cnt > 0u && part_cnt <= 256u && is_user_ptr(idx_ptr) && is_user_ptr(aabb_ptr) &&
            is_user_ptr(bones_ptr) && bone_cnt > 0u && bone_cnt <= 512u) {
            float org[4]{};
            const float* org_opt = nullptr;
            if (is_user_ptr(org_ptr) && mem::safe_read(org_ptr, org, sizeof(org)) &&
                std::isfinite(org[0]) && std::isfinite(org[1]) && std::isfinite(org[2])) {
                org_opt = org;
            }
            float wmin[3] = {1e30f, 1e30f, 1e30f};
            float wmax[3] = {-1e30f, -1e30f, -1e30f};
            uint32_t valid_parts = 0u;
            uint32_t first_b = 0xFFFFu;
            for (uint16_t p = 0; p < part_cnt; ++p) {
                uint16_t bi = 0u;
                float paabb[8]{};
                if (!mem::safe_read(idx_ptr + static_cast<uintptr_t>(p) * 2ull, &bi, sizeof(bi)) ||
                    !mem::safe_read(aabb_ptr + static_cast<uintptr_t>(p) * 32ull, paabb, sizeof(paabb))) {
                    continue;
                }
                const uint32_t clamped_bi = (static_cast<uint32_t>(bi) < bone_cnt)
                    ? static_cast<uint32_t>(bi)
                    : (bone_cnt - 1u);
                float bone_mat[12]{};
                if (!mem::safe_read(bones_ptr + static_cast<uintptr_t>(clamped_bi) * 48ull, bone_mat, sizeof(bone_mat))) {
                    continue;
                }
                float pmin[3]{};
                float pmax[3]{};
                if (!math::transform_aabb_by_frostbite_bone_3x4(paabb, paabb + 4, bone_mat, org_opt, pmin, pmax)) {
                    continue;
                }
                if (first_b == 0xFFFFu) {
                    first_b = clamped_bi;
                }
                for (int k = 0; k < 3; ++k) {
                    wmin[k] = std::min(wmin[k], pmin[k]);
                    wmax[k] = std::max(wmax[k], pmax[k]);
                }
                ++valid_parts;
            }
            if (valid_parts > 0u) {
                float mid[3] = {
                    0.5f * (wmin[0] + wmax[0]),
                    0.5f * (wmin[1] + wmax[1]),
                    0.5f * (wmin[2] + wmax[2]),
                };
                float sz[3] = {wmax[0] - wmin[0], wmax[1] - wmin[1], wmax[2] - wmin[2]};
                if (bones_local != 0u) {
                    float cur_tf[16]{};
                    if (!mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset, cur_tf, sizeof(cur_tf))) {
                        return false;
                    }
                    float world_mid[3]{};
                    math::transform_frostbite_point3(mid, cur_tf, world_mid);
                    std::memcpy(mid, world_mid, sizeof(mid));
                }
                const float dx = mid[0] - base_transform[12];
                const float dy = mid[1] - base_transform[13];
                const float dz = mid[2] - base_transform[14];
                if (std::isfinite(mid[0]) && std::isfinite(mid[1]) && std::isfinite(mid[2]) &&
                    sz[0] <= 6.0f && sz[1] <= 6.0f && sz[2] <= 6.0f &&
                    (dx * dx + dy * dy + dz * dz) <= 16.0f) {
                    std::memcpy(out_cur, mid, sizeof(mid));
                    std::memcpy(out_sz, sz, sizeof(sz));
                    out_src = 2u;
                    out_parts = valid_parts;
                    out_b0 = first_b;
                    return true;
                }
            }
        }
        // Rigid MeshSetLod fallback: static AABB at lod0+0x00/+0x10 transformed by CurTransform.
        float lmin[4]{};
        float lmax[4]{};
        float cur_tf[16]{};
        if (mem::safe_read(lod0 + engine::offsets::kMeshSetLodAabbMinOffset, lmin, sizeof(lmin)) &&
            mem::safe_read(lod0 + engine::offsets::kMeshSetLodAabbMaxOffset, lmax, sizeof(lmax)) &&
            mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset, cur_tf, sizeof(cur_tf)) &&
            math::compute_mesh_instance_aabb_world_center(lmin, lmax, cur_tf, out_cur, out_sz)) {
            const float dx = out_cur[0] - base_transform[12];
            const float dy = out_cur[1] - base_transform[13];
            const float dz = out_cur[2] - base_transform[14];
            if (dx * dx + dy * dy + dz * dz <= 16.0f && dy > -1.00f) {
                out_src = 3u;
                out_parts = 0u;
                out_b0 = 0xFFFFu;
                return true;
            }
        }
        return false;
    };
    auto try_read_inst_aabb_pos = [&](uintptr_t inst_addr, uintptr_t mesh_addr,
                                      float out_cur[3], float out_prev[3], float out_sz[3]) -> bool {
        if (!is_user_ptr(inst_addr) || !is_user_ptr(mesh_addr)) {
            return false;
        }
        float aabb_min[4]{};
        float aabb_max[4]{};
        float cur_tf[16]{};
        if (!mem::safe_read(inst_addr + engine::offsets::kMeshInstanceAabbMinOffset, aabb_min, sizeof(aabb_min)) ||
            !mem::safe_read(inst_addr + engine::offsets::kMeshInstanceAabbMaxOffset, aabb_max, sizeof(aabb_max)) ||
            !mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset, cur_tf, sizeof(cur_tf))) {
            return false;
        }
        if (!math::compute_mesh_instance_aabb_world_center(aabb_min, aabb_max, cur_tf, out_cur, out_sz)) {
            return false;
        }
        const float dx = out_cur[0] - base_transform[12];
        const float dy = out_cur[1] - base_transform[13];
        const float dz = out_cur[2] - base_transform[14];
        if (dx * dx + dy * dy + dz * dz > 16.0f) {
            return false;
        }
        out_prev[0] = out_cur[0];
        out_prev[1] = out_cur[1];
        out_prev[2] = out_cur[2];
        float prev_tf[16]{};
        float prev_c[3]{};
        if (mem::safe_read(mesh_addr + engine::offsets::kMeshModelPrevTransformOffset, prev_tf, sizeof(prev_tf)) &&
            math::compute_mesh_instance_aabb_world_center(aabb_min, aabb_max, prev_tf, prev_c, nullptr)) {
            const float pdx = prev_c[0] - out_cur[0];
            const float pdy = prev_c[1] - out_cur[1];
            const float pdz = prev_c[2] - out_cur[2];
            if (pdx * pdx + pdy * pdy + pdz * pdz <= 4.0f) {
                out_prev[0] = prev_c[0];
                out_prev[1] = prev_c[1];
                out_prev[2] = prev_c[2];
            }
        }
        return true;
    };
    auto try_read_mesh_model_pos = [&](uintptr_t mesh_addr, float out_cur[3], float out_prev[3]) -> bool {
        if (!is_user_ptr(mesh_addr)) {
            return false;
        }
        float cur_tf[16]{};
        if (!mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset, cur_tf, sizeof(cur_tf)) ||
            !std::isfinite(cur_tf[12]) || !std::isfinite(cur_tf[13]) || !std::isfinite(cur_tf[14])) {
            return false;
        }
        uint32_t mtype = 0u;
        mem::safe_read(mesh_addr + engine::offsets::kMeshModelTypeOffset, &mtype, sizeof(mtype));
        const float cdx = cur_tf[12] - base_transform[12];
        const float cdy = cur_tf[13] - base_transform[13];
        const float cdz = cur_tf[14] - base_transform[14];
        if (cdx * cdx + cdy * cdy + cdz * cdz > 16.0f) {
            return false;
        }
        // Guard: if a skinned MeshModel's CurTransform sits at the character's feet (>1.0m below eye),
        // never use feet as the weapon pivot (that would launch the weapon >1m above the player's head!).
        if (mtype == 1u && cdy < -1.00f) {
            return false;
        }
        out_cur[0] = cur_tf[12];
        out_cur[1] = cur_tf[13];
        out_cur[2] = cur_tf[14];
        out_prev[0] = cur_tf[12];
        out_prev[1] = cur_tf[13];
        out_prev[2] = cur_tf[14];
        float prev_tf[16]{};
        if (mem::safe_read(mesh_addr + engine::offsets::kMeshModelPrevTransformOffset, prev_tf, sizeof(prev_tf)) &&
            std::isfinite(prev_tf[12]) && std::isfinite(prev_tf[13]) && std::isfinite(prev_tf[14])) {
            const float pdx = prev_tf[12] - out_cur[0];
            const float pdy = prev_tf[13] - out_cur[1];
            const float pdz = prev_tf[14] - out_cur[2];
            if (pdx * pdx + pdy * pdy + pdz * pdz <= 4.0f) {
                out_prev[0] = prev_tf[12];
                out_prev[1] = prev_tf[13];
                out_prev[2] = prev_tf[14];
            }
        }
        return true;
    };
    {
        std::lock_guard<std::mutex> mrc_lock(g_mrc_1p_draw_mutex);
        for (uint32_t i = 0; i < safe_cnt && !have_orig_pos; ++i) {
            if (targets[i].is_body_only) {
                continue;
            }
            const uintptr_t mrc = targets[i].mrc;
            const uintptr_t flt_mm = targets[i].filter_mesh_model;
            const uintptr_t inst = targets[i].mesh_inst;
            if (!is_user_ptr(mrc)) {
                continue;
            }
            if (inst != 0 && flt_mm != 0 &&
                try_read_lod_skinned_aabb_pos(inst, flt_mm, orig_pos, aabb_size,
                                              wpn_pivot_src, lod_part_cnt, lod_first_bone)) {
                std::memcpy(prev_orig_pos, orig_pos, sizeof(prev_orig_pos));
                have_orig_pos = true;
                break;
            }
            if (inst != 0 && flt_mm != 0 &&
                try_read_inst_aabb_pos(inst, flt_mm, orig_pos, prev_orig_pos, aabb_size)) {
                wpn_pivot_src = 1u;
                have_orig_pos = true;
                break;
            }
            if (flt_mm != 0 && try_read_mesh_model_pos(flt_mm, orig_pos, prev_orig_pos)) {
                wpn_pivot_src = 4u;
                have_orig_pos = true;
                break;
            }
            float sph[4]{};
            const uintptr_t sph_addr = static_cast<uintptr_t>(
                static_cast<intptr_t>(mrc) + engine::offsets::kMrcBoundingSphereOffset);
            if (!mem::safe_read(sph_addr, sph, sizeof(sph)) ||
                !std::isfinite(sph[0]) || !std::isfinite(sph[1]) || !std::isfinite(sph[2])) {
                continue;
            }
            const float dx = sph[0] - base_transform[12];
            const float dy = sph[1] - base_transform[13];
            const float dz = sph[2] - base_transform[14];
            if (dx * dx + dy * dy + dz * dz > 16.0f) {
                continue;
            }
            orig_pos[0] = sph[0];
            orig_pos[1] = sph[1];
            orig_pos[2] = sph[2];
            prev_orig_pos[0] = sph[0];
            prev_orig_pos[1] = sph[1];
            prev_orig_pos[2] = sph[2];
            uintptr_t eb = 0;
            uintptr_t ee = 0;
            if (mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &eb, sizeof(eb)) &&
                mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &ee, sizeof(ee)) &&
                is_user_ptr(eb) && ee > eb) {
                uintptr_t mesh_addr = 0;
                float mcur[3]{};
                float mprev[3]{};
                if (mem::safe_read(eb + engine::offsets::kMrcEntryMeshModelOffset, &mesh_addr, sizeof(mesh_addr)) &&
                    try_read_mesh_model_pos(mesh_addr, mcur, mprev)) {
                    const float mdx = mcur[0] - sph[0];
                    const float mdy = mcur[1] - sph[1];
                    const float mdz = mcur[2] - sph[2];
                    if (mdx * mdx + mdy * mdy + mdz * mdz <= 0.4225f) {
                        std::memcpy(orig_pos, mcur, sizeof(orig_pos));
                        std::memcpy(prev_orig_pos, mprev, sizeof(prev_orig_pos));
                    }
                }
            }
            wpn_pivot_src = 0u;
            have_orig_pos = true;
        }

        // For body-only/melee Heroes (e.g. Luke Skywalker, Darth Vader, Darth Maul, Palpatine) OR
        // elongated weapons (>0.70m, such as lightsabers whose AABB midpoint sits halfway down the
        // blade rather than at the hilt), use the Hero's live 3P primary hand joint as the exact
        // 6DOF grip pivot. For body-only melee/lightsaber Heroes, also capture the live 3P fist
        // basis [right, up=thumb-up, back=-palm_fwd] so the fist + saber rotate upright into the
        // VR controller frame (thumb on top, natural 90-deg forearm) instead of inheriting awkward
        // downward/sideways 3P stances.
        if (is_user_ptr(char_mrc) && is_user_ptr(char_body_mm) &&
            (!have_orig_pos || should_use_hero_hand_as_weapon_pivot(any_body_only, aabb_size))) {
            float hand_pos[3]{};
            if (read_hero_body_hand_world_pos(
                    char_mrc, char_body_mm, base_transform, hand_pos,
                    any_body_only ? orig_hand_basis : nullptr,
                    any_body_only ? &have_orig_hand_basis : nullptr,
                    any_body_only ? orig_hips_pos : nullptr,
                    any_body_only ? &have_orig_hips : nullptr)) {
                if (!have_orig_pos) {
                    std::memcpy(orig_pos, hand_pos, sizeof(orig_pos));
                    std::memcpy(prev_orig_pos, hand_pos, sizeof(prev_orig_pos));
                    wpn_pivot_src = 5u;
                    have_orig_pos = true;
                } else {
                    const float hdx = hand_pos[0] - orig_pos[0];
                    const float hdy = hand_pos[1] - orig_pos[1];
                    const float hdz = hand_pos[2] - orig_pos[2];
                    if (hdx * hdx + hdy * hdy + hdz * hdz <= 1.44f) {
                        std::memcpy(orig_pos, hand_pos, sizeof(orig_pos));
                        std::memcpy(prev_orig_pos, hand_pos, sizeof(prev_orig_pos));
                        wpn_pivot_src = 6u;
                    }
                }
            }
        }
    }

    if (!have_orig_pos) {
        clear_hero_3p_weapon_mesh_delta();
        return;
    }

    const bool use_fist_basis = any_body_only && have_orig_hand_basis;
    const float* cur_hand_basis_opt = use_fist_basis ? orig_hand_basis : nullptr;
    float world_delta[16]{};
    float target_pos[3]{};
    float vr_hand_rows[9]{};
    if (!math::compute_third_person_weapon_mesh_delta(
            base_transform, delta, orig_pos, world_scale, world_delta, target_pos,
            cur_hand_basis_opt, vr_hand_rows)) {
        clear_hero_3p_weapon_mesh_delta();
        return;
    }

    float fist_thumb_up_dot = 0.0f;
    if (use_fist_basis) {
        const float tu_x = orig_hand_basis[3] * world_delta[0] +
                           orig_hand_basis[4] * world_delta[4] +
                           orig_hand_basis[5] * world_delta[8];
        const float tu_y = orig_hand_basis[3] * world_delta[1] +
                           orig_hand_basis[4] * world_delta[5] +
                           orig_hand_basis[5] * world_delta[9];
        const float tu_z = orig_hand_basis[3] * world_delta[2] +
                           orig_hand_basis[4] * world_delta[6] +
                           orig_hand_basis[5] * world_delta[10];
        fist_thumb_up_dot = tu_x * base_transform[4] + tu_y * base_transform[5] + tu_z * base_transform[6];
    }

    float prev_world_delta[16]{};
    {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        bool computed_prev = false;
        if (g_hero_3p_mesh_state.has_prev_frame &&
            g_hero_3p_mesh_state.has_prev_orig_hand_basis == use_fist_basis) {
            const float bdx = base_transform[12] - g_hero_3p_mesh_state.prev_base_tf[12];
            const float bdy = base_transform[13] - g_hero_3p_mesh_state.prev_base_tf[13];
            const float bdz = base_transform[14] - g_hero_3p_mesh_state.prev_base_tf[14];
            if (bdx * bdx + bdy * bdy + bdz * bdz <= 6.25f) {
                const float* prev_wpn_src = (wpn_pivot_src == 2u || wpn_pivot_src == 5u || wpn_pivot_src == 6u)
                    ? g_hero_3p_mesh_state.prev_orig_weapon_pos
                    : prev_orig_pos;
                const float* prev_hand_basis_opt = g_hero_3p_mesh_state.has_prev_orig_hand_basis
                    ? g_hero_3p_mesh_state.prev_orig_hand_basis
                    : nullptr;
                computed_prev = math::compute_third_person_weapon_mesh_delta(
                    g_hero_3p_mesh_state.prev_base_tf,
                    g_hero_3p_mesh_state.prev_delta,
                    prev_wpn_src,
                    g_hero_3p_mesh_state.prev_world_scale,
                    prev_world_delta,
                    nullptr,
                    prev_hand_basis_opt);
            }
        }
        if (!computed_prev) {
            std::memcpy(prev_world_delta, world_delta, sizeof(prev_world_delta));
        }

        // Track smooth 90 Hz camera velocity & frame period using sub-microsecond QPC so
        // UpdatePass_PostAnimation extrapolates Wep_Root smoothly to Render Frame N instead of
        // jumping in discrete 60 Hz Sim Trajectory steps while running.
        const int64_t now_qpc = qpc_now_ticks();
        const int64_t freq = qpc_freq_hz();
        if (g_hero_3p_mesh_state.has_prev_frame &&
            g_hero_3p_mesh_state.qpc_ticks > 0ll &&
            now_qpc > g_hero_3p_mesh_state.qpc_ticks) {
            const float dt_s = static_cast<float>(now_qpc - g_hero_3p_mesh_state.qpc_ticks) / static_cast<float>(freq);
            const float bdx = base_transform[12] - g_hero_3p_mesh_state.prev_base_tf[12];
            const float bdy = base_transform[13] - g_hero_3p_mesh_state.prev_base_tf[13];
            const float bdz = base_transform[14] - g_hero_3p_mesh_state.prev_base_tf[14];
            const float dsq = bdx * bdx + bdy * bdy + bdz * bdz;
            if (dt_s >= 0.002f && dt_s <= 0.100f && dsq <= 2.25f) {
                const float clamped_dt = std::clamp(dt_s, 0.005f, 0.033f);
                g_hero_3p_mesh_state.frame_dt_s =
                    0.80f * g_hero_3p_mesh_state.frame_dt_s + 0.20f * clamped_dt;
                float vx = bdx / dt_s;
                float vy = bdy / dt_s;
                float vz = bdz / dt_s;
                const float speed = std::sqrt(vx * vx + vy * vy + vz * vz);
                if (speed > 20.0f) {
                    const float s = 20.0f / speed;
                    vx *= s;
                    vy *= s;
                    vz *= s;
                }
                g_hero_3p_mesh_state.cam_vel[0] = 0.35f * g_hero_3p_mesh_state.cam_vel[0] + 0.65f * vx;
                g_hero_3p_mesh_state.cam_vel[1] = 0.35f * g_hero_3p_mesh_state.cam_vel[1] + 0.65f * vy;
                g_hero_3p_mesh_state.cam_vel[2] = 0.35f * g_hero_3p_mesh_state.cam_vel[2] + 0.65f * vz;
            } else {
                g_hero_3p_mesh_state.cam_vel[0] = 0.0f;
                g_hero_3p_mesh_state.cam_vel[1] = 0.0f;
                g_hero_3p_mesh_state.cam_vel[2] = 0.0f;
            }
        } else {
            g_hero_3p_mesh_state.cam_vel[0] = 0.0f;
            g_hero_3p_mesh_state.cam_vel[1] = 0.0f;
            g_hero_3p_mesh_state.cam_vel[2] = 0.0f;
            g_hero_3p_mesh_state.frame_dt_s = 0.0111f;
        }
        g_hero_3p_mesh_state.qpc_ticks = now_qpc;

        g_hero_3p_mesh_state.active = true;
        g_hero_3p_mesh_state.tick_ms = now_ms;
        std::memcpy(g_hero_3p_mesh_state.world_delta, world_delta, sizeof(world_delta));
        std::memcpy(g_hero_3p_mesh_state.prev_world_delta, prev_world_delta, sizeof(prev_world_delta));
        g_hero_3p_mesh_state.anchor_base_pos[0] = base_transform[12];
        g_hero_3p_mesh_state.anchor_base_pos[1] = base_transform[13];
        g_hero_3p_mesh_state.anchor_base_pos[2] = base_transform[14];
        g_hero_3p_mesh_state.anchor_fwd[0] = -base_transform[8];
        g_hero_3p_mesh_state.anchor_fwd[1] = -base_transform[9];
        g_hero_3p_mesh_state.anchor_fwd[2] = -base_transform[10];
        g_hero_3p_mesh_state.anchor_up[0] = base_transform[4];
        g_hero_3p_mesh_state.anchor_up[1] = base_transform[5];
        g_hero_3p_mesh_state.anchor_up[2] = base_transform[6];
        {
            // Horizontal torso basis + exact roomscale head shift matching compute_third_person_weapon_mesh_delta.
            math::Vec3 back_h{0.0f, 0.0f, 1.0f};
            math::Vec3 right_h{1.0f, 0.0f, 0.0f};
            const float len_bz = std::hypot(base_transform[8], base_transform[10]);
            if (len_bz > 0.02f) {
                back_h = {base_transform[8] / len_bz, 0.0f, base_transform[10] / len_bz};
                right_h = {back_h.z, 0.0f, -back_h.x};
            } else {
                const float len_rx = std::hypot(base_transform[0], base_transform[2]);
                if (len_rx > 0.02f) {
                    right_h = {base_transform[0] / len_rx, 0.0f, base_transform[2] / len_rx};
                    back_h = {-right_h.z, 0.0f, right_h.x};
                }
            }
            const float ws = std::clamp(std::isfinite(world_scale) ? world_scale : 1.0f, 0.25f, 4.0f);
            math::Vec3 head_h{0.0f, 0.0f, 0.0f};
            if (delta.cancel_head_translation) {
                const math::Vec3 hh = math::rotate_vec3(
                    math::quat_from_yaw_rad(-delta.aim_yaw_rad), delta.head_offset_world);
                head_h = {hh.x * ws, hh.y * ws, hh.z * ws};
            }
            g_hero_3p_mesh_state.anchor_right_h[0] = right_h.x;
            g_hero_3p_mesh_state.anchor_right_h[1] = right_h.y;
            g_hero_3p_mesh_state.anchor_right_h[2] = right_h.z;
            g_hero_3p_mesh_state.anchor_back_h[0] = back_h.x;
            g_hero_3p_mesh_state.anchor_back_h[1] = back_h.y;
            g_hero_3p_mesh_state.anchor_back_h[2] = back_h.z;
            g_hero_3p_mesh_state.head_shift_world[0] = head_h.x * right_h.x + head_h.z * back_h.x;
            g_hero_3p_mesh_state.head_shift_world[1] = head_h.y;
            g_hero_3p_mesh_state.head_shift_world[2] = head_h.x * right_h.z + head_h.z * back_h.z;
        }
        std::memcpy(g_hero_3p_mesh_state.orig_weapon_pos, orig_pos, sizeof(orig_pos));
        std::memcpy(g_hero_3p_mesh_state.prev_orig_weapon_pos, orig_pos, sizeof(orig_pos));
        std::memcpy(g_hero_3p_mesh_state.target_hand_pos, target_pos, sizeof(target_pos));
        std::memcpy(g_hero_3p_mesh_state.aabb_size, aabb_size, sizeof(aabb_size));
        g_hero_3p_mesh_state.wpn_pivot_src = wpn_pivot_src;
        g_hero_3p_mesh_state.lod_part_cnt = lod_part_cnt;
        g_hero_3p_mesh_state.lod_first_bone = lod_first_bone;
        g_hero_3p_mesh_state.has_prev_frame = true;
        g_hero_3p_mesh_state.has_prev_orig_hand_basis = use_fist_basis;
        g_hero_3p_mesh_state.fist_align_active = use_fist_basis;
        g_hero_3p_mesh_state.has_vr_hand_rows = true;
        g_hero_3p_mesh_state.has_orig_hips_pos = have_orig_hips;
        g_hero_3p_mesh_state.left_handed = delta.left_handed;
        g_hero_3p_mesh_state.fist_thumb_up_dot = fist_thumb_up_dot;
        std::memcpy(g_hero_3p_mesh_state.prev_base_tf, base_transform, sizeof(g_hero_3p_mesh_state.prev_base_tf));
        std::memcpy(g_hero_3p_mesh_state.vr_hand_rows, vr_hand_rows, sizeof(g_hero_3p_mesh_state.vr_hand_rows));
        if (have_orig_hips) {
            std::memcpy(g_hero_3p_mesh_state.orig_hips_pos, orig_hips_pos, sizeof(g_hero_3p_mesh_state.orig_hips_pos));
        }
        if (use_fist_basis) {
            std::memcpy(g_hero_3p_mesh_state.prev_orig_hand_basis, orig_hand_basis,
                        sizeof(g_hero_3p_mesh_state.prev_orig_hand_basis));
        }
        g_hero_3p_mesh_state.prev_delta = delta;
        g_hero_3p_mesh_state.prev_world_scale = world_scale;
    }

    g_hero_3p_hand_orig_x.store(orig_pos[0], std::memory_order_relaxed);
    g_hero_3p_hand_orig_y.store(orig_pos[1], std::memory_order_relaxed);
    g_hero_3p_hand_orig_z.store(orig_pos[2], std::memory_order_relaxed);
    g_hero_3p_frame_gen.fetch_add(1, std::memory_order_release);
    g_hero_3p_mesh_active_atomic.store(true, std::memory_order_release);
    g_hero_3p_mrc_watch_active.store(true, std::memory_order_release);

    // Move each local 3P weapon model's SpatialCullTree sphere directly to the live VR hand
    // (radius 1.50m) right before Frostbite's frustum culling runs so the weapon never disappears
    // when the character's 3P hip bone sits below the HMD's bottom frustum edge.
    const auto& sym = engine::symbols();
    if (is_hero_1p_active_recently(now_ms) &&
        sym.spatial_cull_tree_ptr != 0 && sym.spatial_cull_update_sphere_fn != 0) {
        uintptr_t cull_tree = 0;
        if (mem::safe_read(sym.spatial_cull_tree_ptr, &cull_tree, sizeof(cull_tree)) &&
            is_user_ptr(cull_tree)) {
            auto update_sphere = reinterpret_cast<SpatialCullUpdateSphereFn>(sym.spatial_cull_update_sphere_fn);
            alignas(16) const float expanded_sphere[4] = {target_pos[0], target_pos[1], target_pos[2], 2.50f};
            auto update_mrc_cull = [&](uintptr_t mrc) {
                if (!is_user_ptr(mrc)) return;
                uint8_t is_fp_chk = 1u;
                uint16_t cull_h = 0xFFFFu;
                if (mem::safe_read(static_cast<uintptr_t>(static_cast<intptr_t>(mrc) +
                                                          engine::offsets::kMrcIsFirstPersonOffset),
                                   &is_fp_chk, sizeof(is_fp_chk)) &&
                    is_fp_chk == 0u &&
                    mem::safe_read(static_cast<uintptr_t>(static_cast<intptr_t>(mrc) +
                                                          engine::offsets::kMrcCullHandleOffset),
                                   &cull_h, sizeof(cull_h)) &&
                    cull_h != 0xFFFFu) {
                    update_sphere(cull_tree, cull_h, expanded_sphere);
                    if (!g_logged_hero_3p_cull_once.exchange(true, std::memory_order_relaxed)) {
                        log::write("camera_hook: 3P Hero weapon anti-cull sphere active (cullH=0x%04X hand=(%.2f,%.2f,%.2f) r=2.50m)",
                                   static_cast<unsigned>(cull_h),
                                   target_pos[0], target_pos[1], target_pos[2]);
                    }
                }
            };
            for (uint32_t i = 0; i < safe_cnt; ++i) {
                const uintptr_t mrc = targets[i].mrc;
                if (!is_user_ptr(mrc)) {
                    continue;
                }
                bool dup = false;
                for (uint32_t j = 0; j < i; ++j) {
                    if (targets[j].mrc == mrc) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) {
                    update_mrc_cull(mrc);
                }
            }
        }
    }
}

void clear_hero_3p_weapon_mesh_delta() {
    g_hero_3p_mesh_active_atomic.store(false, std::memory_order_release);
    g_hero_arm_valid_atomic.store(false, std::memory_order_release);
    if (g_hero_3p_mesh_restore_countdown.load(std::memory_order_relaxed) == 0u) {
        g_hero_3p_mrc_watch_active.store(false, std::memory_order_release);
    }
    {
        std::lock_guard<std::mutex> alock(g_hero_arm_mutex);
        g_hero_arm_state.valid = false;
    }
    g_hero_saber_stamp_ms.store(0ull, std::memory_order_release);
    g_local_3p_catchup_saber_pose_prov.store(0, std::memory_order_release);
    g_local_3p_catchup_saber_mrc.store(0, std::memory_order_release);
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    clear_hero_saber_stamp_ring_locked();
    g_hero_3p_mesh_state.active = false;
    g_hero_3p_mesh_state.has_prev_frame = false;
    g_hero_3p_mesh_state.has_prev_orig_hand_basis = false;
    g_hero_3p_mesh_state.fist_align_active = false;
    g_hero_3p_mesh_state.has_vr_hand_rows = false;
    g_hero_3p_mesh_state.has_orig_hips_pos = false;
    g_hero_3p_mesh_state.fist_thumb_up_dot = 0.0f;
    g_hero_3p_mesh_state.qpc_ticks = 0ll;
    g_hero_3p_mesh_state.frame_dt_s = 0.0111f;
    g_hero_3p_mesh_state.cam_vel[0] = 0.0f;
    g_hero_3p_mesh_state.cam_vel[1] = 0.0f;
    g_hero_3p_mesh_state.cam_vel[2] = 0.0f;
}

bool should_apply_1p_weapon_mesh_6dof(bool fp_mesh_active, uint8_t is_first_person, float orig_weapon_fov) {
    return fp_mesh_active &&
           is_first_person != 0u &&
           std::isfinite(orig_weapon_fov) &&
           orig_weapon_fov >= engine::offsets::kMrcMinWeaponFovRad;
}

bool is_frostbite_model_slot_type(uint32_t slot_type) {
    // 0 = Model (0x1390), 1 = CompositeModel (0x13A0); 2 = non-Model render entity (0x230).
    return slot_type <= 1u;
}

bool is_frostbite_socket_3p_vis_slot(int32_t vis_slot) {
    // Verified at 0x14170C710..0x14170C788: 0 = active 3P, 1 = secondary 3P, 2 = 1P-only.
    return vis_slot == 0 || vis_slot == 1;
}

bool should_transform_hero_3p_mesh_entry(uintptr_t mrc,
                                         uintptr_t mesh_addr,
                                         size_t mrc_entry_count,
                                         uint32_t mesh_type,
                                         uint32_t bone_count,
                                         bool match_all_entries,
                                         const uintptr_t* mesh_filters,
                                         size_t filter_count) {
    if (mrc == 0 || mesh_addr == 0) {
        return false;
    }
    // Never shift a full humanoid character body skeleton (root MeshModel at mrc - 0x280 with >64 bones)
    // when the weapon shares a composite character ModelRenderCache.
    const bool is_root_mesh = (mrc >= engine::offsets::kRenderEntityToMrcOffset) &&
                              (mesh_addr == (mrc - engine::offsets::kRenderEntityToMrcOffset));
    if (is_root_mesh && mrc_entry_count > 1u && mesh_type == 1u && bone_count > 64u) {
        return false;
    }
    if (match_all_entries) {
        return true;
    }
    if (!mesh_filters || filter_count == 0u) {
        return false;
    }
    for (size_t i = 0; i < filter_count; ++i) {
        if (mesh_filters[i] == mesh_addr) {
            return true;
        }
    }
    return false;
}

bool should_unexclude_hero_3p_weapon_mesh_model(uintptr_t scope_mrc,
                                                uintptr_t ctx_mrc,
                                                uintptr_t mesh_model,
                                                uintptr_t parent_mesh_model,
                                                const uintptr_t* weapon_mms,
                                                size_t weapon_mm_count) {
    if (scope_mrc == 0 || ctx_mrc != scope_mrc || mesh_model == 0 || !weapon_mms || weapon_mm_count == 0u) {
        return false;
    }
    for (size_t i = 0; i < weapon_mm_count; ++i) {
        const uintptr_t w = weapon_mms[i];
        if (w != 0 && (mesh_model == w || (parent_mesh_model != 0 && parent_mesh_model == w))) {
            return true;
        }
    }
    return false;
}

uint32_t frostbite_bone_name_hash(const char* name) {
    if (!name) {
        return 0u;
    }
    uint32_t h = 0x811C9DC5u;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(name); *p != 0u; ++p) {
        h = (h * 0x01000193u) ^ static_cast<uint32_t>(*p);
    }
    return h;
}

HeroArmMaskResult build_hero_arm_bone_mask_by_hashes(const uint32_t* render_bone_hashes,
                                                     const int32_t* render_hierarchy,
                                                     uint32_t render_bone_count,
                                                     bool use_left_arm,
                                                     uint32_t hint_forearm_hash,
                                                     uint32_t hint_hand_hash,
                                                     const uint32_t* hint_extra_keep_hashes,
                                                     size_t hint_extra_keep_count,
                                                     uint8_t* out_keep_mask,
                                                     size_t out_mask_len,
                                                     uint32_t hint_upper_arm_hash,
                                                     const uint32_t* hint_upper_extra_hashes,
                                                     size_t hint_upper_extra_count) {
    HeroArmMaskResult res{};
    if (!render_bone_hashes || !render_hierarchy || !out_keep_mask ||
        render_bone_count < 2u || out_mask_len < render_bone_count) {
        return res;
    }
    std::memset(out_keep_mask, 0, render_bone_count);

    auto find_hash = [&](uint32_t target) -> uint32_t {
        if (target == 0u) return 0xFFFFFFFFu;
        for (uint32_t i = 0; i < render_bone_count; ++i) {
            if (render_bone_hashes[i] == target) {
                return i;
            }
        }
        return 0xFFFFFFFFu;
    };

    auto is_ancestor = [&](uint32_t anc, uint32_t node, int max_hops) -> bool {
        if (anc >= render_bone_count || node >= render_bone_count) return false;
        int32_t p = render_hierarchy[node];
        for (int hop = 0; hop < max_hops && p >= 0 && static_cast<uint32_t>(p) < render_bone_count; ++hop) {
            if (static_cast<uint32_t>(p) == anc) {
                return true;
            }
            const int32_t next_p = render_hierarchy[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
        return false;
    };

    static constexpr const char* kRightUpperArmNames[] = {
        "RightArm", "RightUpperArm", "R_Arm", "R_UpperArm", "Right_Arm", "Right_UpperArm", "Arm_R", "rightarm"
    };
    static constexpr const char* kLeftUpperArmNames[] = {
        "LeftArm", "LeftUpperArm", "L_Arm", "L_UpperArm", "Left_Arm", "Left_UpperArm", "Arm_L", "leftarm"
    };
    static constexpr const char* kRightUpperRollNames[] = {
        "RightArmRoll", "RightArmRoll1", "RightArmRoll2", "RightArmRoll3",
        "RightArm_Roll", "RightArm_Roll1", "RightArm_Roll2",
        "RightArmTwist", "RightArmTwist1", "RightArmTwist2",
        "RightUpperArmRoll", "RightBicep", "R_ArmRoll", "Right_ArmRoll"
    };
    static constexpr const char* kLeftUpperRollNames[] = {
        "LeftArmRoll", "LeftArmRoll1", "LeftArmRoll2", "LeftArmRoll3",
        "LeftArm_Roll", "LeftArm_Roll1", "LeftArm_Roll2",
        "LeftArmTwist", "LeftArmTwist1", "LeftArmTwist2",
        "LeftUpperArmRoll", "LeftBicep", "L_ArmRoll", "Left_ArmRoll"
    };
    static constexpr const char* kRightForearmNames[] = {
        "RightForeArm", "R_ForeArm", "Right_ForeArm", "RightLowerArm", "ForeArm_R", "RightForearm", "rightforearm"
    };
    static constexpr const char* kLeftForearmNames[] = {
        "LeftForeArm", "L_ForeArm", "Left_ForeArm", "LeftLowerArm", "ForeArm_L", "LeftForearm", "leftforearm"
    };
    static constexpr const char* kRightHandNames[] = {
        "RightHand", "R_Hand", "Right_Hand", "Hand_R", "righthand"
    };
    static constexpr const char* kLeftHandNames[] = {
        "LeftHand", "L_Hand", "Left_Hand", "Hand_L", "lefthand"
    };
    static constexpr const char* kRightRollNames[] = {
        "RightForeArmRoll", "RightForeArmRoll1", "RightForeArmRoll2", "RightForeArmRoll3",
        "RightForeArm_Roll", "RightForeArm_Roll1", "RightForeArm_Roll2",
        "RightForeArmTwist", "RightForeArmTwist1", "RightForeArmTwist2",
        "RightElbow", "RightWrist", "RightWristHelper",
        "R_ForeArmRoll", "Right_ForeArmRoll"
    };
    static constexpr const char* kLeftRollNames[] = {
        "LeftForeArmRoll", "LeftForeArmRoll1", "LeftForeArmRoll2", "LeftForeArmRoll3",
        "LeftForeArm_Roll", "LeftForeArm_Roll1", "LeftForeArm_Roll2",
        "LeftForeArmTwist", "LeftForeArmTwist1", "LeftForeArmTwist2",
        "LeftElbow", "LeftWrist", "LeftWristHelper",
        "L_ForeArmRoll", "Left_ForeArmRoll"
    };

    res.forearm_idx = find_hash(hint_forearm_hash);
    if (res.forearm_idx >= render_bone_count) {
        if (use_left_arm) {
            for (const char* n : kLeftForearmNames) {
                res.forearm_idx = find_hash(frostbite_bone_name_hash(n));
                if (res.forearm_idx < render_bone_count) break;
            }
        } else {
            for (const char* n : kRightForearmNames) {
                res.forearm_idx = find_hash(frostbite_bone_name_hash(n));
                if (res.forearm_idx < render_bone_count) break;
            }
        }
    }

    res.hand_idx = find_hash(hint_hand_hash);
    if (res.hand_idx >= render_bone_count) {
        if (use_left_arm) {
            for (const char* n : kLeftHandNames) {
                res.hand_idx = find_hash(frostbite_bone_name_hash(n));
                if (res.hand_idx < render_bone_count) break;
            }
        } else {
            for (const char* n : kRightHandNames) {
                res.hand_idx = find_hash(frostbite_bone_name_hash(n));
                if (res.hand_idx < render_bone_count) break;
            }
        }
    }

    if (res.forearm_idx >= render_bone_count || res.hand_idx >= render_bone_count ||
        res.forearm_idx == res.hand_idx) {
        return HeroArmMaskResult{};
    }

    // Verify true arm hierarchy: Hand must descend from ForeArm (or share the exact UpperArm parent
    // via a ForeArmRoll bone), and ForeArm must NEVER be an ancestor of Head or Neck.
    const bool direct_arm_chain = is_ancestor(res.forearm_idx, res.hand_idx, 8);
    const int32_t forearm_parent = render_hierarchy[res.forearm_idx];
    const bool sibling_roll_chain = !direct_arm_chain && forearm_parent >= 0 &&
        static_cast<uint32_t>(forearm_parent) < render_bone_count &&
        is_ancestor(static_cast<uint32_t>(forearm_parent), res.hand_idx, 4);
    if (!direct_arm_chain && !sibling_roll_chain) {
        return HeroArmMaskResult{};
    }

    const uint32_t head_idx = find_hash(frostbite_bone_name_hash("Head"));
    const uint32_t neck_idx = find_hash(frostbite_bone_name_hash("Neck"));
    const uint32_t spine_idx = find_hash(frostbite_bone_name_hash("Spine"));
    const uint32_t spine1_idx = find_hash(frostbite_bone_name_hash("Spine1"));
    const uint32_t spine2_idx = find_hash(frostbite_bone_name_hash("Spine2"));
    const uint32_t shoulder_idx = find_hash(frostbite_bone_name_hash(use_left_arm ? "LeftShoulder" : "RightShoulder"));
    if ((head_idx < render_bone_count && (res.forearm_idx == head_idx || is_ancestor(res.forearm_idx, head_idx, 16))) ||
        (neck_idx < render_bone_count && (res.forearm_idx == neck_idx || is_ancestor(res.forearm_idx, neck_idx, 16)))) {
        return HeroArmMaskResult{};
    }

    // Resolve UpperArm (RightArm/LeftArm) strictly as an ancestor of ForeArm that is NOT Shoulder/Spine/Head/Neck.
    auto is_valid_upper_arm = [&](uint32_t cand) -> bool {
        if (cand >= render_bone_count || cand == res.forearm_idx || cand == res.hand_idx) return false;
        if (cand == head_idx || cand == neck_idx || cand == spine_idx || cand == spine1_idx ||
            cand == spine2_idx || cand == shoulder_idx) return false;
        if (!is_ancestor(cand, res.forearm_idx, 3)) return false;
        if (head_idx < render_bone_count && is_ancestor(cand, head_idx, 16)) return false;
        if (neck_idx < render_bone_count && is_ancestor(cand, neck_idx, 16)) return false;
        return true;
    };

    uint32_t upper_cand = find_hash(hint_upper_arm_hash);
    if (!is_valid_upper_arm(upper_cand)) {
        upper_cand = 0xFFFFFFFFu;
        if (use_left_arm) {
            for (const char* n : kLeftUpperArmNames) {
                const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
                if (is_valid_upper_arm(idx)) {
                    upper_cand = idx;
                    break;
                }
            }
        } else {
            for (const char* n : kRightUpperArmNames) {
                const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
                if (is_valid_upper_arm(idx)) {
                    upper_cand = idx;
                    break;
                }
            }
        }
    }
    if (!is_valid_upper_arm(upper_cand) && forearm_parent >= 0) {
        const uint32_t fp = static_cast<uint32_t>(forearm_parent);
        if (is_valid_upper_arm(fp) && render_hierarchy[fp] >= 0) {
            upper_cand = fp;
        }
    }
    res.upper_arm_idx = is_valid_upper_arm(upper_cand) ? upper_cand : 0xFFFFFFFFu;

    // Never allow Clavicle/Shoulder, Spine, Hips, Root, Head, or Neck into any kept arm role.
    const uint32_t chain_root = (res.upper_arm_idx < render_bone_count) ? res.upper_arm_idx : res.forearm_idx;
    auto is_forbidden = [&](uint32_t idx) -> bool {
        if (idx >= render_bone_count) return true;
        if (is_ancestor(idx, chain_root, 32)) return true;
        if (idx == shoulder_idx || idx == spine_idx || idx == spine1_idx || idx == spine2_idx) return true;
        if (head_idx < render_bone_count && (idx == head_idx || is_ancestor(head_idx, idx, 32))) return true;
        if (neck_idx < render_bone_count && (idx == neck_idx || is_ancestor(neck_idx, idx, 32))) return true;
        return false;
    };

    // Role 3 (Hand): Hand + every hierarchy descendant of Hand (fingers, thumb, phalanges, weapon attach).
    out_keep_mask[res.hand_idx] = math::kHeroBoneHand;
    for (uint32_t i = 0; i < render_bone_count; ++i) {
        if (out_keep_mask[i] == math::kHeroBoneHand || is_forbidden(i)) continue;
        if (is_ancestor(res.hand_idx, i, 64)) {
            out_keep_mask[i] = math::kHeroBoneHand;
        }
    }

    // Role 2 (ForeArm): ForeArm + ForeArm roll/twist/wrist bones + non-hand descendants of ForeArm.
    out_keep_mask[res.forearm_idx] = math::kHeroBoneForeArm;
    if (hint_extra_keep_hashes && hint_extra_keep_count > 0u) {
        for (size_t k = 0; k < hint_extra_keep_count; ++k) {
            const uint32_t idx = find_hash(hint_extra_keep_hashes[k]);
            if (idx < render_bone_count && !is_forbidden(idx) && idx != res.upper_arm_idx &&
                out_keep_mask[idx] == math::kHeroBoneCollapse) {
                out_keep_mask[idx] = math::kHeroBoneForeArm;
            }
        }
    }
    if (use_left_arm) {
        for (const char* n : kLeftRollNames) {
            const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
            if (idx < render_bone_count && !is_forbidden(idx) && idx != res.upper_arm_idx &&
                out_keep_mask[idx] == math::kHeroBoneCollapse) {
                out_keep_mask[idx] = math::kHeroBoneForeArm;
            }
        }
    } else {
        for (const char* n : kRightRollNames) {
            const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
            if (idx < render_bone_count && !is_forbidden(idx) && idx != res.upper_arm_idx &&
                out_keep_mask[idx] == math::kHeroBoneCollapse) {
                out_keep_mask[idx] = math::kHeroBoneForeArm;
            }
        }
    }
    for (uint32_t i = 0; i < render_bone_count; ++i) {
        if (out_keep_mask[i] != math::kHeroBoneCollapse || is_forbidden(i) || i == res.upper_arm_idx) continue;
        int32_t p = render_hierarchy[i];
        for (int hop = 0; hop < 64 && p >= 0 && static_cast<uint32_t>(p) < render_bone_count; ++hop) {
            const uint8_t pr = out_keep_mask[static_cast<uint32_t>(p)];
            if (pr == math::kHeroBoneHand) {
                out_keep_mask[i] = math::kHeroBoneHand;
                break;
            }
            if (pr == math::kHeroBoneForeArm) {
                out_keep_mask[i] = math::kHeroBoneForeArm;
                break;
            }
            const int32_t next_p = render_hierarchy[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
    }

    // Role 1 (UpperArm): RightArm/LeftArm + explicit upper-arm roll/twist/bicep bones (never capes/pauldrons).
    if (res.upper_arm_idx < render_bone_count) {
        out_keep_mask[res.upper_arm_idx] = math::kHeroBoneUpperArm;
        if (hint_upper_extra_hashes && hint_upper_extra_count > 0u) {
            for (size_t k = 0; k < hint_upper_extra_count; ++k) {
                const uint32_t idx = find_hash(hint_upper_extra_hashes[k]);
                if (idx < render_bone_count && !is_forbidden(idx) &&
                    out_keep_mask[idx] == math::kHeroBoneCollapse) {
                    out_keep_mask[idx] = math::kHeroBoneUpperArm;
                }
            }
        }
        if (use_left_arm) {
            for (const char* n : kLeftUpperRollNames) {
                const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
                if (idx < render_bone_count && !is_forbidden(idx) &&
                    out_keep_mask[idx] == math::kHeroBoneCollapse) {
                    out_keep_mask[idx] = math::kHeroBoneUpperArm;
                }
            }
        } else {
            for (const char* n : kRightUpperRollNames) {
                const uint32_t idx = find_hash(frostbite_bone_name_hash(n));
                if (idx < render_bone_count && !is_forbidden(idx) &&
                    out_keep_mask[idx] == math::kHeroBoneCollapse) {
                    out_keep_mask[idx] = math::kHeroBoneUpperArm;
                }
            }
        }
        // Keep all remaining non-forbidden hierarchy descendants of UpperArm (e.g. bicep, elbow
        // helper, upper-sleeve bones in #146..#149) so they move cleanly with the arm instead of
        // collapsing back to the shoulder socket (ForeArm & Hand subtrees are already assigned).
        for (uint32_t i = 0; i < render_bone_count; ++i) {
            if (out_keep_mask[i] != math::kHeroBoneCollapse || is_forbidden(i)) continue;
            if (is_ancestor(res.upper_arm_idx, i, 64)) {
                out_keep_mask[i] = math::kHeroBoneUpperArm;
            }
        }
    }

    for (uint32_t i = 0; i < render_bone_count; ++i) {
        if (out_keep_mask[i] == math::kHeroBoneUpperArm) {
            ++res.upper_kept_count;
            ++res.kept_count;
        } else if (out_keep_mask[i] == math::kHeroBoneForeArm) {
            ++res.fore_kept_count;
            ++res.kept_count;
        } else if (out_keep_mask[i] == math::kHeroBoneHand) {
            ++res.hand_kept_count;
            ++res.kept_count;
        }
    }
    res.valid = (res.fore_kept_count >= 1u && res.hand_kept_count >= 1u);
    return res;
}

HeroArmMaskResult build_hero_arm_bone_mask(const char* const* bone_names,
                                           const int32_t* hierarchy,
                                           uint32_t bone_count,
                                           bool use_left_arm,
                                           uint8_t* out_keep_mask,
                                           size_t out_mask_len) {
    HeroArmMaskResult res{};
    if (!bone_names || !hierarchy || !out_keep_mask || bone_count < 2u || out_mask_len < bone_count) {
        return res;
    }
    std::memset(out_keep_mask, 0, bone_count);

    auto lower_copy = [](const char* s) -> std::string {
        std::string out;
        if (!s) return out;
        for (size_t i = 0; s[i] != '\0' && i < 64u; ++i) {
            const char c = s[i];
            out.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c);
        }
        return out;
    };
    auto contains = [](const std::string& hay, std::string_view needle) -> bool {
        return hay.find(needle) != std::string::npos;
    };
    auto is_ik_or_helper = [&](const std::string& n) -> bool {
        return n.rfind("ik", 0) == 0 || contains(n, "_ik") || contains(n, "ik_") ||
               contains(n, "effect") || contains(n, "camera") || contains(n, "aim");
    };
    auto is_ancestor = [&](uint32_t anc, uint32_t node, int max_hops) -> bool {
        if (anc >= bone_count || node >= bone_count) return false;
        int32_t p = hierarchy[node];
        for (int hop = 0; hop < max_hops && p >= 0 && static_cast<uint32_t>(p) < bone_count; ++hop) {
            if (static_cast<uint32_t>(p) == anc) return true;
            const int32_t next_p = hierarchy[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
        return false;
    };

    const std::string side = use_left_arm ? "left" : "right";
    const std::string short_side = use_left_arm ? "l_" : "r_";
    const std::string exact_upper = side + "arm";
    const std::string exact_short_upper = short_side + "arm";
    const std::string exact_upper2 = side + "upperarm";
    const std::string exact_short_upper2 = short_side + "upperarm";
    const std::string exact_forearm = side + "forearm";
    const std::string exact_short_forearm = short_side + "forearm";
    const std::string exact_hand = side + "hand";
    const std::string exact_short_hand = short_side + "hand";

    int best_upper_score = 0;
    int best_forearm_score = 0;
    int best_hand_score = 0;
    std::vector<std::string> lower_names(bone_count);
    for (uint32_t i = 0; i < bone_count; ++i) {
        lower_names[i] = lower_copy(bone_names[i]);
        const std::string& n = lower_names[i];
        if (n.empty() || is_ik_or_helper(n)) {
            continue;
        }
        // Score UpperArm joint candidates (RightArm/RightUpperArm, never ForeArm/Shoulder/Roll/Cape).
        int u_score = 0;
        if (n == exact_upper || n == exact_short_upper || n == exact_upper2 || n == exact_short_upper2) {
            u_score = 100;
        } else if (!contains(n, "fore") && !contains(n, "lower") && !contains(n, "roll") &&
                   !contains(n, "twist") && !contains(n, "shoulder") && !contains(n, "clavicle") &&
                   !contains(n, "hand") && !contains(n, "attach") && !contains(n, "cape") &&
                   !contains(n, "pauldron") && !contains(n, "armor")) {
            if (contains(n, exact_upper2) || contains(n, exact_short_upper2)) {
                u_score = 80;
            } else if (contains(n, side + "_arm")) {
                u_score = 70;
            }
        }
        if (u_score > best_upper_score) {
            best_upper_score = u_score;
            res.upper_arm_idx = i;
        }

        // Score ForeArm joint candidates (never match upper arm RightArm/RightArmRoll or shoulder).
        int f_score = 0;
        if (n == exact_forearm || n == exact_short_forearm) {
            f_score = 100;
        } else if (!contains(n, "roll") && !contains(n, "twist") && !contains(n, "attach")) {
            if (contains(n, exact_forearm)) {
                f_score = 80;
            } else if (contains(n, side + "lowerarm") || contains(n, short_side + "lowerarm")) {
                f_score = 70;
            }
        }
        if (f_score > best_forearm_score) {
            best_forearm_score = f_score;
            res.forearm_idx = i;
        }

        // Score Hand joint candidates (exclude wrist/attach/prop/finger bones).
        int h_score = 0;
        if (n == exact_hand || n == exact_short_hand) {
            h_score = 100;
        } else if (!contains(n, "attach") && !contains(n, "roll") && !contains(n, "twist") &&
                   !contains(n, "prop") && !contains(n, "weapon") && !contains(n, "thumb") &&
                   !contains(n, "index") && !contains(n, "middle") && !contains(n, "ring") &&
                   !contains(n, "pinky") && !contains(n, "finger")) {
            if (contains(n, exact_hand)) {
                h_score = 75;
            }
        }
        if (h_score > best_hand_score) {
            best_hand_score = h_score;
            res.hand_idx = i;
        }
    }

    if (res.forearm_idx >= bone_count || res.hand_idx >= bone_count || res.forearm_idx == res.hand_idx) {
        return HeroArmMaskResult{};
    }
    if (res.upper_arm_idx < bone_count && !is_ancestor(res.upper_arm_idx, res.forearm_idx, 3)) {
        res.upper_arm_idx = 0xFFFFFFFFu;
    }

    // Role 3 (Hand): Hand + all hierarchy descendants (fingers, phalanges, thumb, weapon attach).
    out_keep_mask[res.hand_idx] = math::kHeroBoneHand;
    for (uint32_t i = 0; i < bone_count; ++i) {
        if (out_keep_mask[i] != math::kHeroBoneHand && is_ancestor(res.hand_idx, i, 64)) {
            out_keep_mask[i] = math::kHeroBoneHand;
        }
    }

    // Role 2 (ForeArm): ForeArm + ForeArm roll/twist/wrist bones + non-hand descendants.
    out_keep_mask[res.forearm_idx] = math::kHeroBoneForeArm;
    const std::string side_wrist = side + "wrist";
    for (uint32_t i = 0; i < bone_count; ++i) {
        const std::string& n = lower_names[i];
        if (n.empty() || is_ik_or_helper(n) || contains(n, "shoulder") || contains(n, "clavicle")) {
            continue;
        }
        if (out_keep_mask[i] != math::kHeroBoneCollapse) {
            continue;
        }
        if (contains(n, exact_forearm) || contains(n, exact_short_forearm) ||
            contains(n, side + "lowerarm") || contains(n, side_wrist)) {
            out_keep_mask[i] = math::kHeroBoneForeArm;
        } else if (contains(n, exact_hand) || contains(n, exact_short_hand)) {
            out_keep_mask[i] = math::kHeroBoneHand;
        }
    }
    for (uint32_t i = 0; i < bone_count; ++i) {
        if (out_keep_mask[i] != math::kHeroBoneCollapse || i == res.upper_arm_idx) continue;
        int32_t p = hierarchy[i];
        for (int hop = 0; hop < 64 && p >= 0 && static_cast<uint32_t>(p) < bone_count; ++hop) {
            const uint8_t pr = out_keep_mask[static_cast<uint32_t>(p)];
            if (pr == math::kHeroBoneHand) {
                out_keep_mask[i] = math::kHeroBoneHand;
                break;
            }
            if (pr == math::kHeroBoneForeArm) {
                out_keep_mask[i] = math::kHeroBoneForeArm;
                break;
            }
            const int32_t next_p = hierarchy[static_cast<uint32_t>(p)];
            if (next_p == p) break;
            p = next_p;
        }
    }

    // Role 1 (UpperArm): RightArm/LeftArm + explicit upper-arm roll/twist/bicep bones (never shoulder/cape).
    if (res.upper_arm_idx < bone_count) {
        out_keep_mask[res.upper_arm_idx] = math::kHeroBoneUpperArm;
        for (uint32_t i = 0; i < bone_count; ++i) {
            if (out_keep_mask[i] != math::kHeroBoneCollapse) continue;
            const std::string& n = lower_names[i];
            if (n.empty() || is_ik_or_helper(n) || contains(n, "shoulder") || contains(n, "clavicle") ||
                contains(n, "cape") || contains(n, "cloak") || contains(n, "pauldron") || contains(n, "fore")) {
                continue;
            }
            if (contains(n, exact_upper + "roll") || contains(n, exact_upper + "_roll") ||
                contains(n, exact_upper + "twist") || contains(n, exact_short_upper + "roll") ||
                contains(n, exact_upper2) || contains(n, side + "bicep")) {
                out_keep_mask[i] = math::kHeroBoneUpperArm;
            }
        }
    }

    for (uint32_t i = 0; i < bone_count; ++i) {
        if (out_keep_mask[i] == math::kHeroBoneUpperArm) {
            ++res.upper_kept_count;
            ++res.kept_count;
        } else if (out_keep_mask[i] == math::kHeroBoneForeArm) {
            ++res.fore_kept_count;
            ++res.kept_count;
        } else if (out_keep_mask[i] == math::kHeroBoneHand) {
            ++res.hand_kept_count;
            ++res.kept_count;
        }
    }
    res.valid = (res.fore_kept_count >= 1u && res.hand_kept_count >= 1u);
    return res;
}

bool mesh_lod_uses_any_kept_bone(const uint16_t* bone_part_indices,
                                 uint16_t part_count,
                                 const uint8_t* keep_mask,
                                 size_t mask_len) {
    if (!bone_part_indices || !keep_mask || part_count == 0u || mask_len == 0u) {
        return false;
    }
    for (uint16_t i = 0; i < part_count; ++i) {
        const uint16_t bi = bone_part_indices[i];
        if (static_cast<size_t>(bi) < mask_len && keep_mask[bi] != 0u) {
            return true;
        }
    }
    return false;
}

HeroBodyMeshClass classify_hero_body_mesh_instance(const char* mesh_asset_name,
                                                   uint32_t part_count,
                                                   uint32_t arm_parts,
                                                   uint32_t head_parts,
                                                   bool has_direct_arm) {
    std::string base;
    if (mesh_asset_name != nullptr) {
        const char* start = mesh_asset_name;
        for (const char* p = mesh_asset_name; *p != '\0'; ++p) {
            if (*p == '/' || *p == '\\') {
                start = p + 1;
            }
        }
        for (const char* p = start; *p != '\0' && base.size() < 128u; ++p) {
            const char c = *p;
            base.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c);
        }
    }
    auto has_any = [&](std::initializer_list<std::string_view> toks) -> bool {
        for (std::string_view t : toks) {
            if (base.find(t) != std::string::npos) {
                return true;
            }
        }
        return false;
    };

    const bool name_is_head_or_gear = !base.empty() && has_any({
        "hair", "head", "face", "eye", "cornea", "pupil", "teeth", "tooth", "mouth", "tongue",
        "lash", "brow", "beard", "mustache", "stubble", "helmet", "_hat", "hood", "cape", "cloak",
        "poncho", "scarf", "jetpack", "backpack", "holster", "pouch", "skirt", "legs", "pants",
        "boots", "shoes", "pauldron", "vest"
    });
    const bool name_is_body_or_arm = !base.empty() && has_any({
        "body", "arm", "hand", "glove", "gauntlet", "sleeve", "torso", "upperbody", "outfit",
        "suit", "armor", "tunic", "robe", "chest", "jacket", "coat", "shirt",
        "saber", "lightsaber", "hilt", "blade", "weapon"
    });

    if (has_direct_arm) {
        if (name_is_head_or_gear && !name_is_body_or_arm) {
            return HeroBodyMeshClass::Exclude;
        }
        return HeroBodyMeshClass::IncludeArm;
    }
    if (name_is_head_or_gear && !name_is_body_or_arm) {
        return HeroBodyMeshClass::Exclude;
    }
    if (name_is_body_or_arm) {
        return HeroBodyMeshClass::IncludeArm;
    }
    if (arm_parts > 0u) {
        return HeroBodyMeshClass::IncludeArm;
    }
    if (part_count > 0u && head_parts > 0u) {
        return HeroBodyMeshClass::Exclude;
    }
    return HeroBodyMeshClass::IncludeFallback;
}

bool should_prefer_hero_left_arm(bool ok_r, float dwpn_r, bool ok_l, float dwpn_l) {
    if (!ok_l) {
        return false;
    }
    if (!ok_r) {
        return true;
    }
    if (!std::isfinite(dwpn_r) || !std::isfinite(dwpn_l)) {
        return false;
    }
    // All SWBF2 (2017) humanoid heroes hold primary weapons in the right hand; during spawn-in
    // or waist-idle frames the weapon AABB center can briefly sit closer to LeftHand (e.g. Leia
    // frame 0: R=0.28m vs L=0.19m). Only pick Left if Right is clearly far away (>0.50m) while
    // Left is directly gripping the weapon (<0.20m).
    return (dwpn_r > 0.50f && dwpn_l < 0.20f);
}

int8_t select_hero_non_cloth_skinned_lod(uint8_t cloth_lod_cnt,
                                         uint8_t mesh_lod_cnt,
                                         const uint32_t* lod_mesh_types) {
    if (!lod_mesh_types || cloth_lod_cnt == 0u || mesh_lod_cnt == 0u || cloth_lod_cnt >= mesh_lod_cnt) {
        return -1;
    }
    const uint8_t lim = std::min<uint8_t>(mesh_lod_cnt, 16u);
    for (uint8_t li = cloth_lod_cnt; li < lim; ++li) {
        if (lod_mesh_types[li] == 1u) {
            return static_cast<int8_t>(li);
        }
    }
    return -1;
}

HeroClothGpuOverrideDecision decide_hero_cloth_gpu_override(bool is_gpu_cloth_vtable,
                                                            uint8_t cloth_mode,
                                                            uint8_t cloth_has_bones,
                                                            bool have_arm_slot) {
    HeroClothGpuOverrideDecision out{};
    if (!is_gpu_cloth_vtable || !have_arm_slot || cloth_has_bones == 0u ||
        (cloth_mode != 0u && cloth_mode != 2u)) {
        return out;
    }
    // Setting bit 0 on ClothGpuLodData+0x90 selects EAClothGPUWrappingRenderer queue 3 + mode
    // (skipping EAClothComputeSimTransformCS and dispatching EAClothWrappingCS variant 4 | mode,
    // which skins the cloth mesh purely from SkinningBufferManager[boneOffset]).
    out.use_gpu_arm_skinning = true;
    out.target_queue_index = 3u + static_cast<uint32_t>(cloth_mode);
    return out;
}

bool is_hero_melee_or_weapon_mesh_name(const char* mesh_asset_name) {
    if (mesh_asset_name == nullptr || mesh_asset_name[0] == '\0') {
        return false;
    }
    const char* start = mesh_asset_name;
    for (const char* p = mesh_asset_name; *p != '\0'; ++p) {
        if (*p == '/' || *p == '\\') {
            start = p + 1;
        }
    }
    std::string base;
    for (const char* p = start; *p != '\0' && base.size() < 128u; ++p) {
        const char c = *p;
        base.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c);
    }
    auto has_any = [&](std::initializer_list<std::string_view> toks) -> bool {
        for (std::string_view t : toks) {
            if (base.find(t) != std::string::npos) {
                return true;
            }
        }
        return false;
    };
    const bool is_weapon = has_any({
        "saber", "lightsaber", "hilt", "blade", "blaster", "weapon", "wep_", "staff",
        "electrostaff", "vibro", "pike", "baton", "bowcaster", "rifle", "pistol",
        "carbine", "launcher", "cannon", "sword", "axe", "spear", "shield", "melee", "crossguard"
    });
    if (!is_weapon) {
        return false;
    }
    const bool is_non_weapon = has_any({
        "head", "hair", "face", "eye", "body", "hand", "glove", "arm", "torso",
        "cape", "cloak", "robe", "tunic", "jacket", "pants", "boots",
        "terrain", "rock", "tree", "wall", "floor", "crate", "door", "foliage", "bush", "grass", "ground", "decal", "sky"
    });
    return !is_non_weapon;
}

bool is_hero_melee_saber_strict_mesh_name(const char* mesh_asset_name) {
    if (mesh_asset_name == nullptr || mesh_asset_name[0] == '\0') {
        return false;
    }
    char low_buf[160]{};
    size_t low_len = 0u;
    for (; mesh_asset_name[low_len] != '\0' && low_len < sizeof(low_buf); ++low_len) {
        const char c = mesh_asset_name[low_len];
        low_buf[low_len] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    }
    const std::string_view low(low_buf, low_len);
    auto has_any = [&](std::initializer_list<std::string_view> toks) -> bool {
        for (std::string_view t : toks) {
            if (low.find(t) != std::string_view::npos) {
                return true;
            }
        }
        return false;
    };
    // Reject blasters/rifles/character heads/clothing/holsters/environment meshes strictly so enemy
    // troopers or nearby props never match the unparented held-lightsaber draw-time matcher.
    // Note: intentionally allows "handle" / "body" inside explicit saber names (e.g. saber_handle_mesh).
    if (has_any({"blaster", "rifle", "pistol", "carbine", "sniper", "launcher", "bowcaster",
                 "shotgun", "grenade", "detonator", "turret", "droid", "trooper",
                 "projectile", "saberthrow", "throw_",
                 "heads_", "head_", "_head", "hair", "face", "eye", "teeth", "lash", "brow",
                 "beard", "helmet", "cape", "cloak", "robe", "skirt", "tunic", "jacket", "coat",
                 "vest", "shirt", "glove", "torso", "pant", "boot", "holster", "backpack",
                 "jetpack", "pauldron", "terrain", "rock", "tree", "wall", "floor", "crate",
                 "door", "foliage", "bush", "grass", "ground", "decal", "sky"})) {
        return false;
    }
    return has_any({"lightsaber", "saber", "hilt", "blade", "electrostaff", "melee", "vibro",
                    "doubleblade", "crossguard", "weapon_maul", "maul_wep", "darthmaul_wep",
                    "vader_wep", "darthvader_wep", "darthvader_weapon", "vader_weapon",
                    "luke_wep", "luke_weapon", "rey_wep", "kylo_wep", "kylo_weapon",
                    "kyloren_wep", "kyloren_weapon", "yoda_wep", "obiwan_wep",
                    "anakin_wep", "dooku_wep", "grievous_wep", "maul_weapon", "darthmaul_weapon"});
}

bool should_accept_unparented_hero_saber_mrc(bool body_fallback_active,
                                             uint64_t hero_bone_attach_hits,
                                             uintptr_t mrc,
                                             uintptr_t local_char_mrc,
                                             uintptr_t local_pose_prov,
                                             uintptr_t ti_parent,
                                             int32_t ti_parent_bone_idx,
                                             uint32_t max_bone_count,
                                             bool strict_saber_name_matched,
                                             float dist_to_hand_m) {
    if (!body_fallback_active || hero_bone_attach_hits > 0ull || mrc == 0 || mrc == local_char_mrc ||
        max_bone_count > 64u || !strict_saber_name_matched ||
        !std::isfinite(dist_to_hand_m) || dist_to_hand_m < 0.0f || dist_to_hand_m > 1.35f) {
        return false;
    }
    if (ti_parent == 0) {
        return true;  // Unparented dynamic/throwable lightsaber entity currently held near the Hero's hand.
    }
    // Attached to local Hero's MultiTransform with boneIndex == -1 (not handled by getBoneTransform);
    // reject boneIndex >= 0 (already handled by MultiTransform::getBoneTransform -> avoid double shift)
    // and strictly reject any foreign/enemy parent (ti_parent != local_pose_prov).
    return (local_pose_prov != 0 && ti_parent == local_pose_prov && ti_parent_bone_idx < 0);
}

bool compute_hero_saber_catchup_delta(const HeroSaberStampRecord* ring,
                                      size_t ring_count,
                                      uint64_t now_ms,
                                      uintptr_t mrc,
                                      uintptr_t local_char_mrc,
                                      uintptr_t local_pose_prov,
                                      uintptr_t catchup_saber_pose_prov,
                                      uintptr_t ti_parent,
                                      int32_t ti_parent_bone_idx,
                                      uint32_t max_bone_count,
                                      bool strict_saber_name_matched,
                                      const float mesh_cur_pos[3],
                                      const float sphere_pos[3],
                                      const float cur_target_hand_pos[3],
                                      const float cur_vr_hand_rows[9],
                                      float out_catchup_delta[16],
                                      float* out_match_err_m) {
    if (out_match_err_m) {
        *out_match_err_m = 999.0f;
    }
    if (!ring || ring_count == 0u || mrc == 0 || mrc == local_char_mrc ||
        max_bone_count > 64u || !cur_target_hand_pos || !cur_vr_hand_rows || !out_catchup_delta) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(cur_target_hand_pos[i])) {
            return false;
        }
    }
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(cur_vr_hand_rows[i])) {
            return false;
        }
    }

    const bool is_local_bone_child =
        (ti_parent != 0 && local_pose_prov != 0 && ti_parent == local_pose_prov && ti_parent_bone_idx >= 0);
    const bool is_saber_child =
        (ti_parent != 0 && catchup_saber_pose_prov != 0 && ti_parent == catchup_saber_pose_prov);
    const bool is_unparented = (ti_parent == 0);
    // Blueprint-rooted weapon entities (e.g. Darth Vader / Darth Maul throwable lightsaber Prefabs)
    // carry a non-zero Blueprint TransformInstance parent with boneIndex == -1 (distinct from foreign
    // character bone attachments which always carry ti_parent_bone_idx >= 0).
    const bool is_blueprint_root =
        (!is_local_bone_child && !is_saber_child && !is_unparented && ti_parent_bone_idx < 0);
    if (!is_local_bone_child && !is_saber_child && !is_unparented && !is_blueprint_root) {
        return false;  // Strictly reject foreign/enemy character bone attachments (bone >= 0).
    }

    const bool have_cur = mesh_cur_pos != nullptr &&
                          std::isfinite(mesh_cur_pos[0]) &&
                          std::isfinite(mesh_cur_pos[1]) &&
                          std::isfinite(mesh_cur_pos[2]);
    const bool have_sph = sphere_pos != nullptr &&
                          std::isfinite(sphere_pos[0]) &&
                          std::isfinite(sphere_pos[1]) &&
                          std::isfinite(sphere_pos[2]);
    if (!have_cur && !have_sph) {
        return false;
    }

    size_t best_idx = ring_count;
    float best_err = 1e9f;
    uint64_t best_tick = 0ull;
    for (size_t i = 0; i < ring_count; ++i) {
        const auto& r = ring[i];
        if (!r.valid || now_ms < r.tick_ms || (now_ms - r.tick_ms) > 150ull) {
            continue;
        }
        float d_cur = 1e9f;
        if (have_cur) {
            const float dx = mesh_cur_pos[0] - r.wep_world_pos[0];
            const float dy = mesh_cur_pos[1] - r.wep_world_pos[1];
            const float dz = mesh_cur_pos[2] - r.wep_world_pos[2];
            d_cur = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        float d_sph = 1e9f;
        if (have_sph) {
            const float dx = sphere_pos[0] - r.wep_world_pos[0];
            const float dy = sphere_pos[1] - r.wep_world_pos[1];
            const float dz = sphere_pos[2] - r.wep_world_pos[2];
            d_sph = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        const float d_min = std::min(d_cur, d_sph);
        bool ok = false;
        float err = d_min;
        if (is_saber_child) {
            ok = (d_min <= 1.25f);
        } else if (is_local_bone_child) {
            ok = (strict_saber_name_matched && d_min <= 1.00f) || (d_cur <= 0.12f);
            err = (d_cur <= 0.12f) ? d_cur : d_min;
        } else if (is_blueprint_root) {
            // Blueprint-rooted weapon prefab: require tight CurTransform/bone[0] lock (<= 8cm, or
            // <= 20cm with explicit strict saber name) to our own VR-shifted Wep_Root stamp so
            // world props and nearby enemy sabers can never match.
            ok = (d_cur <= 0.08f) || (strict_saber_name_matched && d_cur <= 0.20f);
            err = d_cur;
        } else {
            // Unparented dynamic/throwable saber: tight CurTransform match (<= 8cm)
            // or explicit strict saber mesh name within 0.65m (auto-releases on Lightsaber Throw).
            if (strict_saber_name_matched) {
                ok = (d_min <= 0.65f);
            } else {
                ok = (d_cur <= 0.08f);
                err = d_cur;
            }
        }
        if (!ok) {
            continue;
        }
        if (best_idx == ring_count ||
            err + 0.005f < best_err ||
            (std::fabs(err - best_err) <= 0.005f && r.tick_ms > best_tick)) {
            best_idx = i;
            best_err = err;
            best_tick = r.tick_ms;
        }
    }
    if (best_idx >= ring_count) {
        return false;
    }

    const auto& best = ring[best_idx];
    const float dpx = cur_target_hand_pos[0] - best.hand_dst_pos[0];
    const float dpy = cur_target_hand_pos[1] - best.hand_dst_pos[1];
    const float dpz = cur_target_hand_pos[2] - best.hand_dst_pos[2];
    if ((dpx * dpx + dpy * dpy + dpz * dpz) > 1.44f) {
        return false;  // Reject > 1.20m respawn/teleport jumps.
    }
    if (!math::compose_rigid_delta_from_bases(
            best.hand_dst_pos, best.hand_vr_rows,
            cur_target_hand_pos, cur_vr_hand_rows,
            out_catchup_delta)) {
        return false;
    }
    if (out_match_err_m) {
        *out_match_err_m = best_err;
    }
    return true;
}

bool compute_hero_emitter_saber_catchup_transform(const HeroSaberStampRecord* ring,
                                                  size_t ring_count,
                                                  uint64_t now_ms,
                                                  const float orig_tf[16],
                                                  float max_match_dist_m,
                                                  float tight_lock_dist_m,
                                                  uint64_t preferred_seq,
                                                  const float cur_target_hand_pos[3],
                                                  const float cur_vr_hand_rows[9],
                                                  float out_patched_tf[16],
                                                  uint64_t* out_matched_seq,
                                                  float* out_match_err_m,
                                                  float* out_shift_m,
                                                  const float* expected_local_offset,
                                                  uint64_t preferred_seq_b,
                                                  float preferred_alpha,
                                                  uint64_t* out_matched_seq_b,
                                                  float* out_matched_alpha,
                                                  const float* expected_local_rot) {
    if (out_matched_seq) *out_matched_seq = 0ull;
    if (out_matched_seq_b) *out_matched_seq_b = 0ull;
    if (out_matched_alpha) *out_matched_alpha = 0.0f;
    if (out_match_err_m) *out_match_err_m = 999.0f;
    if (out_shift_m) *out_shift_m = 0.0f;
    if (!ring || ring_count == 0u || !orig_tf || !cur_target_hand_pos || !cur_vr_hand_rows ||
        !out_patched_tf || !std::isfinite(max_match_dist_m) || max_match_dist_m <= 0.0f) {
        return false;
    }
    static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
    for (int idx : kActiveIdx) {
        if (!std::isfinite(orig_tf[idx])) {
            return false;
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        const float ax = orig_tf[axis * 4 + 0];
        const float ay = orig_tf[axis * 4 + 1];
        const float az = orig_tf[axis * 4 + 2];
        const float len_sq = ax * ax + ay * ay + az * az;
        if (len_sq < 0.0025f || len_sq > 400.0f) {
            return false;
        }
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(cur_target_hand_pos[i])) {
            return false;
        }
    }
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(cur_vr_hand_rows[i])) {
            return false;
        }
    }
    const bool use_local_off = expected_local_offset != nullptr &&
                               std::isfinite(expected_local_offset[0]) &&
                               std::isfinite(expected_local_offset[1]) &&
                               std::isfinite(expected_local_offset[2]);

    // Optional rotation projection for pure in-place wrist rotation (0 mm translation):
    // R_wep_est = R_local^T * R_orig.
    bool have_wep_est_q = false;
    math::Quat wep_est_q{};
    if (expected_local_rot != nullptr) {
        float orig_rows[9]{};
        bool rot_ok = extract_normalized_wep_rows(orig_tf, orig_rows);
        for (int i = 0; rot_ok && i < 9; ++i) {
            if (!std::isfinite(expected_local_rot[i])) rot_ok = false;
        }
        if (rot_ok) {
            float est_rows[9]{};
            for (int ri = 0; ri < 3; ++ri) {
                for (int ci = 0; ci < 3; ++ci) {
                    est_rows[ri * 3 + ci] =
                        expected_local_rot[0 * 3 + ri] * orig_rows[0 * 3 + ci] +
                        expected_local_rot[1 * 3 + ri] * orig_rows[1 * 3 + ci] +
                        expected_local_rot[2 * 3 + ri] * orig_rows[2 * 3 + ci];
                }
            }
            wep_est_q = rows_to_quat_orthonormal(est_rows);
            have_wep_est_q = true;
        }
    }

    static constexpr uint64_t kMaxFreshStampAgeMs = 85ull;
    static constexpr uint64_t kMaxSegmentOldAgeMs = 135ull;
    static constexpr float kMaxCatchupShiftM = 0.55f;

    auto stamp_pred_pos = [&](const HeroSaberStampRecord& r, float out_p[3]) {
        float px = r.wep_world_pos[0];
        float py = r.wep_world_pos[1];
        float pz = r.wep_world_pos[2];
        if (use_local_off && r.has_wep_rows) {
            px += expected_local_offset[0] * r.wep_rows[0] +
                  expected_local_offset[1] * r.wep_rows[3] +
                  expected_local_offset[2] * r.wep_rows[6];
            py += expected_local_offset[0] * r.wep_rows[1] +
                  expected_local_offset[1] * r.wep_rows[4] +
                  expected_local_offset[2] * r.wep_rows[7];
            pz += expected_local_offset[0] * r.wep_rows[2] +
                  expected_local_offset[1] * r.wep_rows[5] +
                  expected_local_offset[2] * r.wep_rows[8];
        }
        out_p[0] = px;
        out_p[1] = py;
        out_p[2] = pz;
    };

    auto stamp_dist = [&](const HeroSaberStampRecord& r) -> float {
        float p[3]{};
        stamp_pred_pos(r, p);
        const float dx = orig_tf[12] - p[0];
        const float dy = orig_tf[13] - p[1];
        const float dz = orig_tf[14] - p[2];
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };

    size_t best_a = ring_count;
    size_t best_b = ring_count;
    float best_alpha = 0.0f;
    float best_err = 999.0f;

    // Priority 1: Exact companion EmitterMesh segment (preferred_seq -> preferred_seq_b at preferred_alpha)
    // so EmitterGraph blade receives the EXACT same interpolated M_catchup as EmitterMesh hilt.
    if (preferred_seq != 0ull) {
        size_t idx_a = ring_count;
        size_t idx_b = ring_count;
        for (size_t i = 0; i < ring_count; ++i) {
            const auto& r = ring[i];
            if (!r.valid || now_ms < r.tick_ms || (now_ms - r.tick_ms) > kMaxSegmentOldAgeMs) {
                continue;
            }
            if (r.seq == preferred_seq) idx_a = i;
            if (preferred_seq_b != 0ull && r.seq == preferred_seq_b) idx_b = i;
        }
        if (idx_a < ring_count && idx_b < ring_count &&
            (now_ms - ring[idx_b].tick_ms) <= kMaxFreshStampAgeMs) {
            const float a = std::clamp(std::isfinite(preferred_alpha) ? preferred_alpha : 0.0f, 0.0f, 1.0f);
            float pa[3]{}, pb[3]{};
            stamp_pred_pos(ring[idx_a], pa);
            stamp_pred_pos(ring[idx_b], pb);
            const float ix = pa[0] + a * (pb[0] - pa[0]);
            const float iy = pa[1] + a * (pb[1] - pa[1]);
            const float iz = pa[2] + a * (pb[2] - pa[2]);
            const float d = std::sqrt((orig_tf[12] - ix) * (orig_tf[12] - ix) +
                                      (orig_tf[13] - iy) * (orig_tf[13] - iy) +
                                      (orig_tf[14] - iz) * (orig_tf[14] - iz));
            if (std::isfinite(d) && d <= max_match_dist_m) {
                best_a = idx_a;
                best_b = idx_b;
                best_alpha = a;
                best_err = d;
            }
        } else if (idx_a < ring_count && (now_ms - ring[idx_a].tick_ms) <= kMaxFreshStampAgeMs) {
            const float d = stamp_dist(ring[idx_a]);
            if (std::isfinite(d) && d <= max_match_dist_m) {
                best_a = idx_a;
                best_b = ring_count;
                best_alpha = 0.0f;
                best_err = d;
            }
        }
    }

    // Priority 2: Continuous 6DOF segment projection (tight_lock_dist_m > 0, used for EmitterMesh hilt
    // and offset-calibrated EmitterGraph blade). Frostbite interpolates SimpleState transforms smoothly
    // at 90 Hz between consecutive 30 Hz Sim stamps [A, B] (~44ms behind), so projecting orig_tf onto
    // [A, B] eliminates the 30 Hz sawtooth jump caused by snapping to discrete Sim ticks.
    const bool strict_closest = std::isfinite(tight_lock_dist_m) && tight_lock_dist_m > 0.0f;
    if (best_a >= ring_count && strict_closest) {
        size_t sorted[16]{};
        size_t scnt = 0u;
        const size_t rlim = std::min<size_t>(ring_count, 16u);
        for (size_t i = 0; i < rlim; ++i) {
            const auto& r = ring[i];
            if (!r.valid || r.seq == 0ull || now_ms < r.tick_ms || (now_ms - r.tick_ms) > kMaxSegmentOldAgeMs) {
                continue;
            }
            sorted[scnt++] = i;
        }
        for (size_t i = 1; i < scnt; ++i) {
            const size_t key = sorted[i];
            size_t j = i;
            while (j > 0 && ring[sorted[j - 1]].seq > ring[key].seq) {
                sorted[j] = sorted[j - 1];
                --j;
            }
            sorted[j] = key;
        }

        float best_score = 999.0f;
        uint64_t best_tie_seq = 0ull;
        auto consider_candidate = [&](size_t ia, size_t ib, float alpha, float err_p, float score, uint64_t tie_seq) {
            if (!std::isfinite(err_p) || err_p > max_match_dist_m || !std::isfinite(score)) {
                return;
            }
            if (best_a >= ring_count ||
                score + 0.0025f < best_score ||
                (std::fabs(score - best_score) <= 0.0025f && tie_seq > best_tie_seq)) {
                best_a = ia;
                best_b = ib;
                best_alpha = alpha;
                best_err = err_p;
                best_score = score;
                best_tie_seq = tie_seq;
            }
        };

        // 2a) Consecutive stamp segments [sorted[j], sorted[j+1]]
        for (size_t j = 0; j + 1u < scnt; ++j) {
            const size_t ia = sorted[j];
            const size_t ib = sorted[j + 1u];
            const auto& ra = ring[ia];
            const auto& rb = ring[ib];
            if ((now_ms - rb.tick_ms) > kMaxFreshStampAgeMs) {
                continue;
            }
            if (rb.tick_ms < ra.tick_ms || (rb.tick_ms - ra.tick_ms) > 75ull) {
                continue;
            }
            float pa[3]{}, pb[3]{};
            stamp_pred_pos(ra, pa);
            stamp_pred_pos(rb, pb);
            const float dx = pb[0] - pa[0];
            const float dy = pb[1] - pa[1];
            const float dz = pb[2] - pa[2];
            const float seg_len2 = dx * dx + dy * dy + dz * dz;
            if (!std::isfinite(seg_len2) || seg_len2 > 0.25f) {
                continue;  // Ignore > 0.50m teleport segments.
            }

            float w_sum = 0.0f;
            float a_sum = 0.0f;
            if (seg_len2 >= 4e-6f) {  // >= 2mm segment
                const float ux = orig_tf[12] - pa[0];
                const float uy = orig_tf[13] - pa[1];
                const float uz = orig_tf[14] - pa[2];
                const float a_p = std::clamp((ux * dx + uy * dy + uz * dz) / seg_len2, 0.0f, 1.0f);
                const float wp = seg_len2 / 1e-4f;  // Weight = (L / 1cm)^2
                a_sum += wp * a_p;
                w_sum += wp;
            }

            math::Quat qa{}, qb{};
            bool have_rot_seg = false;
            if (have_wep_est_q && ra.has_wep_rows && rb.has_wep_rows) {
                qa = rows_to_quat_orthonormal(ra.wep_rows);
                qb = rows_to_quat_orthonormal(rb.wep_rows);
                have_rot_seg = true;
                float w_ab[3]{}, w_ae[3]{};
                quat_to_rotvec(math::mul(math::conjugate(qa), qb), w_ab);
                quat_to_rotvec(math::mul(math::conjugate(qa), wep_est_q), w_ae);
                const float ab2 = w_ab[0] * w_ab[0] + w_ab[1] * w_ab[1] + w_ab[2] * w_ab[2];
                if (ab2 >= 6.4e-5f) {  // >= ~0.46 deg rotation
                    const float a_r = std::clamp(
                        (w_ae[0] * w_ab[0] + w_ae[1] * w_ab[1] + w_ae[2] * w_ab[2]) / ab2, 0.0f, 1.0f);
                    const float wr = ab2 / 3.6e-3f;  // Weight = (theta / 3.4deg)^2
                    a_sum += wr * a_r;
                    w_sum += wr;
                }
            }

            const float alpha = (w_sum > 0.0f) ? std::clamp(a_sum / w_sum, 0.0f, 1.0f) : 1.0f;
            const float ix = pa[0] + alpha * dx;
            const float iy = pa[1] + alpha * dy;
            const float iz = pa[2] + alpha * dz;
            const float err_p = std::sqrt((orig_tf[12] - ix) * (orig_tf[12] - ix) +
                                          (orig_tf[13] - iy) * (orig_tf[13] - iy) +
                                          (orig_tf[14] - iz) * (orig_tf[14] - iz));
            float score = err_p;
            if (have_rot_seg) {
                const math::Quat q_interp = slerp_quat(qa, qb, alpha);
                float w_err[3]{};
                quat_to_rotvec(math::mul(math::conjugate(q_interp), wep_est_q), w_err);
                const float err_r_m = 0.15f * std::sqrt(w_err[0] * w_err[0] + w_err[1] * w_err[1] + w_err[2] * w_err[2]);
                score = std::sqrt(err_p * err_p + err_r_m * err_r_m);
            }
            consider_candidate(ia, ib, alpha, err_p, score, rb.seq);
        }

        // 2b) Individual fresh stamps (fallback when only 1 stamp exists or gap > 75ms)
        for (size_t j = 0; j < scnt; ++j) {
            const size_t ia = sorted[j];
            const auto& ra = ring[ia];
            if ((now_ms - ra.tick_ms) > kMaxFreshStampAgeMs) {
                continue;
            }
            const float err_p = stamp_dist(ra);
            float score = err_p;
            if (have_wep_est_q && ra.has_wep_rows) {
                const math::Quat qa = rows_to_quat_orthonormal(ra.wep_rows);
                float w_err[3]{};
                quat_to_rotvec(math::mul(math::conjugate(qa), wep_est_q), w_err);
                const float err_r_m = 0.15f * std::sqrt(w_err[0] * w_err[0] + w_err[1] * w_err[1] + w_err[2] * w_err[2]);
                score = std::sqrt(err_p * err_p + err_r_m * err_r_m);
            }
            consider_candidate(ia, ring_count, 0.0f, err_p, score, ra.seq);
        }
    }

    // Priority 3: Uncalibrated offset match (only when tight_lock_dist_m <= 0):
    // prefer the newest seq within 0.14m so a slow-walk prior tick T_{k-1} that happens to sit
    // closer to the offset shroud never overrides current tick T_k; fallback to closest within max_match_dist_m.
    if (best_a >= ring_count && !strict_closest) {
        const float recent_lim = std::min(max_match_dist_m, 0.14f);
        uint64_t best_recent_seq = 0ull;
        size_t best_recent_idx = ring_count;
        float best_recent_err = 999.0f;
        uint64_t best_close_seq = 0ull;
        size_t best_close_idx = ring_count;
        float best_close_err = 999.0f;
        for (size_t i = 0; i < ring_count; ++i) {
            const auto& r = ring[i];
            if (!r.valid || now_ms < r.tick_ms || (now_ms - r.tick_ms) > kMaxFreshStampAgeMs) {
                continue;
            }
            const float d = stamp_dist(r);
            if (!std::isfinite(d) || d > max_match_dist_m) {
                continue;
            }
            if (d <= recent_lim && (best_recent_idx == ring_count || r.seq > best_recent_seq ||
                                    (r.seq == best_recent_seq && d < best_recent_err))) {
                best_recent_idx = i;
                best_recent_seq = r.seq;
                best_recent_err = d;
            }
            if (best_close_idx == ring_count ||
                d + 0.005f < best_close_err ||
                (std::fabs(d - best_close_err) <= 0.005f && r.seq > best_close_seq)) {
                best_close_idx = i;
                best_close_err = d;
                best_close_seq = r.seq;
            }
        }
        if (best_recent_idx < ring_count) {
            best_a = best_recent_idx;
            best_err = best_recent_err;
        } else if (best_close_idx < ring_count) {
            best_a = best_close_idx;
            best_err = best_close_err;
        }
    }

    if (best_a >= ring_count) {
        return false;
    }

    const auto& ra = ring[best_a];
    float src_hand_pos[3] = {ra.hand_dst_pos[0], ra.hand_dst_pos[1], ra.hand_dst_pos[2]};
    float src_hand_rows[9]{};
    std::memcpy(src_hand_rows, ra.hand_vr_rows, sizeof(src_hand_rows));
    uint64_t out_seq_a = ra.seq;
    uint64_t out_seq_b = 0ull;
    float out_a = 0.0f;
    if (best_b < ring_count) {
        const auto& rb = ring[best_b];
        out_seq_b = rb.seq;
        out_a = std::clamp(best_alpha, 0.0f, 1.0f);
        for (int k = 0; k < 3; ++k) {
            src_hand_pos[k] = ra.hand_dst_pos[k] + out_a * (rb.hand_dst_pos[k] - ra.hand_dst_pos[k]);
        }
        slerp_rows_orthonormal(ra.hand_vr_rows, rb.hand_vr_rows, out_a, src_hand_rows);
    }

    const float dpx = cur_target_hand_pos[0] - src_hand_pos[0];
    const float dpy = cur_target_hand_pos[1] - src_hand_pos[1];
    const float dpz = cur_target_hand_pos[2] - src_hand_pos[2];
    const float shift = std::sqrt(dpx * dpx + dpy * dpy + dpz * dpz);
    if (!std::isfinite(shift) || shift > kMaxCatchupShiftM) {
        return false;  // Reject > 0.55m respawn/teleport/stale world-emitter jumps.
    }

    float catchup_delta[16]{};
    if (!math::compose_rigid_delta_from_bases(
            src_hand_pos, src_hand_rows,
            cur_target_hand_pos, cur_vr_hand_rows,
            catchup_delta)) {
        return false;
    }

    math::transform_frostbite_linear_transform(orig_tf, catchup_delta, out_patched_tf);
    // Preserve Frostbite Emitter LinearTransform .w padding lanes (Emitter*::setTransform zeroes +0x5C).
    out_patched_tf[3] = orig_tf[3];
    out_patched_tf[7] = orig_tf[7];
    out_patched_tf[11] = orig_tf[11];
    out_patched_tf[15] = orig_tf[15];

    if (out_matched_seq) *out_matched_seq = out_seq_a;
    if (out_matched_seq_b) *out_matched_seq_b = out_seq_b;
    if (out_matched_alpha) *out_matched_alpha = out_a;
    if (out_match_err_m) *out_match_err_m = best_err;
    if (out_shift_m) *out_shift_m = shift;
    return true;
}

bool should_pump_hero_wep_tqe(bool vr_active,
                              bool force_1p_heroes,
                              bool body_fallback_active,
                              bool hero_mesh_active,
                              uintptr_t self,
                              uintptr_t expected_vtbl,
                              uintptr_t live_vtbl,
                              uint32_t live_update_mask,
                              uintptr_t live_data_ptr,
                              uintptr_t live_bone_query_ptr,
                              uintptr_t entry_anim_inst,
                              uintptr_t local_anim_inst,
                              uint64_t now_ms,
                              uint64_t last_sim_ms) {
    if (!vr_active || !force_1p_heroes || !body_fallback_active || !hero_mesh_active) {
        return false;
    }
    if (!is_user_ptr(self) || !is_user_ptr(expected_vtbl) || live_vtbl != expected_vtbl) {
        return false;
    }
    if (live_update_mask == 0u || !is_user_ptr(live_data_ptr) || !is_user_ptr(live_bone_query_ptr)) {
        return false;
    }
    if (!is_user_ptr(local_anim_inst) || entry_anim_inst != local_anim_inst) {
        return false;
    }
    if (now_ms < last_sim_ms || (now_ms - last_sim_ms) > 250ull) {
        return false;
    }
    return true;
}

void predict_hero_saber_hand_target(const float target_hand_pos[3],
                                    const float cam_vel[3],
                                    float elapsed_s,
                                    float /*frame_dt_s*/,
                                    float out_dst_pos[3],
                                    float* out_pred_shift_m) {
    if (out_pred_shift_m) {
        *out_pred_shift_m = 0.0f;
    }
    if (!target_hand_pos || !out_dst_pos) {
        return;
    }
    out_dst_pos[0] = target_hand_pos[0];
    out_dst_pos[1] = target_hand_pos[1];
    out_dst_pos[2] = target_hand_pos[2];
    if (!cam_vel || !std::isfinite(cam_vel[0]) || !std::isfinite(cam_vel[1]) || !std::isfinite(cam_vel[2])) {
        return;
    }
    // Compensate ONLY the elapsed time since the latest WorldRenderModule::setupViews (clamped 0..15ms)
    // with zero artificial forward overshoot so Wep_Root never leads ahead of the hand while running.
    const float lead_s = (std::isfinite(elapsed_s) && elapsed_s > 0.0f)
        ? std::clamp(elapsed_s, 0.0f, 0.015f) : 0.0f;
    float dx = cam_vel[0] * lead_s;
    float dy = cam_vel[1] * lead_s;
    float dz = cam_vel[2] * lead_s;
    float shift = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!std::isfinite(shift)) {
        return;
    }
    if (shift > 0.30f) {
        const float s = 0.30f / shift;
        dx *= s;
        dy *= s;
        dz *= s;
        shift = 0.30f;
    }
    out_dst_pos[0] += dx;
    out_dst_pos[1] += dy;
    out_dst_pos[2] += dz;
    if (out_pred_shift_m) {
        *out_pred_shift_m = shift;
    }
}

bool match_hero_arm_to_saber_stamp(const HeroSaberStampRecord* ring,
                                   size_t ring_count,
                                   uint64_t now_ms,
                                   const float body_orig_hand_pos[3],
                                   const float cur_target_hand_pos[3],
                                   float out_hand_dst_pos[3],
                                   float out_hand_vr_rows[9],
                                   float* out_pose_err_m,
                                   float* out_shift_m,
                                   int64_t now_qpc,
                                   int64_t qpc_freq) {
    if (out_pose_err_m) {
        *out_pose_err_m = 999.0f;
    }
    if (out_shift_m) {
        *out_shift_m = 0.0f;
    }
    if (!ring || ring_count == 0u || !body_orig_hand_pos || !cur_target_hand_pos ||
        !out_hand_dst_pos || !out_hand_vr_rows) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(body_orig_hand_pos[i]) || !std::isfinite(cur_target_hand_pos[i])) {
            return false;
        }
    }

    // ClientLevel::updatePostFrame pumps Wep_Root at 90 Hz right before Render Frame N draws, so
    // the lightsaber visible on Frame N sits at the latest (max seq) fresh stamp (<18ms QPC age).
    // Rejecting stamps older than 18ms (QPC) guarantees a 30 Hz stall can NEVER freeze the 90 Hz
    // arm or induce TAA triple-ghosting/elbow pumping.
    const bool use_qpc_gate = (now_qpc > 0ll && qpc_freq > 0ll);
    const int64_t max_qpc_age = use_qpc_gate ? (qpc_freq * 18ll) / 1000ll : 0ll;
    size_t best_idx = ring_count;
    float best_pose_err = 999.0f;
    float best_shift = 0.0f;
    uint64_t best_seq = 0ull;

    for (size_t i = 0; i < ring_count; ++i) {
        const auto& r = ring[i];
        if (!r.valid || !r.has_orig_hand_pos || r.seq == 0ull ||
            now_ms < r.tick_ms || (now_ms - r.tick_ms) > 150ull) {
            continue;
        }
        if (use_qpc_gate) {
            if (r.stamp_qpc <= 0ll || now_qpc < r.stamp_qpc || (now_qpc - r.stamp_qpc) > max_qpc_age) {
                continue;
            }
        }
        const float sx = r.hand_dst_pos[0] - cur_target_hand_pos[0];
        const float sy = r.hand_dst_pos[1] - cur_target_hand_pos[1];
        const float sz = r.hand_dst_pos[2] - cur_target_hand_pos[2];
        const float shift = std::sqrt(sx * sx + sy * sy + sz * sz);
        if (!std::isfinite(shift) || shift > 0.45f) {
            continue;
        }
        bool valid_rows = true;
        for (int k = 0; k < 9; ++k) {
            if (!std::isfinite(r.hand_vr_rows[k])) {
                valid_rows = false;
                break;
            }
        }
        if (!valid_rows) {
            continue;
        }
        if (best_idx == ring_count || r.seq > best_seq) {
            best_idx = i;
            best_seq = r.seq;
            best_shift = shift;
            const float px = body_orig_hand_pos[0] - r.orig_hand_pos[0];
            const float py = body_orig_hand_pos[1] - r.orig_hand_pos[1];
            const float pz = body_orig_hand_pos[2] - r.orig_hand_pos[2];
            best_pose_err = std::sqrt(px * px + py * py + pz * pz);
        }
    }

    if (best_idx >= ring_count) {
        return false;
    }

    std::memcpy(out_hand_dst_pos, ring[best_idx].hand_dst_pos, sizeof(float) * 3u);
    std::memcpy(out_hand_vr_rows, ring[best_idx].hand_vr_rows, sizeof(float) * 9u);
    if (out_pose_err_m) {
        *out_pose_err_m = best_pose_err;
    }
    if (out_shift_m) {
        *out_shift_m = best_shift;
    }
    return true;
}

uint64_t mask_hero_excluded_mesh_views(uint64_t orig_vis_mask, uint64_t main_eye_view_bits) {
    return orig_vis_mask & ~main_eye_view_bits;
}

HeroAttachBoneClass classify_hero_attached_bone_name(const char* bone_name, bool use_left_arm) {
    if (bone_name == nullptr || bone_name[0] == '\0') {
        return HeroAttachBoneClass::Unknown;
    }
    std::string low;
    for (size_t i = 0; bone_name[i] != '\0' && i < 64u; ++i) {
        const char c = bone_name[i];
        low.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c);
    }
    auto has_any = [&](std::initializer_list<std::string_view> toks) -> bool {
        for (std::string_view t : toks) {
            if (low.find(t) != std::string::npos) {
                return true;
            }
        }
        return false;
    };
    auto is_alpha = [](char c) -> bool { return c >= 'a' && c <= 'z'; };
    auto has_side_any = [&](std::initializer_list<std::string_view> toks) -> bool {
        for (std::string_view t : toks) {
            const bool need_start_delim = (t.size() >= 2u && (t[0] == 'r' || t[0] == 'l') && t[1] == '_');
            const bool need_end_delim =
                (t.size() >= 2u && t[t.size() - 2u] == '_' && (t.back() == 'r' || t.back() == 'l'));
            size_t pos = low.find(t);
            while (pos != std::string::npos) {
                const bool ok_start = !need_start_delim || pos == 0u || !is_alpha(low[pos - 1u]);
                const size_t end = pos + t.size();
                const bool ok_end = !need_end_delim || end >= low.size() || !is_alpha(low[end]);
                if (ok_start && ok_end) {
                    return true;
                }
                pos = low.find(t, pos + 1u);
            }
        }
        return false;
    };

    // Never shift holstered/sheathed/belt/back/body/cape/head/leg attachments.
    if (has_any({"holster", "sheath", "scabbard", "belt", "backpack", "jetpack",
                 "cape", "cloak", "robe", "skirt", "tunic", "poncho", "scarf", "pauldron",
                 "helmet", "head", "neck", "face", "eye", "jaw", "hair", "spine", "chest",
                 "hips", "pelvis", "trajectory", "thigh", "upleg", "leg", "calf", "knee",
                 "foot", "toe", "ankle", "shoulder", "clavicle", "upperarm", "forearm",
                 "elbow", "bicep", "back"})) {
        return HeroAttachBoneClass::ExcludedBody;
    }

    // Opposite-side arm/hand/weapon exclusions (delimited for r_/l_ prefixes & _r/_l suffixes
    // so "Wep_Root"/"Weapon_Root" never collide with "wep_r"/"weapon_r", and "Saber_Attach"
    // never collides with "r_attach").
    if (use_left_arm) {
        if (has_side_any({"righthand", "r_hand", "right_hand", "hand_r", "rightarm", "r_arm",
                          "right_arm", "rightwrist", "r_wrist", "rightthumb", "rightindex",
                          "rightmiddle", "rightring", "rightpinky", "rightfinger",
                          "rightweapon", "right_weapon", "wep_r", "weapon_r", "attach_r", "r_attach"})) {
            return HeroAttachBoneClass::ExcludedBody;
        }
    } else {
        if (has_side_any({"lefthand", "l_hand", "left_hand", "hand_l", "leftarm", "l_arm",
                          "left_arm", "leftwrist", "l_wrist", "leftthumb", "leftindex",
                          "leftmiddle", "leftring", "leftpinky", "leftfinger",
                          "leftweapon", "left_weapon", "wep_l", "weapon_l", "attach_l", "l_attach"})) {
            return HeroAttachBoneClass::ExcludedBody;
        }
    }

    // Held weapon / lightsaber / active-hand attachment bones (checked BEFORE bare "root").
    if (has_any({"wep_root", "weaponroot", "weapon_root", "saber", "lightsaber", "hilt",
                 "blade", "melee", "weapon", "wep_", "blaster", "gun", "sword", "staff",
                 "baton", "pike"})) {
        return HeroAttachBoneClass::WeaponOrHand;
    }
    if (use_left_arm) {
        if (has_side_any({"lefthand", "l_hand", "left_hand", "hand_l", "leftwrist", "l_wrist",
                          "leftthumb", "leftindex", "leftmiddle", "leftring", "leftpinky",
                          "leftfinger", "left_prop", "l_prop", "left_attach", "l_attach", "attach_l"})) {
            return HeroAttachBoneClass::WeaponOrHand;
        }
    } else {
        if (has_side_any({"righthand", "r_hand", "right_hand", "hand_r", "rightwrist", "r_wrist",
                          "rightthumb", "rightindex", "rightmiddle", "rightring", "rightpinky",
                          "rightfinger", "right_prop", "r_prop", "right_attach", "r_attach", "attach_r"})) {
            return HeroAttachBoneClass::WeaponOrHand;
        }
    }

    // Exclude bare character root / upper-arm / camera / IK helper bones.
    if (low == "root" || has_side_any({"rightarm", "leftarm", "r_arm", "l_arm", "camera", "aim"})) {
        return HeroAttachBoneClass::ExcludedBody;
    }
    return HeroAttachBoneClass::Unknown;
}

bool should_transform_hero_attached_bone_transform(HeroAttachBoneClass bone_cls,
                                                   const float src_tf[16],
                                                   const float orig_hand_pos[3]) {
    if (bone_cls == HeroAttachBoneClass::ExcludedBody || !src_tf || !orig_hand_pos) {
        return false;
    }
    static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
    for (int idx : kActiveIdx) {
        if (!std::isfinite(src_tf[idx])) {
            return false;
        }
    }
    if (!std::isfinite(orig_hand_pos[0]) || !std::isfinite(orig_hand_pos[1]) || !std::isfinite(orig_hand_pos[2])) {
        return false;
    }
    // Validate non-degenerate affine basis (permits uniform scaling e.g. Yoda while rejecting zero/garbage).
    for (int axis = 0; axis < 3; ++axis) {
        const float ax = src_tf[axis * 4 + 0];
        const float ay = src_tf[axis * 4 + 1];
        const float az = src_tf[axis * 4 + 2];
        const float len_sq = ax * ax + ay * ay + az * az;
        if (len_sq < 0.0025f || len_sq > 400.0f) {
            return false;
        }
    }
    const float dx = src_tf[12] - orig_hand_pos[0];
    const float dy = src_tf[13] - orig_hand_pos[1];
    const float dz = src_tf[14] - orig_hand_pos[2];
    const float dist_sq = dx * dx + dy * dy + dz * dz;
    // Explicit WeaponOrHand bones allow up to 1.25m (covers double-bladed sabers / Wep_Root offset);
    // unnamed Unknown bones must sit within 0.35m of the Hero's live 3P hand joint.
    const float max_dist_sq = (bone_cls == HeroAttachBoneClass::WeaponOrHand) ? 1.5625f : 0.1225f;
    return dist_sq <= max_dist_sq;
}

bool should_transform_hero_anim_bone_output(HeroAttachBoneClass bone_cls,
                                            bool in_scoped_output,
                                            const float src_tf[16],
                                            const float orig_hand_pos[3]) {
    if (!in_scoped_output && bone_cls != HeroAttachBoneClass::WeaponOrHand) {
        return false;
    }
    return should_transform_hero_attached_bone_transform(bone_cls, src_tf, orig_hand_pos);
}

bool should_use_hero_hand_as_weapon_pivot(bool is_body_only, const float aabb_size[3]) {
    if (is_body_only) {
        return true;
    }
    if (aabb_size == nullptr) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (std::isfinite(aabb_size[i]) && aabb_size[i] > 0.70f) {
            return true;
        }
    }
    return false;
}

void set_fp_weapon_mesh_delta(const float world_delta[16],
                              const float prev_world_delta[16],
                              const float anchor_base_pos[3]) {
    if (!world_delta || !anchor_base_pos) {
        clear_fp_weapon_mesh_delta();
        return;
    }
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    std::memcpy(g_fp_mesh_state.world_delta, world_delta, sizeof(g_fp_mesh_state.world_delta));
    if (prev_world_delta) {
        std::memcpy(g_fp_mesh_state.prev_world_delta, prev_world_delta, sizeof(g_fp_mesh_state.prev_world_delta));
    } else {
        std::memcpy(g_fp_mesh_state.prev_world_delta, world_delta, sizeof(g_fp_mesh_state.prev_world_delta));
    }
    std::memcpy(g_fp_mesh_state.anchor_base_pos, anchor_base_pos, sizeof(g_fp_mesh_state.anchor_base_pos));
    g_fp_mesh_state.active = true;
    g_fp_mesh_active_atomic.store(true, std::memory_order_release);
}

void clear_fp_weapon_mesh_delta() {
    g_fp_mesh_active_atomic.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    g_fp_mesh_state.active = false;
}

MrcFpCacheAction decide_mrc_fp_cache_action(bool vr_active,
                                            bool is_first_person,
                                            float weapon_fov,
                                            bool has_entries,
                                            bool has_non_null_fp_proj,
                                            bool has_null_fp_proj) {
    MrcFpCacheAction out{};
    if (!is_first_person) {
        return out;
    }
    const bool has_custom_fov = std::isfinite(weapon_fov) && (weapon_fov >= engine::offsets::kMrcMinWeaponFovRad);
    if (vr_active) {
        out.suppress_weapon_fov = has_custom_fov;
        // Invalidate any stale Theater-mode 55-deg or single-eye cached fpProjParams CB so
        // rebuildViewState immediately rebuilds with pair.second == nullptr (per-eye ViewConstants).
        out.invalidate_cache = has_non_null_fp_proj;
    } else {
        // Upon returning to Theater mode, invalidate once if the model still holds a VR-mode
        // null fpProjParams cache entry so flat-screen 1P weapon FOV is cleanly restored.
        out.suppress_weapon_fov = false;
        out.invalidate_cache = has_custom_fov && has_entries && has_null_fp_proj && !has_non_null_fp_proj;
    }
    return out;
}

bool should_skip_first_person_fov_rebuild(const char* debug_name, uint32_t mask) {
    if (mask != 1u || debug_name == nullptr) {
        return false;
    }
    return std::strstr(debug_name, "isFirstPerson") != nullptr;
}

bool is_valid_projection_matrix4x4(const float proj[16]) {
    if (!proj) {
        return false;
    }
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(proj[i])) {
            return false;
        }
    }
    // Perspective projection has non-zero X/Y scale at [0]/[5] and non-zero perspective divide at [11] (-1 or +1).
    return std::fabs(proj[0]) > 1e-4f && std::fabs(proj[5]) > 1e-4f && std::fabs(proj[11]) > 0.5f;
}

std::string format_rv_trace() {
    std::lock_guard<std::mutex> lock(g_trace_mutex);
    const uint64_t hits = g_main_hits.load(std::memory_order_relaxed);
    std::ostringstream o;
    o << "rv_calls=" << g_total_calls.load(std::memory_order_relaxed)
      << " main_hits=" << hits
      << " eye0=" << g_eye0_hits.load(std::memory_order_relaxed)
      << " eye1=" << g_eye1_hits.load(std::memory_order_relaxed)
      << " asym_frust=" << g_asym_frustum_fixes.load(std::memory_order_relaxed)
      << " fp_proj=" << g_fp_proj_fixes.load(std::memory_order_relaxed)
      << " fp_inv=" << g_fp_cache_invalidations.load(std::memory_order_relaxed)
      << " fp_non_wpn_skip=" << g_fp_non_weapon_skipped.load(std::memory_order_relaxed)
      << " override=" << (g_override_active.load(std::memory_order_relaxed) ? 1 : 0)
      << " main_rv=0x" << std::hex << engine::get_render_view_fast()
      << " seen(" << std::dec << g_recent_count << ")=[";
    for (size_t i = 0; i < g_recent_count; ++i) {
        if (i > 0) o << ",";
        o << "0x" << std::hex << g_recent_rvs[i];
    }
    o << "]" << std::dec;
    if (hits > 0) {
        char buf[160]{};
        std::snprintf(buf, sizeof(buf),
                      " last=(eye=%d pos=%.2f,%.2f,%.2f sx=%.3f sy=%.3f ox=%.3f oy=%.3f)",
                      g_last_eye, g_last_pos[0], g_last_pos[1], g_last_pos[2],
                      g_last_sx, g_last_sy, g_last_ox, g_last_oy);
        o << buf;
    }
    return o.str();
}

}  // namespace swbf2vr::hooks
