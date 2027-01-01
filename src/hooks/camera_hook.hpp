#pragma once

#include "xr/xr_session.hpp"

#include <cstdint>
#include <functional>
#include <string>

namespace swbf2vr::hooks {

using CameraPoseProvider = std::function<bool(bool advance_frame,
                                              int& out_eye_idx,
                                              xr::EyeRenderTargetPose& out_pose,
                                              float& out_world_scale,
                                              xr::HeadAimTracking& out_aim)>;

struct CameraPatchMatch {
    float base_transform[16]{};
    xr::HeadAimTracking aim{};
    uint32_t age = 0;
};

struct CameraMatchStats {
    uint64_t hits = 0;
    uint64_t aged_hits = 0;
    uint64_t misses = 0;
};

bool install_camera_hook(CameraPoseProvider provider);
void remove_camera_hook();
void set_camera_override_active(bool active);
void set_force_1p_heroes(bool enabled);
void set_hero_1p_offsets(float fwd_m, float up_m);
uint64_t get_hero_1p_hits();
uint64_t get_hero_1p_raw_calls();
bool is_hero_1p_active_recently(uint64_t now_ms = 0);
bool is_hero_3p_body_fallback_active();
// Pure gate deciding whether SoldierThirdPersonCamera::computeTransform should snap to 1st-person:
// requires active VR, force_1p, live infantry/hero gameplay (auto-disengages on Victory/Defeat/
// Pre-Spawn/Pause so cinematic end-of-round backgrounds stay unclipped), valid non-zero pivot,
// non-diorama Y, valid chase arm, and orthonormal basis.
bool should_activate_hero_1p_camera(bool vr_active,
                                    bool force_1p,
                                    bool comfort_active,
                                    bool gameplay_active,
                                    const float target_pos[3],
                                    float arm_len,
                                    bool ortho);
// Selects Frostbite RenderView near clip plane under Reversed-Z:
// 0.04m for 1P troopers/vehicles (close blaster/wall clearance) vs 0.12m while Hero/3P -> 1P
// is actively running (clips the 3P character's own head/hair cleanly while staying inside the
// 0.35m character physics capsule to prevent wall-peek clipping and blaster slicing).
float compute_vr_near_plane(float cur_near, bool reversed_z, bool hero_1p_active);
bool get_observed_main_camera_pos(math::Vec3& out_pos);
void disable_camera_for_process_exit_lockfree();
void call_original_rv_update(uintptr_t rv, uint32_t mask, const char* debug_name = "SWBF2VR");
bool get_base_game_transform(float out_tf[16], uint64_t max_age_ms = 250ull);
bool get_base_game_transform_if_matching(const float cur_tf[16], float out_tf[16]);
void record_camera_patch(const float base_tf[16],
                         const float patched_tf[16],
                         const xr::HeadAimTracking& aim,
                         uint64_t now_ms = 0);
void reset_camera_patch_history();
bool match_camera_patch(const float cur_tf[16],
                        CameraPatchMatch& out_match,
                        uint64_t now_ms = 0);
struct MrcFpCacheAction {
    bool suppress_weapon_fov = false;
    bool invalidate_cache = false;
};

CameraMatchStats get_camera_match_stats();
uint64_t get_camera_hook_hits();
uint64_t get_fp_proj_fix_count();
uint64_t get_fp_cache_invalidations();
uint64_t get_fp_mesh_transform_count();
uint64_t get_fp_non_weapon_skipped_count();
uint64_t get_hero_3p_weapon_mesh_count();
uint64_t get_hero_3p_socket_transform_count();
uint64_t get_hero_3p_bone_attach_count();
uint64_t get_hero_3p_weapon_unexclude_count();
uint64_t get_hero_3p_arm_reveal_count();
void notify_camera_respawn();
bool is_death_camera_stabilized();
bool get_camera_comfort_aim_lock(float& out_yaw, float& out_pitch);
float get_camera_comfort_vignette();
uint64_t get_death_stabilize_count();
void set_fp_weapon_mesh_delta(const float world_delta[16],
                              const float prev_world_delta[16],
                              const float anchor_base_pos[3]);
void clear_fp_weapon_mesh_delta();
// Updates the active 3rd-person Hero/Reinforcement weapon 6DOF mesh/socket delta and expands
// its SpatialCullTree bounding sphere to the live VR hand before Frostbite runs view culling.
void update_hero_3p_weapon_mesh_delta(const float base_transform[16],
                                      const math::FirstPersonWeaponDelta& delta,
                                      float world_scale);
void clear_hero_3p_weapon_mesh_delta();
MrcFpCacheAction decide_mrc_fp_cache_action(bool vr_active,
                                            bool is_first_person,
                                            float weapon_fov,
                                            bool has_entries,
                                            bool has_non_null_fp_proj,
                                            bool has_null_fp_proj);
bool should_apply_1p_weapon_mesh_6dof(bool fp_mesh_active, uint8_t is_first_person, float orig_weapon_fov);
bool is_frostbite_model_slot_type(uint32_t slot_type);
bool is_frostbite_socket_3p_vis_slot(int32_t vis_slot);
bool should_transform_hero_3p_mesh_entry(uintptr_t mrc,
                                         uintptr_t mesh_addr,
                                         size_t mrc_entry_count,
                                         uint32_t mesh_type,
                                         uint32_t bone_count,
                                         bool match_all_entries,
                                         const uintptr_t* mesh_filters,
                                         size_t filter_count);
// Pure gate for ModelRenderCache::applyViewFilterToMeshModel (0x140F56690):
// un-excludes ONLY the active 3P Hero weapon MeshModel (and direct weapon child attachments)
// from Frostbite's camera-proximity excludeViewHandle while keeping the Hero's body/head excluded.
bool should_unexclude_hero_3p_weapon_mesh_model(uintptr_t scope_mrc,
                                                uintptr_t ctx_mrc,
                                                uintptr_t mesh_model,
                                                uintptr_t parent_mesh_model,
                                                const uintptr_t* weapon_mms,
                                                size_t weapon_mm_count);
struct HeroArmMaskResult {
    bool valid = false;
    uint32_t upper_arm_idx = 0xFFFFFFFFu;
    uint32_t forearm_idx = 0xFFFFFFFFu;
    uint32_t hand_idx = 0xFFFFFFFFu;
    uint32_t upper_kept_count = 0u;
    uint32_t fore_kept_count = 0u;
    uint32_t hand_kept_count = 0u;
    uint32_t kept_count = 0u;
};
// Exact Frostbite 3 bone-name hash (FNV-1 32-bit, case-sensitive; verified at 0x14084B780 -> 0x140808D14).
uint32_t frostbite_bone_name_hash(const char* name);
// Builds a per-bone role mask (HeroArmBoneRole: 0=Collapse, 1=UpperArm, 2=ForeArm, 3=Hand/Fingers)
// for a Hero's 3P character skeleton for either right or left arm.
HeroArmMaskResult build_hero_arm_bone_mask(const char* const* bone_names,
                                           const int32_t* hierarchy,
                                           uint32_t bone_count,
                                           bool use_left_arm,
                                           uint8_t* out_keep_mask,
                                           size_t out_mask_len);
// Builds a per-bone role mask directly on MeshModel's exact render skeleton (e.g. 248-bone
// visual skeleton with facial/hair bones) using Frostbite FNV-1 BoneNameHashes + render Hierarchy,
// optionally guided by gameplay SkeletonAsset hashes for custom Hero/Alien/Droid bone names.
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
                                                     uint32_t hint_upper_arm_hash = 0u,
                                                     const uint32_t* hint_upper_extra_hashes = nullptr,
                                                     size_t hint_upper_extra_count = 0u);
// Returns true iff a skinned MeshSetLod references at least one kept arm/hand bone
// (used to un-exclude Body/Arm/Glove MeshInstances while leaving Head/Hair/Helmet excluded).
bool mesh_lod_uses_any_kept_bone(const uint16_t* bone_part_indices,
                                 uint16_t part_count,
                                 const uint8_t* keep_mask,
                                 size_t mask_len);
enum class HeroBodyMeshClass : uint8_t {
    Exclude = 0,
    IncludeFallback = 1,
    IncludeArm = 2,
};
// Classifies a skinned MeshInstance on a Hero's 3P body MeshModel using both its Frostbite
// MeshAsset::Name (Asset+0x18) and optional MeshSetLod::bonePartIndices so Body/Arm/Hand/Glove
// MeshInstances are revealed even when bonePartCount == 0 while Head/Hair/Eyes/Cape stay culled.
HeroBodyMeshClass classify_hero_body_mesh_instance(const char* mesh_asset_name,
                                                   uint32_t part_count,
                                                   uint32_t arm_parts,
                                                   uint32_t head_parts,
                                                   bool has_direct_arm);
// Decides whether to select the left arm instead of the primary right arm for 3P Hero arm reveal:
// all SWBF2 (2017) humanoid heroes hold primary weapons in the right hand, so only switch to left
// if right is unavailable or clearly far from the weapon while left is right on the grip.
bool should_prefer_hero_left_arm(bool ok_r, float dwpn_r, bool ok_l, float dwpn_l);
// Selects the highest-detail non-cloth GPU-skinned LOD index (>= cloth_lod_cnt with meshType == 1)
// on a Hero cloth MeshInstance (e.g. hansolo_01_jacket_mesh) so Main Eye Views render its sleeves
// with 2-bone IK armOff while collapsing its torso to 0-area (Shadow Cascades keep live cloth LOD 0).
int8_t select_hero_non_cloth_skinned_lod(uint8_t cloth_lod_cnt,
                                         uint8_t mesh_lod_cnt,
                                         const uint32_t* lod_mesh_types);
struct HeroClothGpuOverrideDecision {
    bool use_gpu_arm_skinning = false;
    uint32_t target_queue_index = 0u;
};
// Decides whether a Hero arm-bearing ClothWrapping MeshInstance (e.g. hansolo_01_jacket_mesh)
// can be routed through EAClothWrappingCS's native skinning-only permutation (bit0=1 -> queue 3+mode,
// skipping 3P cloth sim) with our 2-bone IK armOff bone palette.
HeroClothGpuOverrideDecision decide_hero_cloth_gpu_override(bool is_gpu_cloth_vtable,
                                                            uint8_t cloth_mode,
                                                            uint8_t cloth_has_bones,
                                                            bool have_arm_slot);
// Returns true iff a MeshAsset::Name belongs to a held melee/lightsaber/blaster weapon
// (used to match non-body weapon child meshes on the Hero's own character model).
bool is_hero_melee_or_weapon_mesh_name(const char* mesh_asset_name);
// Strict melee/lightsaber-only MeshAsset::Name classifier (excludes blasters/rifles/body/env)
// used by the stateless draw-time matcher for unparented/throwable lightsabers (e.g. Darth Maul).
bool is_hero_melee_saber_strict_mesh_name(const char* mesh_asset_name);
// Pure stateless gate deciding whether an unparented/non-bone-attached 3P lightsaber ModelRenderCache
// drawn near a melee Hero's hand should receive 6DOF VR hand transform (auto-releases on saber throw,
// rejects enemies/blasters/characters, and stays dormant when direct bone-attach already runs).
bool should_accept_unparented_hero_saber_mrc(bool body_fallback_active,
                                             uint64_t hero_bone_attach_hits,
                                             uintptr_t mrc,
                                             uintptr_t local_char_mrc,
                                             uintptr_t local_pose_prov,
                                             uintptr_t ti_parent,
                                             int32_t ti_parent_bone_idx,
                                             uint32_t max_bone_count,
                                             bool strict_saber_name_matched,
                                             float dist_to_hand_m);
struct HeroSaberStampRecord {
    bool valid = false;
    bool has_orig_hand_pos = false;
    bool has_wep_rows = false;
    bool from_90hz_pump = false;
    uint64_t tick_ms = 0;
    uint64_t seq = 0;
    int64_t stamp_qpc = 0;
    float elapsed_s = 0.0f;
    float lead_s = 0.0f;
    uint32_t stamp_tid = 0u;
    float orig_hand_pos[3]{};   // Raw unpatched 3P RightHand world pos of Animation Pose A(N)
    float wep_world_pos[3]{};   // World pos written to Wep_Root (patched_tf[12..14])
    float wep_rows[9]{};        // Normalized 3x3 basis rows of patched Wep_Root transform
    float hand_dst_pos[3]{};    // Target VR hand pos active when Wep_Root was stamped
    float hand_vr_rows[9]{};    // Target VR hand basis rows active when Wep_Root was stamped
};
// Pure safety gate deciding whether a tracked Hero Wep_Root TransformQueryEntity* is still live
// and eligible for 90 Hz re-evaluation during ClientLevel::updatePostFrame (blocks stale/destroyed/
// disabled entities and guarantees zero dangling pointers on Hero death, pause, or level unload).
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
                              uint64_t last_sim_ms);
// Computes the smooth 90 Hz camera-velocity-extrapolated VR hand target for UpdatePass_PostAnimation
// and 90 Hz ClientLevel::updatePostFrame (Wep_Root stamping), replacing discrete 30/60 Hz steps.
void predict_hero_saber_hand_target(const float target_hand_pos[3],
                                    const float cam_vel[3],
                                    float elapsed_s,
                                    float frame_dt_s,
                                    float out_dst_pos[3],
                                    float* out_pred_shift_m = nullptr);
// Locks a melee/lightsaber Hero's 3P arm/hand IK on Render Frame N to the exact latest (max seq)
// fresh Wep_Root stamp produced for Render Frame N. When now_qpc/qpc_freq are provided, rejects
// stamps older than 18ms so a 30 Hz stall can NEVER freeze the 90 Hz arm or cause triple-ghosting.
bool match_hero_arm_to_saber_stamp(const HeroSaberStampRecord* ring,
                                   size_t ring_count,
                                   uint64_t now_ms,
                                   const float body_orig_hand_pos[3],
                                   const float cur_target_hand_pos[3],
                                   float out_hand_dst_pos[3],
                                   float out_hand_vr_rows[9],
                                   float* out_pose_err_m = nullptr,
                                   float* out_shift_m = nullptr,
                                   int64_t now_qpc = 0ll,
                                   int64_t qpc_freq = 0ll);
// Matches a non-body held lightsaber MRC (already stamped by AnimBoneOutput or MultiTransform
// 1-2 frames earlier, e.g. Darth Vader / Luke / Kylo) against the recent stamp ring and outputs
// the incremental 90 Hz render-time catch-up matrix M_catchup that aligns the saber to the live
// Render-Frame-N VR hand pose with 0 ms lag (auto-releases during Lightsaber Throw).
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
                                      float* out_match_err_m = nullptr);
// Computes the 90 Hz rigid catch-up world LinearTransform for a Hero lightsaber EmitterMesh
// (hilt/mesh at EmitterManager+0x9E0) or EmitterGraph/GpuEmitter (blade/glow/sparks at +0xA90)
// whose Frostbite render-interpolated transform moves continuously at 90 Hz along consecutive
// 30 Hz Sim Wep_Root stamp segments [A, B] (at ~44ms interpolation delay).
// Projects `orig_tf` onto consecutive stamp segments [A, B] (using translation + optional learned
// local rotation `expected_local_rot`) to recover the exact continuous parameter alpha in [0, 1]
// and slerp/lerp the matching VR hand pose, eliminating 30 Hz sawtooth hand vibration while
// preserving local hilt-to-blade offsets to <0.1mm and auto-releasing on Lightsaber Throw
// (> max_match_dist_m), stale stamps (> 85ms), or respawn teleports (> 0.55m).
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
                                                  uint64_t* out_matched_seq = nullptr,
                                                  float* out_match_err_m = nullptr,
                                                  float* out_shift_m = nullptr,
                                                  const float* expected_local_offset = nullptr,
                                                  uint64_t preferred_seq_b = 0ull,
                                                  float preferred_alpha = 0.0f,
                                                  uint64_t* out_matched_seq_b = nullptr,
                                                  float* out_matched_alpha = nullptr,
                                                  const float* expected_local_rot = nullptr);
// Masks out Main Eye View bits (Root0 / Root1, view_type == 0) from an excluded Hero body
// MeshInstance's subEntry->visibleViewsMask while preserving all shadow-cascade view bits.
uint64_t mask_hero_excluded_mesh_views(uint64_t orig_vis_mask, uint64_t main_eye_view_bits);
enum class HeroAttachBoneClass : uint8_t {
    Unknown = 0,       // Unnamed/custom bone: decide by live distance to Hero hand (<= 0.35m)
    WeaponOrHand = 1,  // Active hand or held weapon attachment bone (RightHand, Wep_Root, Lightsaber, etc.)
    ExcludedBody = 2,  // Never move (Head, Spine, Hips, Legs, Cape, Holster, Back, Opposite Arm)
};
// Classifies a Frostbite skeleton bone name for 6DOF Hero lightsaber/melee bone-attachment tracking
// (MultiTransform::getBoneTransform, SubsetTransform::update & AntAnimatableInstance::getBoneTransform).
HeroAttachBoneClass classify_hero_attached_bone_name(const char* bone_name, bool use_left_arm);
// Pure gate verifying a bone's world transform is valid affine and within the allowed hand distance
// before applying world_delta to a local Hero's lightsaber/melee bone attachment.
bool should_transform_hero_attached_bone_transform(HeroAttachBoneClass bone_cls,
                                                   const float src_tf[16],
                                                   const float orig_hand_pos[3]);
// Pure gate for AntAnimatableInstance::getBoneTransform (0x1408477E0): inside GameAnimatable
// bone-output scopes accepts WeaponOrHand & near-hand Unknown; outside those scopes (e.g.
// GameAnimatable::getBoneTransform 0x140D04D00) strictly requires explicit WeaponOrHand bones.
bool should_transform_hero_anim_bone_output(HeroAttachBoneClass bone_cls,
                                            bool in_scoped_output,
                                            const float src_tf[16],
                                            const float orig_hand_pos[3]);
// Returns true when the Hero's 3P RightHand joint should serve as the 6DOF grip pivot instead of
// the weapon AABB center (true for body-only/melee Heroes and elongated >0.70m weapons such as
// lightsabers whose AABB midpoint sits halfway down the blade rather than at the hilt).
bool should_use_hero_hand_as_weapon_pivot(bool is_body_only, const float aabb_size[3]);
bool should_skip_first_person_fov_rebuild(const char* debug_name, uint32_t mask);
bool is_valid_projection_matrix4x4(const float proj[16]);
std::string format_rv_trace();

}  // namespace swbf2vr::hooks
