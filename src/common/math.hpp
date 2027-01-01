#pragma once

#include <array>
#include <cstdint>

namespace swbf2vr::math {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

struct Mat4 {
    std::array<float, 16> m{};
};

Quat normalize(const Quat& q);
Quat conjugate(const Quat& q);
Quat mul(const Quat& a, const Quat& b);
Vec3 rotate_vec3(const Quat& q, const Vec3& v);

Mat4 mat4_mul(const Mat4& a, const Mat4& b);
Mat4 mat4_transpose(const Mat4& a);

// Extract yaw around +Y (OpenXR right-handed Y-up convention) in radians.
float extract_yaw_rad(const Quat& q);
Quat quat_from_yaw_rad(float yaw_rad);
Quat quat_from_pitch_rad(float pitch_rad);
Quat quat_from_roll_rad(float roll_rad);
void extract_euler_yxz(const Quat& q, float& out_yaw, float& out_pitch, float& out_roll);
float wrap_angle_pi(float rad);
float wrap_angle_2pi(float rad);

// Compute world-space pose of a quad placed in front of a reference yaw/position.
void compute_theater_quad_pose(const Vec3& anchor_pos,
                               float anchor_yaw_rad,
                               float distance_m,
                               float height_offset_m,
                               Vec3& out_pos,
                               Quat& out_orient);

// Compose relative OpenXR eye pose onto Frostbite's LinearTransform (row-major, 0-w col).
void compose_vr_camera_transform(const float game_transform[16],
                                 const Vec3& rel_eye_pos,
                                 const Quat& rel_eye_orient,
                                 float world_scale,
                                 float out_transform[16]);

// Build Frostbite row-vector reversed-Z asymmetric projection matrix and exact inverse.
void build_frostbite_asym_projection(float angle_left_rad,
                                     float angle_right_rad,
                                     float angle_up_rad,
                                     float angle_down_rad,
                                     float orig_m22,
                                     float orig_m32,
                                     Mat4& out_proj,
                                     Mat4& out_proj_inv);

struct FrostbiteProjParams {
    float fov_y_rad = 1.57f;
    float fov_x_rad = 1.57f;
    float aspect = 1.0f;
    float off_x = 0.0f;
    float off_y = 0.0f;
};

// Compute native RenderView input scalars (fovY, fovX, aspect, viewportOffset) from OpenXR tangents.
FrostbiteProjParams compute_frostbite_proj_params(float angle_left_rad,
                                                  float angle_right_rad,
                                                  float angle_up_rad,
                                                  float angle_down_rad);

// Compute projective corner rays (c_near - c_far) / max_len from Frostbite Frustum::m_corners[8]
// (8x float4 layout at Frustum + 0x60: c0/c1=BL near/far, c2/c3=TL near/far, c4/c5=BR near/far, c6/c7=TR near/far).
// Returns false if lengths are invalid/degenerate. out_len_ratio receives max_len / min_len if non-null.
bool compute_projective_frustum_corner_rays(const float corners_8x4[32],
                                            Vec3& out_bl,
                                            Vec3& out_br,
                                            Vec3& out_tr,
                                            Vec3& out_tl,
                                            float* out_len_ratio = nullptr);

// Compute 3D aim point in OpenXR LOCAL space lying on the soldier's true firing line
// (starting at anchor_pos along aim_dir) at convergence depth_m in front of eye_center_pos.
Vec3 compute_gun_reticle_world_point(const Vec3& anchor_pos,
                                     const Vec3& eye_center_pos,
                                     const Vec3& aim_dir,
                                     float depth_m,
                                     float world_scale = 1.0f);

// Project a 3D point in OpenXR LOCAL space into an eye's UV [0..1]x[0..1] using its pose and asymmetric FOV.
// Returns false if behind the eye or outside the extended frustum.
bool project_world_point_to_eye_uv(const Vec3& world_point,
                                   const Vec3& eye_pos,
                                   const Quat& eye_orient,
                                   float angle_left_rad,
                                   float angle_right_rad,
                                   float angle_up_rad,
                                   float angle_down_rad,
                                   float& out_u,
                                   float& out_v);

// Compute stabilized two-handed aim orientation from primary hand to off-hand foregrip.
// Aims -Z along normalize(support_pos - primary_pos) while preserving primary_orient's roll.
// Returns false if distance is outside [min_dist_m, max_dist_m] or support hand is behind primary.
bool compute_two_handed_aim_quat(const Vec3& primary_pos,
                                 const Quat& primary_orient,
                                 const Vec3& support_pos,
                                 Quat& out_orient,
                                 float min_dist_m = 0.10f,
                                 float max_dist_m = 0.65f);

struct FirstPersonWeaponDelta {
    Vec3 head_offset_world{};      // (head_center_pos - anchor_pos) in OpenXR LOCAL space
    Vec3 hand_offset_from_head{};  // (hand_pos - head_center_pos) in OpenXR LOCAL space
    float hand_roll_rad = 0.0f;
    float aim_yaw_rad = 0.0f;
    float base_y_offset = 0.0f;    // Local Y offset in T_base (negative lowers blaster from chin to chest)
    float base_z_offset = 0.0f;    // Local Z offset in T_base (negative pushes blaster forward)
    bool cancel_head_translation = true;
    bool apply_hand_6dof = false;
    // When set, the weapon's grip stays on the hand at any pitch, and the weapon is turned by the difference
    // between hand_orient (this frame) and the aim the game camera was built with (an earlier sample).
    bool lock_grip_to_hand = false;
    Quat hand_orient{};
    float aim_pitch_rad = 0.0f;
    Vec3 grip_offset{};            // Weapon-local metres: x right, y up, z forward
    bool left_handed = false;      // Mirror horizontal rest offset when holding blaster in left hand
};

// Speed-adaptive low-pass filter for a tracked controller: steadies a still hand, stays out of the way of a
// moving one. level 0 = off.
class PoseSmoother {
public:
    void reset() { primed_ = false; }
    void update(Vec3& pos, Quat& orient, float dt_s, int level);

private:
    bool primed_ = false;
    Vec3 pos_{};
    Quat orient_{};
    float speed_ = 0.0f;
    float turn_rate_ = 0.0f;
};

// Compute the world-space rigid delta matrix M_world_delta (row-major 4x4, p_new = p_old * M_world_delta)
// that moves Frostbite's 1P weapon + 1P arm meshes from the soldier's eye-attached chin pose to the
// player's lowered chest/hand 6DOF pose (with head-clearance protection so turning left/right never
// passes the weapon across the chin or through the head). Optionally outputs its exact inverse for shadows.
// Returns true if a non-identity transform was computed, false if identity.
bool compute_first_person_weapon_mesh_delta(const float base_transform[16],
                                            const FirstPersonWeaponDelta& delta,
                                            float world_scale,
                                            float out_world_delta[16],
                                            float* out_inv_world_delta = nullptr);

// Transform a Frostbite LinearTransform (4x float4, preserving w-lane padding) by a rigid world delta.
void transform_frostbite_linear_transform(const float src_tf[16],
                                          const float world_delta[16],
                                          float dst_tf[16]);

// Transform a 3D world-space point (e.g. BoundingSphere center or SkinnedMesh BoneOrigin) by world_delta.
void transform_frostbite_point3(const float src_pt[3],
                                const float world_delta[16],
                                float dst_pt[3]);

// Transform a Frostbite 3x4 row-major skinning bone matrix (12 floats = 3x float4 rows, verified at 0x140F599FA)
// by a rigid world_delta. Set add_translation=false when a separate BoneOrigin ShaderParam is also transformed.
void transform_frostbite_bone_3x4(const float src_bone[12],
                                  const float world_delta[16],
                                  bool add_translation,
                                  float dst_bone[12]);

// Compute the world-space 1P weapon camera transform (Frostbite LinearTransform, row-major, w=0 col)
// to write into WorldViewDesc::m_firstPersonTransform (+0x2D10, used by DirectionalShadowModule).
void compute_first_person_weapon_view_transform(const float base_transform[16],
                                                const float eye_transform[16],
                                                const FirstPersonWeaponDelta& delta,
                                                float world_scale,
                                                float out_fp_transform[16]);

// Where a shot should start in the soldier's aim frame (origin = eye, -Z = aim forward), matching
// SWBF2017's compute_first_person_weapon_mesh_delta() grip placement and head-clearance cylinder.
Vec3 compute_muzzle_in_aim_space(const FirstPersonWeaponDelta& delta,
                                 float right_m,
                                 float up_m,
                                 float forward_m,
                                 float world_scale = 1.0f,
                                 bool is_hero_3p_blaster = false);

// Scale an eye render size, then shrink proportionally if either side exceeds max_w / max_h
// (e.g. Pimax Crystal Super >4096 px vs Frostbite 4096 px native RT cap), snapped to 8 px.
// Returns true if the size had to be shrunk to fit.
bool fit_eye_size(uint32_t base_w, uint32_t base_h, float scale, uint32_t max_w, uint32_t max_h,
                  uint32_t& out_w, uint32_t& out_h);

// Rotate a movement stick vector (x = right, y = forward) from head yaw into Frostbite's aim yaw frame
// so pushing forward moves where the player is looking even when Hand-Aim points elsewhere.
void rotate_move_to_aim_frame(float& x, float& y, float head_yaw_rad, float aim_yaw_rad);

// Clamps locked 6DOF hand-from-head offset to a body-safe 1P reach envelope so extending the arm
// completely forward/sideways never pulls Frostbite's 141-bone 1P soldier torso out in front of view.
Vec3 clamp_locked_hand_offset(const Vec3& hand_from_head_raw, float hand_y_bias, float world_scale);

// Removes Frostbite's over-the-shoulder horizontal pivot shift (aimSim+0x460 - aimSim+0x230)
// from render_state's 3P chase pivot so VR 1st-person Hero/Reinforcement cameras sit dead-center
// on the character's head/spine rather than on the left/right shoulder, preserving exact Y height
// and smooth render-frame interpolation (rotating by render_yaw - sim_yaw per 0x1416DF51C).
void remove_third_person_shoulder_offset(const float target_pos[3],
                                         float shift_x,
                                         float shift_z,
                                         float sim_yaw_rad,
                                         float render_yaw_rad,
                                         float out_centered_pos[3]);

// Converts Frostbite's 3rd-person character chase camera (SoldierThirdPersonCamera) into a 1st-person
// head/visor camera anchored directly on the character's target pivot (heroes, reinforcements, 3P units).
// Uses Frostbite row-major basis: row 1 = up, row 2 = back (forward = -row 2).
bool compute_third_person_to_first_person_pos(const float cam_tf[16],
                                              const float target_pos[3],
                                              float fwd_m,
                                              float up_m,
                                              float out_pos[3]);

// Computes the right-handed orthonormal world-space basis [right(3), up(3), back(3)] of a Hero's
// 3P hand/fist from live joint world positions (wrist, elbow, and optional finger MCP knuckles):
//   - fwd   = palm direction (wrist -> middle knuckle, fallback midpoint(index,pinky), fallback forearm)
//   - up    = thumb-up axis across the knuckles (pinky -> index, fallback pinky/wrist -> thumb),
//             orthogonalized against fwd (same right-handed convention for both Right and Left hands)
//   - back  = -fwd
//   - right = cross(up, back)   (det == +1.0, exact SO(3))
// Used for melee/lightsaber/Force Heroes so the 3P fist + weapon rotate rigidly into the VR
// controller's upright thumb-on-top frame instead of inheriting awkward downward/sideways 3P stances.
bool compute_hero_hand_fist_basis(const float hand_world[3],
                                  const float elbow_world[3],
                                  const float* index_world_opt,
                                  const float* middle_world_opt,
                                  const float* pinky_world_opt,
                                  const float* thumb_world_opt,
                                  float out_basis_rows[9]);

// Composes a world-space rigid 4x4 LinearTransform delta M (row-vector: p_new = p_old * M)
// directly from a live same-snapshot 3P hand pose (src_pos, src_basis_rows [right,up,back])
// into a target VR hand pose (dst_pos, dst_basis_rows [right,up,back]).
// Used inside MultiTransform/AnimBoneOutput/MRC hooks so the saber bone (Wep_Root) and hand
// fingers always transform from the exact same skeleton snapshot with 0 mm (R_w - I)*delta drift.
bool compose_rigid_delta_from_bases(const float src_pos[3],
                                    const float src_basis_rows[9],
                                    const float dst_pos[3],
                                    const float dst_basis_rows[9],
                                    float out_world_delta[16]);

// Computes the world-space rigid delta matrix M_world_delta (row-major 4x4, p_new = p_old * M_world_delta)
// that moves a 3rd-person Hero/Reinforcement weapon from its original Frostbite world pivot (orig_weapon_pos)
// into the player's live 6DOF VR hand (or comfortable lower-right/left 1P view in Head-Aim), rotating
// around the grip pivot by the live display-time hand orientation delta relative to base_transform
// (or relative to orig_hand_basis_opt for melee/lightsaber Heroes whose 3P fist sits at an arbitrary
// downward/sideways idle angle). Optionally outputs the target world hand position and target VR
// hand orientation basis rows [right(3), up(3), back(3)].
bool compute_third_person_weapon_mesh_delta(const float base_transform[16],
                                            const FirstPersonWeaponDelta& delta,
                                            const float orig_weapon_pos[3],
                                            float world_scale,
                                            float out_world_delta[16],
                                            float out_target_pos[3] = nullptr,
                                            const float* orig_hand_basis_opt = nullptr,
                                            float out_vr_basis_rows[9] = nullptr);

// Pure bit-scan index math matching Frostbite's power-of-2 chunked ModelHandle pool (0x140D405F0).
// Returns false if handle < 2 or out of plausible pool bounds.
bool compute_frostbite_handle_pool_slot(uint32_t handle, uint32_t& out_bucket, uint32_t& out_local_idx);

// Computes the exact world-space center of a Frostbite MeshInstance from its live local AABB
// (mesh_inst+0x00 min, +0x10 max, updated per frame in MeshModel::CurTransform space by 0x140E69C20)
// and MeshModel::CurTransform (+0x130). Rejects uninitialized, inverted, degenerate, or huge AABBs.
bool compute_mesh_instance_aabb_world_center(const float aabb_min[3],
                                             const float aabb_max[3],
                                             const float mesh_tf[16],
                                             float out_world_center[3],
                                             float out_size[3] = nullptr);

// Transforms a bind-pose axis-aligned bounding box [part_min, part_max] by a Frostbite 3x4 row-major
// skinning bone matrix (12 floats: row0=(m00,m01,m02,tx), row1=(m10,m11,m12,ty), row2=(m20,m21,m22,tz),
// verified at 0x1403F3170 & 0x140E6A204) and optional world origin offset, writing the exact transformed
// world-space AABB [out_min, out_max]. Returns false on degenerate/non-finite inputs.
bool transform_aabb_by_frostbite_bone_3x4(const float part_min[3],
                                          const float part_max[3],
                                          const float bone_3x4[12],
                                          const float* bone_origin_opt,
                                          float out_min[3],
                                          float out_max[3]);

// Transforms a bind-pose point (e.g. SkeletonAsset::ModelPose[b].trans) by a live Frostbite 3x4
// GPU skinning matrix (+ optional bone origin) to recover the exact live world-space joint position.
bool transform_point_by_frostbite_bone_3x4(const float bind_pt[3],
                                           const float bone_3x4[12],
                                           const float* bone_origin_opt,
                                           float out_world[3]);

// Per-bone role mask for Hero 3P -> 1P arm reveal skinning:
//   0 = Collapse to shoulder joint (Head/Hair/Neck/Spine/Clavicle/Legs/Off-hand)
//   1 = UpperArm (RightArm + RightArmRoll*): 2-bone analytical IK from VR shoulder to IK elbow
//   2 = ForeArm (RightForeArm + proximal roll): 2-bone analytical IK from IK elbow to 6DOF wrist
//   3 = Hand (RightHand + all fingers/grip): rigid world_delta (millimeter-locked to 6DOF weapon)
//   4 = ForeArmDistal (distal RightForeArmRoll1/RightWrist near wrist cuff): half-angle swing bridge
//       between ForeArm and Hand pivoted at the exact wrist seam to eliminate cuff/wrist gap & LBS pinch
enum HeroArmBoneRole : uint8_t {
    kHeroBoneCollapse = 0u,
    kHeroBoneUpperArm = 1u,
    kHeroBoneForeArm = 2u,
    kHeroBoneHand = 3u,
    kHeroBoneForeArmDistal = 4u,
};

struct HeroTwoBoneIkDebug {
    float shoulder_eff[3]{};
    float elbow_ik[3]{};
    float hand_new[3]{};
    float scale_upper = 1.0f;
    float scale_fore = 1.0f;
    float wrist_swing_deg = 0.0f;
};

// Computes the anatomical VR shoulder socket anchor from the Hero's live 3P shoulder joint +
// roomscale head offset, clamped gently relative to eye_world in the horizontal torso basis so
// violent 3P animations never poke the shoulder into the 0.12m near clip plane or detach behind.
void compute_hero_shoulder_anchor_vr(const float shoulder_world_orig[3],
                                     const float eye_world[3],
                                     const float right_h[3],
                                     const float back_h[3],
                                     const float head_shift_world[3],
                                     float upper_arm_len,
                                     bool use_left_arm,
                                     float out_shoulder_vr[3]);

// Builds per-view Hero 1P arm-only GPU skinning matrices for the character's 3P body MeshModel:
// - Kept weapon-hand + forearm bones (keep_mask[b] != 0) are rigidly transformed by world_delta
//   so the Hero's real fingers stay millimeter-locked to the 6DOF weapon grip & trigger.
// - All other body/head/neck/torso/leg bones (keep_mask[b] == 0) are collapsed to scale=0 at the
//   single transformed elbow joint (world_delta * elbow_world_orig), discarding all head/torso/leg
//   triangles as zero-area while smoothly capping the forearm sleeve closed at the elbow with zero
//   stretched triangles. Preserves exact GPU bone-origin compensation when bone_origin_opt != nullptr.
bool build_hero_arm_only_skinning_matrices(const float* src_bones,
                                           uint32_t bone_count,
                                           const uint8_t* keep_mask,
                                           const float world_delta[16],
                                           const float elbow_world_orig[3],
                                           const float* bone_origin_opt,
                                           float* dst_bones);

// Builds per-view Hero 1P full connected-arm (UpperArm + ForeArm + Hand/Fingers) GPU skinning
// matrices using analytical 2-bone Law-of-Cosines IK from the player's VR shoulder to the 6DOF
// weapon wrist:
// - Hand/finger bones (role == kHeroBoneHand) move rigidly by world_delta (exact weapon grip lock).
// - ForeArm bones (role == kHeroBoneForeArm) connect E_ik -> H_new via pure shortest-arc swing from
//   the forearm's world_delta orientation (zero wrist twist/candy-wrapper pinch, exact wrist seam).
// - UpperArm bones (role == kHeroBoneUpperArm) connect S_eff -> E_ik via pure shortest-arc swing
//   from the forearm's IK orientation (zero elbow twist pinch, exact elbow & shoulder seams).
// - All non-arm bones (role == kHeroBoneCollapse) collapse to scale=0 at S_eff (clean shoulder cap
//   outside peripheral FOV, zero head/hair/torso clipping, full-body shadows preserved in cascades).
bool build_hero_two_bone_ik_arm_skinning_matrices(const float* src_bones,
                                                  uint32_t bone_count,
                                                  const uint8_t* bone_roles,
                                                  const float world_delta[16],
                                                  const float shoulder_world_orig[3],
                                                  const float elbow_world_orig[3],
                                                  const float hand_world_orig[3],
                                                  const float shoulder_vr_target[3],
                                                  const float elbow_pole_hint[3],
                                                  const float* bone_origin_opt,
                                                  float* dst_bones,
                                                  HeroTwoBoneIkDebug* out_dbg = nullptr);

struct CameraComfortOutput {
    bool active = false;             // True while death/ragdoll/knockdown comfort stabilization is engaged
    bool locked = false;             // True while world anchor is rock-solid stationary (not blending out)
    bool hard_cut = false;           // True on a single-frame >2.5m camera cut (e.g. killer-cam / respawn)
    float vignette_strength = 0.0f;  // Automatic soft peripheral comfort vignette [0.0 .. 0.55]
    const char* trigger_reason = "none";
};

// Stabilizes Frostbite's violent flat-screen infantry death/ragdoll/knockdown camera (horizon lock,
// vertical drop/bounce hold, yaw-spin suppression, and soft peripheral comfort vignette) while keeping
// normal infantry gameplay and Starfighter/vehicle 6DOF flight 100% untouched.
class VrCameraComfortStabilizer {
public:
    void reset();
    void notify_respawn();
    CameraComfortOutput update(const float raw_tf[16],
                               float dt_s,
                               bool infantry_aim_live,
                               bool aim_matched,
                               float out_tf[16]);

private:
    bool primed_ = false;
    bool respawn_pending_ = false;
    bool active_ = false;
    bool blending_out_ = false;
    float post_respawn_grace_s_ = 0.0f;
    float recent_infantry_s_ = 0.0f;
    float unmatched_s_ = 0.0f;
    float unmatched_min_y_ = 0.0f;
    float unmatched_max_y_ = 0.0f;
    float unmatched_yaw_span_ = 0.0f;
    float unmatched_horiz_dist_ = 0.0f;
    float matched_recovery_s_ = 0.0f;
    float active_elapsed_s_ = 0.0f;
    float vignette_ = 0.0f;
    Vec3 prev_raw_pos_{};
    float prev_raw_yaw_ = 0.0f;
    float prev_raw_pitch_ = 0.0f;
    float prev_vy_ = 0.0f;
    Vec3 stable_pos_{};
    float stable_yaw_ = 0.0f;
    float stable_pitch_ = 0.0f;
};

}  // namespace swbf2vr::math
