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
void disable_camera_for_process_exit_lockfree();
void call_original_rv_update(uintptr_t rv, uint32_t mask, const char* debug_name = "SWBF2VR");
bool get_base_game_transform(float out_tf[16]);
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
void notify_camera_respawn();
bool is_death_camera_stabilized();
bool get_camera_comfort_aim_lock(float& out_yaw, float& out_pitch);
float get_camera_comfort_vignette();
uint64_t get_death_stabilize_count();
void set_fp_weapon_mesh_delta(const float world_delta[16],
                              const float prev_world_delta[16],
                              const float anchor_base_pos[3]);
void clear_fp_weapon_mesh_delta();
MrcFpCacheAction decide_mrc_fp_cache_action(bool vr_active,
                                            bool is_first_person,
                                            float weapon_fov,
                                            bool has_entries,
                                            bool has_non_null_fp_proj,
                                            bool has_null_fp_proj);
bool should_apply_1p_weapon_mesh_6dof(bool fp_mesh_active, uint8_t is_first_person, float orig_weapon_fov);
bool should_skip_first_person_fov_rebuild(const char* debug_name, uint32_t mask);
bool is_valid_projection_matrix4x4(const float proj[16]);
std::string format_rv_trace();

}  // namespace swbf2vr::hooks
