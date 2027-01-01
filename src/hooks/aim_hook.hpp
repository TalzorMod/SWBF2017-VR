#pragma once

#include <cstdint>
#include <functional>
#include <string>

namespace swbf2vr::hooks {

enum class AimMode {
    Off = 0,
    Head = 1,
    Hand = 2,
};

struct AimSourceSample {
    float yaw_rad = 0.0f;
    float pitch_rad = 0.0f;
    float head_yaw_rad = 0.0f;
    bool is_hand = false;
    bool hand_tracked = false;
};

using AimPoseProvider = std::function<bool(AimSourceSample& out_sample)>;

struct HeadAimState {
    bool active = false;
    bool live = false;
    bool gameplay_active = false;
    bool is_hand = false;
    bool hand_tracked = false;
    float applied_yaw = 0.0f;
    float applied_pitch = 0.0f;
    float last_game_yaw = 0.0f;
    float last_game_pitch = 0.0f;
    float yaw_sign = -1.0f;
    float pitch_sign = 1.0f;
    float min_pitch_rad = -1.466f;
    float max_pitch_rad = 1.466f;
    bool override_dist_active = false;
    uint64_t hits = 0;
    uint64_t respawn_count = 0;
};

const char* aim_mode_name(AimMode m);
bool install_aim_hook(AimPoseProvider provider);
void remove_aim_hook();
void set_head_aim_active(bool active);
void disable_aim_for_process_exit_lockfree();
// Lock-free check whether Frostbite's AimAssist::update ticked recently (true during live
// infantry/hero gameplay even in aim_mode=off, false on Victory/Defeat/Pause/Pre-Spawn).
bool is_gameplay_aim_active(uint64_t max_age_ms = 200ull);
// Smooth-turn stick speed ceiling (deg/s) so Frostbite turn acceleration stays predictable in VR.
void set_max_turn_speed(float deg_per_s);
float cap_turn(float yaw_delta, float dt_s, float max_deg_per_s);
std::string format_turning();
// Horizon lock: sets aimer pitch directly from head/hand pitch every update while on foot,
// so look-stick drift or recoil cannot leave the horizon tilted (vehicles/starfighters untouched).
void set_horizon_lock(bool enabled);
void sanitize_aim_pitch_limits(float raw_min, float raw_max, float& out_min, float& out_max);
float next_aim_pitch(float current, float source, float source_delta, bool delta_valid, float sign, bool locked);
float next_aim_pitch_clamped(float current,
                             float source,
                             float source_delta,
                             bool delta_valid,
                             float sign,
                             bool locked,
                             float min_pitch_rad,
                             float max_pitch_rad);
void request_aim_recenter();
void add_snap_turn_yaw(float openxr_yaw_delta_rad);
void set_head_aim_signs(float yaw_sign, float pitch_sign);
HeadAimState get_head_aim_state();

// One aimer update: the angles written to the game and the head/hand angles they came from.
struct AimRecord {
    float game_yaw = 0.0f;
    float game_pitch = 0.0f;
    float applied_yaw = 0.0f;
    float applied_pitch = 0.0f;
};
enum class AimMatch { None, Newest, Older, Between };
// Finds which update (records[0] = newest) a game camera with these angles was built from (tight 0.3 deg sync).
AimMatch match_aim_record(const AimRecord* records, size_t count, float cam_yaw, float cam_pitch, AimRecord& out);
// Loose camera-to-aimer coupling check (default 0.14 rad ~ 8 deg) for VR comfort stabilization so
// live sprinting, recoil, hand-aim offsets, or frame-time jitter never false-trigger death-cam lock.
bool is_camera_coupled_to_aim(const AimRecord* records,
                              size_t count,
                              float cam_yaw,
                              float cam_pitch,
                              float max_err_rad = 0.14f);

enum class AimerDecision {
    KeepSame = 0,
    AcquireNew = 1,
    SwitchCameraMatch = 2,
    IgnoreSecondary = 3,
};
// Guards against Arcade/multi-soldier frames where a secondary AimAssist* ticks alongside the local player.
AimerDecision evaluate_aimer_candidate(bool has_prev,
                                       uintptr_t locked_aimer,
                                       uint64_t elapsed_ms,
                                       uintptr_t candidate_aimer,
                                       bool has_camera,
                                       float cam_yaw,
                                       float cam_pitch,
                                       float locked_game_yaw,
                                       float locked_game_pitch,
                                       float cand_game_yaw,
                                       float cand_game_pitch);
// While alive, get_head_aim_state() on this thread reports the aim matching `game_transform`.
class CameraAimScope {
public:
    explicit CameraAimScope(const float game_transform[16]);
    ~CameraAimScope();
    bool matched() const { return matched_; }
    bool camera_coupled() const { return camera_coupled_; }
    CameraAimScope(const CameraAimScope&) = delete;
    CameraAimScope& operator=(const CameraAimScope&) = delete;

private:
    bool matched_ = false;
    bool camera_coupled_ = false;
};
std::string format_aim_sync();
std::string format_aim_status();

}  // namespace swbf2vr::hooks
