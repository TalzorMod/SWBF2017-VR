#include "xr/controller_actions.hpp"

#include "common/log.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace swbf2vr::xr {

namespace {

int16_t to_stick_axis(float v) {
    const float clamped = std::clamp(v, -1.0f, 1.0f);
    return static_cast<int16_t>(std::lround(clamped * 32767.0f));
}

uint8_t to_trigger_byte(float v) {
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<uint8_t>(std::lround(clamped * 255.0f));
}

bool xr_ok(XrInstance instance, XrResult r, const char* what) {
    if (XR_SUCCEEDED(r)) {
        return true;
    }
    char text[XR_MAX_RESULT_STRING_SIZE]{};
    if (instance == XR_NULL_HANDLE || XR_FAILED(xrResultToString(instance, r, text))) {
        std::snprintf(text, sizeof(text), "XrResult(%d)", static_cast<int>(r));
    }
    log::write("xr_actions: %s failed: %s", what, text);
    return false;
}

bool create_action(XrInstance instance,
                   XrActionSet set,
                   const char* name,
                   XrActionType type,
                   uint32_t subaction_count,
                   const XrPath* subactions,
                   XrAction* out_action) {
    XrActionCreateInfo info{XR_TYPE_ACTION_CREATE_INFO};
    info.actionType = type;
    std::strncpy(info.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
    std::strncpy(info.localizedActionName, name, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
    info.countSubactionPaths = subaction_count;
    info.subactionPaths = subactions;
    return xr_ok(instance, xrCreateAction(set, &info, out_action), name);
}

bool suggest_profile(XrInstance instance,
                     const char* profile_str,
                     const std::vector<std::pair<XrAction, const char*>>& pairs) {
    XrPath profile = XR_NULL_PATH;
    if (XR_FAILED(xrStringToPath(instance, profile_str, &profile))) {
        return false;
    }
    std::vector<XrActionSuggestedBinding> bindings;
    bindings.reserve(pairs.size());
    for (const auto& [act, path_str] : pairs) {
        XrPath p = XR_NULL_PATH;
        if (XR_SUCCEEDED(xrStringToPath(instance, path_str, &p))) {
            bindings.push_back({act, p});
        }
    }
    if (bindings.empty()) {
        return false;
    }
    XrInteractionProfileSuggestedBinding suggested{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggested.interactionProfile = profile;
    suggested.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
    suggested.suggestedBindings = bindings.data();
    const XrResult r = xrSuggestInteractionProfileBindings(instance, &suggested);
    if (XR_SUCCEEDED(r)) {
        log::write("xr_actions: suggested profile %s (%u bindings)",
                   profile_str, static_cast<unsigned>(bindings.size()));
    } else {
        log::write("xr_actions: profile %s skipped (XrResult %d)",
                   profile_str, static_cast<int>(r));
    }
    return XR_SUCCEEDED(r);
}

}  // namespace

XINPUT_GAMEPAD map_to_xinput(const ControllerState& state) {
    return map_to_xinput(state, XInputMappingOptions{});
}

XINPUT_GAMEPAD map_to_xinput(const ControllerState& state, const XInputMappingOptions& opts) {
    XINPUT_GAMEPAD gp{};
    if (!state.active) {
        return gp;
    }

    if (state.a) gp.wButtons |= XINPUT_GAMEPAD_A;
    if (state.b) gp.wButtons |= XINPUT_GAMEPAD_B;
    if (state.x) gp.wButtons |= XINPUT_GAMEPAD_X;
    if (state.y) gp.wButtons |= XINPUT_GAMEPAD_Y;
    if (state.left_stick_click) gp.wButtons |= XINPUT_GAMEPAD_LEFT_THUMB;
    if (state.right_stick_click) gp.wButtons |= XINPUT_GAMEPAD_RIGHT_THUMB;
    if (state.menu) gp.wButtons |= XINPUT_GAMEPAD_START;
    if (state.left_bumper || (!opts.suppress_left_grip && state.left_grip > 0.6f)) {
        gp.wButtons |= XINPUT_GAMEPAD_LEFT_SHOULDER;
    }
    if (state.right_bumper || (!opts.suppress_right_grip && state.right_grip > 0.6f)) {
        gp.wButtons |= XINPUT_GAMEPAD_RIGHT_SHOULDER;
    }

    const float lt = opts.left_handed_triggers ? state.right_trigger : state.left_trigger;
    const float rt = opts.left_handed_triggers ? state.left_trigger : state.right_trigger;
    gp.wButtons |= static_cast<WORD>(state.dpad | state.raw_dpad);
    gp.bLeftTrigger = to_trigger_byte(lt);
    gp.bRightTrigger = to_trigger_byte(rt);

    const float lx = opts.left_handed_swap_sticks ? state.look_x : state.move_x;
    const float ly = opts.left_handed_swap_sticks ? state.look_y : state.move_y;
    const float rx = opts.left_handed_swap_sticks ? state.move_x : state.look_x;
    const float ry = opts.left_handed_swap_sticks ? state.move_y : state.look_y;
    gp.sThumbLX = to_stick_axis(lx);
    gp.sThumbLY = to_stick_axis(ly);
    gp.sThumbRX = to_stick_axis(rx);
    gp.sThumbRY = opts.lock_look_pitch ? static_cast<SHORT>(0) : to_stick_axis(ry);
    return gp;
}

void SnapTurnProcessor::reset() {
    active_dir_ = 0;
    last_fire_ms_ = 0;
}

float SnapTurnProcessor::update(float stick_x, uint64_t now_ms, float snap_deg) {
    constexpr float kTriggerThresh = 0.65f;
    constexpr float kReleaseThresh = 0.30f;
    constexpr uint64_t kRepeatIntervalMs = 320ull;
    constexpr float kDegToRad = 0.017453292519943295f;

    const float abs_x = std::fabs(stick_x);
    if (abs_x <= kReleaseThresh) {
        active_dir_ = 0;
        return 0.0f;
    }

    int dir = 0;
    if (stick_x >= kTriggerThresh) {
        dir = 1;   // Turn right -> negative OpenXR yaw
    } else if (stick_x <= -kTriggerThresh) {
        dir = -1;  // Turn left -> positive OpenXR yaw
    } else {
        return 0.0f;
    }

    const float step_rad = std::clamp(snap_deg, 15.0f, 90.0f) * kDegToRad;
    if (dir != active_dir_) {
        active_dir_ = dir;
        last_fire_ms_ = now_ms;
        return (dir > 0) ? -step_rad : step_rad;
    }
    if (now_ms >= last_fire_ms_ && (now_ms - last_fire_ms_) >= kRepeatIntervalMs) {
        last_fire_ms_ = now_ms;
        return (dir > 0) ? -step_rad : step_rad;
    }
    return 0.0f;
}

void PhysicalGestureDetector::reset() {
    has_prev_[0] = false;
    has_prev_[1] = false;
    prev_ms_ = 0;
    fast_frames_[0] = 0;
    fast_frames_[1] = 0;
    swing_dist_[0] = 0.0f;
    swing_dist_[1] = 0.0f;
    prev_hand_dist_ = 1.0f;
    has_prev_dist_ = false;
}

GestureResult PhysicalGestureDetector::update(const ControllerState& state,
                                              uint64_t now_ms,
                                              bool enable_melee,
                                              bool enable_cooling,
                                              bool left_handed) {
    GestureResult res{};
    if (!state.active || (!enable_melee && !enable_cooling)) {
        reset();
        return res;
    }

    const uint64_t dt_ms = (prev_ms_ > 0 && now_ms > prev_ms_) ? (now_ms - prev_ms_) : 0ull;
    const float dt_s = static_cast<float>(dt_ms) * 0.001f;
    const bool dt_valid = (dt_s >= 0.004f && dt_s <= 0.12f);

    float speeds[2]{0.0f, 0.0f};
    for (int i = 0; i < 2; ++i) {
        const auto& hp = state.aim_poses[i];
        if (!hp.valid) {
            has_prev_[i] = false;
            fast_frames_[i] = 0;
            swing_dist_[i] = 0.0f;
            continue;
        }
        if (has_prev_[i] && dt_valid) {
            const float dx = hp.position.x - prev_pos_[i].x;
            const float dy = hp.position.y - prev_pos_[i].y;
            const float dz = hp.position.z - prev_pos_[i].z;
            const float step_dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            const float speed = step_dist / dt_s;
            if (std::isfinite(speed) && speed < 12.0f) {
                speeds[i] = speed;
                if (speed >= 3.10f) {
                    fast_frames_[i] = std::min(fast_frames_[i] + 1, 10);
                    swing_dist_[i] += step_dist;
                } else {
                    fast_frames_[i] = 0;
                    swing_dist_[i] = 0.0f;
                }
            } else {
                fast_frames_[i] = 0;
                swing_dist_[i] = 0.0f;
            }
        } else {
            fast_frames_[i] = 0;
            swing_dist_[i] = 0.0f;
        }
        prev_pos_[i] = hp.position;
        has_prev_[i] = true;
    }
    prev_ms_ = now_ms;

    // 1. Melee swing gesture (vigorous sustained swing: >= 3.1 m/s for >= 3 frames and >= 14 cm travel)
    constexpr uint64_t kMeleeCooldownMs = 750ull;
    if (enable_melee && (last_melee_ms_ == 0 || (now_ms >= last_melee_ms_ && (now_ms - last_melee_ms_) >= kMeleeCooldownMs))) {
        int mask = 0;
        if (fast_frames_[0] >= 3 && swing_dist_[0] >= 0.14f) mask |= 1;
        if (fast_frames_[1] >= 3 && swing_dist_[1] >= 0.14f) mask |= 2;
        if (mask != 0) {
            last_melee_ms_ = now_ms;
            fast_frames_[0] = 0;
            fast_frames_[1] = 0;
            swing_dist_[0] = 0.0f;
            swing_dist_[1] = 0.0f;
            res.event = GestureEvent::MeleeSwing;
            res.hand_mask = mask;
            return res;
        }
    }

    // 2. Optional cooling-flush tap gesture (off-hand quickly taps within 15cm of primary hand)
    constexpr uint64_t kCoolingCooldownMs = 900ull;
    if (enable_cooling && state.aim_poses[0].valid && state.aim_poses[1].valid) {
        const int support = left_handed ? 1 : 0;
        const float dx = state.aim_poses[0].position.x - state.aim_poses[1].position.x;
        const float dy = state.aim_poses[0].position.y - state.aim_poses[1].position.y;
        const float dz = state.aim_poses[0].position.z - state.aim_poses[1].position.z;
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const bool cooled = (last_cooling_ms_ == 0 ||
                             (now_ms >= last_cooling_ms_ && (now_ms - last_cooling_ms_) >= kCoolingCooldownMs));
        if (cooled && has_prev_dist_ && prev_hand_dist_ > 0.20f && dist < 0.15f &&
            speeds[support] >= 0.70f && speeds[support] < 5.5f) {
            last_cooling_ms_ = now_ms;
            prev_hand_dist_ = dist;
            res.event = GestureEvent::CoolingFlush;
            res.hand_mask = 3;
            return res;
        }
        prev_hand_dist_ = dist;
        has_prev_dist_ = true;
    } else {
        has_prev_dist_ = false;
    }

    return res;
}

void StickDpadProcessor::reset() {
    owned_ = false;
    dir_ = 0;
}

uint16_t StickDpadProcessor::process(ControllerState& state, bool enabled, bool swap_sticks) {
    state.dpad = 0;
    if (!enabled || !state.active) {
        reset();
        return 0;
    }
    constexpr float kPress = 0.60f;
    constexpr float kRelease = 0.35f;
    // When left-handed stick swap is active on a controller without capacitive thumbrests
    // (e.g. PSVR2 Sense on KRVR), Menu sits on the left controller so route D-pad via the
    // right stick (look_x/y) to avoid forcing one-thumb Menu + Left Stick chords.
    const bool use_left_stick = swap_sticks && state.thumbrest_supported;
    float& sx = use_left_stick ? state.move_x : state.look_x;
    float& sy = use_left_stick ? state.move_y : state.look_y;
    const bool modifier = state.menu || state.thumbrest[use_left_stick ? 1 : 0];
    const float ax = std::fabs(sx), ay = std::fabs(sy);
    const float mag = std::max(ax, ay);

    // A stick that is already turning the view keeps turning it until it is let go.
    if (mag < kRelease) {
        owned_ = modifier;
        dir_ = 0;
    } else if (!modifier && dir_ == 0) {
        owned_ = false;  // Only brushed the modifier: give the stick back at once
    }
    uint16_t pressed = 0;
    if (owned_) {
        // A direction stays down until the stick recenters, even if the thumb slips off the rest.
        if (dir_ == 0 && modifier && mag >= kPress) {
            dir_ = (ay >= ax) ? (sy > 0.0f ? XINPUT_GAMEPAD_DPAD_UP : XINPUT_GAMEPAD_DPAD_DOWN)
                              : (sx > 0.0f ? XINPUT_GAMEPAD_DPAD_RIGHT : XINPUT_GAMEPAD_DPAD_LEFT);
            pressed = dir_;
        }
        sx = 0.0f;
        sy = 0.0f;
        state.dpad = dir_;
    }
    return pressed;
}

void MenuNavigationDetector::reset() {
    active_ = false;
    prev_aim_live_ = false;
    prev_in_menu_diorama_ = false;
    has_prev_cam_ = false;
    prev_cam_ = {};
    prev_ms_ = 0;
    moving_since_ms_ = 0;
    level_enter_ms_ = 0;
    trigger_saw_released_ = false;
    trigger_held_since_ms_ = 0;
    cut_to_static_pending_ = false;
    static_since_ms_ = 0;
    last_reason_ = "reset";
}

void MenuNavigationDetector::notify_level_entered(uint64_t now_ms) {
    active_ = true;
    prev_aim_live_ = false;
    prev_in_menu_diorama_ = false;
    has_prev_cam_ = false;
    prev_cam_ = {};
    prev_ms_ = 0;
    moving_since_ms_ = 0;
    level_enter_ms_ = now_ms;
    trigger_saw_released_ = false;
    trigger_held_since_ms_ = 0;
    cut_to_static_pending_ = false;
    static_since_ms_ = 0;
    last_reason_ = "level_enter";
}

void MenuNavigationDetector::notify_menu_opened(uint64_t now_ms) {
    active_ = true;
    moving_since_ms_ = 0;
    level_enter_ms_ = now_ms;
    trigger_saw_released_ = false;
    trigger_held_since_ms_ = 0;
    cut_to_static_pending_ = false;
    static_since_ms_ = 0;
    last_reason_ = "menu_btn";
}

bool MenuNavigationDetector::update(bool aim_live,
                                    bool cursor_visible,
                                    bool in_menu_diorama,
                                    bool have_cam_pos,
                                    const math::Vec3& cam_pos,
                                    uint64_t now_ms,
                                    bool vehicle_trigger_active) {
    const bool left_diorama = prev_in_menu_diorama_ && !in_menu_diorama;
    prev_in_menu_diorama_ = in_menu_diorama;

    if (aim_live) {
        active_ = false;
        prev_aim_live_ = true;
        moving_since_ms_ = 0;
        level_enter_ms_ = 0;
        trigger_saw_released_ = false;
        trigger_held_since_ms_ = 0;
        cut_to_static_pending_ = false;
        static_since_ms_ = 0;
        last_reason_ = "aim_live";
        has_prev_cam_ = have_cam_pos;
        if (have_cam_pos) {
            prev_cam_ = cam_pos;
            prev_ms_ = now_ms;
        }
        return false;
    }

    if (cursor_visible || in_menu_diorama) {
        active_ = true;
        prev_aim_live_ = false;
        moving_since_ms_ = 0;
        trigger_saw_released_ = !vehicle_trigger_active;
        trigger_held_since_ms_ = 0;
        cut_to_static_pending_ = false;
        static_since_ms_ = 0;
        last_reason_ = in_menu_diorama ? "diorama" : "cursor";
        has_prev_cam_ = have_cam_pos;
        if (have_cam_pos) {
            prev_cam_ = cam_pos;
            prev_ms_ = now_ms;
        }
        return true;
    }

    // Leaving the Respawn / Class-Select diorama with cursor hidden means the player just spawned
    // into the live world (including stationary AT-STs, tanks, speeders, turrets, or starfighters
    // where infantry AimAssist stays inactive). Release menu mode immediately so Left Stick drives
    // and the 62% menu dim overlay never obscures the cockpit.
    if (left_diorama) {
        active_ = false;
        prev_aim_live_ = false;
        moving_since_ms_ = 0;
        level_enter_ms_ = 0;
        trigger_saw_released_ = false;
        trigger_held_since_ms_ = 0;
        cut_to_static_pending_ = false;
        static_since_ms_ = 0;
        last_reason_ = "left_diorama";
        has_prev_cam_ = have_cam_pos;
        if (have_cam_pos) {
            prev_cam_ = cam_pos;
            prev_ms_ = now_ms;
        }
        return false;
    }

    // Pure Gamepad Mode transition from active infantry (aim_live: true -> false) into Pause,
    // Respawn, Defeat, or Victory/End-of-Round where SWBF2 keeps the Windows cursor hidden and the
    // camera stays in the level (not the y < -500 diorama). Always latch menu mode — do NOT let a
    // trigger still held during death immediately cancel it!
    if (prev_aim_live_) {
        active_ = true;
        prev_aim_live_ = false;
        moving_since_ms_ = 0;
        level_enter_ms_ = now_ms;
        trigger_saw_released_ = !vehicle_trigger_active;
        trigger_held_since_ms_ = 0;
        cut_to_static_pending_ = false;
        static_since_ms_ = 0;
        last_reason_ = "aim_lost";
        has_prev_cam_ = have_cam_pos;
        if (have_cam_pos) {
            prev_cam_ = cam_pos;
            prev_ms_ = now_ms;
        }
        return true;
    }

    const bool in_grace = (level_enter_ms_ != 0 && now_ms >= level_enter_ms_ &&
                           (now_ms - level_enter_ms_) < 2000ull);

    // Edge-gated sustained trigger press (>= 350 ms AFTER trigger was released, outside the 2.0 s
    // level/defeat transition grace window) releases stationary vehicles (AT-ST / tank / turret)
    // after unpausing, without ever dismissing Defeat/Victory menus on stray stick/trigger contact.
    if (active_) {
        if (!vehicle_trigger_active) {
            trigger_saw_released_ = true;
            trigger_held_since_ms_ = 0;
        } else if (!in_grace && trigger_saw_released_) {
            if (trigger_held_since_ms_ == 0) {
                trigger_held_since_ms_ = now_ms;
            } else if (now_ms >= trigger_held_since_ms_ && (now_ms - trigger_held_since_ms_) >= 350ull) {
                active_ = false;
                moving_since_ms_ = 0;
                trigger_held_since_ms_ = 0;
                last_reason_ = "vehicle_trigger";
            }
        }
    }

    if (have_cam_pos) {
        if (has_prev_cam_ && now_ms > prev_ms_) {
            const float dt_s = static_cast<float>(now_ms - prev_ms_) * 0.001f;
            if (dt_s >= 0.004f && dt_s <= 0.5f) {
                const float dx = cam_pos.x - prev_cam_.x;
                const float dy = cam_pos.y - prev_cam_.y;
                const float dz = cam_pos.z - prev_cam_.z;
                const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                const float speed = dist / dt_s;

                if (active_) {
                    // Require real vehicle/starfighter velocity (not slow Defeat/Victory/Overview pans).
                    const float min_speed = in_grace ? 6.0f : 3.5f;
                    const uint64_t min_dur_ms = in_grace ? 600ull : 400ull;
                    if (std::isfinite(speed) && speed > min_speed) {
                        if (moving_since_ms_ == 0) {
                            moving_since_ms_ = now_ms;
                        } else if ((now_ms - moving_since_ms_) >= min_dur_ms) {
                            active_ = false;
                            moving_since_ms_ = 0;
                            last_reason_ = "cam_motion";
                        }
                    } else {
                        moving_since_ms_ = 0;
                    }
                } else {
                    // Defeat / Victory / End-of-Round directly from Vehicle/Starfighter/Hero (!aim_live):
                    // a hard camera cut (> 8 m jump) landing on a static camera (< 0.35 m/s for >= 350 ms)
                    // automatically re-engages menu mode so the Defeat/Continue menu is always visible in VR.
                    if (std::isfinite(dist) && dist > 8.0f) {
                        cut_to_static_pending_ = true;
                        static_since_ms_ = 0;
                    } else if (cut_to_static_pending_) {
                        if (vehicle_trigger_active || (std::isfinite(speed) && speed > 1.0f)) {
                            cut_to_static_pending_ = false;
                            static_since_ms_ = 0;
                        } else if (std::isfinite(speed) && speed < 0.35f) {
                            if (static_since_ms_ == 0) {
                                static_since_ms_ = now_ms;
                            } else if ((now_ms - static_since_ms_) >= 350ull) {
                                active_ = true;
                                cut_to_static_pending_ = false;
                                static_since_ms_ = 0;
                                trigger_saw_released_ = !vehicle_trigger_active;
                                trigger_held_since_ms_ = 0;
                                last_reason_ = "cut_to_static";
                            }
                        }
                    }
                }
            }
        }
        prev_cam_ = cam_pos;
        prev_ms_ = now_ms;
        has_prev_cam_ = true;
    }

    return active_;
}

void MenuStickDpadProcessor::reset() {
    dir_ = 0;
}

uint16_t MenuStickDpadProcessor::process(ControllerState& state, bool in_game_menu, bool swap_sticks) {
    if (!in_game_menu || !state.active) {
        dir_ = 0;
        return 0;
    }
    // If manual StickDpad (Menu + Right Stick) already emitted a D-pad bit this frame, defer to it.
    if (state.dpad != 0) {
        dir_ = 0;
        return 0;
    }

    constexpr float kPress = 0.55f;
    constexpr float kRelease = 0.30f;
    float& sx = swap_sticks ? state.look_x : state.move_x;
    float& sy = swap_sticks ? state.look_y : state.move_y;
    const float ax = std::fabs(sx);
    const float ay = std::fabs(sy);
    const float mag = std::max(ax, ay);

    uint16_t prev_dir = dir_;
    if (mag < kRelease) {
        dir_ = 0;
    } else if (dir_ == 0) {
        if (mag >= kPress) {
            dir_ = (ay >= ax)
                ? (sy > 0.0f ? XINPUT_GAMEPAD_DPAD_UP : XINPUT_GAMEPAD_DPAD_DOWN)
                : (sx > 0.0f ? XINPUT_GAMEPAD_DPAD_RIGHT : XINPUT_GAMEPAD_DPAD_LEFT);
        }
    } else {
        // Allow clean cardinal switching if the stick rolls decisively onto another direction.
        const bool cur_vert = (dir_ == XINPUT_GAMEPAD_DPAD_UP || dir_ == XINPUT_GAMEPAD_DPAD_DOWN);
        const uint16_t cand = (ay >= ax)
            ? (sy > 0.0f ? XINPUT_GAMEPAD_DPAD_UP : XINPUT_GAMEPAD_DPAD_DOWN)
            : (sx > 0.0f ? XINPUT_GAMEPAD_DPAD_RIGHT : XINPUT_GAMEPAD_DPAD_LEFT);
        if (cand != dir_ && mag >= kPress) {
            const bool cand_vert = (cand == XINPUT_GAMEPAD_DPAD_UP || cand == XINPUT_GAMEPAD_DPAD_DOWN);
            if (cur_vert == cand_vert) {
                // Opposite direction on same axis (e.g. Left -> Right)
                dir_ = cand;
            } else {
                const float new_mag = cand_vert ? ay : ax;
                const float old_mag = cur_vert ? ay : ax;
                if (new_mag > old_mag * 1.35f) {
                    dir_ = cand;
                }
            }
        }
    }

    // Zero left-stick analog axis while in UI menus so screens that listen to both Stick and
    // D-Pad never double-skip, while letting digital D-Pad wake & navigate every SWBF2 menu.
    sx = 0.0f;
    sy = 0.0f;
    state.dpad |= dir_;
    return (dir_ != 0 && dir_ != prev_dir) ? dir_ : 0u;
}

void MainMenuEscHelper::reset() {
    holding_ = false;
    fired_ = false;
    start_ms_ = 0;
}

bool MainMenuEscHelper::update(bool in_main_menu, bool b_pressed, bool menu_held, uint64_t now_ms) {
    if (!in_main_menu || menu_held || !b_pressed) {
        holding_ = false;
        fired_ = false;
        start_ms_ = 0;
        return false;
    }
    if (!holding_) {
        holding_ = true;
        fired_ = false;
        start_ms_ = now_ms;
        return false;
    }
    if (!fired_ && now_ms >= start_ms_ && (now_ms - start_ms_) >= 750ull) {
        fired_ = true;
        return true;
    }
    return false;
}

void ControllerShortcutProcessor::reset() {
    l3r3_holding_ = false;
    l3r3_fired_ = false;
    l3r3_start_ms_ = 0;
    menu_holding_ = false;
    menu_chord_used_ = false;
    menu_start_ms_ = 0;
    prev_a_ = false;
    prev_b_ = false;
    prev_x_ = false;
    prev_y_ = false;
    prev_l3_ = false;
    prev_r3_ = false;
    suppress_mask_ = 0;
}

ShortcutResult ControllerShortcutProcessor::process(ControllerState& state, uint64_t now_ms, bool enabled) {
    ShortcutResult res{};
    if (!enabled || !state.active) {
        reset();
        return res;
    }

    constexpr uint8_t kBitA = 1u << 0;
    constexpr uint8_t kBitB = 1u << 1;
    constexpr uint8_t kBitX = 1u << 2;
    constexpr uint8_t kBitY = 1u << 3;
    constexpr uint8_t kBitL3 = 1u << 4;
    constexpr uint8_t kBitR3 = 1u << 5;
    constexpr uint64_t kL3R3HoldMs = 350ull;
    constexpr uint64_t kMenuTapMaxMs = 450ull;

    const bool raw_a = state.a;
    const bool raw_b = state.b;
    const bool raw_x = state.x;
    const bool raw_y = state.y;
    const bool raw_l3 = state.left_stick_click;
    const bool raw_r3 = state.right_stick_click;
    const bool raw_menu = state.menu;

    if (raw_menu) {
        if (!menu_holding_) {
            menu_holding_ = true;
            menu_start_ms_ = now_ms;
            menu_chord_used_ = false;
        }
        // Suppress Menu while held so chords never open the Pause Menu.
        state.menu = false;

        if (raw_a && !prev_a_) {
            res.action = ShortcutAction::Recenter;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitA;
        } else if (raw_x && !prev_x_) {
            res.action = ShortcutAction::ToggleAimMode;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitX;
        } else if (raw_y && !prev_y_) {
            res.action = ShortcutAction::ToggleHud;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitY;
        } else if (raw_b && !prev_b_) {
            res.action = ShortcutAction::CycleVrMode;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitB;
        } else if (raw_l3 && !prev_l3_) {
            res.action = ShortcutAction::ToggleFirstPerson;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitL3;
        } else if (raw_r3 && !prev_r3_) {
            res.action = ShortcutAction::ToggleVrMenu;
            menu_chord_used_ = true;
            suppress_mask_ |= kBitR3;
        }

        // Prevent chord buttons from leaking into the game while Menu is held.
        if (raw_a) suppress_mask_ |= kBitA;
        if (raw_b) suppress_mask_ |= kBitB;
        if (raw_x) suppress_mask_ |= kBitX;
        if (raw_y) suppress_mask_ |= kBitY;
        if (raw_l3) suppress_mask_ |= kBitL3;
        if (raw_r3) suppress_mask_ |= kBitR3;
        state.a = false;
        state.b = false;
        state.x = false;
        state.y = false;
        state.left_stick_click = false;
        state.right_stick_click = false;

        l3r3_holding_ = false;
        l3r3_fired_ = false;
    } else {
        if (menu_holding_) {
            const uint64_t held_ms = (now_ms >= menu_start_ms_) ? (now_ms - menu_start_ms_) : 0ull;
            if (!menu_chord_used_ && held_ms < kMenuTapMaxMs) {
                res.emit_menu_start_pulse = true;
            }
            menu_holding_ = false;
            menu_chord_used_ = false;
        }

        // L3 + R3 simultaneous hold -> Recenter without needing Menu.
        if (raw_l3 && raw_r3) {
            if (!l3r3_holding_) {
                l3r3_holding_ = true;
                l3r3_start_ms_ = now_ms;
                l3r3_fired_ = false;
            } else if (!l3r3_fired_ && now_ms >= l3r3_start_ms_ && (now_ms - l3r3_start_ms_) >= kL3R3HoldMs) {
                l3r3_fired_ = true;
                res.action = ShortcutAction::Recenter;
            }
            suppress_mask_ |= (kBitL3 | kBitR3);
            state.left_stick_click = false;
            state.right_stick_click = false;
        } else {
            l3r3_holding_ = false;
            l3r3_fired_ = false;
        }
    }

    // Keep any chord-consumed button suppressed until physically released.
    if (suppress_mask_ & kBitA) { if (raw_a) state.a = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitA); }
    if (suppress_mask_ & kBitB) { if (raw_b) state.b = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitB); }
    if (suppress_mask_ & kBitX) { if (raw_x) state.x = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitX); }
    if (suppress_mask_ & kBitY) { if (raw_y) state.y = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitY); }
    if (suppress_mask_ & kBitL3) { if (raw_l3) state.left_stick_click = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitL3); }
    if (suppress_mask_ & kBitR3) { if (raw_r3) state.right_stick_click = false; else suppress_mask_ &= static_cast<uint8_t>(~kBitR3); }

    prev_a_ = raw_a;
    prev_b_ = raw_b;
    prev_x_ = raw_x;
    prev_y_ = raw_y;
    prev_l3_ = raw_l3;
    prev_r3_ = raw_r3;
    return res;
}

bool should_enable_thumbrest_actions(const char* runtime_name) {
    if (runtime_name == nullptr) {
        return true;
    }
    return std::strstr(runtime_name, "KRVR") == nullptr;
}

bool ControllerActions::create(XrInstance instance,
                               XrSession session,
                               bool enable_frame_controller,
                               bool enable_thumbrest) {
    XrActionSetCreateInfo set_info{XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(set_info.actionSetName, "gameplay", XR_MAX_ACTION_SET_NAME_SIZE - 1);
    std::strncpy(set_info.localizedActionSetName, "Gameplay", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE - 1);
    set_info.priority = 0;

    if (!xr_ok(instance, xrCreateActionSet(instance, &set_info, &action_set_), "xrCreateActionSet")) {
        return false;
    }

    if (!xr_ok(instance, xrStringToPath(instance, "/user/hand/left", &hand_paths_[0]), "left_hand_path") ||
        !xr_ok(instance, xrStringToPath(instance, "/user/hand/right", &hand_paths_[1]), "right_hand_path")) {
        destroy();
        return false;
    }

    has_frame_actions_ = false;
    has_thumbrest_actions_ = false;

    bool ok =
        create_action(instance, action_set_, "move", XR_ACTION_TYPE_VECTOR2F_INPUT, 0, nullptr, &move_) &&
        create_action(instance, action_set_, "look", XR_ACTION_TYPE_VECTOR2F_INPUT, 0, nullptr, &look_) &&
        create_action(instance, action_set_, "left_trigger", XR_ACTION_TYPE_FLOAT_INPUT, 0, nullptr, &left_trigger_) &&
        create_action(instance, action_set_, "right_trigger", XR_ACTION_TYPE_FLOAT_INPUT, 0, nullptr, &right_trigger_) &&
        create_action(instance, action_set_, "left_grip", XR_ACTION_TYPE_FLOAT_INPUT, 0, nullptr, &left_grip_) &&
        create_action(instance, action_set_, "right_grip", XR_ACTION_TYPE_FLOAT_INPUT, 0, nullptr, &right_grip_) &&
        create_action(instance, action_set_, "button_a", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &a_) &&
        create_action(instance, action_set_, "button_b", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &b_) &&
        create_action(instance, action_set_, "button_x", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &x_) &&
        create_action(instance, action_set_, "button_y", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &y_) &&
        create_action(instance, action_set_, "left_stick_click", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &left_stick_click_) &&
        create_action(instance, action_set_, "right_stick_click", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &right_stick_click_) &&
        create_action(instance, action_set_, "menu", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &menu_) &&
        create_action(instance, action_set_, "aim_pose", XR_ACTION_TYPE_POSE_INPUT, 2, hand_paths_, &aim_pose_) &&
        create_action(instance, action_set_, "grip_pose", XR_ACTION_TYPE_POSE_INPUT, 2, hand_paths_, &grip_pose_) &&
        create_action(instance, action_set_, "haptic", XR_ACTION_TYPE_VIBRATION_OUTPUT, 2, hand_paths_, &haptic_);

    // Create dedicated Steam Frame bumper / D-pad actions ONLY when XR_VALVE_frame_controller_interaction
    // is enabled so other runtimes (e.g. KRVR 2.0, Meta, VDXR) never see unbound actions in the action set.
    if (ok && enable_frame_controller) {
        ok = create_action(instance, action_set_, "left_bumper", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &left_bumper_) &&
             create_action(instance, action_set_, "right_bumper", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &right_bumper_) &&
             create_action(instance, action_set_, "dpad_up", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &dpad_up_) &&
             create_action(instance, action_set_, "dpad_down", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &dpad_down_) &&
             create_action(instance, action_set_, "dpad_left", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &dpad_left_) &&
             create_action(instance, action_set_, "dpad_right", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &dpad_right_);
        has_frame_actions_ = ok;
    }

    // Create capacitive thumbrest actions ONLY when supported (skip on KRVR where PSVR2 Sense lacks
    // thumbrest sensors so KRVR receives the exact clean 16-action / 19-binding Touch profile).
    if (ok && enable_thumbrest) {
        ok = create_action(instance, action_set_, "left_thumbrest", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &thumbrest_[0]) &&
             create_action(instance, action_set_, "right_thumbrest", XR_ACTION_TYPE_BOOLEAN_INPUT, 0, nullptr, &thumbrest_[1]);
        has_thumbrest_actions_ = ok;
    }

    if (!ok) {
        destroy();
        return false;
    }

    // Oculus Touch / Quest / Virtual Desktop / PSVR2 Sense compatibility profile
    const std::vector<std::pair<XrAction, const char*>> touch_bindings = {
        {move_, "/user/hand/left/input/thumbstick"},
        {look_, "/user/hand/right/input/thumbstick"},
        {left_trigger_, "/user/hand/left/input/trigger/value"},
        {right_trigger_, "/user/hand/right/input/trigger/value"},
        {left_grip_, "/user/hand/left/input/squeeze/value"},
        {right_grip_, "/user/hand/right/input/squeeze/value"},
        {a_, "/user/hand/right/input/a/click"},
        {b_, "/user/hand/right/input/b/click"},
        {x_, "/user/hand/left/input/x/click"},
        {y_, "/user/hand/left/input/y/click"},
        {left_stick_click_, "/user/hand/left/input/thumbstick/click"},
        {right_stick_click_, "/user/hand/right/input/thumbstick/click"},
        {menu_, "/user/hand/left/input/menu/click"},
        {aim_pose_, "/user/hand/left/input/aim/pose"},
        {aim_pose_, "/user/hand/right/input/aim/pose"},
        {grip_pose_, "/user/hand/left/input/grip/pose"},
        {grip_pose_, "/user/hand/right/input/grip/pose"},
        {haptic_, "/user/hand/left/output/haptic"},
        {haptic_, "/user/hand/right/output/haptic"},
    };
    auto rest_bindings = touch_bindings;
    if (has_thumbrest_actions_) {
        rest_bindings.push_back({thumbrest_[0], "/user/hand/left/input/thumbrest/touch"});
        rest_bindings.push_back({thumbrest_[1], "/user/hand/right/input/thumbrest/touch"});
    }
    // One unknown path makes the runtime reject a whole profile, so retry without the thumbrests.
    auto suggest_touch = [&](const char* profile) {
        if (!has_thumbrest_actions_ || !suggest_profile(instance, profile, rest_bindings)) {
            suggest_profile(instance, profile, touch_bindings);
        }
    };
    suggest_touch("/interaction_profiles/oculus/touch_controller");
    // Meta Quest 3 / 3S Touch Plus & Quest Pro Touch Pro (gracefully skipped if runtime uses Touch fallback)
    suggest_touch("/interaction_profiles/meta/touch_controller_plus");
    suggest_touch("/interaction_profiles/facebook/touch_controller_pro");
    // Pico 4 / Pico 4 Ultra controllers
    suggest_profile(instance, "/interaction_profiles/bytedance/pico4_controller", touch_bindings);
    // HP Reverb G2 Mixed Reality controllers
    suggest_profile(instance, "/interaction_profiles/hp/mixed_reality_controller", touch_bindings);

    // HTC Vive Cosmos / Focus controllers (squeeze/click)
    suggest_profile(instance, "/interaction_profiles/htc/vive_cosmos_controller", {
        {move_, "/user/hand/left/input/thumbstick"},
        {look_, "/user/hand/right/input/thumbstick"},
        {left_trigger_, "/user/hand/left/input/trigger/value"},
        {right_trigger_, "/user/hand/right/input/trigger/value"},
        {left_grip_, "/user/hand/left/input/squeeze/click"},
        {right_grip_, "/user/hand/right/input/squeeze/click"},
        {a_, "/user/hand/right/input/a/click"},
        {b_, "/user/hand/right/input/b/click"},
        {x_, "/user/hand/left/input/x/click"},
        {y_, "/user/hand/left/input/y/click"},
        {left_stick_click_, "/user/hand/left/input/thumbstick/click"},
        {right_stick_click_, "/user/hand/right/input/thumbstick/click"},
        {menu_, "/user/hand/left/input/menu/click"},
        {aim_pose_, "/user/hand/left/input/aim/pose"},
        {aim_pose_, "/user/hand/right/input/aim/pose"},
        {grip_pose_, "/user/hand/left/input/grip/pose"},
        {grip_pose_, "/user/hand/right/input/grip/pose"},
        {haptic_, "/user/hand/left/output/haptic"},
        {haptic_, "/user/hand/right/output/haptic"},
    });

    // Windows Mixed Reality Motion Controller fallback
    suggest_profile(instance, "/interaction_profiles/microsoft/motion_controller", {
        {move_, "/user/hand/left/input/thumbstick"},
        {look_, "/user/hand/right/input/thumbstick"},
        {left_trigger_, "/user/hand/left/input/trigger/value"},
        {right_trigger_, "/user/hand/right/input/trigger/value"},
        {left_grip_, "/user/hand/left/input/squeeze/click"},
        {right_grip_, "/user/hand/right/input/squeeze/click"},
        {a_, "/user/hand/right/input/trackpad/click"},
        {x_, "/user/hand/left/input/trackpad/click"},
        {left_stick_click_, "/user/hand/left/input/thumbstick/click"},
        {right_stick_click_, "/user/hand/right/input/thumbstick/click"},
        {menu_, "/user/hand/left/input/menu/click"},
        {aim_pose_, "/user/hand/left/input/aim/pose"},
        {aim_pose_, "/user/hand/right/input/aim/pose"},
        {grip_pose_, "/user/hand/left/input/grip/pose"},
        {grip_pose_, "/user/hand/right/input/grip/pose"},
        {haptic_, "/user/hand/left/output/haptic"},
        {haptic_, "/user/hand/right/output/haptic"},
    });

    // Valve Index Controller profile: prefer Left Trackpad Press for Menu so SteamVR's reserved
    // System button does not hijack Menu+R3 / VR shortcuts; fall back to system/click if unsupported.
    const std::vector<std::pair<XrAction, const char*>> index_base = {
        {move_, "/user/hand/left/input/thumbstick"},
        {look_, "/user/hand/right/input/thumbstick"},
        {left_trigger_, "/user/hand/left/input/trigger/value"},
        {right_trigger_, "/user/hand/right/input/trigger/value"},
        {left_grip_, "/user/hand/left/input/squeeze/value"},
        {right_grip_, "/user/hand/right/input/squeeze/value"},
        {a_, "/user/hand/right/input/a/click"},
        {b_, "/user/hand/right/input/b/click"},
        {x_, "/user/hand/left/input/a/click"},
        {y_, "/user/hand/left/input/b/click"},
        {left_stick_click_, "/user/hand/left/input/thumbstick/click"},
        {right_stick_click_, "/user/hand/right/input/thumbstick/click"},
        {aim_pose_, "/user/hand/left/input/aim/pose"},
        {aim_pose_, "/user/hand/right/input/aim/pose"},
        {grip_pose_, "/user/hand/left/input/grip/pose"},
        {grip_pose_, "/user/hand/right/input/grip/pose"},
        {haptic_, "/user/hand/left/output/haptic"},
        {haptic_, "/user/hand/right/output/haptic"},
    };
    auto index_trackpad = index_base;
    index_trackpad.push_back({menu_, "/user/hand/left/input/trackpad/force"});
    if (!suggest_profile(instance, "/interaction_profiles/valve/index_controller", index_trackpad)) {
        auto index_fallback = index_base;
        index_fallback.push_back({menu_, "/user/hand/left/input/system/click"});
        suggest_profile(instance, "/interaction_profiles/valve/index_controller", index_fallback);
    }

    // Valve Steam Frame Controller profile (XR_VALVE_frame_controller_interaction):
    // Right controller houses the full A/B/X/Y diamond; left controller houses a physical D-pad,
    // and both controllers have dedicated bumpers + grip squeeze. Progressively layer optional
    // menu / shoulder / d-pad paths so a single variant mismatch never rejects the profile.
    if (has_frame_actions_) {
        const char* kFrameProfile = "/interaction_profiles/valve/frame_controller_valve";
        std::vector<std::pair<XrAction, const char*>> frame_bindings = {
            {move_, "/user/hand/left/input/thumbstick"},
            {look_, "/user/hand/right/input/thumbstick"},
            {left_trigger_, "/user/hand/left/input/trigger/value"},
            {right_trigger_, "/user/hand/right/input/trigger/value"},
            {left_grip_, "/user/hand/left/input/squeeze/value"},
            {right_grip_, "/user/hand/right/input/squeeze/value"},
            {a_, "/user/hand/right/input/a/click"},
            {b_, "/user/hand/right/input/b/click"},
            {x_, "/user/hand/right/input/x/click"},
            {y_, "/user/hand/right/input/y/click"},
            {left_stick_click_, "/user/hand/left/input/thumbstick/click"},
            {right_stick_click_, "/user/hand/right/input/thumbstick/click"},
            {aim_pose_, "/user/hand/left/input/aim/pose"},
            {aim_pose_, "/user/hand/right/input/aim/pose"},
            {grip_pose_, "/user/hand/left/input/grip/pose"},
            {grip_pose_, "/user/hand/right/input/grip/pose"},
            {haptic_, "/user/hand/left/output/haptic"},
            {haptic_, "/user/hand/right/output/haptic"},
        };
        if (suggest_profile(instance, kFrameProfile, frame_bindings)) {
            auto try_layer = [&](const std::vector<std::pair<XrAction, const char*>>& extra) -> bool {
                auto candidate = frame_bindings;
                candidate.insert(candidate.end(), extra.begin(), extra.end());
                if (suggest_profile(instance, kFrameProfile, candidate)) {
                    frame_bindings = std::move(candidate);
                    return true;
                }
                return false;
            };

            const char* menu_used = "none";
            if (try_layer({{menu_, "/user/hand/left/input/menu/click"}})) {
                menu_used = "left/menu/click";
            } else if (try_layer({{menu_, "/user/hand/left/input/view/click"}})) {
                menu_used = "left/view/click";
            } else if (try_layer({{menu_, "/user/hand/right/input/menu/click"}})) {
                menu_used = "right/menu/click";
            } else if (try_layer({{menu_, "/user/hand/left/input/system/click"}})) {
                menu_used = "left/system/click";
            }

            const char* bumper_used = "none";
            if (try_layer({{left_bumper_, "/user/hand/left/input/shoulder/click"},
                           {right_bumper_, "/user/hand/right/input/shoulder/click"}})) {
                bumper_used = "shoulder/click";
            } else if (try_layer({{left_bumper_, "/user/hand/left/input/bumper/click"},
                                  {right_bumper_, "/user/hand/right/input/bumper/click"}})) {
                bumper_used = "bumper/click";
            }

            const char* dpad_used = "none";
            if (try_layer({{dpad_up_, "/user/hand/left/input/dpad_up/click"},
                           {dpad_down_, "/user/hand/left/input/dpad_down/click"},
                           {dpad_left_, "/user/hand/left/input/dpad_left/click"},
                           {dpad_right_, "/user/hand/left/input/dpad_right/click"}})) {
                dpad_used = "dpad_*/click";
            } else if (try_layer({{dpad_up_, "/user/hand/left/input/dpad/up/click"},
                                  {dpad_down_, "/user/hand/left/input/dpad/down/click"},
                                  {dpad_left_, "/user/hand/left/input/dpad/left/click"},
                                  {dpad_right_, "/user/hand/left/input/dpad/right/click"}})) {
                dpad_used = "dpad/*/click";
            } else if (try_layer({{dpad_up_, "/user/hand/left/input/dpad/up"},
                                  {dpad_down_, "/user/hand/left/input/dpad/down"},
                                  {dpad_left_, "/user/hand/left/input/dpad/left"},
                                  {dpad_right_, "/user/hand/left/input/dpad/right"}})) {
                dpad_used = "dpad/*";
            }
            log::write("xr_actions: Steam Frame profile active (menu=%s bumper=%s dpad=%s)",
                       menu_used, bumper_used, dpad_used);
        }
    }

    // Khronos Simple Controller fallback
    suggest_profile(instance, "/interaction_profiles/khr/simple_controller", {
        {left_trigger_, "/user/hand/left/input/select/click"},
        {right_trigger_, "/user/hand/right/input/select/click"},
        {menu_, "/user/hand/left/input/menu/click"},
        {aim_pose_, "/user/hand/left/input/aim/pose"},
        {aim_pose_, "/user/hand/right/input/aim/pose"},
        {grip_pose_, "/user/hand/left/input/grip/pose"},
        {grip_pose_, "/user/hand/right/input/grip/pose"},
        {haptic_, "/user/hand/left/output/haptic"},
        {haptic_, "/user/hand/right/output/haptic"},
    });

    for (int i = 0; i < 2; ++i) {
        XrActionSpaceCreateInfo space_info{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        space_info.subactionPath = hand_paths_[i];
        space_info.poseInActionSpace.orientation.w = 1.0f;

        space_info.action = aim_pose_;
        xrCreateActionSpace(session, &space_info, &aim_spaces_[i]);

        space_info.action = grip_pose_;
        xrCreateActionSpace(session, &space_info, &grip_spaces_[i]);
    }

    XrSessionActionSetsAttachInfo attach_info{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attach_info.countActionSets = 1;
    attach_info.actionSets = &action_set_;
    if (!xr_ok(instance, xrAttachSessionActionSets(session, &attach_info), "xrAttachSessionActionSets")) {
        destroy();
        return false;
    }

    log::write("xr_actions: action set attached");
    return true;
}

void ControllerActions::destroy() {
    for (int i = 0; i < 2; ++i) {
        if (aim_spaces_[i] != XR_NULL_HANDLE) {
            xrDestroySpace(aim_spaces_[i]);
            aim_spaces_[i] = XR_NULL_HANDLE;
        }
        if (grip_spaces_[i] != XR_NULL_HANDLE) {
            xrDestroySpace(grip_spaces_[i]);
            grip_spaces_[i] = XR_NULL_HANDLE;
        }
    }
    if (action_set_ != XR_NULL_HANDLE) {
        xrDestroyActionSet(action_set_);
        action_set_ = XR_NULL_HANDLE;
    }
    move_ = XR_NULL_HANDLE;
    look_ = XR_NULL_HANDLE;
    left_trigger_ = XR_NULL_HANDLE;
    right_trigger_ = XR_NULL_HANDLE;
    left_grip_ = XR_NULL_HANDLE;
    right_grip_ = XR_NULL_HANDLE;
    a_ = XR_NULL_HANDLE;
    b_ = XR_NULL_HANDLE;
    x_ = XR_NULL_HANDLE;
    y_ = XR_NULL_HANDLE;
    left_stick_click_ = XR_NULL_HANDLE;
    right_stick_click_ = XR_NULL_HANDLE;
    menu_ = XR_NULL_HANDLE;
    left_bumper_ = XR_NULL_HANDLE;
    right_bumper_ = XR_NULL_HANDLE;
    dpad_up_ = XR_NULL_HANDLE;
    dpad_down_ = XR_NULL_HANDLE;
    dpad_left_ = XR_NULL_HANDLE;
    dpad_right_ = XR_NULL_HANDLE;
    thumbrest_[0] = XR_NULL_HANDLE;
    thumbrest_[1] = XR_NULL_HANDLE;
    aim_pose_ = XR_NULL_HANDLE;
    grip_pose_ = XR_NULL_HANDLE;
    haptic_ = XR_NULL_HANDLE;
    has_frame_actions_ = false;
    has_thumbrest_actions_ = false;
    thumbrest_logged_ = false;
    thumbrest_touch_logged_ = false;
    sticks_active_logged_ = false;
    first_left_stick_logged_ = false;
    first_right_stick_logged_ = false;
    first_left_btn_logged_ = false;
    first_right_btn_logged_ = false;
    sync_err_logged_ = false;
    sync_non_zero_logged_ = false;
    left_grip_latched_ = false;
    right_grip_latched_ = false;
    haptic_active_[0] = false;
    haptic_active_[1] = false;
}

void ControllerActions::apply_haptics(XrSession session, float left_amp, float right_amp) {
    if (session == XR_NULL_HANDLE || haptic_ == XR_NULL_HANDLE) {
        return;
    }
    const float amps[2] = {
        std::clamp(left_amp, 0.0f, 1.0f),
        std::clamp(right_amp, 0.0f, 1.0f),
    };
    for (int i = 0; i < 2; ++i) {
        if (hand_paths_[i] == XR_NULL_PATH) {
            continue;
        }
        XrHapticActionInfo hi{XR_TYPE_HAPTIC_ACTION_INFO};
        hi.action = haptic_;
        hi.subactionPath = hand_paths_[i];
        if (amps[i] > 0.01f) {
            XrHapticVibration vib{XR_TYPE_HAPTIC_VIBRATION};
            vib.duration = 40000000LL;  // 40 ms refreshed every frame; auto-decays if app stalls
            vib.frequency = XR_FREQUENCY_UNSPECIFIED;
            vib.amplitude = amps[i];
            if (XR_SUCCEEDED(xrApplyHapticFeedback(
                    session, &hi, reinterpret_cast<const XrHapticBaseHeader*>(&vib)))) {
                haptic_active_[i] = true;
            }
        } else if (haptic_active_[i]) {
            xrStopHapticFeedback(session, &hi);
            haptic_active_[i] = false;
        }
    }
}

void ControllerActions::stop_haptics(XrSession session) {
    apply_haptics(session, 0.0f, 0.0f);
}

void ControllerActions::poll(XrSession session,
                             XrSpace base_space,
                             XrTime predicted_time,
                             ControllerState& out_state) {
    out_state = ControllerState{};
    if (action_set_ == XR_NULL_HANDLE || session == XR_NULL_HANDLE) {
        return;
    }

    XrActiveActionSet active_set{};
    active_set.actionSet = action_set_;
    active_set.subactionPath = XR_NULL_PATH;

    XrActionsSyncInfo sync_info{XR_TYPE_ACTIONS_SYNC_INFO};
    sync_info.countActiveActionSets = 1;
    sync_info.activeActionSets = &active_set;
    const XrResult sync_res = xrSyncActions(session, &sync_info);
    if (XR_FAILED(sync_res)) {
        if (!sync_err_logged_) {
            sync_err_logged_ = true;
            log::write("xr_actions: xrSyncActions failed (XrResult %d)", static_cast<int>(sync_res));
        }
        return;
    }
    if (sync_res != XR_SUCCESS) {
        if (!sync_non_zero_logged_) {
            sync_non_zero_logged_ = true;
            log::write("xr_actions: xrSyncActions returned non-zero success (XrResult %d)", static_cast<int>(sync_res));
        }
    } else if (sync_non_zero_logged_) {
        sync_non_zero_logged_ = false;
        log::write("xr_actions: xrSyncActions resumed XR_SUCCESS");
    }

    auto read_vec2 = [&](XrAction act, float& x, float& y) -> bool {
        if (act == XR_NULL_HANDLE) return false;
        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = act;
        XrActionStateVector2f st{XR_TYPE_ACTION_STATE_VECTOR2F};
        if (XR_SUCCEEDED(xrGetActionStateVector2f(session, &gi, &st)) && st.isActive) {
            x = st.currentState.x;
            y = st.currentState.y;
            return true;
        }
        return false;
    };

    auto read_float = [&](XrAction act, float& v) -> bool {
        if (act == XR_NULL_HANDLE) return false;
        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = act;
        XrActionStateFloat st{XR_TYPE_ACTION_STATE_FLOAT};
        if (XR_SUCCEEDED(xrGetActionStateFloat(session, &gi, &st)) && st.isActive) {
            v = st.currentState;
            return true;
        }
        return false;
    };

    auto read_bool = [&](XrAction act, bool& b) -> bool {
        if (act == XR_NULL_HANDLE) return false;
        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = act;
        XrActionStateBoolean st{XR_TYPE_ACTION_STATE_BOOLEAN};
        if (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &st)) && st.isActive) {
            b = (st.currentState == XR_TRUE);
            return true;
        }
        return false;
    };

    const bool move_ok = read_vec2(move_, out_state.move_x, out_state.move_y);
    const bool look_ok = read_vec2(look_, out_state.look_x, out_state.look_y);
    bool any_active = move_ok || look_ok;
    any_active |= read_float(left_trigger_, out_state.left_trigger);
    any_active |= read_float(right_trigger_, out_state.right_trigger);
    any_active |= read_float(left_grip_, out_state.left_grip);
    any_active |= read_float(right_grip_, out_state.right_grip);
    const bool a_ok = read_bool(a_, out_state.a);
    const bool b_ok = read_bool(b_, out_state.b);
    any_active |= a_ok || b_ok;
    any_active |= read_bool(x_, out_state.x);
    any_active |= read_bool(y_, out_state.y);
    any_active |= read_bool(left_stick_click_, out_state.left_stick_click);
    any_active |= read_bool(right_stick_click_, out_state.right_stick_click);
    const bool menu_ok = read_bool(menu_, out_state.menu);
    any_active |= menu_ok;
    if (has_frame_actions_) {
        any_active |= read_bool(left_bumper_, out_state.left_bumper);
        any_active |= read_bool(right_bumper_, out_state.right_bumper);
        bool dp_u = false, dp_d = false, dp_l = false, dp_r = false;
        any_active |= read_bool(dpad_up_, dp_u);
        any_active |= read_bool(dpad_down_, dp_d);
        any_active |= read_bool(dpad_left_, dp_l);
        any_active |= read_bool(dpad_right_, dp_r);
        uint16_t raw_dp = 0;
        if (dp_u) raw_dp |= XINPUT_GAMEPAD_DPAD_UP;
        if (dp_d) raw_dp |= XINPUT_GAMEPAD_DPAD_DOWN;
        if (dp_l) raw_dp |= XINPUT_GAMEPAD_DPAD_LEFT;
        if (dp_r) raw_dp |= XINPUT_GAMEPAD_DPAD_RIGHT;
        out_state.raw_dpad = raw_dp;
    }
    bool rest_l = false;
    bool rest_r = false;
    if (has_thumbrest_actions_) {
        rest_l = read_bool(thumbrest_[0], out_state.thumbrest[0]);
        rest_r = read_bool(thumbrest_[1], out_state.thumbrest[1]);
        out_state.thumbrest_supported = rest_l || rest_r;
        if ((out_state.thumbrest[0] || out_state.thumbrest[1]) && !thumbrest_touch_logged_) {
            thumbrest_touch_logged_ = true;
            log::write("xr_actions: first thumbrest touch seen (%s)", out_state.thumbrest[0] ? "left" : "right");
        }
    }
    if (any_active && !thumbrest_logged_) {
        thumbrest_logged_ = true;
        if (move_ok || look_ok) sticks_active_logged_ = true;
        log::write("xr_actions: input active (move=%d look=%d a=%d b=%d menu=%d restL=%d restR=%d frame_ext=%d thumbrest=%d)",
                   move_ok ? 1 : 0, look_ok ? 1 : 0, a_ok ? 1 : 0, b_ok ? 1 : 0, menu_ok ? 1 : 0,
                   rest_l ? 1 : 0, rest_r ? 1 : 0, has_frame_actions_ ? 1 : 0, has_thumbrest_actions_ ? 1 : 0);
    }
    if ((move_ok || look_ok) && !sticks_active_logged_) {
        sticks_active_logged_ = true;
        log::write("xr_actions: sticks became active (move=%d look=%d)", move_ok ? 1 : 0, look_ok ? 1 : 0);
    }
    if (!first_left_stick_logged_ &&
        (std::fabs(out_state.move_x) > 0.20f || std::fabs(out_state.move_y) > 0.20f)) {
        first_left_stick_logged_ = true;
        log::write("xr_actions: first LEFT stick move=(%.2f,%.2f,act=%d)",
                   out_state.move_x, out_state.move_y, move_ok ? 1 : 0);
    }
    if (!first_right_stick_logged_ &&
        (std::fabs(out_state.look_x) > 0.20f || std::fabs(out_state.look_y) > 0.20f)) {
        first_right_stick_logged_ = true;
        log::write("xr_actions: first RIGHT stick look=(%.2f,%.2f,act=%d)",
                   out_state.look_x, out_state.look_y, look_ok ? 1 : 0);
    }
    if (!first_left_btn_logged_ &&
        (out_state.x || out_state.y || out_state.menu || out_state.left_stick_click ||
         out_state.left_bumper || out_state.raw_dpad != 0 ||
         out_state.left_trigger > 0.35f || out_state.left_grip > 0.35f)) {
        first_left_btn_logged_ = true;
        log::write("xr_actions: first LEFT btn (x=%d y=%d m=%d l3=%d lt=%.2f lg=%.2f raw_dpad=0x%X) move=(%.2f,%.2f,act=%d)",
                   out_state.x ? 1 : 0, out_state.y ? 1 : 0, out_state.menu ? 1 : 0,
                   out_state.left_stick_click ? 1 : 0, out_state.left_trigger, out_state.left_grip,
                   static_cast<unsigned>(out_state.raw_dpad),
                   out_state.move_x, out_state.move_y, move_ok ? 1 : 0);
    }
    if (!first_right_btn_logged_ &&
        (out_state.a || out_state.b || out_state.right_stick_click || out_state.right_bumper ||
         out_state.right_trigger > 0.35f || out_state.right_grip > 0.35f)) {
        first_right_btn_logged_ = true;
        log::write("xr_actions: first RIGHT btn (a=%d b=%d r3=%d rt=%.2f rg=%.2f) look=(%.2f,%.2f,act=%d)",
                   out_state.a ? 1 : 0, out_state.b ? 1 : 0, out_state.right_stick_click ? 1 : 0,
                   out_state.right_trigger, out_state.right_grip,
                   out_state.look_x, out_state.look_y, look_ok ? 1 : 0);
    }

    // Hysteresis latch for grip-as-bumper.
    left_grip_latched_ = left_grip_latched_ ? (out_state.left_grip > 0.35f) : (out_state.left_grip > 0.65f);
    right_grip_latched_ = right_grip_latched_ ? (out_state.right_grip > 0.35f) : (out_state.right_grip > 0.65f);
    out_state.left_grip = left_grip_latched_ ? 1.0f : 0.0f;
    out_state.right_grip = right_grip_latched_ ? 1.0f : 0.0f;

    if (base_space != XR_NULL_HANDLE && predicted_time > 0) {
        for (int i = 0; i < 2; ++i) {
            auto locate_hand = [&](XrSpace sp, HandPose& dst) {
                if (sp == XR_NULL_HANDLE) return;
                XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
                if (XR_SUCCEEDED(xrLocateSpace(sp, base_space, predicted_time, &loc)) &&
                    (loc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) &&
                    (loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT)) {
                    dst.valid = true;
                    dst.position = {loc.pose.position.x, loc.pose.position.y, loc.pose.position.z};
                    dst.orientation = {loc.pose.orientation.x, loc.pose.orientation.y,
                                       loc.pose.orientation.z, loc.pose.orientation.w};
                    any_active = true;
                }
            };
            locate_hand(aim_spaces_[i], out_state.aim_poses[i]);
            locate_hand(grip_spaces_[i], out_state.grip_poses[i]);
        }
    }

    out_state.active = any_active;
}

void ControllerActions::log_current_profiles(XrInstance instance, XrSession session) const {
    if (instance == XR_NULL_HANDLE || session == XR_NULL_HANDLE) {
        return;
    }
    const char* hands[2] = {"left", "right"};
    for (int i = 0; i < 2; ++i) {
        if (hand_paths_[i] == XR_NULL_PATH) continue;
        XrInteractionProfileState st{XR_TYPE_INTERACTION_PROFILE_STATE};
        if (XR_SUCCEEDED(xrGetCurrentInteractionProfile(session, hand_paths_[i], &st))) {
            char buf[256]{};
            uint32_t len = 0;
            if (st.interactionProfile != XR_NULL_PATH &&
                XR_SUCCEEDED(xrPathToString(instance, st.interactionProfile, sizeof(buf), &len, buf))) {
                log::write("xr_actions: active %s profile -> %s", hands[i], buf);
            } else {
                log::write("xr_actions: active %s profile -> <none>", hands[i]);
            }
        }
    }
}

void ControllerActions::locate_aim_poses(XrSpace base_space, XrTime time, HandPose out[2]) const {
    for (int i = 0; i < 2; ++i) {
        out[i] = HandPose{};
        if (aim_spaces_[i] == XR_NULL_HANDLE || base_space == XR_NULL_HANDLE || time <= 0) continue;
        XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
        if (XR_SUCCEEDED(xrLocateSpace(aim_spaces_[i], base_space, time, &loc)) &&
            (loc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) &&
            (loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT)) {
            out[i].valid = true;
            out[i].position = {loc.pose.position.x, loc.pose.position.y, loc.pose.position.z};
            out[i].orientation = {loc.pose.orientation.x, loc.pose.orientation.y,
                                  loc.pose.orientation.z, loc.pose.orientation.w};
        }
    }
}

}  // namespace swbf2vr::xr
