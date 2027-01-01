#pragma once

#include "common/config.hpp"
#include "xr/controller_actions.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace swbf2vr::xr {

enum class VrMenuItemId : int {
    RenderMode = 0,
    AimMode,
    LocomotionMode,
    AaMode,
    StereoHbao,
    VrScale,
    TurnMode,
    TurnSpeed,
    SnapAngle,
    HorizonLock,
    ThumbrestDpad,
    ComfortVignette,
    WeaponOwn,
    GripRight,
    GripUp,
    GripForward,
    GripAngle,
    GripReset,
    FireFromGun,
    MuzzleForward,
    MuzzleUp,
    MuzzleRight,
    WeaponSmoothing,
    TwoHandedGrip,
    LeftHanded,
    HeightOffset,
    Force1pHeroes,
    Hero1pFwd,
    Hero1pUp,
    VrHud,
    VrHudScale,
    VrHudOpacity,
    ReticleStyle,
    ReticleScale,
    MeleeGesture,
    CoolingGesture,
    HapticScale,
    Recenter,
    SaveConfig,
    QuitGame,
    Count
};

struct VrMenuAction {
    bool navigated = false;
    bool adjust = false;
    bool closed = false;
    VrMenuItemId item = VrMenuItemId::Count;
    int delta = 0;  // -1 = Left/Decrease, +1 = Right/Increase/Activate
};

struct VrMenuDisplayState {
    std::string mode_label = "StereoSBS";
    float fps = 0.0f;
    uint32_t eye_w = 0;
    uint32_t eye_h = 0;
    bool two_handed_active = false;
    std::string weapon;       // Current weapon, empty if unknown
    bool weapon_own = false;  // It has its own offsets
    bool weapon_pending = false;
    config::Config cfg{};
};

struct VrMenuKeyInput {
    bool up = false;
    bool down = false;
    bool left = false;
    bool right = false;
    bool accept = false;
    bool back = false;
};

class VrMenu {
public:
    static constexpr uint32_t kWidth = 640u;
    static constexpr uint32_t kHeight = 544u;

    VrMenu();

    bool is_open() const { return open_; }
    void set_open(bool open, uint64_t now_ms);
    void toggle(uint64_t now_ms) { set_open(!open_, now_ms); }

    int selected_index() const { return selected_; }
    void set_toast(const std::string& msg, uint64_t now_ms, uint32_t duration_ms = 2500u);

    VrMenuAction update_input(const ControllerState& ctrl,
                              const VrMenuKeyInput& keys,
                              uint64_t now_ms);

    // Re-rasterize RGBA8 pixel buffer only if open and state/selection/toast changed.
    // Returns true if pixels were updated.
    bool render_if_needed(const VrMenuDisplayState& state, uint64_t now_ms);

    const uint8_t* rgba_pixels() const { return pixels_.data(); }
    uint32_t texture_version() const { return version_; }

    static const char* item_label(VrMenuItemId id);

private:
    void rasterize(const VrMenuDisplayState& state, uint64_t now_ms);

    bool open_ = false;
    int selected_ = 0;
    int scroll_top_ = 0;
    uint32_t version_ = 0;
    bool dirty_ = true;

    int nav_v_dir_ = 0;
    uint64_t nav_v_next_ms_ = 0;
    int nav_h_dir_ = 0;
    uint64_t nav_h_next_ms_ = 0;
    bool prev_a_ = false;
    bool prev_b_ = false;
    bool prev_key_accept_ = false;
    bool prev_key_back_ = false;
    uint64_t open_grace_until_ms_ = 0;

    std::string toast_msg_;
    uint64_t toast_until_ms_ = 0;
    bool toast_was_visible_ = false;
    uint64_t last_header_refresh_ms_ = 0;
    std::string last_signature_;

    std::vector<uint8_t> pixels_;
};

}  // namespace swbf2vr::xr
