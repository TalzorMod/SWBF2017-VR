#include "xr/vr_menu.hpp"

#include "common/version.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace swbf2vr::xr {

namespace {

// Clean 8x8 ASCII bitmap font (0x20..0x7E), MSB-left (bit 7 = leftmost pixel).
constexpr uint8_t kFont8x8[95][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // ' ' 0x20
    {0x18,0x18,0x18,0x18,0x18,0x00,0x18,0x00}, // '!'
    {0x66,0x66,0x24,0x00,0x00,0x00,0x00,0x00}, // '"'
    {0x24,0x7E,0x24,0x24,0x7E,0x24,0x00,0x00}, // '#'
    {0x18,0x3E,0x60,0x3C,0x06,0x7C,0x18,0x00}, // '$'
    {0x62,0x64,0x08,0x10,0x26,0x46,0x00,0x00}, // '%'
    {0x38,0x44,0x38,0x5A,0x44,0x3A,0x00,0x00}, // '&'
    {0x18,0x18,0x10,0x00,0x00,0x00,0x00,0x00}, // '\''
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, // '('
    {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}, // ')'
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, // '*'
    {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}, // '+'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, // ','
    {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}, // '-'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, // '.'
    {0x02,0x04,0x08,0x10,0x20,0x40,0x00,0x00}, // '/'
    {0x3C,0x66,0x6E,0x76,0x66,0x66,0x3C,0x00}, // '0' 0x30
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, // '1'
    {0x3C,0x66,0x06,0x1C,0x30,0x60,0x7E,0x00}, // '2'
    {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00}, // '3'
    {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00}, // '4'
    {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00}, // '5'
    {0x3C,0x60,0x7C,0x66,0x66,0x66,0x3C,0x00}, // '6'
    {0x7E,0x06,0x0C,0x18,0x30,0x30,0x30,0x00}, // '7'
    {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00}, // '8'
    {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x38,0x00}, // '9'
    {0x00,0x18,0x18,0x00,0x18,0x18,0x00,0x00}, // ':'
    {0x00,0x18,0x18,0x00,0x18,0x18,0x30,0x00}, // ';'
    {0x0C,0x18,0x30,0x60,0x30,0x18,0x0C,0x00}, // '<'
    {0x00,0x00,0x7E,0x00,0x7E,0x00,0x00,0x00}, // '='
    {0x30,0x18,0x0C,0x06,0x0C,0x18,0x30,0x00}, // '>'
    {0x3C,0x66,0x06,0x1C,0x18,0x00,0x18,0x00}, // '?'
    {0x3C,0x66,0x6E,0x6A,0x6E,0x60,0x3C,0x00}, // '@' 0x40
    {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00}, // 'A'
    {0x7C,0x66,0x66,0x7C,0x66,0x66,0x7C,0x00}, // 'B'
    {0x3C,0x66,0x60,0x60,0x60,0x66,0x3C,0x00}, // 'C'
    {0x78,0x6C,0x66,0x66,0x66,0x6C,0x78,0x00}, // 'D'
    {0x7E,0x60,0x60,0x7C,0x60,0x60,0x7E,0x00}, // 'E'
    {0x7E,0x60,0x60,0x7C,0x60,0x60,0x60,0x00}, // 'F'
    {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3E,0x00}, // 'G'
    {0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x00}, // 'H'
    {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'I'
    {0x1E,0x0C,0x0C,0x0C,0x6C,0x6C,0x38,0x00}, // 'J'
    {0x66,0x6C,0x78,0x70,0x78,0x6C,0x66,0x00}, // 'K'
    {0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x00}, // 'L'
    {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00}, // 'M'
    {0x66,0x76,0x7E,0x7E,0x6E,0x66,0x66,0x00}, // 'N'
    {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}, // 'O'
    {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00}, // 'P' 0x50
    {0x3C,0x66,0x66,0x66,0x6A,0x6C,0x36,0x00}, // 'Q'
    {0x7C,0x66,0x66,0x7C,0x6C,0x66,0x66,0x00}, // 'R'
    {0x3C,0x66,0x60,0x3C,0x06,0x66,0x3C,0x00}, // 'S'
    {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, // 'T'
    {0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}, // 'U'
    {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00}, // 'V'
    {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00}, // 'W'
    {0x66,0x66,0x3C,0x18,0x3C,0x66,0x66,0x00}, // 'X'
    {0x66,0x66,0x66,0x3C,0x18,0x18,0x18,0x00}, // 'Y'
    {0x7E,0x06,0x0C,0x18,0x30,0x60,0x7E,0x00}, // 'Z'
    {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}, // '['
    {0x40,0x20,0x10,0x08,0x04,0x02,0x00,0x00}, // '\\'
    {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}, // ']'
    {0x18,0x3C,0x66,0x00,0x00,0x00,0x00,0x00}, // '^'
    {0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x00}, // '_'
    {0x30,0x18,0x0C,0x00,0x00,0x00,0x00,0x00}, // '`' 0x60
    {0x00,0x00,0x3C,0x06,0x3E,0x66,0x3E,0x00}, // 'a'
    {0x60,0x60,0x7C,0x66,0x66,0x66,0x7C,0x00}, // 'b'
    {0x00,0x00,0x3C,0x66,0x60,0x66,0x3C,0x00}, // 'c'
    {0x06,0x06,0x3E,0x66,0x66,0x66,0x3E,0x00}, // 'd'
    {0x00,0x00,0x3C,0x66,0x7E,0x60,0x3C,0x00}, // 'e'
    {0x1C,0x30,0x7C,0x30,0x30,0x30,0x30,0x00}, // 'f'
    {0x00,0x00,0x3E,0x66,0x66,0x3E,0x06,0x3C}, // 'g'
    {0x60,0x60,0x7C,0x66,0x66,0x66,0x66,0x00}, // 'h'
    {0x18,0x00,0x38,0x18,0x18,0x18,0x3C,0x00}, // 'i'
    {0x0C,0x00,0x1C,0x0C,0x0C,0x0C,0x6C,0x38}, // 'j'
    {0x60,0x60,0x66,0x6C,0x78,0x6C,0x66,0x00}, // 'k'
    {0x38,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'l'
    {0x00,0x00,0x76,0x7F,0x6B,0x6B,0x63,0x00}, // 'm'
    {0x00,0x00,0x7C,0x66,0x66,0x66,0x66,0x00}, // 'n'
    {0x00,0x00,0x3C,0x66,0x66,0x66,0x3C,0x00}, // 'o'
    {0x00,0x00,0x7C,0x66,0x66,0x7C,0x60,0x60}, // 'p' 0x70
    {0x00,0x00,0x3E,0x66,0x66,0x3E,0x06,0x06}, // 'q'
    {0x00,0x00,0x7C,0x66,0x60,0x60,0x60,0x00}, // 'r'
    {0x00,0x00,0x3E,0x60,0x3C,0x06,0x7C,0x00}, // 's'
    {0x30,0x30,0x7C,0x30,0x30,0x36,0x1C,0x00}, // 't'
    {0x00,0x00,0x66,0x66,0x66,0x66,0x3E,0x00}, // 'u'
    {0x00,0x00,0x66,0x66,0x66,0x3C,0x18,0x00}, // 'v'
    {0x00,0x00,0x63,0x6B,0x6B,0x7F,0x36,0x00}, // 'w'
    {0x00,0x00,0x66,0x3C,0x18,0x3C,0x66,0x00}, // 'x'
    {0x00,0x00,0x66,0x66,0x66,0x3E,0x06,0x3C}, // 'y'
    {0x00,0x00,0x7E,0x0C,0x18,0x30,0x7E,0x00}, // 'z'
    {0x0E,0x18,0x18,0x70,0x18,0x18,0x0E,0x00}, // '{'
    {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, // '|'
    {0x70,0x18,0x18,0x0E,0x18,0x18,0x70,0x00}, // '}'
    {0x32,0x4C,0x00,0x00,0x00,0x00,0x00,0x00}, // '~'
};

struct Rgba {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t a;
};

constexpr int kVisibleRows = 12;

void fill_rect(uint8_t* dst, uint32_t w, uint32_t h,
               int x0, int y0, int rw, int rh, Rgba col) {
    const int cx0 = std::max(0, x0);
    const int cy0 = std::max(0, y0);
    const int cx1 = std::min(static_cast<int>(w), x0 + rw);
    const int cy1 = std::min(static_cast<int>(h), y0 + rh);
    for (int y = cy0; y < cy1; ++y) {
        uint8_t* row = dst + static_cast<size_t>(y) * w * 4;
        for (int x = cx0; x < cx1; ++x) {
            row[x * 4 + 0] = col.r;
            row[x * 4 + 1] = col.g;
            row[x * 4 + 2] = col.b;
            row[x * 4 + 3] = col.a;
        }
    }
}

void draw_char(uint8_t* dst, uint32_t w, uint32_t h,
               int x, int y, char ch, int scale, Rgba col) {
    if (ch < 0x20 || ch > 0x7E) {
        ch = '?';
    }
    const uint8_t* glyph = kFont8x8[ch - 0x20];
    for (int gy = 0; gy < 8; ++gy) {
        const uint8_t bits = glyph[gy];
        if (bits == 0) continue;
        for (int gx = 0; gx < 8; ++gx) {
            if ((bits & (0x80u >> gx)) != 0) {
                fill_rect(dst, w, h, x + gx * scale, y + gy * scale, scale, scale, col);
            }
        }
    }
}

void draw_text(uint8_t* dst, uint32_t w, uint32_t h,
               int x, int y, const std::string& text, int scale, Rgba col) {
    int cx = x;
    const int step = 8 * scale;
    for (char ch : text) {
        if (cx + step > static_cast<int>(w) - 8) {
            break;
        }
        draw_char(dst, w, h, cx, y, ch, scale, col);
        cx += step;
    }
}

void draw_text_right(uint8_t* dst, uint32_t w, uint32_t h,
                     int right_x, int y, const std::string& text, int scale, Rgba col) {
    const int text_w = static_cast<int>(text.size()) * 8 * scale;
    draw_text(dst, w, h, right_x - text_w, y, text, scale, col);
}

std::string format_item_value(VrMenuItemId id, const VrMenuDisplayState& st) {
    char buf[64]{};
    const auto& c = st.cfg;
    switch (id) {
        case VrMenuItemId::RenderMode:
            return st.mode_label;
        case VrMenuItemId::AimMode:
            if (c.aim_mode == "hand") return "Hand 6DOF";
            if (c.aim_mode == "off") return "OFF";
            return "Head";
        case VrMenuItemId::LocomotionMode:
            return (c.locomotion_mode == "hand") ? "Hand" : "Head";
        case VrMenuItemId::AaMode:
            if (c.sbs_aa_mode == "smaa") return "SMAA 1x";
            if (c.sbs_aa_mode == "taa") return "Per-Eye TAA";
            if (c.sbs_aa_mode == "fxaa") return "FXAA";
            return "None";
        case VrMenuItemId::StereoHbao:
            return c.vr_hbao ? "ON" : "OFF";
        case VrMenuItemId::VrScale:
            std::snprintf(buf, sizeof(buf), "%.2f (%ux%u)", c.vr_scale, st.eye_w, st.eye_h);
            return buf;
        case VrMenuItemId::TurnMode:
            return (c.turn_mode == "snap") ? "Snap Turn" : "Smooth";
        case VrMenuItemId::TurnSpeed:
            std::snprintf(buf, sizeof(buf), "%.0f deg/s", c.turn_speed_deg);
            return buf;
        case VrMenuItemId::SnapAngle:
            std::snprintf(buf, sizeof(buf), "%.0f deg", c.snap_turn_deg);
            return buf;
        case VrMenuItemId::ThumbrestDpad:
            return c.thumbrest_dpad ? "ON" : "OFF";
        case VrMenuItemId::HorizonLock:
            return c.horizon_lock ? "ON" : "OFF";
        case VrMenuItemId::ComfortVignette:
            if (c.comfort_vignette < 0.01f) return "OFF";
            std::snprintf(buf, sizeof(buf), "%.0f%%", c.comfort_vignette * 100.0f);
            return buf;
        case VrMenuItemId::WeaponOwn: {
            std::string name = st.weapon.substr(0, 13);
            for (char& ch : name) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
            if (st.weapon_pending) return "Checking gun...";
            if (name.empty()) return "All (no weapon)";
            return st.weapon_own ? name + " only" : "All (" + name + ")";
        }
        case VrMenuItemId::GripRight:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.grip_right_m * 100.0f);
            return buf;
        case VrMenuItemId::GripUp:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.grip_up_m * 100.0f);
            return buf;
        case VrMenuItemId::GripForward:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.grip_forward_m * 100.0f);
            return buf;
        case VrMenuItemId::GripAngle:
            std::snprintf(buf, sizeof(buf), "%+.0f deg", c.hand_pitch_offset_deg);
            return buf;
        case VrMenuItemId::GripReset:
            return "[ PRESS A ]";
        case VrMenuItemId::FireFromGun:
            return c.fire_from_gun ? "ON" : "OFF";
        case VrMenuItemId::MuzzleForward:
            std::snprintf(buf, sizeof(buf), "%.0f cm", c.muzzle_forward_m * 100.0f);
            return buf;
        case VrMenuItemId::MuzzleUp:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.muzzle_up_m * 100.0f);
            return buf;
        case VrMenuItemId::MuzzleRight:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.muzzle_right_m * 100.0f);
            return buf;
        case VrMenuItemId::WeaponSmoothing:
            return c.weapon_smoothing <= 0 ? "OFF" : c.weapon_smoothing == 1 ? "Low" : c.weapon_smoothing == 2 ? "Medium" : "High";
        case VrMenuItemId::TwoHandedGrip:
            if (!c.two_handed_grip) return "OFF";
            return st.two_handed_active ? "ON (LOCK)" : "ON";
        case VrMenuItemId::LeftHanded:
            if (!c.left_handed) return "OFF (Right)";
            return c.left_handed_swap_sticks ? "ON + Sticks" : "ON (Left)";
        case VrMenuItemId::HeightOffset:
            std::snprintf(buf, sizeof(buf), "%+.2f m", c.height_offset_m);
            return buf;
        case VrMenuItemId::Force1pHeroes:
            return c.vr_force_1p_heroes ? "ON" : "OFF";
        case VrMenuItemId::Hero1pFwd:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.hero_1p_fwd_m * 100.0f);
            return buf;
        case VrMenuItemId::Hero1pUp:
            std::snprintf(buf, sizeof(buf), "%+.0f cm", c.hero_1p_up_m * 100.0f);
            return buf;
        case VrMenuItemId::VrHud:
            return c.vr_hud ? "ON" : "OFF";
        case VrMenuItemId::VrHudScale:
            std::snprintf(buf, sizeof(buf), "%.0f%%", c.vr_hud_scale * 100.0f);
            return buf;
        case VrMenuItemId::VrHudOpacity:
            std::snprintf(buf, sizeof(buf), "%.0f%%", c.vr_hud_opacity * 100.0f);
            return buf;
        case VrMenuItemId::ReticleStyle:
            if (!c.vr_reticle) return "OFF";
            return (c.reticle_style == "dot") ? "Center Dot" : "Crosshair";
        case VrMenuItemId::ReticleScale:
            std::snprintf(buf, sizeof(buf), "%.0f%%", c.reticle_scale * 100.0f);
            return buf;
        case VrMenuItemId::MeleeGesture:
            return c.vr_melee_gesture ? "ON" : "OFF";
        case VrMenuItemId::CoolingGesture:
            return c.vr_cooling_gesture ? "ON" : "OFF";
        case VrMenuItemId::HapticScale:
            std::snprintf(buf, sizeof(buf), "%.0f%%", c.haptic_scale * 100.0f);
            return buf;
        case VrMenuItemId::Recenter:
            return "[ PRESS A ]";
        case VrMenuItemId::SaveConfig:
            return "[ PRESS A ]";
        case VrMenuItemId::QuitGame:
            return "[ PRESS A ]";
        case VrMenuItemId::Count:
            break;
    }
    return "";
}

}  // namespace

VrMenu::VrMenu() : pixels_(static_cast<size_t>(kWidth) * kHeight * 4u, 0u) {}

const char* VrMenu::item_label(VrMenuItemId id) {
    switch (id) {
        case VrMenuItemId::RenderMode:      return "VR Mode";
        case VrMenuItemId::AimMode:         return "Aim Mode";
        case VrMenuItemId::LocomotionMode:  return "Move Dir";
        case VrMenuItemId::AaMode:          return "Anti-Aliasing";
        case VrMenuItemId::StereoHbao:      return "Stereo HBAO";
        case VrMenuItemId::VrScale:         return "Eye Scale";
        case VrMenuItemId::TurnMode:        return "Turn Mode";
        case VrMenuItemId::TurnSpeed:       return "Max Turn Speed";
        case VrMenuItemId::SnapAngle:       return "Snap Angle";
        case VrMenuItemId::HorizonLock:     return "Horizon Lock";
        case VrMenuItemId::ThumbrestDpad:   return "Thumbrest D-Pad";
        case VrMenuItemId::ComfortVignette: return "Comfort Vignette";
        case VrMenuItemId::WeaponOwn:       return "Offsets For";
        case VrMenuItemId::GripRight:       return "Grip Left/Right";
        case VrMenuItemId::GripUp:          return "Grip Down/Up";
        case VrMenuItemId::GripForward:     return "Grip Back/Fwd";
        case VrMenuItemId::GripAngle:       return "Grip Angle";
        case VrMenuItemId::GripReset:       return "Reset Grip";
        case VrMenuItemId::FireFromGun:     return "Fire From Gun";
        case VrMenuItemId::MuzzleForward:   return "Muzzle Forward";
        case VrMenuItemId::MuzzleUp:        return "Muzzle Down/Up";
        case VrMenuItemId::MuzzleRight:     return "Muzzle Left/Right";
        case VrMenuItemId::WeaponSmoothing: return "Weapon Smooth";
        case VrMenuItemId::TwoHandedGrip:   return "Two-Handed Grip";
        case VrMenuItemId::LeftHanded:      return "Left-Handed";
        case VrMenuItemId::HeightOffset:    return "Height Offset";
        case VrMenuItemId::Force1pHeroes:   return "Hero/3P -> 1P";
        case VrMenuItemId::Hero1pFwd:       return "Hero 1P Fwd";
        case VrMenuItemId::Hero1pUp:        return "Hero 1P Up";
        case VrMenuItemId::VrHud:           return "VR HUD";
        case VrMenuItemId::VrHudScale:      return "HUD Scale";
        case VrMenuItemId::VrHudOpacity:    return "HUD Opacity";
        case VrMenuItemId::ReticleStyle:    return "Reticle";
        case VrMenuItemId::ReticleScale:    return "Reticle Scale";
        case VrMenuItemId::MeleeGesture:    return "Melee Swing";
        case VrMenuItemId::CoolingGesture:  return "Cooling Tap";
        case VrMenuItemId::HapticScale:     return "Haptics";
        case VrMenuItemId::Recenter:        return "Recenter View";
        case VrMenuItemId::SaveConfig:      return "Save swbf2vr.ini";
        case VrMenuItemId::QuitGame:        return "Quit Game";
        case VrMenuItemId::Count:           break;
    }
    return "";
}

void VrMenu::set_open(bool open, uint64_t now_ms) {
    if (open_ == open) {
        return;
    }
    open_ = open;
    nav_v_dir_ = 0;
    nav_h_dir_ = 0;
    nav_v_next_ms_ = 0;
    nav_h_next_ms_ = 0;
    prev_a_ = true;  // Ignore currently held buttons on open transition
    prev_b_ = true;
    prev_key_accept_ = true;
    prev_key_back_ = true;
    open_grace_until_ms_ = now_ms + 180ull;
    dirty_ = true;
}

void VrMenu::set_toast(const std::string& msg, uint64_t now_ms, uint32_t duration_ms) {
    toast_msg_ = msg;
    toast_until_ms_ = now_ms + duration_ms;
    dirty_ = true;
}

VrMenuAction VrMenu::update_input(const ControllerState& ctrl,
                                  const VrMenuKeyInput& keys,
                                  uint64_t now_ms) {
    VrMenuAction act{};
    if (!open_) {
        return act;
    }

    const bool raw_a = ctrl.active && ctrl.a;
    const bool raw_b = ctrl.active && ctrl.b;
    const bool in_grace = (now_ms < open_grace_until_ms_);

    if (!in_grace) {
        if ((raw_b && !prev_b_) || (keys.back && !prev_key_back_)) {
            open_ = false;
            act.closed = true;
            prev_a_ = raw_a;
            prev_b_ = raw_b;
            prev_key_accept_ = keys.accept;
            prev_key_back_ = keys.back;
            return act;
        }
    }

    constexpr float kAxisOn = 0.55f;
    constexpr float kAxisOff = 0.25f;
    constexpr uint64_t kRepeatDelayMs = 340ull;
    constexpr uint64_t kRepeatRateMs = 135ull;

    const float stick_y = ctrl.active
        ? ((std::fabs(ctrl.move_y) >= std::fabs(ctrl.look_y)) ? ctrl.move_y : ctrl.look_y)
        : 0.0f;
    const float stick_x = ctrl.active
        ? ((std::fabs(ctrl.move_x) >= std::fabs(ctrl.look_x)) ? ctrl.move_x : ctrl.look_x)
        : 0.0f;

    const uint16_t dp = ctrl.active ? static_cast<uint16_t>(ctrl.dpad | ctrl.raw_dpad) : 0u;
    int v_dir = 0;
    if (keys.up || (dp & XINPUT_GAMEPAD_DPAD_UP) || stick_y >= kAxisOn) {
        v_dir = -1;  // Move selection up
    } else if (keys.down || (dp & XINPUT_GAMEPAD_DPAD_DOWN) || stick_y <= -kAxisOn) {
        v_dir = 1;   // Move selection down
    } else if (std::fabs(stick_y) > kAxisOff && nav_v_dir_ != 0) {
        v_dir = nav_v_dir_;
    }

    int h_dir = 0;
    if (keys.left || (dp & XINPUT_GAMEPAD_DPAD_LEFT) || stick_x <= -kAxisOn) {
        h_dir = -1;
    } else if (keys.right || (dp & XINPUT_GAMEPAD_DPAD_RIGHT) || stick_x >= kAxisOn) {
        h_dir = 1;
    } else if (std::fabs(stick_x) > kAxisOff && nav_h_dir_ != 0) {
        h_dir = nav_h_dir_;
    }

    const int item_count = static_cast<int>(VrMenuItemId::Count);
    if (!in_grace) {
        if (v_dir != 0) {
            if (v_dir != nav_v_dir_) {
                nav_v_dir_ = v_dir;
                nav_v_next_ms_ = now_ms + kRepeatDelayMs;
                selected_ = (selected_ + v_dir + item_count) % item_count;
                act.navigated = true;
                dirty_ = true;
            } else if (now_ms >= nav_v_next_ms_) {
                nav_v_next_ms_ = now_ms + kRepeatRateMs;
                selected_ = (selected_ + v_dir + item_count) % item_count;
                act.navigated = true;
                dirty_ = true;
            }
        } else {
            nav_v_dir_ = 0;
        }

        if (selected_ < scroll_top_) {
            scroll_top_ = selected_;
        } else if (selected_ >= scroll_top_ + kVisibleRows) {
            scroll_top_ = selected_ - kVisibleRows + 1;
        }
        scroll_top_ = std::clamp(scroll_top_, 0, std::max(0, item_count - kVisibleRows));

        const bool accept_edge = (raw_a && !prev_a_) || (keys.accept && !prev_key_accept_);
        const auto cur_item = static_cast<VrMenuItemId>(selected_);
        const bool is_action_item = (cur_item == VrMenuItemId::Recenter ||
                                     cur_item == VrMenuItemId::SaveConfig ||
                                     cur_item == VrMenuItemId::QuitGame ||
                                     cur_item == VrMenuItemId::GripReset);
        if (accept_edge) {
            act.adjust = true;
            act.item = cur_item;
            act.delta = 1;
            dirty_ = true;
        } else if (h_dir != 0 && !is_action_item) {
            if (h_dir != nav_h_dir_) {
                nav_h_dir_ = h_dir;
                nav_h_next_ms_ = now_ms + kRepeatDelayMs;
                act.adjust = true;
                act.item = cur_item;
                act.delta = h_dir;
                dirty_ = true;
            } else if (now_ms >= nav_h_next_ms_) {
                nav_h_next_ms_ = now_ms + kRepeatRateMs;
                act.adjust = true;
                act.item = cur_item;
                act.delta = h_dir;
                dirty_ = true;
            }
        } else if (h_dir == 0) {
            nav_h_dir_ = 0;
        }
    }

    prev_a_ = raw_a;
    prev_b_ = raw_b;
    prev_key_accept_ = keys.accept;
    prev_key_back_ = keys.back;
    return act;
}

bool VrMenu::render_if_needed(const VrMenuDisplayState& state, uint64_t now_ms) {
    if (!open_) {
        return false;
    }

    const bool toast_visible = (!toast_msg_.empty() && now_ms < toast_until_ms_);
    if (toast_visible != toast_was_visible_) {
        dirty_ = true;
        toast_was_visible_ = toast_visible;
    }
    if (now_ms >= last_header_refresh_ms_ + 500ull) {
        last_header_refresh_ms_ = now_ms;
        dirty_ = true;
    }

    char sig_buf[256]{};
    std::snprintf(sig_buf, sizeof(sig_buf),
                  "%d|%d|%s|%.0f|%ux%u|%s|%s|%d|%.2f|%s|%.0f|%.2f|%d|%d|%d|%d|%.2f|%d|%s|%d|%d|%.2f|%d|hl%d",
                  selected_, scroll_top_, state.mode_label.c_str(), state.fps,
                  state.eye_w, state.eye_h, state.cfg.aim_mode.c_str(), state.cfg.sbs_aa_mode.c_str(),
                  state.cfg.vr_hbao ? 1 : 0, state.cfg.vr_scale, state.cfg.turn_mode.c_str(),
                  state.cfg.snap_turn_deg, state.cfg.comfort_vignette,
                  state.cfg.two_handed_grip ? 1 : 0, state.two_handed_active ? 1 : 0,
                  state.cfg.left_handed ? 1 : 0, state.cfg.left_handed_swap_sticks ? 1 : 0,
                  state.cfg.height_offset_m, state.cfg.vr_hud ? 1 : 0,
                  state.cfg.reticle_style.c_str(), state.cfg.vr_reticle ? 1 : 0,
                  state.cfg.vr_melee_gesture ? 1 : 0, state.cfg.haptic_scale,
                  toast_visible ? 1 : 0,
                  state.cfg.horizon_lock ? 1 : 0);
    std::string sig = sig_buf;
    {
        char extra[224]{};
        std::snprintf(extra, sizeof(extra), "|g%.2f,%.2f,%.2f,%.0f,%d,%d,%d,%.2f,%.2f,%.2f,%.0f,%d|%s|hs%.2f|ho%.2f|rs%.2f|h1p%d,%.2f,%.2f",
                      state.cfg.grip_right_m, state.cfg.grip_up_m,
                      state.cfg.grip_forward_m, state.cfg.hand_pitch_offset_deg, state.cfg.weapon_smoothing,
                      state.cfg.thumbrest_dpad ? 1 : 0, state.cfg.fire_from_gun ? 1 : 0,
                      state.cfg.muzzle_forward_m, state.cfg.muzzle_up_m, state.cfg.muzzle_right_m,
                      state.cfg.turn_speed_deg,
                      state.weapon_pending ? 2 : (state.weapon_own ? 1 : 0),
                      state.cfg.locomotion_mode.c_str(), state.cfg.vr_hud_scale, state.cfg.vr_hud_opacity,
                      state.cfg.reticle_scale,
                      state.cfg.vr_force_1p_heroes ? 1 : 0, state.cfg.hero_1p_fwd_m, state.cfg.hero_1p_up_m);
        sig += state.weapon;
        sig += extra;
    }
    if (state.cfg.vr_cooling_gesture) sig += "|c1";
    if (toast_visible) sig += "|" + toast_msg_;

    if (!dirty_ && sig == last_signature_) {
        return false;
    }

    last_signature_ = std::move(sig);
    dirty_ = false;
    rasterize(state, now_ms);
    ++version_;
    return true;
}

void VrMenu::rasterize(const VrMenuDisplayState& state, uint64_t now_ms) {
    uint8_t* dst = pixels_.data();

    // Star Wars dark tactical glass palette
    const Rgba bg_panel{8, 16, 28, 232};
    const Rgba bg_header{14, 32, 54, 246};
    const Rgba bg_footer{12, 24, 42, 244};
    const Rgba border_cyan{64, 210, 255, 255};
    const Rgba sep_line{34, 92, 130, 220};
    const Rgba row_alt{12, 24, 40, 232};
    const Rgba row_sel_bg{64, 52, 18, 244};
    const Rgba row_sel_bar{255, 198, 48, 255};
    const Rgba col_title{110, 230, 255, 255};
    const Rgba col_fps_ok{110, 255, 150, 255};
    const Rgba col_text{218, 234, 246, 255};
    const Rgba col_sel_text{255, 245, 200, 255};
    const Rgba col_val{130, 220, 255, 255};
    const Rgba col_sel_val{255, 212, 76, 255};
    const Rgba col_action{140, 255, 175, 255};
    const Rgba col_hint{150, 186, 210, 255};
    const Rgba col_toast_bg{18, 66, 40, 248};
    const Rgba col_toast_txt{150, 255, 180, 255};
    const Rgba col_scroll_bg{20, 42, 66, 220};
    const Rgba col_scroll_fg{76, 210, 255, 255};

    // Panel background + crisp double border
    fill_rect(dst, kWidth, kHeight, 0, 0, static_cast<int>(kWidth), static_cast<int>(kHeight), bg_panel);
    fill_rect(dst, kWidth, kHeight, 0, 0, static_cast<int>(kWidth), 3, border_cyan);
    fill_rect(dst, kWidth, kHeight, 0, static_cast<int>(kHeight) - 3, static_cast<int>(kWidth), 3, border_cyan);
    fill_rect(dst, kWidth, kHeight, 0, 0, 3, static_cast<int>(kHeight), border_cyan);
    fill_rect(dst, kWidth, kHeight, static_cast<int>(kWidth) - 3, 0, 3, static_cast<int>(kHeight), border_cyan);

    // Header bar (2-line TalzorMod signature banner)
    fill_rect(dst, kWidth, kHeight, 3, 3, static_cast<int>(kWidth) - 6, 59, bg_header);
    fill_rect(dst, kWidth, kHeight, 3, 62, static_cast<int>(kWidth) - 6, 2, sep_line);

    draw_text(dst, kWidth, kHeight, 18, 11, "TALZORMOD", 2, row_sel_bar);

    char title_buf[64]{};
    std::snprintf(title_buf, sizeof(title_buf), "SWBF2017-VR v%s", SWBF2VR_VERSION_STRING);
    draw_text(dst, kWidth, kHeight, 18, 35, title_buf, 2, col_title);

    char fps_buf[32]{};
    std::snprintf(fps_buf, sizeof(fps_buf), "%.0f FPS", state.fps);
    draw_text_right(dst, kWidth, kHeight, static_cast<int>(kWidth) - 18, 11, fps_buf, 2, col_fps_ok);

    if (state.eye_w > 0 && state.eye_h > 0) {
        char res_buf[32]{};
        std::snprintf(res_buf, sizeof(res_buf), "%ux%u", state.eye_w, state.eye_h);
        draw_text_right(dst, kWidth, kHeight, static_cast<int>(kWidth) - 18, 35, res_buf, 2, col_val);
    }

    // Menu rows (12 visible rows, 34px each -> y = 72..480)
    const int item_count = static_cast<int>(VrMenuItemId::Count);
    const int row_y0 = 72;
    const int row_h = 34;
    const int row_x = 16;
    const int row_w = static_cast<int>(kWidth) - 44;  // Room for scrollbar on right

    for (int vis = 0; vis < kVisibleRows; ++vis) {
        const int idx = scroll_top_ + vis;
        if (idx >= item_count) break;
        const auto id = static_cast<VrMenuItemId>(idx);
        const int y = row_y0 + vis * row_h;
        const bool is_sel = (idx == selected_);

        if (is_sel) {
            fill_rect(dst, kWidth, kHeight, row_x, y, row_w, row_h - 2, row_sel_bg);
            fill_rect(dst, kWidth, kHeight, row_x, y, 6, row_h - 2, row_sel_bar);
            fill_rect(dst, kWidth, kHeight, row_x, y, row_w, 1, row_sel_bar);
            fill_rect(dst, kWidth, kHeight, row_x, y + row_h - 3, row_w, 1, row_sel_bar);
        } else if ((vis & 1) != 0) {
            fill_rect(dst, kWidth, kHeight, row_x, y, row_w, row_h - 2, row_alt);
        }

        const bool is_action = (id == VrMenuItemId::Recenter ||
                                id == VrMenuItemId::SaveConfig ||
                                id == VrMenuItemId::QuitGame ||
                                id == VrMenuItemId::GripReset);
        const Rgba lbl_col = is_sel ? col_sel_text : (is_action ? col_action : col_text);
        const Rgba val_col = is_sel ? col_sel_val : (is_action ? col_action : col_val);

        draw_text(dst, kWidth, kHeight, row_x + 14, y + 9, item_label(id), 2, lbl_col);

        std::string val = format_item_value(id, state);
        if (is_sel && !is_action) {
            val = "< " + val + " >";
        }
        draw_text_right(dst, kWidth, kHeight, row_x + row_w - 12, y + 9, val, 2, val_col);
    }

    // Scrollbar indicator
    if (item_count > kVisibleRows) {
        const int sb_x = static_cast<int>(kWidth) - 18;
        const int sb_y = row_y0;
        const int sb_h = kVisibleRows * row_h - 2;
        fill_rect(dst, kWidth, kHeight, sb_x, sb_y, 8, sb_h, col_scroll_bg);
        const int thumb_h = std::max(24, (sb_h * kVisibleRows) / item_count);
        const int max_scroll = item_count - kVisibleRows;
        const int thumb_y = sb_y + ((sb_h - thumb_h) * scroll_top_) / std::max(1, max_scroll);
        fill_rect(dst, kWidth, kHeight, sb_x, thumb_y, 8, thumb_h, col_scroll_fg);
    }

    // Footer bar / Toast notification
    const int foot_y = static_cast<int>(kHeight) - 52;
    fill_rect(dst, kWidth, kHeight, 3, foot_y - 2, static_cast<int>(kWidth) - 6, 2, sep_line);
    const bool show_toast = (!toast_msg_.empty() && now_ms < toast_until_ms_);
    if (show_toast) {
        fill_rect(dst, kWidth, kHeight, 3, foot_y, static_cast<int>(kWidth) - 6, 49, col_toast_bg);
        draw_text(dst, kWidth, kHeight, 20, foot_y + 16, toast_msg_, 2, col_toast_txt);
    } else {
        fill_rect(dst, kWidth, kHeight, 3, foot_y, static_cast<int>(kWidth) - 6, 49, bg_footer);
        draw_text(dst, kWidth, kHeight, 16, foot_y + 8,  "STICK: Move/Change  |  A: Toggle", 2, col_hint);
        draw_text(dst, kWidth, kHeight, 16, foot_y + 28, "B / Menu+R3 / F8: Close Menu", 2, col_hint);
    }
}

}  // namespace swbf2vr::xr
