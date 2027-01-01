#include "common/config.hpp"

#include <windows.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <mutex>
#include <sstream>

namespace swbf2vr::config {

namespace {

std::string trim(std::string_view s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
        ++start;
    }
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        --end;
    }
    return std::string(s.substr(start, end - start));
}

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool parse_bool(std::string_view val, bool fallback) {
    const std::string low = to_lower(trim(val));
    if (low == "1" || low == "true" || low == "yes" || low == "on") {
        return true;
    }
    if (low == "0" || low == "false" || low == "no" || low == "off") {
        return false;
    }
    return fallback;
}

float parse_float(std::string_view val, float fallback) {
    const std::string s = trim(val);
    if (s.empty()) {
        return fallback;
    }
    char* end = nullptr;
    const float v = std::strtof(s.c_str(), &end);
    if (end == s.c_str() || !std::isfinite(v)) {
        return fallback;
    }
    return v;
}

void parse_weapon(const std::string& val, Config& cfg) {
    const size_t bar = val.find('|');
    if (bar == std::string::npos) return;
    const std::string name = trim(std::string_view(val).substr(0, bar));
    std::string rest = val.substr(bar + 1);
    std::replace(rest.begin(), rest.end(), '|', ' ');
    std::istringstream in(rest);
    in.imbue(std::locale::classic());
    float v[7]{};
    std::string scope;
    for (float& f : v) {
        if (!(in >> f) || !std::isfinite(f)) return;
    }
    in >> scope;
    if (name.empty() || name.size() > 120 || cfg.weapons.size() >= 300) return;
    WeaponOffsets o{};
    o.grip_right_m = std::clamp(v[0], -0.30f, 0.30f);
    o.grip_up_m = std::clamp(v[1], -0.30f, 0.30f);
    o.grip_forward_m = std::clamp(v[2], -0.30f, 0.30f);
    o.angle_deg = std::clamp(v[3], -45.0f, 45.0f);
    o.muzzle_forward_m = std::clamp(v[4], 0.0f, 1.5f);
    o.muzzle_up_m = std::clamp(v[5], -0.30f, 0.30f);
    o.muzzle_right_m = std::clamp(v[6], -0.30f, 0.30f);
    o.own = scope != "all";
    cfg.weapons[name] = o;
}

void apply_kv(const std::string& key, const std::string& val, Config& cfg) {
    const std::string k = to_lower(key);
    if (k == "enabled") {
        cfg.enabled = parse_bool(val, cfg.enabled);
    } else if (k == "theater") {
        cfg.theater = parse_bool(val, cfg.theater);
    } else if (k == "research") {
        cfg.research = parse_bool(val, cfg.research);
    } else if (k == "virtual_gamepad") {
        cfg.virtual_gamepad = parse_bool(val, cfg.virtual_gamepad);
    } else if (k == "theater_width_m") {
        cfg.theater_width_m = std::clamp(parse_float(val, cfg.theater_width_m), 0.5f, 12.0f);
    } else if (k == "theater_distance_m") {
        cfg.theater_distance_m = std::clamp(parse_float(val, cfg.theater_distance_m), 0.5f, 12.0f);
    } else if (k == "theater_height_m") {
        cfg.theater_height_m = std::clamp(parse_float(val, cfg.theater_height_m), -3.0f, 3.0f);
    } else if (k == "vr_scale") {
        cfg.vr_scale = std::clamp(parse_float(val, cfg.vr_scale), 0.25f, 1.00f);
    } else if (k == "world_scale") {
        cfg.world_scale = std::clamp(parse_float(val, cfg.world_scale), 0.25f, 4.0f);
    } else if (k == "ipd_scale") {
        cfg.ipd_scale = std::clamp(parse_float(val, cfg.ipd_scale), 0.0f, 2.0f);
    } else if (k == "culling_fov") {
        cfg.culling_fov = std::clamp(parse_float(val, cfg.culling_fov), 60.0f, 140.0f);
    } else if (k == "auto_vr_clean") {
        cfg.auto_vr_clean = parse_bool(val, cfg.auto_vr_clean);
    } else if (k == "vr_delay") {
        cfg.vr_delay = std::clamp(static_cast<int>(std::lround(parse_float(val, static_cast<float>(cfg.vr_delay)))), 0, 2);
    } else if (k == "stereo_delay") {
        cfg.stereo_delay = std::clamp(static_cast<int>(std::lround(parse_float(val, static_cast<float>(cfg.stereo_delay)))), 0, 2);
    } else if (k == "stereo_asym_fov") {
        cfg.stereo_asym_fov = parse_bool(val, cfg.stereo_asym_fov);
    } else if (k == "head_aim") {
        cfg.head_aim = parse_bool(val, cfg.head_aim);
        if (!cfg.head_aim) {
            cfg.aim_mode = "off";
        } else if (cfg.aim_mode == "off") {
            cfg.aim_mode = "head";
        }
    } else if (k == "aim_mode") {
        const std::string low = to_lower(trim(val));
        if (low == "head" || low == "hand" || low == "off") {
            cfg.aim_mode = low;
            cfg.head_aim = (cfg.aim_mode != "off");
        }
    } else if (k == "hand_pitch_offset_deg") {
        cfg.hand_pitch_offset_deg = std::clamp(parse_float(val, cfg.hand_pitch_offset_deg), -45.0f, 45.0f);
    } else if (k == "vr_res_scale") {
        cfg.vr_res_scale = std::clamp(parse_float(val, cfg.vr_res_scale), 0.5f, 2.0f);
    } else if (k == "vr_sharpen") {
        cfg.vr_sharpen = std::clamp(parse_float(val, cfg.vr_sharpen), 0.0f, 1.0f);
    } else if (k == "mono_taa") {
        cfg.mono_taa = parse_bool(val, cfg.mono_taa);
    } else if (k == "sbs_res_scale") {
        cfg.sbs_res_scale = std::clamp(parse_float(val, cfg.sbs_res_scale), 0.5f, 2.0f);
    } else if (k == "sbs_native_rt") {
        cfg.sbs_native_rt = parse_bool(val, cfg.sbs_native_rt);
    } else if (k == "sbs_aa_mode") {
        const std::string low = to_lower(trim(val));
        if (low == "smaa" || low == "taa" || low == "fxaa" || low == "none") {
            cfg.sbs_aa_mode = low;
        }
    } else if (k == "vr_hbao") {
        cfg.vr_hbao = parse_bool(val, cfg.vr_hbao);
    } else if (k == "vr_local_reflections") {
        cfg.vr_local_reflections = parse_bool(val, cfg.vr_local_reflections);
    } else if (k == "vr_shadow_culling") {
        cfg.vr_shadow_culling = parse_bool(val, cfg.vr_shadow_culling);
    } else if (k == "vr_resample_mode") {
        const std::string low = to_lower(trim(val));
        if (low == "lanczos" || low == "bicubic_sharp" || low == "bicubic" || low == "linear") {
            cfg.vr_resample_mode = low;
        }
    } else if (k == "vr_taa_sharpness") {
        cfg.vr_taa_sharpness = std::clamp(parse_float(val, cfg.vr_taa_sharpness), 0.0f, 2.0f);
    } else if (k == "vr_lod_scale") {
        cfg.vr_lod_scale = std::clamp(parse_float(val, cfg.vr_lod_scale), 0.5f, 4.0f);
    } else if (k == "vr_mip_bias") {
        cfg.vr_mip_bias = std::clamp(parse_float(val, cfg.vr_mip_bias), -1.5f, 1.0f);
    } else if (k == "vr_anisotropy") {
        const int parsed = static_cast<int>(std::lround(parse_float(val, static_cast<float>(cfg.vr_anisotropy))));
        cfg.vr_anisotropy = (parsed < 0) ? -1 : std::clamp(parsed, 0, 16);
    } else if (k == "vr_reticle") {
        cfg.vr_reticle = parse_bool(val, cfg.vr_reticle);
    } else if (k == "reticle_scale") {
        cfg.reticle_scale = std::clamp(parse_float(val, cfg.reticle_scale), 0.15f, 2.0f);
    } else if (k == "reticle_depth_m") {
        cfg.reticle_depth_m = std::clamp(parse_float(val, cfg.reticle_depth_m), 1.0f, 100.0f);
    } else if (k == "auto_first_person") {
        cfg.auto_first_person = parse_bool(val, cfg.auto_first_person);
    } else if (k == "sbs_asym_fov") {
        cfg.sbs_asym_fov = parse_bool(val, cfg.sbs_asym_fov);
    } else if (k == "haptic_scale") {
        cfg.haptic_scale = std::clamp(parse_float(val, cfg.haptic_scale), 0.0f, 1.0f);
    } else if (k == "controller_shortcuts") {
        cfg.controller_shortcuts = parse_bool(val, cfg.controller_shortcuts);
    } else if (k == "vr_hud") {
        cfg.vr_hud = parse_bool(val, cfg.vr_hud);
    } else if (k == "vr_hud_scale") {
        cfg.vr_hud_scale = std::clamp(parse_float(val, cfg.vr_hud_scale), 0.4f, 2.0f);
    } else if (k == "vr_hud_opacity") {
        cfg.vr_hud_opacity = std::clamp(parse_float(val, cfg.vr_hud_opacity), 0.20f, 1.00f);
    } else if (k == "vr_hud_depth_m") {
        cfg.vr_hud_depth_m = std::clamp(parse_float(val, cfg.vr_hud_depth_m), 0.8f, 10.0f);
    } else if (k == "vr_hud_mask_center") {
        cfg.vr_hud_mask_center = parse_bool(val, cfg.vr_hud_mask_center);
    } else if (k == "vr_weapon_6dof") {
        cfg.vr_weapon_6dof = parse_bool(val, cfg.vr_weapon_6dof);
    } else if (k == "vr_weapon_y_offset") {
        cfg.vr_weapon_y_offset = std::clamp(parse_float(val, cfg.vr_weapon_y_offset), -0.40f, 0.20f);
    } else if (k == "turn_mode") {
        const std::string low = to_lower(trim(val));
        if (low == "smooth" || low == "snap") {
            cfg.turn_mode = low;
        }
    } else if (k == "locomotion_mode") {
        const std::string low = to_lower(trim(val));
        if (low == "head" || low == "hand") {
            cfg.locomotion_mode = low;
        }
    } else if (k == "turn_speed_deg") {
        cfg.turn_speed_deg = std::clamp(parse_float(val, cfg.turn_speed_deg), 30.0f, 360.0f);
    } else if (k == "weapon") {
        parse_weapon(val, cfg);
    } else if (k == "snap_turn_deg") {
        cfg.snap_turn_deg = std::clamp(parse_float(val, cfg.snap_turn_deg), 15.0f, 90.0f);
    } else if (k == "comfort_vignette") {
        cfg.comfort_vignette = std::clamp(parse_float(val, cfg.comfort_vignette), 0.0f, 0.85f);
    } else if (k == "left_handed") {
        cfg.left_handed = parse_bool(val, cfg.left_handed);
    } else if (k == "left_handed_swap_sticks") {
        cfg.left_handed_swap_sticks = parse_bool(val, cfg.left_handed_swap_sticks);
    } else if (k == "thumbrest_dpad") {
        cfg.thumbrest_dpad = parse_bool(val, cfg.thumbrest_dpad);
    } else if (k == "horizon_lock") {
        cfg.horizon_lock = parse_bool(val, cfg.horizon_lock);
    } else if (k == "grip_right_m") {
        cfg.grip_right_m = std::clamp(parse_float(val, cfg.grip_right_m), -0.30f, 0.30f);
    } else if (k == "grip_up_m") {
        cfg.grip_up_m = std::clamp(parse_float(val, cfg.grip_up_m), -0.30f, 0.30f);
    } else if (k == "grip_forward_m") {
        cfg.grip_forward_m = std::clamp(parse_float(val, cfg.grip_forward_m), -0.30f, 0.30f);
    } else if (k == "fire_from_gun") {
        cfg.fire_from_gun = parse_bool(val, cfg.fire_from_gun);
    } else if (k == "muzzle_forward_m") {
        cfg.muzzle_forward_m = std::clamp(parse_float(val, cfg.muzzle_forward_m), 0.0f, 1.5f);
    } else if (k == "muzzle_right_m") {
        cfg.muzzle_right_m = std::clamp(parse_float(val, cfg.muzzle_right_m), -0.30f, 0.30f);
    } else if (k == "muzzle_up_m") {
        cfg.muzzle_up_m = std::clamp(parse_float(val, cfg.muzzle_up_m), -0.30f, 0.30f);
    } else if (k == "weapon_smoothing") {
        cfg.weapon_smoothing = static_cast<int>(std::lround(
            std::clamp(parse_float(val, static_cast<float>(cfg.weapon_smoothing)), 0.0f, 3.0f)));
    } else if (k == "two_handed_grip") {
        cfg.two_handed_grip = parse_bool(val, cfg.two_handed_grip);
    } else if (k == "height_offset_m") {
        cfg.height_offset_m = std::clamp(parse_float(val, cfg.height_offset_m), -0.60f, 0.60f);
    } else if (k == "vr_force_1p_heroes") {
        cfg.vr_force_1p_heroes = parse_bool(val, cfg.vr_force_1p_heroes);
    } else if (k == "hero_1p_fwd_m") {
        cfg.hero_1p_fwd_m = std::clamp(parse_float(val, cfg.hero_1p_fwd_m), -0.20f, 0.60f);
    } else if (k == "hero_1p_up_m") {
        cfg.hero_1p_up_m = std::clamp(parse_float(val, cfg.hero_1p_up_m), -0.30f, 0.50f);
    } else if (k == "reticle_style") {
        const std::string low = to_lower(trim(val));
        if (low == "crosshair" || low == "dot") {
            cfg.reticle_style = low;
        }
    } else if (k == "vr_melee_gesture") {
        cfg.vr_melee_gesture = parse_bool(val, cfg.vr_melee_gesture);
    } else if (k == "vr_cooling_gesture") {
        cfg.vr_cooling_gesture = parse_bool(val, cfg.vr_cooling_gesture);
    } else if (k == "dump_dir" && !val.empty()) {
        cfg.dump_dir = val;
    }
}

void apply_env_override(const char* env_name, const char* key, Config& cfg) {
    char buf[512]{};
    const DWORD n = GetEnvironmentVariableA(env_name, buf, sizeof(buf));
    if (n > 0 && n < sizeof(buf)) {
        apply_kv(key, buf, cfg);
    }
}

}  // namespace

WeaponOffsets get_offsets(const Config& c) {
    WeaponOffsets o{};
    o.grip_right_m = c.grip_right_m;
    o.grip_up_m = c.grip_up_m;
    o.grip_forward_m = c.grip_forward_m;
    o.angle_deg = c.hand_pitch_offset_deg;
    o.muzzle_forward_m = c.muzzle_forward_m;
    o.muzzle_up_m = c.muzzle_up_m;
    o.muzzle_right_m = c.muzzle_right_m;
    return o;
}

void set_offsets(Config& c, const WeaponOffsets& o) {
    c.grip_right_m = o.grip_right_m;
    c.grip_up_m = o.grip_up_m;
    c.grip_forward_m = o.grip_forward_m;
    c.hand_pitch_offset_deg = o.angle_deg;
    c.muzzle_forward_m = o.muzzle_forward_m;
    c.muzzle_up_m = o.muzzle_up_m;
    c.muzzle_right_m = o.muzzle_right_m;
}

namespace {
bool same_offsets(const WeaponOffsets& a, const WeaponOffsets& b) {
    const float d = std::fabs(a.grip_right_m - b.grip_right_m) + std::fabs(a.grip_up_m - b.grip_up_m) +
                    std::fabs(a.grip_forward_m - b.grip_forward_m) + std::fabs(a.angle_deg - b.angle_deg) +
                    std::fabs(a.muzzle_forward_m - b.muzzle_forward_m) + std::fabs(a.muzzle_up_m - b.muzzle_up_m) +
                    std::fabs(a.muzzle_right_m - b.muzzle_right_m);
    return d < 1e-4f;
}
}  // namespace

bool WeaponOffsetSwitcher::has_own(const Config& cfg) const {
    const auto it = cfg.weapons.find(weapon_);
    return !weapon_.empty() && (it == cfg.weapons.end() || it->second.own);
}

void WeaponOffsetSwitcher::store(Config& cfg) {
    WeaponOffsets live = get_offsets(cfg);
    if (using_own_) {
        if (cfg.weapons.count(weapon_) || !same_offsets(live, shared_)) cfg.weapons[weapon_] = live;
    } else {
        shared_ = live;
    }
}

void WeaponOffsetSwitcher::apply(Config& cfg) {
    using_own_ = has_own(cfg);
    const auto it = cfg.weapons.find(weapon_);
    set_offsets(cfg, using_own_ && it != cfg.weapons.end() ? it->second : shared_);
}

bool WeaponOffsetSwitcher::select(Config& cfg, const std::string& weapon) {
    if (weapon == weapon_) return false;
    const WeaponOffsets before = get_offsets(cfg);
    store(cfg);
    weapon_ = weapon;
    apply(cfg);
    return !same_offsets(before, get_offsets(cfg));
}

bool WeaponOffsetSwitcher::set_own(Config& cfg, bool own) {
    if (weapon_.empty()) return false;
    store(cfg);
    const auto it = cfg.weapons.find(weapon_);
    if (it != cfg.weapons.end()) {
        it->second.own = own;
    } else {
        cfg.weapons[weapon_] = shared_;
        cfg.weapons[weapon_].own = own;
    }
    apply(cfg);
    return true;
}

Config WeaponOffsetSwitcher::for_saving(const Config& cfg) const {
    Config out = cfg;
    if (using_own_) {
        const WeaponOffsets live = get_offsets(cfg);
        if (out.weapons.count(weapon_) || !same_offsets(live, shared_)) out.weapons[weapon_] = live;
        set_offsets(out, shared_);
    }
    return out;
}

void parse_ini(std::string_view content, Config& cfg) {
    size_t pos = 0;
    while (pos < content.size()) {
        size_t nl = content.find('\n', pos);
        if (nl == std::string_view::npos) {
            nl = content.size();
        }
        std::string line = trim(content.substr(pos, nl - pos));
        pos = nl + 1;

        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') {
            continue;
        }
        const size_t eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        std::string key = trim(std::string_view(line).substr(0, eq));
        std::string val = trim(std::string_view(line).substr(eq + 1));
        const size_t comment_pos = val.find_first_of("#;");
        if (comment_pos != std::string::npos) {
            val = trim(std::string_view(val).substr(0, comment_pos));
        }
        apply_kv(key, val, cfg);
    }
}

std::string format_default_ini(const Config& cfg) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << "# SWBF2017-VR by TalzorMod (swbf2vr.ini)\n"
        << "# Place beside starwarsbattlefrontii.exe\n\n"
        << "[general]\n"
        << "enabled = " << (cfg.enabled ? 1 : 0) << "\n"
        << "theater = " << (cfg.theater ? 1 : 0) << "\n"
        << "research = " << (cfg.research ? 1 : 0) << "\n"
        << "virtual_gamepad = " << (cfg.virtual_gamepad ? 1 : 0) << "\n\n"
        << "[theater]\n"
        << "theater_width_m = " << cfg.theater_width_m << "\n"
        << "theater_distance_m = " << cfg.theater_distance_m << "\n"
        << "theater_height_m = " << cfg.theater_height_m << "\n\n"
        << "[vr]\n"
        << "vr_scale = " << cfg.vr_scale << "\n"
        << "world_scale = " << cfg.world_scale << "\n"
        << "ipd_scale = " << cfg.ipd_scale << "\n"
        << "culling_fov = " << cfg.culling_fov << "\n"
        << "auto_vr_clean = " << (cfg.auto_vr_clean ? 1 : 0) << "\n"
        << "vr_delay = " << cfg.vr_delay << "\n"
        << "stereo_delay = " << cfg.stereo_delay << "\n"
        << "stereo_asym_fov = " << (cfg.stereo_asym_fov ? 1 : 0) << "\n"
        << "head_aim = " << (cfg.head_aim ? 1 : 0) << "\n"
        << "aim_mode = " << cfg.aim_mode << "\n"
        << "hand_pitch_offset_deg = " << cfg.hand_pitch_offset_deg << "\n"
        << "vr_res_scale = " << cfg.vr_res_scale << "\n"
        << "vr_sharpen = " << cfg.vr_sharpen << "\n"
        << "mono_taa = " << (cfg.mono_taa ? 1 : 0) << "\n"
        << "sbs_res_scale = " << cfg.sbs_res_scale << "\n"
        << "sbs_native_rt = " << (cfg.sbs_native_rt ? 1 : 0) << "\n"
        << "sbs_aa_mode = " << cfg.sbs_aa_mode << "\n"
        << "vr_hbao = " << (cfg.vr_hbao ? 1 : 0) << "\n"
        << "vr_local_reflections = " << (cfg.vr_local_reflections ? 1 : 0) << "\n"
        << "vr_shadow_culling = " << (cfg.vr_shadow_culling ? 1 : 0) << "\n"
        << "vr_resample_mode = " << cfg.vr_resample_mode << "\n"
        << "vr_taa_sharpness = " << cfg.vr_taa_sharpness << "\n"
        << "vr_lod_scale = " << cfg.vr_lod_scale << "\n"
        << "vr_mip_bias = " << cfg.vr_mip_bias << "\n"
        << "vr_anisotropy = " << cfg.vr_anisotropy << "\n"
        << "vr_reticle = " << (cfg.vr_reticle ? 1 : 0) << "\n"
        << "reticle_scale = " << cfg.reticle_scale << "\n"
        << "reticle_depth_m = " << cfg.reticle_depth_m << "\n"
        << "auto_first_person = " << (cfg.auto_first_person ? 1 : 0) << "\n"
        << "sbs_asym_fov = " << (cfg.sbs_asym_fov ? 1 : 0) << "\n"
        << "haptic_scale = " << cfg.haptic_scale << "\n"
        << "controller_shortcuts = " << (cfg.controller_shortcuts ? 1 : 0) << "\n"
        << "vr_hud = " << (cfg.vr_hud ? 1 : 0) << "\n"
        << "vr_hud_scale = " << cfg.vr_hud_scale << "\n"
        << "vr_hud_opacity = " << cfg.vr_hud_opacity << "\n"
        << "vr_hud_depth_m = " << cfg.vr_hud_depth_m << "\n"
        << "vr_hud_mask_center = " << (cfg.vr_hud_mask_center ? 1 : 0) << "\n"
        << "vr_weapon_6dof = " << (cfg.vr_weapon_6dof ? 1 : 0) << "\n"
        << "vr_weapon_y_offset = " << cfg.vr_weapon_y_offset << "\n"
        << "turn_mode = " << cfg.turn_mode << "\n"
        << "locomotion_mode = " << cfg.locomotion_mode << "\n"
        << "turn_speed_deg = " << cfg.turn_speed_deg << "\n"
        << "snap_turn_deg = " << cfg.snap_turn_deg << "\n"
        << "comfort_vignette = " << cfg.comfort_vignette << "\n"
        << "left_handed = " << (cfg.left_handed ? 1 : 0) << "\n"
        << "left_handed_swap_sticks = " << (cfg.left_handed_swap_sticks ? 1 : 0) << "\n"
        << "thumbrest_dpad = " << (cfg.thumbrest_dpad ? 1 : 0) << "\n"
        << "horizon_lock = " << (cfg.horizon_lock ? 1 : 0) << "\n"
        << "grip_right_m = " << cfg.grip_right_m << "\n"
        << "grip_up_m = " << cfg.grip_up_m << "\n"
        << "grip_forward_m = " << cfg.grip_forward_m << "\n"
        << "fire_from_gun = " << (cfg.fire_from_gun ? 1 : 0) << "\n"
        << "muzzle_forward_m = " << cfg.muzzle_forward_m << "\n"
        << "muzzle_right_m = " << cfg.muzzle_right_m << "\n"
        << "muzzle_up_m = " << cfg.muzzle_up_m << "\n"
        << "weapon_smoothing = " << cfg.weapon_smoothing << "\n"
        << "two_handed_grip = " << (cfg.two_handed_grip ? 1 : 0) << "\n"
        << "height_offset_m = " << cfg.height_offset_m << "\n"
        << "vr_force_1p_heroes = " << (cfg.vr_force_1p_heroes ? 1 : 0) << "\n"
        << "hero_1p_fwd_m = " << cfg.hero_1p_fwd_m << "\n"
        << "hero_1p_up_m = " << cfg.hero_1p_up_m << "\n"
        << "reticle_style = " << cfg.reticle_style << "\n"
        << "vr_melee_gesture = " << (cfg.vr_melee_gesture ? 1 : 0) << "\n"
        << "vr_cooling_gesture = " << (cfg.vr_cooling_gesture ? 1 : 0) << "\n\n"
        << "[paths]\n"
        << "dump_dir = " << cfg.dump_dir << "\n";
    if (!cfg.weapons.empty()) {
        oss << "\n[weapons]\n# weapon = name | grip right, up, forward (m) | angle (deg) | muzzle forward, up, right (m) | own, or all to use the shared offsets\n";
        for (const auto& [name, o] : cfg.weapons) {
            oss << "weapon = " << name << " | " << o.grip_right_m << " " << o.grip_up_m << " " << o.grip_forward_m << " | " << o.angle_deg
                << " | " << o.muzzle_forward_m << " " << o.muzzle_up_m << " " << o.muzzle_right_m << " | " << (o.own ? "own" : "all") << "\n";
        }
    }
    return oss.str();
}

Config load(const std::filesystem::path& ini_path) {
    Config cfg{};
    std::error_code ec;
    if (std::filesystem::exists(ini_path, ec)) {
        std::ifstream ifs(ini_path, std::ios::binary);
        if (ifs) {
            std::ostringstream ss;
            ss << ifs.rdbuf();
            parse_ini(ss.str(), cfg);
        }
    } else {
        std::ofstream ofs(ini_path, std::ios::binary);
        if (ofs) {
            const std::string text = format_default_ini(cfg);
            ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
        }
    }

    apply_env_override("SWBF2VR_ENABLED", "enabled", cfg);
    apply_env_override("SWBF2VR_THEATER", "theater", cfg);
    apply_env_override("SWBF2VR_RESEARCH", "research", cfg);
    apply_env_override("SWBF2VR_VIRTUAL_GAMEPAD", "virtual_gamepad", cfg);
    apply_env_override("SWBF2VR_THEATER_WIDTH_M", "theater_width_m", cfg);
    apply_env_override("SWBF2VR_THEATER_DISTANCE_M", "theater_distance_m", cfg);
    apply_env_override("SWBF2VR_THEATER_HEIGHT_M", "theater_height_m", cfg);
    apply_env_override("SWBF2VR_VR_SCALE", "vr_scale", cfg);
    apply_env_override("SWBF2VR_WORLD_SCALE", "world_scale", cfg);
    apply_env_override("SWBF2VR_IPD_SCALE", "ipd_scale", cfg);
    apply_env_override("SWBF2VR_CULLING_FOV", "culling_fov", cfg);
    apply_env_override("SWBF2VR_AUTO_VR_CLEAN", "auto_vr_clean", cfg);
    apply_env_override("SWBF2VR_VR_DELAY", "vr_delay", cfg);
    apply_env_override("SWBF2VR_STEREO_DELAY", "stereo_delay", cfg);
    apply_env_override("SWBF2VR_STEREO_ASYM_FOV", "stereo_asym_fov", cfg);
    apply_env_override("SWBF2VR_HEAD_AIM", "head_aim", cfg);
    apply_env_override("SWBF2VR_AIM_MODE", "aim_mode", cfg);
    apply_env_override("SWBF2VR_HAND_PITCH_OFFSET_DEG", "hand_pitch_offset_deg", cfg);
    apply_env_override("SWBF2VR_VR_RES_SCALE", "vr_res_scale", cfg);
    apply_env_override("SWBF2VR_VR_SHARPEN", "vr_sharpen", cfg);
    apply_env_override("SWBF2VR_MONO_TAA", "mono_taa", cfg);
    apply_env_override("SWBF2VR_SBS_RES_SCALE", "sbs_res_scale", cfg);
    apply_env_override("SWBF2VR_SBS_NATIVE_RT", "sbs_native_rt", cfg);
    apply_env_override("SWBF2VR_SBS_AA_MODE", "sbs_aa_mode", cfg);
    apply_env_override("SWBF2VR_VR_HBAO", "vr_hbao", cfg);
    apply_env_override("SWBF2VR_VR_LOCAL_REFLECTIONS", "vr_local_reflections", cfg);
    apply_env_override("SWBF2VR_VR_SHADOW_CULLING", "vr_shadow_culling", cfg);
    apply_env_override("SWBF2VR_VR_RESAMPLE_MODE", "vr_resample_mode", cfg);
    apply_env_override("SWBF2VR_VR_TAA_SHARPNESS", "vr_taa_sharpness", cfg);
    apply_env_override("SWBF2VR_VR_LOD_SCALE", "vr_lod_scale", cfg);
    apply_env_override("SWBF2VR_VR_MIP_BIAS", "vr_mip_bias", cfg);
    apply_env_override("SWBF2VR_VR_ANISOTROPY", "vr_anisotropy", cfg);
    apply_env_override("SWBF2VR_VR_RETICLE", "vr_reticle", cfg);
    apply_env_override("SWBF2VR_RETICLE_SCALE", "reticle_scale", cfg);
    apply_env_override("SWBF2VR_RETICLE_DEPTH_M", "reticle_depth_m", cfg);
    apply_env_override("SWBF2VR_AUTO_FIRST_PERSON", "auto_first_person", cfg);
    apply_env_override("SWBF2VR_SBS_ASYM_FOV", "sbs_asym_fov", cfg);
    apply_env_override("SWBF2VR_HAPTIC_SCALE", "haptic_scale", cfg);
    apply_env_override("SWBF2VR_CONTROLLER_SHORTCUTS", "controller_shortcuts", cfg);
    apply_env_override("SWBF2VR_VR_HUD", "vr_hud", cfg);
    apply_env_override("SWBF2VR_VR_HUD_SCALE", "vr_hud_scale", cfg);
    apply_env_override("SWBF2VR_VR_HUD_OPACITY", "vr_hud_opacity", cfg);
    apply_env_override("SWBF2VR_VR_HUD_DEPTH_M", "vr_hud_depth_m", cfg);
    apply_env_override("SWBF2VR_VR_HUD_MASK_CENTER", "vr_hud_mask_center", cfg);
    apply_env_override("SWBF2VR_VR_WEAPON_6DOF", "vr_weapon_6dof", cfg);
    apply_env_override("SWBF2VR_VR_WEAPON_Y_OFFSET", "vr_weapon_y_offset", cfg);
    apply_env_override("SWBF2VR_TURN_MODE", "turn_mode", cfg);
    apply_env_override("SWBF2VR_LOCOMOTION_MODE", "locomotion_mode", cfg);
    apply_env_override("SWBF2VR_TURN_SPEED_DEG", "turn_speed_deg", cfg);
    apply_env_override("SWBF2VR_SNAP_TURN_DEG", "snap_turn_deg", cfg);
    apply_env_override("SWBF2VR_COMFORT_VIGNETTE", "comfort_vignette", cfg);
    apply_env_override("SWBF2VR_LEFT_HANDED", "left_handed", cfg);
    apply_env_override("SWBF2VR_LEFT_HANDED_SWAP_STICKS", "left_handed_swap_sticks", cfg);
    apply_env_override("SWBF2VR_THUMBREST_DPAD", "thumbrest_dpad", cfg);
    apply_env_override("SWBF2VR_HORIZON_LOCK", "horizon_lock", cfg);
    apply_env_override("SWBF2VR_GRIP_RIGHT_M", "grip_right_m", cfg);
    apply_env_override("SWBF2VR_GRIP_UP_M", "grip_up_m", cfg);
    apply_env_override("SWBF2VR_GRIP_FORWARD_M", "grip_forward_m", cfg);
    apply_env_override("SWBF2VR_FIRE_FROM_GUN", "fire_from_gun", cfg);
    apply_env_override("SWBF2VR_MUZZLE_FORWARD_M", "muzzle_forward_m", cfg);
    apply_env_override("SWBF2VR_MUZZLE_UP_M", "muzzle_up_m", cfg);
    apply_env_override("SWBF2VR_MUZZLE_RIGHT_M", "muzzle_right_m", cfg);
    apply_env_override("SWBF2VR_WEAPON_SMOOTHING", "weapon_smoothing", cfg);
    apply_env_override("SWBF2VR_TWO_HANDED_GRIP", "two_handed_grip", cfg);
    apply_env_override("SWBF2VR_HEIGHT_OFFSET_M", "height_offset_m", cfg);
    apply_env_override("SWBF2VR_VR_FORCE_1P_HEROES", "vr_force_1p_heroes", cfg);
    apply_env_override("SWBF2VR_HERO_1P_FWD_M", "hero_1p_fwd_m", cfg);
    apply_env_override("SWBF2VR_HERO_1P_UP_M", "hero_1p_up_m", cfg);
    apply_env_override("SWBF2VR_RETICLE_STYLE", "reticle_style", cfg);
    apply_env_override("SWBF2VR_VR_MELEE_GESTURE", "vr_melee_gesture", cfg);
    apply_env_override("SWBF2VR_VR_COOLING_GESTURE", "vr_cooling_gesture", cfg);
    apply_env_override("SWBF2VR_DUMP_DIR", "dump_dir", cfg);
    return cfg;
}

bool save(const std::filesystem::path& ini_path, const Config& cfg) {
    static std::mutex g_save_mutex;
    std::lock_guard<std::mutex> lock(g_save_mutex);
    const std::string text = format_default_ini(cfg);
    std::filesystem::path tmp_path = ini_path;
    tmp_path += L".tmp";
    {
        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            return false;
        }
        ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
        ofs.flush();
        if (!ofs.good()) {
            return false;
        }
    }
    if (!MoveFileExW(tmp_path.c_str(), ini_path.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        std::error_code ec;
        std::filesystem::remove(tmp_path, ec);
        return false;
    }
    return true;
}

}  // namespace swbf2vr::config
