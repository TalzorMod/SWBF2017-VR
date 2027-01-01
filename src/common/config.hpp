#pragma once

#include <filesystem>
#include <map>
#include <string>
#include <string_view>

namespace swbf2vr::config {

// Everything that places a weapon in the hand, and where its shots start.
struct WeaponOffsets {
    float grip_right_m = 0.0f;
    float grip_up_m = 0.0f;
    float grip_forward_m = 0.0f;
    float angle_deg = 0.0f;
    float muzzle_forward_m = 0.85f;
    float muzzle_up_m = 0.12f;
    float muzzle_right_m = -0.05f;
    bool own = true;  // false: kept, but the shared offsets are used
};

struct Config {
    bool enabled = true;
    bool theater = true;
    bool research = false;
    bool virtual_gamepad = true;
    float theater_width_m = 2.8f;
    float theater_distance_m = 2.2f;
    float theater_height_m = 0.0f;
    float vr_scale = 0.85f;
    float world_scale = 1.0f;
    float ipd_scale = 1.0f;
    float culling_fov = 115.0f;
    bool auto_vr_clean = true;
    int vr_delay = 0;
    int stereo_delay = 1;
    bool stereo_asym_fov = false;
    bool head_aim = true;
    std::string aim_mode = "hand";      // "hand" | "head" | "off"
    float hand_pitch_offset_deg = 0.0f; // Right controller barrel pitch trim (-45..+45 deg)
    float vr_res_scale = 1.30f;
    float vr_sharpen = 0.18f;
    bool mono_taa = true;
    float sbs_res_scale = 1.00f;
    bool sbs_native_rt = true;
    std::string sbs_aa_mode = "taa";          // "taa" | "smaa" | "fxaa" | "none" (per-eye native TAA verified)
    bool vr_hbao = true;                      // Stereo-safe per-eye HBAO contact shadows
    bool vr_local_reflections = true;         // 3D world-space PBR reflection probes (WRS+0x573; SSR stays OFF)
    bool vr_shadow_culling = true;            // Per-eye shadow cull volume & occlusion culling
    std::string vr_resample_mode = "lanczos"; // "lanczos" | "bicubic_sharp" | "bicubic" | "linear"
    float vr_taa_sharpness = 1.0f;            // Frostbite TemporalAASharpness (0.0..2.0)
    float vr_lod_scale = 1.75f;               // MeshSettings::GlobalLodScale (0.5..4.0; 1.75 = Vanilla Ultra)
    float vr_mip_bias = -0.60f;               // ShaderSystemSettings::MipmapBias (-1.5..1.0)
    int vr_anisotropy = 16;                   // ShaderSystemSettings::ForceMaxAnisotropy (-1..16)
    bool vr_reticle = true;
    float reticle_scale = 0.62f;
    float reticle_depth_m = 12.0f;      // 3D stereo reticle convergence depth (1..100 m)
    bool auto_first_person = false;
    bool sbs_asym_fov = true;
    float haptic_scale = 1.0f;          // PSVR2 Sense haptic intensity (0.0..1.0)
    bool controller_shortcuts = true;   // L3+R3 Recenter & Menu+button chords
    bool vr_hud = true;                 // Composite real 2D in-game HUD in VR
    float vr_hud_scale = 1.0f;          // Virtual VR HUD size scale (0.4..2.0)
    float vr_hud_opacity = 1.0f;        // Virtual VR HUD opacity during gameplay (0.20..1.00)
    float vr_hud_depth_m = 2.2f;        // Virtual VR HUD stereo depth (0.8..10.0 m)
    bool vr_hud_mask_center = true;     // Mask 2D center crosshair while aiming live
    bool vr_weapon_6dof = true;         // 6DOF 1P weapon tracking via FirstPersonTransform
    float vr_weapon_y_offset = -0.12f;  // Vertical 1P weapon offset in StereoSBS (-0.40..+0.20 m)
    std::string turn_mode = "smooth";         // "smooth" | "snap"
    std::string locomotion_mode = "head";     // "head" | "hand" (movement reference direction in Hand-Aim)
    float turn_speed_deg = 180.0f;            // Max game-driven smooth turn speed (30..360 deg/s)
    float snap_turn_deg = 30.0f;              // Snap-turn step angle (15..90 deg)
    float comfort_vignette = 0.0f;            // Dynamic locomotion/turn vignette (0.0..0.85, 0=off)
    bool left_handed = false;                 // Left controller primary 6DOF aim & firing trigger
    bool left_handed_swap_sticks = false;     // Also swap left/right thumbsticks in left-handed mode
    bool thumbrest_dpad = true;               // Left thumbrest (or held Menu) + right stick acts as the D-pad
    bool horizon_lock = true;                 // Pitch follows the headset/hand only; look stick up/down is ignored on foot
    float grip_right_m = 0.0f;               // Hand-Aim: weapon position in your hand (-0.30..0.30 m, + = right)
    float grip_up_m = 0.0f;                  // + = up
    float grip_forward_m = 0.0f;             // + = forward
    bool fire_from_gun = true;               // Hand-Aim: your shots start at the gun instead of the eye
    float muzzle_forward_m = 0.85f;          // Where shots start, ahead of the grip
    float muzzle_up_m = 0.12f;               // above (+) or below (-) it
    float muzzle_right_m = -0.05f;           // and to the right (+) or left (-)
    int weapon_smoothing = 1;                // Controller jitter filter: 0=off 1=low 2=medium 3=high
    bool two_handed_grip = true;              // Off-hand virtual stock stabilization in Hand-Aim
    float height_offset_m = 0.0f;             // Seated/standing vertical eye offset (-0.60..+0.60 m)
    bool vr_force_1p_heroes = true;           // Snap 3P Hero/Reinforcement chase camera to 1P visor position
    float hero_1p_fwd_m = 0.13f;              // 3P->1P forward offset ahead of character head pivot (-0.20..+0.60 m)
    float hero_1p_up_m = 0.02f;               // 3P->1P vertical offset above character head pivot (-0.30..+0.50 m)
    std::string reticle_style = "crosshair";  // "crosshair" | "dot"
    bool vr_melee_gesture = true;             // Physical melee swing gesture (R3 pulse)
    bool vr_cooling_gesture = false;          // Off-hand tap near weapon for cooling flush (X pulse)
    std::string dump_dir = "dumps";
    std::map<std::string, WeaponOffsets> weapons;  // By the game's weapon name
};

WeaponOffsets get_offsets(const Config& cfg);
void set_offsets(Config& cfg, const WeaponOffsets& o);

// Tracks which weapon's offsets are live in a Config, so everything else can keep reading the plain fields.
class WeaponOffsetSwitcher {
public:
    const std::string& weapon() const { return weapon_; }
    bool has_own(const Config& cfg) const;
    bool select(Config& cfg, const std::string& weapon);  // True if the live offsets changed
    bool set_own(Config& cfg, bool own);                  // False if no weapon is known
    Config for_saving(const Config& cfg) const;           // Shared offsets back in the plain fields

private:
    void store(Config& cfg);
    void apply(Config& cfg);
    std::string weapon_;
    WeaponOffsets shared_{};
    bool using_own_ = false;
};

void parse_ini(std::string_view content, Config& cfg);
std::string format_default_ini(const Config& cfg);
Config load(const std::filesystem::path& ini_path);
bool save(const std::filesystem::path& ini_path, const Config& cfg);

}  // namespace swbf2vr::config
