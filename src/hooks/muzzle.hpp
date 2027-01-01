#pragma once

#include "common/math.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>

// Makes shots start at the gun drawn in the player's hand instead of the soldier's eye.
namespace swbf2vr::hooks::muzzle {

struct Settings {
    bool enabled = true;
    float right_m = -0.05f;
    float up_m = 0.12f;
    float forward_m = 0.85f;
    float world_scale = 1.0f;
    bool hero_1p_blaster = false;          // Active Hero 1P blaster: matches 3P hero reach envelope (no -6cm 1P hand_y_bias)
    bool suppress_non_blaster_hero = false;// Active lightsaber / Force-only Hero: pause muzzle override to preserve bone-attached VFX
};

// Weapon pose for the given aim, or false if the hand isn't tracked.
using PoseProvider = std::function<bool(float aim_yaw, float aim_pitch, math::FirstPersonWeaponDelta& out)>;

void start(const std::filesystem::path& report_path, PoseProvider provider);
void stop();      // Lock-free async stop safe under Windows OS Loader Lock (DLL_PROCESS_DETACH terminating)
void shutdown();  // Stops & joins worker thread and restores original FiringFunctionData (WM_CLOSE / FreeLibrary)
void set_settings(const Settings& s);
void on_aim_update(uintptr_t aimer, float aim_yaw, float aim_pitch, bool hand_aim);
void on_drawn(const math::FirstPersonWeaponDelta& delta, float world_scale = 1.0f);  // Rendered frame pose for gap telemetry
// Latest live 3D muzzle offset in tracking axes (game meters, relative to soldier eye) while Fire From Gun is active.
bool get_active_muzzle_offset(math::Vec3& out_offset_m);
std::string current_weapon();  // The game's asset name for the weapon in hand, empty if it can't be told
bool weapon_pending();         // True for a few seconds after a respawn, until the weapon is known
void on_tick(bool aim_live);   // Puts the game's own values back once hand aiming stops
void notify_level_unload();    // Clears per-level cached FiringFunctionData on level unload/load transitions

}  // namespace swbf2vr::hooks::muzzle
