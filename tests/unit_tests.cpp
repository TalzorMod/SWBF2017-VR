#include "common/config.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/firing_data.hpp"
#include "engine/frostbite.hpp"
#include "hooks/aim_hook.hpp"
#include "hooks/camera_hook.hpp"
#include "hooks/present_hook.hpp"
#include "hooks/stereo_sbs_hook.hpp"
#include "hooks/muzzle.hpp"
#include "hooks/xinput_hook.hpp"
#include "safety/offline_guard.hpp"
#include "xr/controller_actions.hpp"
#include "xr/vr_menu.hpp"
#include "xr/xr_session.hpp"

#include <d3dcompiler.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

bool near_f(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

void test_config_parsing() {
    const swbf2vr::config::Config defaults{};
    check(!defaults.research, "default research=false");
    check(near_f(defaults.vr_scale, 0.85f), "default vr_scale=0.85");
    check(defaults.vr_delay == 0, "default vr_delay=0");
    check(defaults.stereo_delay == 1, "default stereo_delay=1");
    check(!defaults.stereo_asym_fov, "default stereo_asym_fov=false");
    check(defaults.head_aim, "default head_aim=true");
    check(defaults.aim_mode == "hand", "default aim_mode=hand");
    check(near_f(defaults.hand_pitch_offset_deg, 0.0f), "default hand_pitch_offset_deg=0.0");
    check(near_f(defaults.vr_res_scale, 1.30f), "default vr_res_scale=1.30");
    check(near_f(defaults.vr_sharpen, 0.18f), "default vr_sharpen=0.18");
    check(defaults.mono_taa, "default mono_taa=true");
    check(near_f(defaults.sbs_res_scale, 1.00f), "default sbs_res_scale=1.00");
    check(defaults.sbs_native_rt, "default sbs_native_rt=true");
    check(defaults.vr_reticle, "default vr_reticle=true");
    check(near_f(defaults.reticle_scale, 0.62f), "default reticle_scale=0.62");
    check(near_f(defaults.reticle_depth_m, 12.0f), "default reticle_depth_m=12.0");
    check(!defaults.auto_first_person, "default auto_first_person=false");
    check(defaults.sbs_asym_fov, "default sbs_asym_fov=true");
    check(near_f(defaults.haptic_scale, 1.0f), "default haptic_scale=1.0");
    check(defaults.controller_shortcuts, "default controller_shortcuts=true");
    check(defaults.vr_hud, "default vr_hud=true");
    check(near_f(defaults.vr_hud_scale, 1.0f), "default vr_hud_scale=1.0");
    check(near_f(defaults.vr_hud_depth_m, 2.2f), "default vr_hud_depth_m=2.2");
    check(defaults.vr_hud_mask_center, "default vr_hud_mask_center=true");
    check(defaults.vr_weapon_6dof, "default vr_weapon_6dof=true");
    check(near_f(defaults.vr_weapon_y_offset, -0.12f), "default vr_weapon_y_offset=-0.12");
    check(defaults.sbs_aa_mode == "taa", "default sbs_aa_mode=taa");
    check(defaults.vr_hbao, "default vr_hbao=true");
    check(defaults.vr_local_reflections, "default vr_local_reflections=true");
    check(defaults.vr_shadow_culling, "default vr_shadow_culling=true");
    check(defaults.vr_resample_mode == "lanczos", "default vr_resample_mode=lanczos");
    check(near_f(defaults.vr_taa_sharpness, 1.0f), "default vr_taa_sharpness=1.0");
    check(near_f(defaults.vr_lod_scale, 1.75f), "default vr_lod_scale=1.75");
    check(near_f(defaults.vr_mip_bias, -0.60f), "default vr_mip_bias=-0.60");
    check(defaults.vr_anisotropy == 16, "default vr_anisotropy=16");
    check(defaults.dump_dir == "dumps", "default dump_dir=dumps");

    swbf2vr::config::Config cfg{};
    const char* sample = R"(
# comment
[general]
enabled = 0
theater = true
research = off
virtual_gamepad = 1

[theater]
theater_width_m = 3.5 # inline comment
theater_distance_m = 2.75
theater_height_m = 0.25

[vr]
vr_scale = 0.90
vr_delay = 1
stereo_delay = 2
stereo_asym_fov = 1
head_aim = 0
aim_mode = hand
hand_pitch_offset_deg = -7.5
vr_res_scale = 1.75
vr_sharpen = 0.35
mono_taa = 0
sbs_res_scale = 1.25
sbs_native_rt = 0
sbs_aa_mode = taa
vr_hbao = 0
vr_local_reflections = 0
vr_shadow_culling = 0
vr_resample_mode = bicubic_sharp
vr_taa_sharpness = 1.35
vr_lod_scale = 2.0
vr_mip_bias = -0.50
vr_anisotropy = 8
vr_reticle = 0
reticle_scale = 0.50
reticle_depth_m = 20.0
auto_first_person = 1
sbs_asym_fov = 0
haptic_scale = 0.65
controller_shortcuts = 0
vr_hud = 0
vr_hud_scale = 1.25
vr_hud_depth_m = 3.0
vr_hud_mask_center = 0
vr_weapon_6dof = 0
vr_weapon_y_offset = -0.18

[paths]
dump_dir = D:\CustomDumps
)";
    swbf2vr::config::parse_ini(sample, cfg);
    check(!cfg.enabled, "config enabled=0");
    check(cfg.theater, "config theater=true");
    check(!cfg.research, "config research=off");
    check(cfg.virtual_gamepad, "config virtual_gamepad=1");
    check(near_f(cfg.theater_width_m, 3.5f), "config theater_width_m=3.5");
    check(near_f(cfg.theater_distance_m, 2.75f), "config theater_distance_m=2.75");
    check(near_f(cfg.theater_height_m, 0.25f), "config theater_height_m=0.25");
    check(near_f(cfg.vr_scale, 0.90f), "config vr_scale=0.90");
    check(cfg.vr_delay == 1, "config vr_delay=1");
    check(cfg.stereo_delay == 2, "config stereo_delay=2");
    check(cfg.stereo_asym_fov, "config stereo_asym_fov=1");
    check(cfg.head_aim, "config aim_mode=hand enables head_aim");
    check(cfg.aim_mode == "hand", "config aim_mode=hand");
    check(near_f(cfg.hand_pitch_offset_deg, -7.5f), "config hand_pitch_offset_deg=-7.5");
    check(near_f(cfg.vr_res_scale, 1.75f), "config vr_res_scale=1.75");
    check(near_f(cfg.vr_sharpen, 0.35f), "config vr_sharpen=0.35");
    check(!cfg.mono_taa, "config mono_taa=0");
    check(near_f(cfg.sbs_res_scale, 1.25f), "config sbs_res_scale=1.25");
    check(!cfg.sbs_native_rt, "config sbs_native_rt=0");
    check(cfg.sbs_aa_mode == "taa", "config sbs_aa_mode=taa");
    check(!cfg.vr_hbao, "config vr_hbao=0");
    check(!cfg.vr_local_reflections, "config vr_local_reflections=0");
    check(!cfg.vr_shadow_culling, "config vr_shadow_culling=0");
    check(cfg.vr_resample_mode == "bicubic_sharp", "config vr_resample_mode=bicubic_sharp");
    check(near_f(cfg.vr_taa_sharpness, 1.35f), "config vr_taa_sharpness=1.35");
    check(near_f(cfg.vr_lod_scale, 2.0f), "config vr_lod_scale=2.0");
    check(near_f(cfg.vr_mip_bias, -0.50f), "config vr_mip_bias=-0.50");
    check(cfg.vr_anisotropy == 8, "config vr_anisotropy=8");
    check(!cfg.vr_reticle, "config vr_reticle=0");
    check(near_f(cfg.reticle_scale, 0.50f), "config reticle_scale=0.50");
    check(near_f(cfg.reticle_depth_m, 20.0f), "config reticle_depth_m=20.0");
    check(cfg.auto_first_person, "config auto_first_person=1");
    check(!cfg.sbs_asym_fov, "config sbs_asym_fov=0");
    check(near_f(cfg.haptic_scale, 0.65f), "config haptic_scale=0.65");
    check(!cfg.controller_shortcuts, "config controller_shortcuts=0");
    check(!cfg.vr_hud, "config vr_hud=0");
    check(near_f(cfg.vr_hud_scale, 1.25f), "config vr_hud_scale=1.25");
    check(near_f(cfg.vr_hud_depth_m, 3.0f), "config vr_hud_depth_m=3.0");
    check(!cfg.vr_hud_mask_center, "config vr_hud_mask_center=0");
    check(!cfg.vr_weapon_6dof, "config vr_weapon_6dof=0");
    check(near_f(cfg.vr_weapon_y_offset, -0.18f), "config vr_weapon_y_offset=-0.18");
    check(cfg.dump_dir == R"(D:\CustomDumps)", "config dump_dir");

    // Key-order invariance: head_aim = 1 after aim_mode = hand must not clobber hand mode.
    swbf2vr::config::Config cfg_rev{};
    swbf2vr::config::parse_ini("aim_mode = hand\nhead_aim = 1\n", cfg_rev);
    check(cfg_rev.head_aim && cfg_rev.aim_mode == "hand",
          "config head_aim=1 after aim_mode=hand preserves hand");
    swbf2vr::config::parse_ini("head_aim = 0\n", cfg_rev);
    check(!cfg_rev.head_aim && cfg_rev.aim_mode == "off",
          "config head_aim=0 disables aim_mode");
    swbf2vr::config::parse_ini("head_aim = 1\n", cfg_rev);
    check(cfg_rev.head_aim && cfg_rev.aim_mode == "head",
          "config head_aim=1 re-enables head from off");
}

void test_aob_scanner_and_rip_rel32() {
    const std::vector<uint8_t> buf = {
        0x48, 0x89, 0x5C, 0x24, 0x08,
        0x48, 0x8B, 0x05, 0x12, 0x34, 0x56, 0x00,
        0x48, 0x85, 0xC0, 0x74, 0x10,
        0x48, 0x8B, 0x05, 0xAA, 0xBB, 0xCC, 0x00,
        0x48, 0x85, 0xC0, 0x74, 0x20
    };
    const auto hit1 = swbf2vr::mem::aob_scan(buf.data(), buf.size(), "48 8B 05 ?? ?? ?? ?? 48 85 C0");
    check(hit1.has_value() && *hit1 == 5, "aob_scan wildcard match at offset 5");

    const auto all_hits = swbf2vr::mem::aob_scan_all(buf.data(), buf.size(), "48 8B 05 ?? ?? ?? ?? 48 85 C0", 8);
    check(all_hits.size() == 2 && all_hits[0] == 5 && all_hits[1] == 17,
          "aob_scan_all returns both matches at offsets 5 and 17");

    const auto capped = swbf2vr::mem::aob_scan_all(buf.data(), buf.size(), "48 8B 05 ?? ?? ?? ?? 48 85 C0", 1);
    check(capped.size() == 1 && capped[0] == 5, "aob_scan_all respects max_hits=1");

    const auto hit2 = swbf2vr::mem::aob_scan(buf.data(), buf.size(), "48 89 5C ? 08");
    check(hit2.has_value() && *hit2 == 0, "aob_scan single ? match at offset 0");

    const auto miss = swbf2vr::mem::aob_scan(buf.data(), buf.size(), "CC CC CC CC");
    check(!miss.has_value(), "aob_scan miss");

    const auto bad = swbf2vr::mem::aob_scan(buf.data(), buf.size(), "48 8Z");
    check(!bad.has_value(), "aob_scan invalid hex rejected");

    // RIP-relative 32-bit displacement resolution (positive and negative disp32)
    uint8_t instr_pos[7] = {0x48, 0x8B, 0x05, 0x00, 0x00, 0x00, 0x00};
    const int32_t disp_pos = 0x123456;
    std::memcpy(instr_pos + 3, &disp_pos, sizeof(disp_pos));
    const uintptr_t addr_pos = reinterpret_cast<uintptr_t>(instr_pos);
    const auto tgt_pos = swbf2vr::mem::resolve_rip_rel32(addr_pos, 3, 7);
    check(tgt_pos.has_value() && *tgt_pos == addr_pos + 7 + static_cast<uintptr_t>(disp_pos),
          "resolve_rip_rel32 positive displacement");

    uint8_t instr_neg[7] = {0x48, 0x8D, 0x0D, 0x00, 0x00, 0x00, 0x00};
    const int32_t disp_neg = -0x2000;
    std::memcpy(instr_neg + 3, &disp_neg, sizeof(disp_neg));
    const uintptr_t addr_neg = reinterpret_cast<uintptr_t>(instr_neg);
    const auto tgt_neg = swbf2vr::mem::resolve_rip_rel32(addr_neg, 3, 7);
    check(tgt_neg.has_value() &&
              *tgt_neg == static_cast<uintptr_t>(static_cast<intptr_t>(addr_neg + 7) + disp_neg),
          "resolve_rip_rel32 negative displacement");
}

void test_safety_online_flags() {
    check(!swbf2vr::safety::has_blocked_online_flag(
              R"("C:\Games\STAR WARS Battlefront II\starwarsbattlefrontii.exe" -novid -windowed)"),
          "offline flags allowed");
    check(swbf2vr::safety::has_blocked_online_flag("starwarsbattlefrontii.exe -online"),
          "-online flag blocked");
    check(swbf2vr::safety::has_blocked_online_flag("starwarsbattlefrontii.exe -MP"),
          "-MP flag blocked case-insensitively");
    check(swbf2vr::safety::has_blocked_online_flag("starwarsbattlefrontii.exe +connect 127.0.0.1"),
          "+connect flag blocked");
    check(swbf2vr::safety::has_blocked_online_flag("starwarsbattlefrontii.exe -multiplayer"),
          "-multiplayer flag blocked");
    check(swbf2vr::safety::has_blocked_online_flag("starwarsbattlefrontii.exe -server"),
          "-server flag blocked");
}

void test_vr_math() {
    const float yaw = 1.5707963f;  // +90 deg
    const swbf2vr::math::Quat q = swbf2vr::math::quat_from_yaw_rad(yaw);
    const float extracted = swbf2vr::math::extract_yaw_rad(q);
    check(near_f(extracted, yaw, 1e-3f), "extract_yaw_rad matches quat_from_yaw_rad");

    swbf2vr::math::Vec3 qpos{};
    swbf2vr::math::Quat qori{};
    swbf2vr::math::compute_theater_quad_pose({1.0f, 1.5f, 2.0f}, 0.0f, 2.5f, 0.25f, qpos, qori);
    check(near_f(qpos.x, 1.0f) && near_f(qpos.y, 1.75f) && near_f(qpos.z, -0.5f),
          "compute_theater_quad_pose forward -Z at yaw=0");
    check(near_f(qori.w, 1.0f), "compute_theater_quad_pose identity orientation at yaw=0");

    // Verify pitch +30 deg rotates (0,0,-1) to (0, +0.5, -0.866)
    const swbf2vr::math::Quat q_p30 = swbf2vr::math::quat_from_pitch_rad(0.52359877f);
    const swbf2vr::math::Vec3 fwd_p30 = swbf2vr::math::rotate_vec3(q_p30, {0.0f, 0.0f, -1.0f});
    check(near_f(fwd_p30.x, 0.0f, 1e-4f) &&
          near_f(fwd_p30.y, 0.5f, 1e-4f) &&
          near_f(fwd_p30.z, -0.8660254f, 1e-4f),
          "quat_from_pitch_rad(+30deg) looks up");

    // Multi-axis Euler Y-X-Z round-trip
    const float test_y = 0.72f;
    const float test_p = -0.38f;
    const float test_r = 0.21f;
    const swbf2vr::math::Quat q_yxz = swbf2vr::math::mul(
        swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(test_y),
                           swbf2vr::math::quat_from_pitch_rad(test_p)),
        swbf2vr::math::quat_from_roll_rad(test_r));
    float out_y = 0.0f, out_p = 0.0f, out_r = 0.0f;
    swbf2vr::math::extract_euler_yxz(q_yxz, out_y, out_p, out_r);
    check(near_f(out_y, test_y, 1e-4f) &&
          near_f(out_p, test_p, 1e-4f) &&
          near_f(out_r, test_r, 1e-4f),
          "extract_euler_yxz round-trip");

    // Angle wrap helpers
    constexpr float kPi = 3.14159265359f;
    check(near_f(swbf2vr::math::wrap_angle_pi(-3.0f * kPi + 0.2f), -kPi + 0.2f, 1e-4f),
          "wrap_angle_pi negative wrap");
    check(near_f(swbf2vr::math::wrap_angle_pi(2.5f * kPi), 0.5f * kPi, 1e-4f),
          "wrap_angle_pi positive wrap");
    check(near_f(swbf2vr::math::wrap_angle_2pi(-0.1f), 2.0f * kPi - 0.1f, 1e-4f),
          "wrap_angle_2pi negative wrap");
    check(near_f(swbf2vr::math::wrap_angle_2pi(2.5f * kPi), 0.5f * kPi, 1e-4f),
          "wrap_angle_2pi positive wrap");
}

void test_controller_xinput_map() {
    swbf2vr::xr::ControllerState st{};
    st.active = true;
    st.a = true;
    st.x = true;
    st.left_grip = 1.0f;
    st.right_trigger = 0.5f;
    st.move_x = -1.0f;
    st.move_y = 1.0f;

    const XINPUT_GAMEPAD gp = swbf2vr::xr::map_to_xinput(st);
    check((gp.wButtons & XINPUT_GAMEPAD_A) != 0, "map_to_xinput A");
    check((gp.wButtons & XINPUT_GAMEPAD_X) != 0, "map_to_xinput X");
    check((gp.wButtons & XINPUT_GAMEPAD_LEFT_SHOULDER) != 0, "map_to_xinput LB from grip");
    check((gp.wButtons & XINPUT_GAMEPAD_B) == 0, "map_to_xinput B unset");
    check(gp.bRightTrigger >= 127 && gp.bRightTrigger <= 128, "map_to_xinput RT half");
    check(gp.sThumbLX == -32767 && gp.sThumbLY == 32767, "map_to_xinput left stick");
}

void test_logger() {
    const std::filesystem::path p = std::filesystem::temp_directory_path() / "swbf2vr_unit_test_log.txt";
    std::error_code ec;
    std::filesystem::remove(p, ec);

    swbf2vr::log::init(p);
    swbf2vr::log::write("logger probe %d", 42);
    swbf2vr::log::shutdown();

    check(std::filesystem::exists(p, ec), "logger created file");
    std::ifstream ifs(p, std::ios::binary);
    std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    ifs.close();
    std::filesystem::remove(p, ec);
    check(content.find("logger probe 42") != std::string::npos, "logger wrote formatted message");
}

void test_orthonormal_matrix() {
    const float id[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        10.0f, 20.0f, 30.0f, 1.0f,
    };
    check(swbf2vr::engine::is_orthonormal_transform4x4(id), "identity+translation is orthonormal");

    const float bad[16] = {
        2.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    };
    check(!swbf2vr::engine::is_orthonormal_transform4x4(bad), "scaled matrix rejected");

    const float fb_linear[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        10.0f, 20.0f, 30.0f, 0.0f,
    };
    check(swbf2vr::engine::is_orthonormal_transform4x4(fb_linear), "Frostbite LinearTransform (w=0) is orthonormal");

    // 3rd-person Frostbite LinearTransform carries arbitrary/non-zero/NaN SIMD .w padding lanes
    // (m[3], m[7], m[11], m[15]) that MUST be ignored when validating the 3x3 basis + translation.
    const float fb_3p_noisy_w[16] = {
        1.0f, 0.0f, 0.0f, 0.5f,
        0.0f, 1.0f, 0.0f, -123.45f,
        0.0f, 0.0f, 1.0f, std::numeric_limits<float>::quiet_NaN(),
        10.0f, 20.0f, 30.0f, 42.0f,
    };
    check(swbf2vr::engine::is_orthonormal_transform4x4(fb_3p_noisy_w),
          "Frostbite 3P LinearTransform with noisy/NaN .w padding lanes accepted");
    check(swbf2vr::engine::transforms_nearly_equal(fb_linear, fb_3p_noisy_w, 1e-5f),
          "transforms_nearly_equal ignores SIMD .w padding lanes");

    const float bad_sheared[16] = {
        1.0f, 0.5f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    };
    check(!swbf2vr::engine::is_orthonormal_transform4x4(bad_sheared), "sheared non-orthogonal 3x3 rejected");

    const float bad_nan_pos[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        std::numeric_limits<float>::quiet_NaN(), 20.0f, 30.0f, 1.0f,
    };
    check(!swbf2vr::engine::is_orthonormal_transform4x4(bad_nan_pos), "NaN in active translation lane rejected");
}

void test_stereo_math() {
    const float game_tf[16] = {
        0.0f, 0.0f, -1.0f, 0.0f,
        0.0f, 1.0f,  0.0f, 0.0f,
        1.0f, 0.0f,  0.0f, 0.0f,
        10.0f, 20.0f, 30.0f, 0.0f,
    };
    float out_id[16]{};
    swbf2vr::math::compose_vr_camera_transform(
        game_tf, {0.5f, 0.1f, -0.2f}, {0.0f, 0.0f, 0.0f, 1.0f}, 2.0f, out_id);
    check(near_f(out_id[0], 0.0f) && near_f(out_id[2], -1.0f), "compose identity preserves Right_g");
    check(near_f(out_id[12], 10.0f - 0.4f), "compose translated X via Back_g");
    check(near_f(out_id[13], 20.0f + 0.2f), "compose translated Y via Up_g");
    check(near_f(out_id[14], 30.0f - 1.0f), "compose translated Z via Right_g");
    check(near_f(out_id[15], 0.0f), "compose preserves Frostbite w=0");

    const swbf2vr::math::Quat yaw90 = swbf2vr::math::quat_from_yaw_rad(1.5707963f);
    float out_rot[16]{};
    swbf2vr::math::compose_vr_camera_transform(
        game_tf, {0.0f, 0.0f, 0.0f}, yaw90, 1.0f, out_rot);
    check(swbf2vr::engine::is_orthonormal_transform4x4(out_rot), "compose rotated basis remains orthonormal");

    constexpr float kDegToRad = 0.0174532925f;
    swbf2vr::math::Mat4 p{}, p_inv{};
    swbf2vr::math::build_frostbite_asym_projection(
        -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad,
        5.0e-6f, 0.1f, p, p_inv);
    const swbf2vr::math::Mat4 prod = swbf2vr::math::mat4_mul(p, p_inv);
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            const float expected = (r == c) ? 1.0f : 0.0f;
            check(near_f(prod.m[r * 4 + c], expected, 1e-4f), "P * P_inv == I");
        }
    }

    const swbf2vr::math::Mat4 pt = swbf2vr::math::mat4_transpose(p);
    check(near_f(pt.m[3 * 4 + 2], p.m[2 * 4 + 3]), "mat4_transpose swaps (2,3) and (3,2)");

    const auto pp_asym = swbf2vr::math::compute_frostbite_proj_params(
        -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad);
    const float sy_nat = 1.0f / std::tan(pp_asym.fov_y_rad * 0.5f);
    const float sx_nat = sy_nat / pp_asym.aspect;
    check(near_f(sy_nat, p.m[5], 1e-4f), "native fovY matches proj sy");
    check(near_f(sx_nat, p.m[0], 1e-4f), "native aspect matches proj sx");
    check(near_f(1.0f / std::tan(pp_asym.fov_x_rad * 0.5f), p.m[0], 1e-4f), "native fovX matches proj sx");
    check(near_f(2.0f * pp_asym.off_x, p.m[8], 1e-4f), "native off_x matches proj ox");
    check(near_f(2.0f * pp_asym.off_y, p.m[9], 1e-4f), "native off_y matches proj oy");

    const auto pp_sym = swbf2vr::math::compute_frostbite_proj_params(
        -60.0f * kDegToRad, 60.0f * kDegToRad, 50.0f * kDegToRad, -50.0f * kDegToRad);
    swbf2vr::math::Mat4 ps{}, ps_inv{};
    swbf2vr::math::build_frostbite_asym_projection(
        -60.0f * kDegToRad, 60.0f * kDegToRad, 50.0f * kDegToRad, -50.0f * kDegToRad,
        0.0f, 0.1f, ps, ps_inv);
    check(near_f(pp_sym.off_x, 0.0f, 1e-5f), "symmetric FOV has off_x=0");
    check(near_f(pp_sym.off_y, 0.0f, 1e-5f), "symmetric FOV has off_y=0");
    check(near_f(1.0f / std::tan(pp_sym.fov_y_rad * 0.5f), ps.m[5], 1e-4f), "symmetric fovY matches proj sy");

    // Asymmetric stereo reticle alignment across eyes
    const auto pp_l = swbf2vr::math::compute_frostbite_proj_params(
        -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad);
    const auto pp_r = swbf2vr::math::compute_frostbite_proj_params(
        -45.0f * kDegToRad, 60.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad);
    const float ret_u_l = 0.5f - pp_l.off_x;
    const float ret_v_l = 0.5f + pp_l.off_y;
    const float ret_u_r = 0.5f - pp_r.off_x;
    const float ret_v_r = 0.5f + pp_r.off_y;
    check(near_f(ret_u_l + ret_u_r, 1.0f, 1e-4f), "asymmetric reticle U mirrors across eyes");
    check(near_f(ret_v_l, ret_v_r, 1e-4f), "asymmetric reticle V matches across eyes");

    // Pitched +45 deg upright camera keeps zero roll on head yaw
    const float c45 = std::cos(45.0f * kDegToRad);
    const float s45 = std::sin(45.0f * kDegToRad);
    const float pitched_tf[16] = {
        1.0f,  0.0f, 0.0f, 0.0f,
        0.0f,   c45,  s45, 0.0f,
        0.0f,  -s45,  c45, 0.0f,
        10.0f, 20.0f, 30.0f, 0.0f,
    };
    const swbf2vr::math::Quat yaw15 = swbf2vr::math::quat_from_yaw_rad(15.0f * kDegToRad);
    float out_pitched[16]{};
    swbf2vr::math::compose_vr_camera_transform(
        pitched_tf, {0.032f, 0.0f, 0.2f}, yaw15, 1.0f, out_pitched);
    check(std::fabs(out_pitched[1]) < 1e-4f, "pitched upright camera keeps zero roll on head yaw");
    check(near_f(out_pitched[13], 20.0f, 1e-4f), "pitched upright camera keeps leveled IPD/room height");

    // 3D-to-eye UV projection
    float uv_inf_u = 0.0f, uv_inf_v = 0.0f;
    const swbf2vr::math::Quat q_id{0.0f, 0.0f, 0.0f, 1.0f};
    check(swbf2vr::math::project_world_point_to_eye_uv(
              {0.0f, 0.0f, -10000.0f}, {0.0f, 0.0f, 0.0f}, q_id,
              -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad,
              uv_inf_u, uv_inf_v) &&
              near_f(uv_inf_u, ret_u_l, 1e-4f) && near_f(uv_inf_v, ret_v_l, 1e-4f),
          "project_world_point_to_eye_uv at infinity matches asymmetric optical axis");

    float uv_12l_u = 0.0f, uv_12l_v = 0.0f;
    float uv_12r_u = 0.0f, uv_12r_v = 0.0f;
    check(swbf2vr::math::project_world_point_to_eye_uv(
              {0.0f, 0.0f, -12.0f}, {-0.032f, 0.0f, 0.0f}, q_id,
              -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad,
              uv_12l_u, uv_12l_v) &&
              swbf2vr::math::project_world_point_to_eye_uv(
                  {0.0f, 0.0f, -12.0f}, {0.032f, 0.0f, 0.0f}, q_id,
                  -45.0f * kDegToRad, 60.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad,
                  uv_12r_u, uv_12r_v) &&
              (uv_12l_u > ret_u_l) && (uv_12r_u < ret_u_r) && near_f(uv_12l_v, uv_12r_v, 1e-4f),
          "12m target shows inward stereo convergence disparity");

    float uv_back_u = 0.0f, uv_back_v = 0.0f;
    check(!swbf2vr::math::project_world_point_to_eye_uv(
              {0.0f, 0.0f, 2.0f}, {0.0f, 0.0f, 0.0f}, q_id,
              -60.0f * kDegToRad, 45.0f * kDegToRad, 45.0f * kDegToRad, -50.0f * kDegToRad,
              uv_back_u, uv_back_v),
          "behind-camera point rejected");
}

void test_swbf2017_engine_offsets() {
    using namespace swbf2vr::engine::offsets;
    // Verified SWBF2 (2017) Frostbite 3 RenderView (0x4F0) & WorldViewDesc (0x2E10) invariants
    static_assert(kRenderViewSize == 0x04F0, "SWBF2017 RenderView size");
    static_assert(kRvTransform == 0x0000, "SWBF2017 RenderView::transform");
    static_assert(kRvViewportOffset == 0x0040, "SWBF2017 RenderView::viewportOffset");
    static_assert(kRvFovY == 0x00B0, "SWBF2017 RenderView::fovY");
    static_assert(kRvNearPlane == 0x00C8, "SWBF2017 RenderView::nearPlane");
    static_assert(kRvFarPlane == 0x00CC, "SWBF2017 RenderView::farPlane");
    static_assert(kRvAspect == 0x00D0, "SWBF2017 RenderView::aspect");
    static_assert(kRvReversedZ == 0x00EA, "SWBF2017 RenderView::reversedZ");
    static_assert(kRvInfiniteFarPlane == 0x00EC, "SWBF2017 RenderView::infiniteFarPlane");
    static_assert(kRvUseCustomProj == 0x00ED, "SWBF2017 RenderView::useCustomProj");
    static_assert(kRvFrustum == 0x0100, "SWBF2017 RenderView::frustum");
    static_assert(kRvProjectionMatrix == 0x0330, "SWBF2017 RenderView::projMatrix");

    static_assert(kWrmViewsBegin == 0xAA80, "SWBF2017 WRM::m_views.begin");
    static_assert(kWorldViewDescSize == 0x2E10, "SWBF2017 WorldViewDesc size");
    static_assert(kWvdMainView == 0x0060, "SWBF2017 WVD::mainView");
    static_assert(kWvdCullView - kWvdMainView == kRenderViewSize, "WVD CullView stride");
    static_assert(kWvdPrevView - kWvdCullView == kRenderViewSize, "WVD PrevView stride");
    static_assert(kWvdShadowCullView - kWvdPrevView == kRenderViewSize, "WVD ShadowCullView stride");
    static_assert(kWvdForegroundView - kWvdShadowCullView == kRenderViewSize, "WVD ForegroundView stride");
    static_assert(kWvdResScaleTable == 0x0028 && kWvdOutputColor == 0x0030 &&
                      kWvdOutputColorTex == 0x0038 && kWvdEnableResScale == 0x0040 &&
                      kWvdViewportRect == 0x0048,
                  "SWBF2017 WVD output targets & viewport");
    static_assert(kWvdForegroundEnable == 0x2D01, "SWBF2017 WVD foregroundEnable");
    static_assert(kWvdFirstPersonTransform == 0x2D10, "SWBF2017 WVD firstPersonTransform");
    static_assert(kWvdPrevFirstPersonTransform == 0x2D50, "SWBF2017 WVD prevFirstPersonTransform");
    static_assert(kWvdCustomFirstPersonFov == 0x2D90, "SWBF2017 WVD customFirstPersonFov");

    static_assert(kDx11TextureD3D11ResourceOffset == 0x00F8, "SWBF2017 Dx11Texture -> ID3D11Texture2D*");
    static_assert(kDx11RtvD3D11Rtv0Offset == 0x0018, "SWBF2017 Dx11RTV -> ID3D11RenderTargetView*[0]");
    static_assert(kDx11RtvWidthOffset == 0x0070 && kDx11RtvHeightOffset == 0x0074, "SWBF2017 Dx11RTV size");

    static_assert(kFrustumCornersOffset == 0x0060, "Frustum corners offset");
    static_assert(kPhysSkyCbRayTL == 0x03E8 && kPhysSkyCbRayTR == 0x03F8 &&
                      kPhysSkyCbRayBL == 0x0408 && kPhysSkyCbRayBR == 0x0418,
                  "SWBF2017 PhysicalSky CB rays");
    static_assert(kAerialPerspShaderHash == 0xF7360720u, "AerialPersp shader hash");
    static_assert(kRenderCtxVtblSetComputeShader == 0x0348, "SWBF2017 RenderContext::setComputeShader");
    static_assert(kRenderCtxVtblDrawImmediateQuad == 0x01D0, "SWBF2017 RenderContext::drawImmediateQuad");
    static_assert(kAimAssistYaw == 0x0068 && kAimAssistPitch == 0x006C, "SWBF2017 AimAssist yaw/pitch");
    static_assert(kWvdName == 0x0008, "SWBF2017 WVD name offset == 0x0008");
    static_assert(kWvdShadowCullView == 0x0F30, "SWBF2017 WVD shadowCullView == 0x0F30");
    static_assert(kPostProcessViewIndex == 0x0018, "SWBF2017 PostProcessView viewIdx == 0x0018");

    check(kWvdForegroundView == 0x1420, "SWBF2017 WVD foregroundView == 0x1420");
    check(kWvdFirstPersonTransform == 0x2D10, "SWBF2017 WVD firstPersonTransform == 0x2D10");
}

void test_projective_sky_rays() {
    constexpr float kDegToRad = 0.017453292519943295f;
    constexpr float kRadToDeg = 57.29577951308232f;
    constexpr float kNear = 0.1f;
    constexpr float kFar = 1000.0f;

    auto build_corners = [&](float l_deg, float r_deg, float u_deg, float d_deg) {
        const float tl = std::tan(l_deg * kDegToRad);
        const float tr = std::tan(r_deg * kDegToRad);
        const float tu = std::tan(u_deg * kDegToRad);
        const float td = std::tan(d_deg * kDegToRad);
        std::array<float, 32> c{};
        auto set_corner = [&](int idx, float x, float y, float z) {
            c[idx * 4 + 0] = x;
            c[idx * 4 + 1] = y;
            c[idx * 4 + 2] = z;
            c[idx * 4 + 3] = 0.0f;
        };
        set_corner(0, tl * kNear, td * kNear, -kNear);
        set_corner(1, tl * kFar,  td * kFar,  -kFar);
        set_corner(2, tl * kNear, tu * kNear, -kNear);
        set_corner(3, tl * kFar,  tu * kFar,  -kFar);
        set_corner(4, tr * kNear, td * kNear, -kNear);
        set_corner(5, tr * kFar,  td * kFar,  -kFar);
        set_corner(6, tr * kNear, tu * kNear, -kNear);
        set_corner(7, tr * kFar,  tu * kFar,  -kFar);
        return c;
    };

    auto vec_len = [](const swbf2vr::math::Vec3& v) -> float {
        return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    };
    auto norm3 = [&](const swbf2vr::math::Vec3& v) -> swbf2vr::math::Vec3 {
        const float n = vec_len(v);
        return {v.x / n, v.y / n, v.z / n};
    };

    // Symmetric frustum
    {
        const auto c_sym = build_corners(-60.0f, 60.0f, 50.0f, -50.0f);
        swbf2vr::math::Vec3 bl{}, br{}, tr{}, tl{};
        float ratio = 0.0f;
        check(swbf2vr::math::compute_projective_frustum_corner_rays(c_sym.data(), bl, br, tr, tl, &ratio),
              "symmetric projective sky rays succeed");
        check(near_f(ratio, 1.0f, 1e-4f), "symmetric frustum ratio == 1.0");
    }

    // Asymmetric frustums
    const auto c_l = build_corners(-60.0f, 45.0f, 45.0f, -50.0f);
    const auto c_r = build_corners(-45.0f, 60.0f, 45.0f, -50.0f);
    swbf2vr::math::Vec3 l_bl{}, l_br{}, l_tr{}, l_tl{};
    swbf2vr::math::Vec3 r_bl{}, r_br{}, r_tr{}, r_tl{};
    float ratio_l = 0.0f, ratio_r = 0.0f;
    check(swbf2vr::math::compute_projective_frustum_corner_rays(c_l.data(), l_bl, l_br, l_tr, l_tl, &ratio_l) &&
              swbf2vr::math::compute_projective_frustum_corner_rays(c_r.data(), r_bl, r_br, r_tr, r_tl, &ratio_r),
          "asymmetric projective sky rays succeed");
    check(ratio_l > 1.34f && ratio_r > 1.34f, "asymmetric corner length ratio > 1.34");

    auto interp_quad_angles = [&](float l_deg, float r_deg, float u_deg, float d_deg,
                                  const swbf2vr::math::Vec3& v0, const swbf2vr::math::Vec3& v1,
                                  const swbf2vr::math::Vec3& v2, const swbf2vr::math::Vec3& v3,
                                  float ax_deg, float ay_deg, float& out_sx_deg, float& out_sy_deg) {
        const float tl = std::tan(l_deg * kDegToRad);
        const float tr = std::tan(r_deg * kDegToRad);
        const float tu = std::tan(u_deg * kDegToRad);
        const float td = std::tan(d_deg * kDegToRad);
        const float u = (std::tan(ax_deg * kDegToRad) - tl) / (tr - tl);
        const float v = (std::tan(ay_deg * kDegToRad) - td) / (tu - td);
        swbf2vr::math::Vec3 ray{};
        if (u >= v) {
            const float w0 = 1.0f - u;
            const float w1 = u - v;
            const float w2 = v;
            ray = {w0 * v0.x + w1 * v1.x + w2 * v2.x,
                   w0 * v0.y + w1 * v1.y + w2 * v2.y,
                   w0 * v0.z + w1 * v1.z + w2 * v2.z};
        } else {
            const float w0 = 1.0f - v;
            const float w2 = u;
            const float w3 = v - u;
            ray = {w0 * v0.x + w2 * v2.x + w3 * v3.x,
                   w0 * v0.y + w2 * v2.y + w3 * v3.y,
                   w0 * v0.z + w2 * v2.z + w3 * v3.z};
        }
        out_sx_deg = std::atan2(-ray.x, ray.z) * kRadToDeg;
        out_sy_deg = std::atan2(-ray.y, ray.z) * kRadToDeg;
    };

    float max_mono_err_deg = 0.0f;
    float max_bino_disp_deg = 0.0f;
    for (float ay : {-20.0f, 0.0f, 20.0f}) {
        for (float ax : {-30.0f, -15.0f, 0.0f, 15.0f, 30.0f}) {
            float lsx = 0.0f, lsy = 0.0f, rsx = 0.0f, rsy = 0.0f;
            interp_quad_angles(-60.0f, 45.0f, 45.0f, -50.0f, l_bl, l_br, l_tr, l_tl, ax, ay, lsx, lsy);
            interp_quad_angles(-45.0f, 60.0f, 45.0f, -50.0f, r_bl, r_br, r_tr, r_tl, ax, ay, rsx, rsy);
            max_mono_err_deg = std::max(max_mono_err_deg,
                                        std::max(std::hypot(lsx - ax, lsy - ay), std::hypot(rsx - ax, rsy - ay)));
            max_bino_disp_deg = std::max(max_bino_disp_deg, std::hypot(lsx - rsx, lsy - rsy));
        }
    }
    check(max_mono_err_deg < 1e-3f, "projective sky rays eliminate monocular angular warp");
    check(max_bino_disp_deg < 1e-3f, "projective sky rays eliminate binocular sky disparity");

    // Control: per-corner normalized rays produce >15 deg H disparity
    {
        float lsx = 0.0f, lsy = 0.0f, rsx = 0.0f, rsy = 0.0f;
        interp_quad_angles(-60.0f, 45.0f, 45.0f, -50.0f,
                           norm3(l_bl), norm3(l_br), norm3(l_tr), norm3(l_tl),
                           0.0f, 0.0f, lsx, lsy);
        interp_quad_angles(-45.0f, 60.0f, 45.0f, -50.0f,
                           norm3(r_bl), norm3(r_br), norm3(r_tr), norm3(r_tl),
                           0.0f, 0.0f, rsx, rsy);
        check(std::fabs(lsx - rsx) > 15.0f && std::fabs(lsy - rsy) > 9.0f,
              "control: per-corner normalized rays exhibit large disparity");
    }

    // Verify 3-vertex fullscreen triangle extrapolation (v0=TL, v1=2*TR-TL, v2=2*BL-TL) used by ScreenQuadEyeVec
    {
        const swbf2vr::math::Vec3 v0 = l_tl;
        const swbf2vr::math::Vec3 v1{2.0f * l_tr.x - l_tl.x, 2.0f * l_tr.y - l_tl.y, 2.0f * l_tr.z - l_tl.z};
        const swbf2vr::math::Vec3 v2{2.0f * l_bl.x - l_tl.x, 2.0f * l_bl.y - l_tl.y, 2.0f * l_bl.z - l_tl.z};
        // At UV (0.5, 0.5) inside the [0,2]x[0,2] triangle -> barycentric weights (1 - u/2 - v/2, u/2, v/2) = (0.5, 0.25, 0.25)?
        // Wait: v0=(0,0), v1=(2,0), v2=(0,2) -> p(u,v) = v0 + (u/2)*(v1-v0) + (v/2)*(v2-v0) = (1-u-v)*TL + u*TR + v*BL
        // At (u=1, v=1) => TR + BL - TL == BR (since corners are affine in (tanX, tanY, 1)!)
        const swbf2vr::math::Vec3 br_rec{
            v0.x + 0.5f * (v1.x - v0.x) + 0.5f * (v2.x - v0.x),
            v0.y + 0.5f * (v1.y - v0.y) + 0.5f * (v2.y - v0.y),
            v0.z + 0.5f * (v1.z - v0.z) + 0.5f * (v2.z - v0.z),
        };
        check(near_f(br_rec.x, l_br.x, 1e-4f) &&
                  near_f(br_rec.y, l_br.y, 1e-4f) &&
                  near_f(br_rec.z, l_br.z, 1e-4f),
              "3-vertex fullscreen triangle exactly reconstructs BR projective corner ray");
    }
}

void test_safe_resolution_scale() {
    check(near_f(swbf2vr::engine::compute_safe_resolution_scale(1.75f, 3440, 1440), 1.75f, 1e-4f),
          "safe resScale keeps 1.75 at 3440x1440");
    check(near_f(swbf2vr::engine::compute_safe_resolution_scale(1.75f, 5160, 2160), 1.24f, 1e-4f),
          "safe resScale caps 5160x2160 DLDSR to 1.24");
    check(near_f(swbf2vr::engine::compute_safe_resolution_scale(1.75f, 6880, 2880), 1.00f, 1e-4f),
          "safe resScale caps 6880x2880 DSR to 1.00");
    check(near_f(swbf2vr::engine::compute_safe_resolution_scale(0.80f, 5160, 2160), 0.80f, 1e-4f),
          "safe resScale preserves sub-1.0 scale");
    check(near_f(swbf2vr::engine::compute_safe_resolution_scale(1.75f, 0, 0), 1.75f, 1e-4f),
          "safe resScale keeps requested scale when backbuffer unknown");
}

void test_camera_patch_ring_buffer() {
    auto make_tf = [](float yaw_rad, float pitch_rad, float px, float py, float pz) {
        const swbf2vr::math::Quat q = swbf2vr::math::normalize(
            swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(yaw_rad),
                               swbf2vr::math::quat_from_pitch_rad(pitch_rad)));
        const swbf2vr::math::Vec3 r = swbf2vr::math::rotate_vec3(q, {1.0f, 0.0f, 0.0f});
        const swbf2vr::math::Vec3 u = swbf2vr::math::rotate_vec3(q, {0.0f, 1.0f, 0.0f});
        const swbf2vr::math::Vec3 b = swbf2vr::math::rotate_vec3(q, {0.0f, 0.0f, 1.0f});
        return std::array<float, 16>{
            r.x, r.y, r.z, 0.0f,
            u.x, u.y, u.z, 0.0f,
            b.x, b.y, b.z, 0.0f,
            px,  py,  pz,  0.0f,
        };
    };

    swbf2vr::hooks::reset_camera_patch_history();

    const auto base0 = make_tf(0.20f, 0.05f, 10.0f, 2.0f, -5.0f);
    const auto base1 = make_tf(0.202f, 0.051f, 10.001f, 2.0f, -5.0f);
    const auto base2 = make_tf(0.35f, 0.08f, 10.12f, 2.0f, -5.08f);
    const swbf2vr::xr::HeadAimTracking aim0{true, 0.20f, 0.05f, false, false};
    const swbf2vr::xr::HeadAimTracking aim1{true, 0.202f, 0.051f, false, false};
    const swbf2vr::xr::HeadAimTracking aim2{true, 0.35f, 0.08f, true, true};

    float patch0[16]{}, patch1[16]{}, patch2[16]{};
    swbf2vr::math::compose_vr_camera_transform(base0.data(), {0.25f, 0.02f, -0.15f}, swbf2vr::math::quat_from_roll_rad(0.01f), 1.0f, patch0);
    swbf2vr::math::compose_vr_camera_transform(base1.data(), {0.251f, 0.02f, -0.15f}, swbf2vr::math::quat_from_roll_rad(0.011f), 1.0f, patch1);
    swbf2vr::math::compose_vr_camera_transform(base2.data(), {0.26f, 0.02f, -0.14f}, swbf2vr::math::quat_from_roll_rad(0.02f), 1.0f, patch2);

    swbf2vr::hooks::record_camera_patch(base0.data(), patch0, aim0, 1000);
    swbf2vr::hooks::record_camera_patch(base1.data(), patch1, aim1, 1011);
    swbf2vr::hooks::record_camera_patch(base2.data(), patch2, aim2, 1022);

    swbf2vr::hooks::CameraPatchMatch m0{};
    check(swbf2vr::hooks::match_camera_patch(patch0, m0, 1025), "ring buffer matches pipelined frame N");
    check(m0.age == 2, "ring buffer reports exact age=2 for frame N");
    check(near_f(m0.base_transform[12], base0[12], 1e-5f) && near_f(m0.base_transform[0], base0[0], 1e-5f),
          "ring buffer recovers exact base_N transform");
    check(m0.aim.live && !m0.aim.is_hand && near_f(m0.aim.applied_yaw, aim0.applied_yaw, 1e-6f),
          "ring buffer recovers exact aim_N snapshot");

    float patch1_noisy_w[16]{};
    std::memcpy(patch1_noisy_w, patch1, sizeof(patch1));
    patch1_noisy_w[3] = 0.77f;
    patch1_noisy_w[7] = -99.5f;
    patch1_noisy_w[11] = std::numeric_limits<float>::quiet_NaN();
    patch1_noisy_w[15] = 3.14f;
    swbf2vr::hooks::CameraPatchMatch m1{};
    check(swbf2vr::hooks::match_camera_patch(patch1_noisy_w, m1, 1026),
          "ring buffer matches frame N+1 despite noisy/NaN SIMD .w lanes");
    check(m1.age == 1 && near_f(m1.aim.applied_yaw, aim1.applied_yaw, 1e-6f),
          "ring buffer recovers exact frame N+1 despite tiny tremor");

    swbf2vr::hooks::CameraPatchMatch m_old{};
    check(!swbf2vr::hooks::match_camera_patch(patch2, m_old, 2000),
          "ring buffer rejects expired (>500ms) entries");

    const auto stats = swbf2vr::hooks::get_camera_match_stats();
    check(stats.hits == 2 && stats.aged_hits == 2 && stats.misses == 1,
          "camera match stats track hits, aged_hits, and misses");

    swbf2vr::hooks::reset_camera_patch_history();
    const auto cleared = swbf2vr::hooks::get_camera_match_stats();
    check(cleared.hits == 0 && cleared.aged_hits == 0 && cleared.misses == 0,
          "reset_camera_patch_history clears counters");
}

void test_sbs_aim_cancellation_and_reticle() {
    constexpr float kDegToRad = 0.017453292519943295f;
    const float aim_n_yaw = 0.25f;
    const float aim_n_pitch = 0.10f;
    const swbf2vr::math::Quat q_base_n = swbf2vr::math::normalize(
        swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(aim_n_yaw),
                           swbf2vr::math::quat_from_pitch_rad(aim_n_pitch)));
    const swbf2vr::math::Vec3 r0 = swbf2vr::math::rotate_vec3(q_base_n, {1.0f, 0.0f, 0.0f});
    const swbf2vr::math::Vec3 u0 = swbf2vr::math::rotate_vec3(q_base_n, {0.0f, 1.0f, 0.0f});
    const swbf2vr::math::Vec3 b0 = swbf2vr::math::rotate_vec3(q_base_n, {0.0f, 0.0f, 1.0f});
    const float base_n[16] = {
        r0.x, r0.y, r0.z, 0.0f,
        u0.x, u0.y, u0.z, 0.0f,
        b0.x, b0.y, b0.z, 0.0f,
        0.0f, 1.7f, 0.0f, 0.0f,
    };

    const float target_yaw = 0.28f;
    const float target_pitch = 0.12f;
    const float target_roll = 0.03f;
    const swbf2vr::math::Quat q_target = swbf2vr::math::normalize(
        swbf2vr::math::mul(swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(target_yaw),
                                              swbf2vr::math::quat_from_pitch_rad(target_pitch)),
                           swbf2vr::math::quat_from_roll_rad(target_roll)));
    const swbf2vr::math::Vec3 target_fwd = swbf2vr::math::rotate_vec3(q_target, {0.0f, 0.0f, -1.0f});

    const swbf2vr::math::Quat rel_matched = swbf2vr::math::normalize(
        swbf2vr::math::mul(swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(target_yaw - aim_n_yaw),
                                              swbf2vr::math::quat_from_pitch_rad(target_pitch - aim_n_pitch)),
                           swbf2vr::math::quat_from_roll_rad(target_roll)));
    float tf_matched[16]{};
    swbf2vr::math::compose_vr_camera_transform(base_n, {0.0f, 0.0f, 0.0f}, rel_matched, 1.0f, tf_matched);
    const swbf2vr::math::Vec3 fwd_matched{-tf_matched[8], -tf_matched[9], -tf_matched[10]};
    check(near_f(fwd_matched.x, target_fwd.x, 1e-4f) &&
              near_f(fwd_matched.y, target_fwd.y, 1e-4f) &&
              near_f(fwd_matched.z, target_fwd.z, 1e-4f),
          "matched aim_N cancellation produces exact target eye forward");

    const float sym_l = -60.0f * kDegToRad;
    const float sym_r = 60.0f * kDegToRad;
    const float sym_u = 50.0f * kDegToRad;
    const float sym_d = -50.0f * kDegToRad;

    const swbf2vr::math::Vec3 anchor{0.0f, 0.0f, 0.0f};
    const swbf2vr::math::Vec3 fwd_0{0.0f, 0.0f, -1.0f};
    const swbf2vr::math::Quat q_0{0.0f, 0.0f, 0.0f, 1.0f};
    const swbf2vr::math::Vec3 leaned_eye{-0.50f, 0.15f, -4.0f};
    const swbf2vr::math::Vec3 aim_pt = swbf2vr::math::compute_gun_reticle_world_point(
        anchor, leaned_eye, fwd_0, 12.0f, 1.0f);
    check(near_f(aim_pt.x, 0.0f, 1e-5f) && near_f(aim_pt.y, 0.0f, 1e-5f) &&
              near_f(aim_pt.z, -16.0f, 1e-5f),
          "6DOF reticle world point stays on anchor gun ray at 12m eye depth");

    float u_lean = 0.0f, v_lean = 0.0f;
    check(swbf2vr::math::project_world_point_to_eye_uv(
              aim_pt, leaned_eye, q_0, sym_l, sym_r, sym_u, sym_d, u_lean, v_lean) &&
              u_lean > 0.51f && v_lean > 0.505f,
          "6DOF leaned-left camera shifts reticle right/down onto true gun impact ray");
}

void test_controller_shortcuts() {
    swbf2vr::xr::ControllerShortcutProcessor proc;

    // Short Menu tap (< 450 ms) emits START pulse on release
    {
        swbf2vr::xr::ControllerState st{};
        st.active = true;
        st.menu = true;
        const auto r1 = proc.process(st, 1000, true);
        check(r1.action == swbf2vr::xr::ShortcutAction::None && !r1.emit_menu_start_pulse && !st.menu,
              "shortcut Menu press suppresses immediate START");

        st.menu = false;
        const auto r2 = proc.process(st, 1180, true);
        check(r2.action == swbf2vr::xr::ShortcutAction::None && r2.emit_menu_start_pulse,
              "shortcut Menu short release emits START pulse");
    }

    // Menu + X triggers ToggleAimMode without leaking X or START
    {
        swbf2vr::xr::ControllerState st{};
        st.active = true;
        st.menu = true;
        proc.process(st, 2000, true);

        st.menu = true;
        st.x = true;
        const auto r1 = proc.process(st, 2050, true);
        check(r1.action == swbf2vr::xr::ShortcutAction::ToggleAimMode && !st.menu && !st.x,
              "shortcut Menu+X triggers ToggleAimMode and suppresses X");

        st.menu = false;
        st.x = true;
        const auto r2 = proc.process(st, 2100, true);
        check(r2.action == swbf2vr::xr::ShortcutAction::None && !r2.emit_menu_start_pulse && !st.x,
              "shortcut Menu+X release does not leak X or START");

        st.x = false;
        proc.process(st, 2150, true);
        st.x = true;
        proc.process(st, 2200, true);
        check(st.x, "shortcut normal X passes through after chord release");
    }

    // Menu + A/Y/B/L3/R3
    {
        auto run_chord = [&](auto setter, uint64_t t0) {
            swbf2vr::xr::ControllerState st{};
            st.active = true;
            st.menu = true;
            proc.process(st, t0, true);
            st.menu = true;
            setter(st, true);
            const auto r = proc.process(st, t0 + 30, true);
            st.menu = false;
            setter(st, false);
            proc.process(st, t0 + 60, true);
            return r.action;
        };
        check(run_chord([](auto& s, bool v) { s.a = v; }, 3000) == swbf2vr::xr::ShortcutAction::Recenter,
              "shortcut Menu+A -> Recenter");
        check(run_chord([](auto& s, bool v) { s.y = v; }, 3200) == swbf2vr::xr::ShortcutAction::ToggleHud,
              "shortcut Menu+Y -> ToggleHud");
        check(run_chord([](auto& s, bool v) { s.b = v; }, 3400) == swbf2vr::xr::ShortcutAction::CycleVrMode,
              "shortcut Menu+B -> CycleVrMode");
        check(run_chord([](auto& s, bool v) { s.left_stick_click = v; }, 3600) == swbf2vr::xr::ShortcutAction::ToggleFirstPerson,
              "shortcut Menu+L3 -> ToggleFirstPerson");
        check(run_chord([](auto& s, bool v) { s.right_stick_click = v; }, 3800) == swbf2vr::xr::ShortcutAction::ToggleVrMenu,
              "shortcut Menu+R3 -> ToggleVrMenu");
    }

    // L3 + R3 simultaneous hold >= 350ms
    {
        swbf2vr::xr::ControllerState st{};
        st.active = true;
        st.left_stick_click = true;
        st.right_stick_click = true;
        const auto r0 = proc.process(st, 5000, true);
        check(r0.action == swbf2vr::xr::ShortcutAction::None && !st.left_stick_click && !st.right_stick_click,
              "shortcut L3+R3 hold starts cleanly with suppression");

        st.left_stick_click = true;
        st.right_stick_click = true;
        const auto r1 = proc.process(st, 5360, true);
        check(r1.action == swbf2vr::xr::ShortcutAction::Recenter && !st.left_stick_click && !st.right_stick_click,
              "shortcut L3+R3 fires Recenter after 350ms");

        st.left_stick_click = true;
        st.right_stick_click = true;
        const auto r2 = proc.process(st, 5500, true);
        check(r2.action == swbf2vr::xr::ShortcutAction::None,
              "shortcut L3+R3 does not repeat while held");
    }
}

void test_first_person_weapon_6dof_math() {
    constexpr float kDegToRad = 0.017453292519943295f;
    const float aim_yaw = 30.0f * kDegToRad;
    const float aim_pitch = 20.0f * kDegToRad;
    const swbf2vr::math::Quat q_base = swbf2vr::math::normalize(
        swbf2vr::math::mul(swbf2vr::math::quat_from_yaw_rad(aim_yaw),
                           swbf2vr::math::quat_from_pitch_rad(aim_pitch)));
    const swbf2vr::math::Vec3 rb = swbf2vr::math::rotate_vec3(q_base, {1.0f, 0.0f, 0.0f});
    const swbf2vr::math::Vec3 ub = swbf2vr::math::rotate_vec3(q_base, {0.0f, 1.0f, 0.0f});
    const swbf2vr::math::Vec3 bb = swbf2vr::math::rotate_vec3(q_base, {0.0f, 0.0f, 1.0f});
    const float base_tf[16] = {
        rb.x, rb.y, rb.z, 0.0f,
        ub.x, ub.y, ub.z, 0.0f,
        bb.x, bb.y, bb.z, 0.0f,
        12.0f, 4.0f, -7.0f, 0.0f,
    };

    // Head-Aim cancels room lean while preserving exact stereo IPD
    {
        const swbf2vr::math::Vec3 head_off_world{-0.15f, 0.09f, -0.19f};
        const swbf2vr::math::Vec3 head_in_h = swbf2vr::math::rotate_vec3(
            swbf2vr::math::quat_from_yaw_rad(-aim_yaw), head_off_world);
        const swbf2vr::math::Vec3 left_ipd_h{-0.032f, 0.0f, 0.0f};
        const swbf2vr::math::Vec3 eye_rel_with_lean{
            head_in_h.x + left_ipd_h.x,
            head_in_h.y + left_ipd_h.y,
            head_in_h.z + left_ipd_h.z,
        };
        const swbf2vr::math::Quat q_head_roll = swbf2vr::math::quat_from_roll_rad(-15.0f * kDegToRad);

        float eye_lean_tf[16]{};
        float eye_ipd_only_tf[16]{};
        swbf2vr::math::compose_vr_camera_transform(base_tf, eye_rel_with_lean, q_head_roll, 1.0f, eye_lean_tf);
        swbf2vr::math::compose_vr_camera_transform(base_tf, left_ipd_h, q_head_roll, 1.0f, eye_ipd_only_tf);

        swbf2vr::math::FirstPersonWeaponDelta d{};
        d.head_offset_world = head_off_world;
        d.aim_yaw_rad = aim_yaw;
        d.cancel_head_translation = true;
        d.apply_hand_6dof = false;

        float fp_tf[16]{};
        swbf2vr::math::compute_first_person_weapon_view_transform(base_tf, eye_lean_tf, d, 1.0f, fp_tf);
        bool all_eq = true;
        for (int i = 0; i < 16; ++i) {
            if (!near_f(fp_tf[i], eye_ipd_only_tf[i], 1e-4f)) {
                all_eq = false;
            }
        }
        check(all_eq, "1P weapon transform in Head-Aim cancels room lean and keeps stereo IPD");
    }

    // StereoSBS local Y/Z lowering offset
    {
        swbf2vr::math::FirstPersonWeaponDelta d{};
        d.cancel_head_translation = false;
        d.apply_hand_6dof = false;
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.04f;
        float fp_tf[16]{};
        swbf2vr::math::compute_first_person_weapon_view_transform(base_tf, base_tf, d, 1.0f, fp_tf);
        const float dx = base_tf[12] - fp_tf[12];
        const float dy = base_tf[13] - fp_tf[13];
        const float dz = base_tf[14] - fp_tf[14];
        const float vx = dx * fp_tf[0] + dy * fp_tf[1] + dz * fp_tf[2];
        const float vy = dx * fp_tf[4] + dy * fp_tf[5] + dz * fp_tf[6];
        const float vz = dx * fp_tf[8] + dy * fp_tf[9] + dz * fp_tf[10];
        check(near_f(vx, 0.0f, 1e-4f) && near_f(vy, -0.12f, 1e-4f) && near_f(vz, -0.04f, 1e-4f),
              "StereoSBS base_y/z_offset lowers blaster 12cm down and 4cm forward");
    }
}

void test_frostbite_quality_controls() {
    using namespace swbf2vr::engine;
    check(parse_aa_mode("smaa") == offsets::kAaModeSmaa1x, "parse_aa_mode smaa=6");
    check(parse_aa_mode("taa") == offsets::kAaModeTemporalAA, "parse_aa_mode taa=8");
    check(parse_aa_mode("fxaa") == offsets::kAaModeFxaaHigh, "parse_aa_mode fxaa=3");
    check(parse_aa_mode("none") == offsets::kAaModeNone, "parse_aa_mode none=0");
    check(parse_aa_mode("invalid") == offsets::kAaModeSmaa1x, "parse_aa_mode fallback=smaa");
    check(std::string(aa_mode_name(offsets::kAaModeSmaa1x)) == "smaa", "aa_mode_name smaa");
    check(std::string(aa_mode_name(offsets::kAaModeTemporalAA)) == "taa", "aa_mode_name taa");

    check(parse_resample_mode("lanczos") == offsets::kResampleLanczosSeparable, "parse_resample lanczos=4");
    check(parse_resample_mode("bicubic_sharp") == offsets::kResampleBicubicSharpSeparable, "parse_resample bicubic_sharp=6");
    check(parse_resample_mode("bicubic") == offsets::kResampleBicubic, "parse_resample bicubic=2");
    check(parse_resample_mode("linear") == offsets::kResampleLinear, "parse_resample linear=1");

    uint32_t rw = 0, rh = 0;
    compute_sbs_internal_size(3488, 2800, 1.15f, true, rw, rh);
    check(rw == 4012u && rh == 3220u, "SSAA 3488x2800 * 1.15 = 4012x3220");

    compute_sbs_internal_size(4096, 3288, 1.00f, true, rw, rh);
    check(rw == 4096u && rh == 3288u, "Native 4K/eye 4096x3288 * 1.00 stays exact 1:1");

    compute_sbs_internal_size(4096, 3288, 1.50f, true, rw, rh);
    check(rw <= 4608u && rh <= 3840u && (static_cast<uint64_t>(rw) * rh) <= 16700000ull,
          "Extreme SSAA request clamps safely to VRAM ceiling");

    compute_sbs_internal_size(3072, 2472, 0.75f, true, rw, rh);
    check(rw == 2304u && rh == 1856u, "Downscale 3072x2472 * 0.75 = 2304x1856");
}

void test_comfort_twohanded_gestures_and_menu() {
    constexpr float kDegToRad = 0.017453292519943295f;

    // 1. Config save round-trip
    {
        swbf2vr::config::Config cfg{};
        cfg.vr_scale = 0.90f;
        cfg.turn_mode = "snap";
        cfg.snap_turn_deg = 45.0f;
        cfg.comfort_vignette = 0.50f;
        cfg.left_handed = true;
        cfg.left_handed_swap_sticks = true;
        cfg.horizon_lock = false;
        cfg.thumbrest_dpad = false;
        cfg.grip_right_m = 0.03f;
        cfg.grip_up_m = -0.07f;
        cfg.grip_forward_m = 0.12f;
        cfg.weapon_smoothing = 3;
        cfg.two_handed_grip = false;
        cfg.height_offset_m = 0.25f;
        cfg.reticle_style = "dot";
        cfg.vr_melee_gesture = false;
        cfg.vr_cooling_gesture = true;

        const std::filesystem::path tmp_ini = std::filesystem::temp_directory_path() / "swbf2vr_save_test.ini";
        std::error_code ec;
        std::filesystem::remove(tmp_ini, ec);
        check(swbf2vr::config::save(tmp_ini, cfg), "config::save writes INI atomically");
        const swbf2vr::config::Config reloaded = swbf2vr::config::load(tmp_ini);
        std::filesystem::remove(tmp_ini, ec);

        check(near_f(reloaded.vr_scale, 0.90f), "save round-trip vr_scale=0.90");
        check(reloaded.turn_mode == "snap", "save round-trip turn_mode=snap");
        check(near_f(reloaded.snap_turn_deg, 45.0f), "save round-trip snap_turn_deg=45");
        check(near_f(reloaded.comfort_vignette, 0.50f), "save round-trip comfort_vignette=0.50");
        check(reloaded.left_handed && reloaded.left_handed_swap_sticks, "save round-trip left_handed+sticks");
        check(!reloaded.horizon_lock, "save round-trip horizon_lock=0");
        check(!reloaded.thumbrest_dpad, "save round-trip thumbrest_dpad=0");
        check(near_f(reloaded.grip_right_m, 0.03f) && near_f(reloaded.grip_up_m, -0.07f) &&
                  near_f(reloaded.grip_forward_m, 0.12f) && reloaded.weapon_smoothing == 3,
              "save round-trip grip offsets & weapon_smoothing");
        {
            swbf2vr::xr::ControllerState hs{};
            hs.active = true; hs.look_x = 0.8f; hs.look_y = 0.9f; hs.move_y = 0.7f;
            swbf2vr::xr::XInputMappingOptions ho{};
            check(swbf2vr::xr::map_to_xinput(hs, ho).sThumbRY > 20000, "look pitch passes when unlocked");
            ho.lock_look_pitch = true;
            const auto hg = swbf2vr::xr::map_to_xinput(hs, ho);
            check(hg.sThumbRY == 0 && hg.sThumbRX > 20000 && hg.sThumbLY > 15000, "horizon lock drops only look pitch");
            using swbf2vr::hooks::next_aim_pitch;
            check(near_f(next_aim_pitch(0.12f, 0.09f, 0.01f, true, 1.0f, true), 0.09f), "locked pitch equals head pitch");
            check(near_f(next_aim_pitch(0.12f, 0.09f, 2.0f, false, 1.0f, true), 0.09f), "locked pitch survives tracking jump");
            check(near_f(next_aim_pitch(0.12f, 0.09f, 0.01f, true, 1.0f, false), 0.13f), "unlocked pitch keeps delta");
            check(near_f(next_aim_pitch(0.12f, 0.09f, 2.0f, false, 1.0f, false), 0.12f), "unlocked pitch ignores tracking jump");
            check(near_f(next_aim_pitch(0.0f, 1.6f, 0.0f, true, 1.0f, true), 1.466f), "locked pitch is clamped");
        }
        check(!reloaded.two_handed_grip, "save round-trip two_handed_grip=0");
        check(near_f(reloaded.height_offset_m, 0.25f), "save round-trip height_offset_m=0.25");
        check(reloaded.reticle_style == "dot", "save round-trip reticle_style=dot");
        check(!reloaded.vr_melee_gesture && reloaded.vr_cooling_gesture, "save round-trip gestures");
    }

    // 2. Two-handed virtual stock aim quaternion
    {
        const swbf2vr::math::Vec3 pri_pos{0.15f, -0.20f, -0.25f};
        const swbf2vr::math::Quat pri_ori = swbf2vr::math::quat_from_roll_rad(18.0f * kDegToRad);
        const swbf2vr::math::Vec3 sup_pos{0.15f - 0.08f, -0.20f + 0.05f, -0.25f - 0.34f};
        swbf2vr::math::Quat two_q{};
        check(swbf2vr::math::compute_two_handed_aim_quat(pri_pos, pri_ori, sup_pos, two_q),
              "compute_two_handed_aim_quat succeeds for realistic foregrip");

        const swbf2vr::math::Vec3 aim_fwd = swbf2vr::math::rotate_vec3(two_q, {0.0f, 0.0f, -1.0f});
        const float dist = std::sqrt(0.08f * 0.08f + 0.05f * 0.05f + 0.34f * 0.34f);
        check(near_f(aim_fwd.x, -0.08f / dist, 1e-4f) &&
              near_f(aim_fwd.y, 0.05f / dist, 1e-4f) &&
              near_f(aim_fwd.z, -0.34f / dist, 1e-4f),
              "two-handed aim -Z aligns along primary->support vector");

        check(!swbf2vr::math::compute_two_handed_aim_quat(pri_pos, pri_ori, {0.15f, -0.20f, -0.30f}, two_q),
              "two-handed rejects support hand < 10cm");
        check(!swbf2vr::math::compute_two_handed_aim_quat(pri_pos, pri_ori, {0.15f, -0.20f, -1.10f}, two_q),
              "two-handed rejects support hand > 65cm");
    }

    // 3. SnapTurnProcessor
    {
        swbf2vr::xr::SnapTurnProcessor snap;
        check(near_f(snap.update(0.20f, 1000, 30.0f), 0.0f), "snap turn ignores deadzone");
        check(near_f(snap.update(0.85f, 1020, 30.0f), -30.0f * kDegToRad, 1e-4f), "snap turn right -30 deg");
        check(near_f(snap.update(0.85f, 1150, 30.0f), 0.0f), "snap turn suppresses repeat before 320ms");
        check(near_f(snap.update(0.85f, 1360, 30.0f), -30.0f * kDegToRad, 1e-4f), "snap turn repeats after 320ms");
        check(near_f(snap.update(0.0f, 1400, 30.0f), 0.0f), "snap turn resets on neutral");
        check(near_f(snap.update(-0.90f, 1420, 45.0f), +45.0f * kDegToRad, 1e-4f), "snap turn left +45 deg");
    }

    // 4. PhysicalGestureDetector
    {
        swbf2vr::xr::PhysicalGestureDetector gest;
        swbf2vr::xr::ControllerState st{};
        st.active = true;
        st.aim_poses[1].valid = true;
        st.aim_poses[1].position = {0.2f, 0.0f, -0.3f};
        check(gest.update(st, 1000, true, false, false).event == swbf2vr::xr::GestureEvent::None,
              "gesture baseline emits None");

        st.aim_poses[1].position = {0.2f, 0.0f, -0.35f};
        gest.update(st, 1010, true, false, false);
        st.aim_poses[1].position = {0.2f, 0.0f, -0.40f};
        gest.update(st, 1020, true, false, false);
        st.aim_poses[1].position = {0.2f, 0.0f, -0.45f};
        const auto m1 = gest.update(st, 1030, true, false, false);
        check(m1.event == swbf2vr::xr::GestureEvent::MeleeSwing && (m1.hand_mask & 2) != 0,
              "gesture 3-frame vigorous melee swing triggers MeleeSwing");
    }

    // 5. Left-handed XInput mapping & foregrip guard
    {
        swbf2vr::xr::ControllerState st{};
        st.active = true;
        st.left_trigger = 1.0f;
        st.right_trigger = 0.25f;
        st.left_grip = 1.0f;
        st.right_grip = 1.0f;
        st.move_x = 0.5f;
        st.look_x = -0.8f;

        swbf2vr::xr::XInputMappingOptions opts{};
        opts.left_handed_triggers = true;
        opts.left_handed_swap_sticks = true;
        opts.suppress_left_grip = true;
        const XINPUT_GAMEPAD gp = swbf2vr::xr::map_to_xinput(st, opts);
        check(gp.bRightTrigger == 255 && gp.bLeftTrigger >= 63 && gp.bLeftTrigger <= 64,
              "left-handed mapping swaps LT/RT triggers");
        check(gp.sThumbLX < -20000 && gp.sThumbRX > 15000, "left-handed stick swap swaps LX/RX");
        check((gp.wButtons & XINPUT_GAMEPAD_LEFT_SHOULDER) == 0 &&
                  (gp.wButtons & XINPUT_GAMEPAD_RIGHT_SHOULDER) != 0,
              "suppress_left_grip suppresses LB without blocking RB");
    }

    // 6. VrMenu navigation, adjustment, closing, and RGBA8 rasterization
    {
        swbf2vr::xr::VrMenu menu;
        check(!menu.is_open(), "VrMenu starts closed");
        menu.set_open(true, 1000);
        check(menu.is_open(), "VrMenu opens");

        swbf2vr::xr::VrMenuDisplayState disp{};
        disp.mode_label = "StereoSBS";
        disp.fps = 90.0f;
        disp.eye_w = 3688;
        disp.eye_h = 2960;
        check(menu.render_if_needed(disp, 1000) && menu.texture_version() == 1u,
              "VrMenu rasterizes initial frame and bumps version");
        check(!menu.render_if_needed(disp, 1100) && menu.texture_version() == 1u,
              "VrMenu skips redundant rasterization when unchanged");

        swbf2vr::xr::ControllerState c{};
        c.active = true;
        c.move_y = -0.9f;
        const auto a1 = menu.update_input(c, {}, 1250);
        check(a1.navigated && menu.selected_index() == 1, "VrMenu stick down advances selection");

        c.move_y = 0.0f;
        c.move_x = 0.9f;
        const auto a2 = menu.update_input(c, {}, 1300);
        check(a2.adjust && a2.item == swbf2vr::xr::VrMenuItemId::AimMode && a2.delta == 1,
              "VrMenu stick right emits adjust +1 on AimMode");

        menu.set_toast("SAVED TO swbf2vr.ini!", 1320, 2000);
        check(menu.render_if_needed(disp, 1320) && menu.texture_version() == 2u,
              "VrMenu toast triggers re-rasterization");

        c.move_x = 0.0f;
        c.b = false;
        menu.update_input(c, {}, 1350);
        c.b = true;
        const auto a3 = menu.update_input(c, {}, 1400);
        check(a3.closed && !menu.is_open(), "VrMenu B button closes menu");
    }
}

void test_stick_dpad() {
    using namespace swbf2vr::xr;
    StickDpadProcessor d;
    auto step = [&](bool rest, bool menu, float x, float y, ControllerState& st, bool swap = false) {
        st = ControllerState{};
        st.active = true;
        st.thumbrest[swap ? 1 : 0] = rest;
        st.menu = menu;
        (swap ? st.move_x : st.look_x) = x;
        (swap ? st.move_y : st.look_y) = y;
        return d.process(st, true, swap);
    };
    ControllerState st;
    check(step(false, false, 0.9f, 0, st) == 0 && near_f(st.look_x, 0.9f) && st.dpad == 0, "stick turns normally without thumbrest");
    check(step(true, false, 0.9f, 0, st) == 0 && near_f(st.look_x, 0.9f) && st.dpad == 0, "touching rest mid-turn does not interrupt");
    step(true, false, 0, 0, st);
    check(step(true, false, 0.2f, -0.9f, st) == XINPUT_GAMEPAD_DPAD_DOWN && near_f(st.look_x, 0) && near_f(st.look_y, 0), "rest + stick down is D-pad down");
    check(map_to_xinput(st).wButtons == XINPUT_GAMEPAD_DPAD_DOWN && map_to_xinput(st).sThumbRX == 0, "game sees only D-pad down");
    check(step(true, false, 0.2f, -0.9f, st) == 0 && st.dpad == XINPUT_GAMEPAD_DPAD_DOWN, "press reported once and held");
    step(false, false, 0, 0, st);
    check(st.dpad == 0, "centering releases D-pad");
    step(true, false, 0, 0, st);
    check(step(true, false, 0, 0.9f, st) == XINPUT_GAMEPAD_DPAD_UP, "D-pad up"); step(true, false, 0, 0, st);
    check(step(true, false, -0.9f, 0, st) == XINPUT_GAMEPAD_DPAD_LEFT, "D-pad left"); step(true, false, 0, 0, st);
    check(step(true, false, 0.9f, 0, st) == XINPUT_GAMEPAD_DPAD_RIGHT, "D-pad right"); step(false, false, 0, 0, st);
    d.reset();

    ControllerShortcutProcessor sc;
    step(false, true, 0, 0, st); sc.process(st, 1000, true);
    const auto hit = step(false, true, 0, -1, st);
    sc.process(st, 1050, true);
    if (hit) sc.mark_menu_used();
    check(hit == XINPUT_GAMEPAD_DPAD_DOWN && map_to_xinput(st).wButtons == XINPUT_GAMEPAD_DPAD_DOWN, "Menu + stick down is D-pad down");
    step(false, false, 0, 0, st);
    check(!sc.process(st, 1100, true).emit_menu_start_pulse, "Menu release after D-pad does not pause");
}

void test_weapon_grip_and_sync() {
    using namespace swbf2vr::math;
    constexpr float kD = 0.0174532925f;
    const Vec3 anchor{0.2f, 1.6f, -0.1f};
    const Vec3 head{0.35f, 1.55f, -0.25f};
    const Vec3 eye{0.382f, 1.55f, -0.25f};
    const Vec3 hand{0.50f, 1.28f, -0.62f};
    const Quat q_eye = mul(mul(quat_from_yaw_rad(12 * kD), quat_from_pitch_rad(-9 * kD)), quat_from_roll_rad(3 * kD));
    const float hy = -14 * kD, hp = 22 * kD, hr = 35 * kD;
    const Quat q_hand = mul(mul(quat_from_yaw_rad(hy), quat_from_pitch_rad(hp)), quat_from_roll_rad(hr));
    const float world0[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 340,327,446,0};
    auto sub3 = [](Vec3 a, Vec3 b) { return Vec3{a.x - b.x, a.y - b.y, a.z - b.z}; };
    auto to_world = [](const float m[16], Vec3 p) {
        return Vec3{p.x*m[0]+p.y*m[4]+p.z*m[8]+m[12], p.x*m[1]+p.y*m[5]+p.z*m[9]+m[13], p.x*m[2]+p.y*m[6]+p.z*m[10]+m[14]}; };
    auto to_view = [](const float m[16], Vec3 w) {
        const Vec3 d{w.x-m[12], w.y-m[13], w.z-m[14]};
        return Vec3{d.x*m[0]+d.y*m[1]+d.z*m[2], d.x*m[4]+d.y*m[5]+d.z*m[6], d.x*m[8]+d.y*m[9]+d.z*m[10]}; };
    auto place = [&](float ay, float ap, Vec3 vertex, Vec3 offset, bool locked) {
        float base[16]{}, eye_tf[16]{}, fp[16]{};
        compose_vr_camera_transform(world0, {0, 0, 0}, mul(quat_from_yaw_rad(ay), quat_from_pitch_rad(ap)), 1.0f, base);
        float ey = 0, ep = 0, er = 0;
        extract_euler_yxz(q_eye, ey, ep, er);
        compose_vr_camera_transform(base, rotate_vec3(quat_from_yaw_rad(-ay), sub3(eye, anchor)),
            mul(mul(quat_from_yaw_rad(ey - ay), quat_from_pitch_rad(ep - ap)), quat_from_roll_rad(er)), 1.0f, eye_tf);
        FirstPersonWeaponDelta d{};
        d.head_offset_world = sub3(head, anchor);
        d.hand_offset_from_head = sub3(hand, head);
        d.hand_roll_rad = hr;
        d.aim_yaw_rad = ay;
        d.aim_pitch_rad = ap;
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.04f;
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = locked;
        d.hand_orient = q_hand;
        d.grip_offset = offset;
        compute_first_person_weapon_view_transform(base, eye_tf, d, 1.0f, fp);
        check(swbf2vr::engine::is_orthonormal_transform4x4(fp), "locked weapon transform is orthonormal");
        const Vec3 v = to_view(fp, to_world(base, vertex));
        const Vec3 r = rotate_vec3(q_eye, v);
        return Vec3{r.x + eye.x, r.y + eye.y, r.z + eye.z};
    };
    auto dist = [](Vec3 a, Vec3 b) { return std::sqrt((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)+(a.z-b.z)*(a.z-b.z)); };
    const Vec3 grip{0.15f, -0.18f, -0.32f}, muzzle{0.15f, -0.10f, -0.85f};
    float worst_new = 0.0f, worst_old = 0.0f;
    const Vec3 fresh_g = place(hy, hp, grip, {}, true), fresh_m = place(hy, hp, muzzle, {}, true);
    const Vec3 old_g = place(hy, hp, grip, {}, false), old_m = place(hy, hp, muzzle, {}, false);
    for (float e : {-6.0f, -2.0f, 1.0f, 4.0f}) {
        const float ay = hy + e * kD, ap = hp - 0.7f * e * kD;
        worst_new = std::max({worst_new, dist(place(ay, ap, grip, {}, true), fresh_g), dist(place(ay, ap, muzzle, {}, true), fresh_m)});
        worst_old = std::max({worst_old, dist(place(ay, ap, grip, {}, false), old_g), dist(place(ay, ap, muzzle, {}, false), old_m)});
    }
    check(worst_new < 5e-4f, "weapon stays locked when game aim sample is stale");
    check(worst_old > 0.02f, "control covers stale-aim weapon shift");

    const Vec3 b0 = place(hy, hp, grip, {}, true), b1 = place(hy, hp, {0.15f, -0.18f, -1.32f}, {}, true);
    check(dist(sub3(b1, b0), rotate_vec3(q_hand, {0, 0, -1})) < 1e-3f, "barrel points along hand");
    const Vec3 mv = sub3(place(hy, hp, grip, {0.05f, 0.03f, 0.08f}, true), fresh_g);
    check(dist(mv, rotate_vec3(q_hand, {0.05f, 0.03f, -0.08f})) < 1e-3f, "grip offsets follow hand axes");

    PoseSmoother sm;
    float jitter_in = 0, jitter_out = 0;
    Vec3 prev{};
    for (int i = 0; i < 200; ++i) {
        const float n = ((i * 7919) % 17 - 8) * 0.0001f;
        Vec3 p{n, 0, 0};
        Quat q{};
        sm.update(p, q, 1 / 72.0f, 1);
        if (i > 20) { jitter_in = std::max(jitter_in, std::fabs(n)); jitter_out = std::max(jitter_out, std::fabs(p.x - prev.x)); }
        prev = p;
    }
    check(jitter_out < jitter_in, "PoseSmoother steadies still hand");
    PoseSmoother mv_sm;
    float lag = 0;
    for (int i = 0; i < 72; ++i) { Vec3 p{i / 72.0f, 0, 0}; const float raw = p.x; Quat q{}; mv_sm.update(p, q, 1 / 72.0f, 1); lag = raw - p.x; }
    check(lag < 0.005f, "PoseSmoother Low lags 1 m/s hand by under 5 ms");

    using namespace swbf2vr::hooks;
    constexpr float kPi = 3.14159265f;
    const AimRecord rec[3] = {{0.30f, 0.10f, -0.50f, 0.10f}, {0.26f, 0.08f, -0.46f, 0.08f}, {0.22f, 0.06f, -0.42f, 0.06f}};
    AimRecord out{};
    check(match_aim_record(rec, 3, kPi - 0.30f, 0.10f, out) == AimMatch::Newest && near_f(out.applied_yaw, -0.50f), "match_aim_record newest");
    check(match_aim_record(rec, 3, kPi - 0.26f, 0.08f, out) == AimMatch::Older && near_f(out.applied_yaw, -0.46f), "match_aim_record older");
    check(match_aim_record(rec, 3, kPi - 0.28f, 0.09f, out) == AimMatch::Between && near_f(out.applied_yaw, -0.48f, 1e-3f), "match_aim_record between");
    check(match_aim_record(rec, 3, kPi - 0.60f, 0.10f, out) == AimMatch::None, "match_aim_record unrelated rejected");
}

void test_hdr_scrgb_and_hud_probe() {
    using namespace swbf2vr::xr;

    // 1. Half-float decoding (0.0, 1.0, -2.5, subnormal, 65504)
    check(near_f(half_to_float(0x0000u), 0.0f, 1e-6f), "half_to_float +0.0");
    check(near_f(half_to_float(0x3C00u), 1.0f, 1e-6f), "half_to_float 1.0");
    check(near_f(half_to_float(0xC100u), -2.5f, 1e-6f), "half_to_float -2.5");
    check(near_f(half_to_float(0x4100u), 2.5f, 1e-6f), "half_to_float 2.5");
    check(half_to_float(0x0001u) > 0.0f && half_to_float(0x0001u) < 1e-6f, "half_to_float tiny subnormal");

    // 2. Neutral highlight-desaturating scRGB tonemap (240-nit ref scale = 1/3.0, zero orange crush)
    float r = 0.0f, g = 0.0f, b = 0.0f;
    tonemap_scrgb_to_sdr(0.0f, 0.0f, 0.0f, r, g, b);
    check(near_f(r, 0.0f) && near_f(g, 0.0f) && near_f(b, 0.0f), "scRGB tonemap black stays 0");

    // Midtone below compression knee (0.76) stays strictly linear (x = c / 3.0)
    tonemap_scrgb_to_sdr(1.5f, 0.75f, 0.375f, r, g, b);
    check(near_f(r, 0.50f, 1e-5f) && near_f(g, 0.25f, 1e-5f) && near_f(b, 0.125f, 1e-5f),
          "scRGB tonemap midtone linear");

    // Bright warm HDR highlight (measured Live Test #5 Theater maxRgb=(13.688, 3.998, 1.061)):
    // PBR Neutral must compress below 1.0 AND gently desaturate toward bright warm white
    // (higher G/R and B/R than raw 0.292/0.077 ratio, preventing murky neon orange!).
    tonemap_scrgb_to_sdr(13.688f, 3.998f, 1.061f, r, g, b);
    check(r > 0.95f && r < 1.0f, "scRGB tonemap compresses bright HDR highlight below 1.0");
    check((g / r) > 0.45f && (b / r) > 0.30f && r > g && g > b,
          "scRGB PBR Neutral desaturates extreme warm highlight cleanly (no orange crush)");

    // Frostbite HDR10_Float UI paper-white (3.75 = 300 nits) stays strictly neutral & bright (~0.92 linear)
    tonemap_scrgb_to_sdr(3.75f, 3.75f, 3.75f, r, g, b);
    check(r > 0.90f && r < 0.96f && near_f(r, g, 1e-6f) && near_f(g, b, 1e-6f),
          "scRGB tonemap 300-nit UI white stays strictly neutral and bright");

    // 3. SMPTE ST.2084 PQ EOTF + PQ->SDR tonemap (native Frostbite HDR eye RTs)
    check(near_f(pq_to_linear_nits(0.0f), 0.0f, 1e-5f), "PQ EOTF 0 -> 0 nits");
    check(near_f(pq_to_linear_nits(0.508078f), 100.0f, 0.25f), "PQ EOTF 0.5081 -> 100 nits");
    check(near_f(pq_to_linear_nits(0.579133f), 200.0f, 0.5f), "PQ EOTF 0.5791 -> 200 nits");
    check(near_f(pq_to_linear_nits(0.580689f), 203.0f, 0.5f), "PQ EOTF 0.5807 -> 203 nits (BT.2408)");
    check(near_f(pq_to_linear_nits(0.62189f), 300.0f, 1.0f), "PQ EOTF 0.6219 -> 300 nits");
    check(near_f(pq_to_linear_nits(1.0f), 10000.0f, 1.0f), "PQ EOTF 1.0 -> 10000 nits");

    // Live Test #5 Mono6DOF PQ probe avg=(0.300, 0.253, 0.222) -> vivid non-gray linear contrast
    tonemap_pq_to_sdr(0.300f, 0.253f, 0.222f, r, g, b);
    check(r > 0.09f && r < 0.12f && g < 0.06f && b < 0.04f && (r / b) > 2.5f,
          "PQ->SDR restores true contrast and saturation on Mono6DOF scene");
    // Live Test #5 Mono6DOF PQ probe max=(0.514, 0.494, 0.521) -> bright crisp highlights (~0.85/0.70/0.91 linear)
    tonemap_pq_to_sdr(0.514f, 0.494f, 0.521f, r, g, b);
    check(r > 0.80f && g > 0.68f && b > 0.85f && b < 1.0f,
          "PQ->SDR maps ~100-nit PQ highlights near SDR white without flat gray crush");

    // 3b. 1024-entry 1D PQ->Linear LUT (100 nits = 1.0) matches exact ST.2084 EOTF across [0..1]
    {
        float lut[1024]{};
        fill_pq_to_linear_lut(lut);
        check(near_f(lut[0], 0.0f, 1e-6f), "PQ LUT[0] = 0.0");
        check(near_f(lut[1023], 100.0f, 1e-2f), "PQ LUT[1023] = 100.0 (10000 nits / 100)");
        auto sample_lut = [&](float pq) {
            const float f = std::clamp(pq, 0.0f, 1.0f) * 1023.0f;
            const int i0 = std::min(1022, static_cast<int>(f));
            const float t = f - static_cast<float>(i0);
            return lut[i0] * (1.0f - t) + lut[i0 + 1] * t;
        };
        for (float pq : {0.0f, 0.05f, 0.15f, 0.30f, 0.508078f, 0.579133f, 0.65f, 0.80f, 1.0f}) {
            const float exact = pq_to_linear_nits(pq) * 0.01f;
            const float approx = sample_lut(pq);
            const float rel_err = std::fabs(approx - exact) / std::max(exact, 1e-3f);
            check(rel_err < 2e-3f, "PQ 1D LUT linear interpolation matches exact ST.2084 EOTF within 0.2%");
        }
    }

    // 3c. TPDF sRGB linear-domain dither step preserves OLED black (0.0) and matches analytical dL/dsRGB
    {
        check(near_f(approx_srgb_linear_lsb_step(0.0f), 0.0f, 1e-9f), "sRGB dither preserves true OLED black (0.0)");
        check(near_f(approx_srgb_linear_lsb_step(1e-6f), 0.0f, 1e-9f), "sRGB dither ignores near-zero black floor");
        auto srgb_to_lin = [](float s) {
            return (s <= 0.04045f) ? (s / 12.92f) : std::pow((s + 0.055f) / 1.055f, 2.4f);
        };
        for (int q = 1; q < 255; ++q) {
            const float s0 = static_cast<float>(q) / 255.0f;
            const float s1 = static_cast<float>(q + 1) / 255.0f;
            const float l0 = srgb_to_lin(s0);
            const float exact_step = srgb_to_lin(s1) - l0;
            const float approx_step = approx_srgb_linear_lsb_step(l0);
            const float rel_err = std::fabs(approx_step - exact_step) / exact_step;
            check(rel_err < 0.02f, "sRGB linear dither LSB step matches exact analytical sRGB step (<2%)");
        }
    }

    // 4. Probe ping-pong slot selector (never deadlocks when one slot is still drawing)
    {
        const bool both_free[2] = {false, false};
        const bool slot0_busy[2] = {true, false};
        const bool slot1_busy[2] = {false, true};
        const bool both_busy[2] = {true, true};
        check(select_free_probe_slot(both_free, 0) == 0, "probe slot picks preferred when free");
        check(select_free_probe_slot(slot0_busy, 0) == 1, "probe slot falls back to free alt slot 1");
        check(select_free_probe_slot(slot1_busy, 1) == 0, "probe slot falls back to free alt slot 0");
        check(select_free_probe_slot(both_busy, 0) == -1, "probe slot returns -1 when both slots busy");
    }

    // 5. Compile actual HLSL kBlitVS & kBlitPS shaders via d3dcompiler_47 to verify zero syntax errors
    {
        using D3DCompileFn = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*,
                                              ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT,
                                              ID3DBlob**, ID3DBlob**);
        HMODULE mod = LoadLibraryW(L"d3dcompiler_47.dll");
        if (mod) {
            auto fn = reinterpret_cast<D3DCompileFn>(GetProcAddress(mod, "D3DCompile"));
            if (fn) {
                ID3DBlob* vs_blob = nullptr;
                ID3DBlob* ps_blob = nullptr;
                ID3DBlob* err_blob = nullptr;
                const char* vs_src = blit_vs_source();
                const char* ps_src = blit_ps_source();
                const HRESULT hr_vs = fn(vs_src, std::strlen(vs_src), "blit_vs", nullptr, nullptr,
                                         "main", "vs_5_0", 0, 0, &vs_blob, &err_blob);
                if (FAILED(hr_vs) && err_blob) {
                    std::fprintf(stderr, "VS compile err: %.*s\n",
                                 static_cast<int>(err_blob->GetBufferSize()),
                                 static_cast<const char*>(err_blob->GetBufferPointer()));
                }
                if (err_blob) { err_blob->Release(); err_blob = nullptr; }
                const HRESULT hr_ps = fn(ps_src, std::strlen(ps_src), "blit_ps", nullptr, nullptr,
                                         "main", "ps_5_0", 0, 0, &ps_blob, &err_blob);
                if (FAILED(hr_ps) && err_blob) {
                    std::fprintf(stderr, "PS compile err: %.*s\n",
                                 static_cast<int>(err_blob->GetBufferSize()),
                                 static_cast<const char*>(err_blob->GetBufferPointer()));
                }
                check(SUCCEEDED(hr_vs) && vs_blob != nullptr, "kBlitVS compiles cleanly with vs_5_0");
                check(SUCCEEDED(hr_ps) && ps_blob != nullptr, "kBlitPS compiles cleanly with ps_5_0");
                if (vs_blob) vs_blob->Release();
                if (ps_blob) ps_blob->Release();
                if (err_blob) err_blob->Release();
            }
            FreeLibrary(mod);
        }
    }

    // 6. Backbuffer probe: transparent HUD over black vs opaque full-screen 2D scene
    float hud_only[16][4]{};
    // Simulate minimap/cooldown icons on 3 edge points; corners & center are pure black
    hud_only[1][0] = 0.8f; hud_only[1][1] = 0.9f; hud_only[1][2] = 1.0f; hud_only[1][3] = 1.0f;
    hud_only[13][0] = 2.0f; hud_only[13][1] = 1.8f; hud_only[13][2] = 0.2f; hud_only[13][3] = 1.0f;
    hud_only[14][0] = 0.6f; hud_only[14][1] = 0.6f; hud_only[14][2] = 0.6f; hud_only[14][3] = 1.0f;
    const auto p_hud = analyze_backbuffer_samples(hud_only, true);
    check(p_hud.lit_count == 3u && p_hud.corner_lit_count == 0u && !p_hud.is_opaque_scene,
          "backbuffer probe allows clean VR HUD over black");

    float full_2d_scene[16][4]{};
    for (int i = 0; i < 16; ++i) {
        full_2d_scene[i][0] = 0.35f;
        full_2d_scene[i][1] = 0.30f;
        full_2d_scene[i][2] = 0.25f;
        full_2d_scene[i][3] = 1.0f;
    }
    const auto p_scene = analyze_backbuffer_samples(full_2d_scene, true);
    check(p_scene.lit_count == 16u && p_scene.corner_lit_count == 4u && p_scene.is_opaque_scene,
          "backbuffer probe detects opaque 2D game scene and suppresses VR HUD");

    // Dark corridor frozen Theater frame: only 6/16 lit pixels, but all 16 pixels have opaque alpha=1.0
    float dark_frozen_scene[16][4]{};
    for (int i = 0; i < 16; ++i) {
        dark_frozen_scene[i][3] = 1.0f;
        if (i < 6) {
            dark_frozen_scene[i][0] = 0.25f;
            dark_frozen_scene[i][1] = 0.20f;
            dark_frozen_scene[i][2] = 0.15f;
        }
    }
    const auto p_dark = analyze_backbuffer_samples(dark_frozen_scene, true);
    check(p_dark.lit_count == 6u && p_dark.avg_alpha >= 0.99f && p_dark.is_opaque_scene,
          "backbuffer probe suppresses dark frozen opaque-alpha scene");
}

void test_dual_aimer_lock() {
    using namespace swbf2vr::hooks;
    constexpr float kPi = 3.14159265f;
    const uintptr_t kPlayer = 0x4DF93190ull;
    const uintptr_t kOther  = 0x4D750D80ull;
    const float cam_yaw = 1.0f;
    const float cam_pitch = -0.15f;
    const float player_yaw = kPi - cam_yaw;

    check(evaluate_aimer_candidate(false, 0, 0, kPlayer, false, 0, 0, 0, 0, player_yaw, cam_pitch) ==
              AimerDecision::AcquireNew,
          "dual-aimer: initial acquire");
    check(evaluate_aimer_candidate(true, kPlayer, 11, kPlayer, true, cam_yaw, cam_pitch,
                                   player_yaw, cam_pitch, player_yaw, cam_pitch) ==
              AimerDecision::KeepSame,
          "dual-aimer: keeps same locked aimer");
    check(evaluate_aimer_candidate(true, kPlayer, 0, kOther, true, cam_yaw, cam_pitch,
                                   player_yaw, cam_pitch, 0.2f, 0.0f) ==
              AimerDecision::IgnoreSecondary,
          "dual-aimer: ignores secondary aimer arriving at gap=0ms");
    check(evaluate_aimer_candidate(true, kOther, 0, kPlayer, true, cam_yaw, cam_pitch,
                                   0.2f, 0.0f, player_yaw, cam_pitch) ==
              AimerDecision::SwitchCameraMatch,
          "dual-aimer: switches lock when wrong aimer was locked and true player aimer matches camera");
    check(evaluate_aimer_candidate(true, kPlayer, 400, kOther, true, cam_yaw, cam_pitch,
                                   player_yaw, cam_pitch, 0.2f, 0.0f) ==
              AimerDecision::AcquireNew,
          "dual-aimer: acquires new aimer after genuine >250ms respawn gap");
}

void test_stereo_eye_lock_state() {
    using namespace swbf2vr::hooks;
    StereoEyeLockState st{};
    const uintptr_t kEyeL = 0x0000000340D255F0ull;
    const uintptr_t kEyeR = 0x0000000340D25EB0ull;
    const uintptr_t kNewL = 0x000000037E34FDF0ull;

    check(st.classify(kEyeL, 1000000) == StereoEyeRole::Primary,
          "stereo eye lock: first eye acquires Primary");
    check(st.classify(kEyeR, 1000600) == StereoEyeRole::Secondary,
          "stereo eye lock: second eye 0.6ms later classified Secondary");
    check(st.classify(kEyeL, 1011000) == StereoEyeRole::Primary,
          "stereo eye lock: primary eye next frame stays Primary");
    check(st.classify(kEyeR, 1011700) == StereoEyeRole::Secondary,
          "stereo eye lock: secondary eye next frame stays Secondary");
    check(st.classify(kNewL, 1300000) == StereoEyeRole::Primary,
          "stereo eye lock: promotes new pointer after >250ms respawn gap");
    check(st.classify(kEyeR, 1300500) == StereoEyeRole::Secondary,
          "stereo eye lock: old/other eye is Secondary after promotion");

    st.reset();
    check(st.classify(kEyeR, 1301000) == StereoEyeRole::Primary,
          "stereo eye lock: reset allows immediate re-acquisition");

    // Exposure hooks must ONLY be enabled in StereoSBS (never during startup/Theater/Mono6DOF)
    check(!should_enable_stereo_exposure_hooks(WorldViewMode::Off),
          "stereo exposure hooks disabled in Theater/Off");
    check(!should_enable_stereo_exposure_hooks(WorldViewMode::NativeMono),
          "stereo exposure hooks disabled in Mono6DOF");
    check(should_enable_stereo_exposure_hooks(WorldViewMode::StereoSBS),
          "stereo exposure hooks enabled in StereoSBS");

    // Deterministic PostProcessView::viewIdx (+0x18) classification (immune to worker-thread order)
    check(classify_exposure_view_index(0u) == ExposureViewRole::Primary,
          "exposure viewIdx 0 (Root0/Left) -> Primary");
    check(classify_exposure_view_index(1u) == ExposureViewRole::Secondary,
          "exposure viewIdx 1 (Root1/Right) -> Secondary");
    check(classify_exposure_view_index(2u) == ExposureViewRole::Ignore &&
              classify_exposure_view_index(0xFFFFFFFFu) == ExposureViewRole::Ignore,
          "exposure viewIdx >= 2 (reflection/other) -> Ignore");
}

void test_wndproc_input_guard() {
    using namespace swbf2vr::hooks;
    const intptr_t lp_sc29 = static_cast<intptr_t>(0x29u << 16);
    const intptr_t lp_sc11 = static_cast<intptr_t>(0x11u << 16);  // 'W'

    // On-demand WndProc subclass policy: ZERO subclassing during startup / Theater when menu is closed
    check(!should_subclass_game_window(false, false),
          "wndproc guard: does not subclass game window in Theater with menu closed");
    check(should_subclass_game_window(true, false),
          "wndproc guard: subclasses game window when VR console guard active");
    check(should_subclass_game_window(false, true),
          "wndproc guard: subclasses game window when VR menu guard active");
    check(should_subclass_game_window(true, true),
          "wndproc guard: subclasses game window when both guards active");

    // One-shot latch policy: never install during startup/Theater, install once on first VR/menu
    // entry, never uninstall/re-churn on Theater switches, only reinstall if HWND changed.
    check(compute_wndproc_guard_action(false, false, false) == WndProcGuardAction::None,
          "wndproc latch: no-op during startup/initial Theater");
    check(compute_wndproc_guard_action(true, false, false) == WndProcGuardAction::Install,
          "wndproc latch: installs once on first VR/menu activation");
    check(compute_wndproc_guard_action(true, true, true) == WndProcGuardAction::None,
          "wndproc latch: no-op when already latched on same HWND");
    check(compute_wndproc_guard_action(false, true, true) == WndProcGuardAction::None,
          "wndproc latch: stays latched (no SetWindowLongPtr churn) when returning to Theater");
    check(compute_wndproc_guard_action(true, true, false) == WndProcGuardAction::Install,
          "wndproc latch: reinstalls cleanly if game recreates HWND");

    // Nothing blocked when both guards are off
    check(!should_block_game_window_message(WM_KEYDOWN, VK_OEM_5, lp_sc29, false, false),
          "wndproc guard: disabled lets console key pass");
    check(!should_block_game_window_message(WM_KEYDOWN, VK_F8, 0, false, false),
          "wndproc guard: disabled lets F8 pass");

    // Console guard (VR active or menu open) blocks German VK_OEM_5, US VK_OEM_3, scancode 0x29, and WM_CHAR
    check(should_block_game_window_message(WM_KEYDOWN, VK_OEM_5, lp_sc29, true, false),
          "wndproc guard: blocks German console VK_OEM_5 in VR");
    check(should_block_game_window_message(WM_KEYDOWN, VK_OEM_3, lp_sc29, true, false),
          "wndproc guard: blocks US console VK_OEM_3 in VR");
    check(should_block_game_window_message(WM_KEYDOWN, 0xDC, lp_sc29, true, false),
          "wndproc guard: blocks hardware scancode 0x29 in VR");
    check(should_block_game_window_message(WM_CHAR, '^', 0, true, false),
          "wndproc guard: blocks WM_CHAR '^' in VR");
    check(should_block_game_window_message(WM_CHAR, 0xB0u, 0, true, false),
          "wndproc guard: blocks WM_CHAR degree sign in VR");
    check(should_block_game_window_message(WM_CHAR, '`', 0, true, false),
          "wndproc guard: blocks WM_CHAR backtick in VR");
    check(should_block_raw_keyboard_input(0x29u, VK_OEM_5, RI_KEY_MAKE, true, false),
          "wndproc guard: blocks RawInput scancode 0x29 console keydown");

    // VR hotkeys (F5..F11) keydown are blocked in VR so toggling F6/F8 never flips SWBF2 UI to keyboard mode
    check(should_block_game_window_message(WM_KEYDOWN, VK_F6, 0, true, false),
          "wndproc guard: blocks F6 VR mode hotkey keydown in VR");
    check(should_block_game_window_message(WM_KEYDOWN, VK_F8, 0, true, false),
          "wndproc guard: blocks F8 VR menu hotkey keydown in VR");
    check(should_block_raw_keyboard_input(0x40u, VK_F6, RI_KEY_MAKE, true, false),
          "wndproc guard: blocks RawInput F6 VR mode hotkey keydown in VR");
    check(should_block_raw_keyboard_input(0x42u, VK_F8, RI_KEY_MAKE, true, false),
          "wndproc guard: blocks RawInput F8 VR menu hotkey keydown in VR");
    check(!should_block_game_window_message(WM_KEYDOWN, VK_F6, 0, false, false),
          "wndproc guard: lets F6 pass when guard disabled");

    // CRITICAL: NEVER block key-up (WM_KEYUP, WM_SYSKEYUP, RawInput RI_KEY_BREAK) so F6/F8 pressed
    // before WndProc latch can never stick permanently held down in Frostbite's KeyboardDevice.
    check(!should_block_game_window_message(WM_KEYUP, VK_F6, 0, true, true),
          "wndproc guard: NEVER blocks WM_KEYUP for F6");
    check(!should_block_game_window_message(WM_KEYUP, VK_F8, 0, true, true),
          "wndproc guard: NEVER blocks WM_KEYUP for F8");
    check(!should_block_game_window_message(WM_SYSKEYUP, VK_F8, 0, true, true),
          "wndproc guard: NEVER blocks WM_SYSKEYUP for F8");
    check(!should_block_game_window_message(WM_KEYUP, VK_UP, 0, true, true),
          "wndproc guard: NEVER blocks WM_KEYUP for menu navigation keys");
    check(!should_block_game_window_message(WM_KEYUP, VK_OEM_5, lp_sc29, true, true),
          "wndproc guard: NEVER blocks WM_KEYUP for console key");
    check(!should_block_raw_keyboard_input(0x40u, VK_F6, RI_KEY_BREAK, true, true),
          "wndproc guard: NEVER blocks RawInput RI_KEY_BREAK for F6");
    check(!should_block_raw_keyboard_input(0x42u, VK_F8, RI_KEY_BREAK, true, true),
          "wndproc guard: NEVER blocks RawInput RI_KEY_BREAK for F8");
    check(!should_block_raw_keyboard_input(0x48u, VK_UP, RI_KEY_BREAK | RI_KEY_E0, true, true),
          "wndproc guard: NEVER blocks RawInput RI_KEY_BREAK|RI_KEY_E0 for arrow keys");
    check(should_block_raw_keyboard_input(0x48u, VK_UP, RI_KEY_E0, true, true),
          "wndproc guard: still blocks RawInput RI_KEY_E0 arrow keydown while VR menu open");

    // Gameplay keys pass through in VR when menu is closed
    check(!should_block_game_window_message(WM_KEYDOWN, 'W', lp_sc11, true, false),
          "wndproc guard: allows WASD gameplay keys in VR");
    check(!should_block_game_window_message(WM_KEYDOWN, VK_ESCAPE, 0, true, false),
          "wndproc guard: allows Escape when VR menu is closed");
    check(!should_block_raw_keyboard_input(0x11u, 'W', RI_KEY_MAKE, true, false),
          "wndproc guard: allows RawInput 'W' when VR menu is closed");

    // Menu guard blocks F8, arrows, Enter, Escape, Backspace keydowns while VR menu is open
    check(should_block_game_window_message(WM_KEYDOWN, VK_F8, 0, true, true),
          "wndproc guard: blocks F8 while VR menu open");
    check(should_block_game_window_message(WM_KEYDOWN, VK_UP, 0, true, true),
          "wndproc guard: blocks Up arrow while VR menu open");
    check(should_block_game_window_message(WM_KEYDOWN, VK_RETURN, 0, true, true),
          "wndproc guard: blocks Enter while VR menu open");
    check(should_block_game_window_message(WM_KEYDOWN, VK_ESCAPE, 0, true, true),
          "wndproc guard: blocks Escape while VR menu open");
    check(should_block_raw_keyboard_input(0x42u, VK_F8, RI_KEY_MAKE, true, true),
          "wndproc guard: blocks RawInput F8 keydown while VR menu open");
    check(!should_block_game_window_message(WM_MOUSEMOVE, 0, 0, true, true),
          "wndproc guard: never blocks WM_MOUSEMOVE");
}

void test_fp_weapon_proj_and_vr_menu_hud_policy() {
    // 1. ModelRenderCache::rebuildViewState if (isFirstPerson) projection override guard
    {
        using namespace swbf2vr::hooks;
        check(should_skip_first_person_fov_rebuild("ModelRenderCache::rebuildViewState if (isFirstPerson)", 1u),
              "1P proj guard: matches ModelRenderCache::rebuildViewState if (isFirstPerson) with mask=1");
        check(!should_skip_first_person_fov_rebuild("ModelRenderCache::rebuildViewState if (isFirstPerson)", 0xFu),
              "1P proj guard: ignores non-projection mask");
        check(!should_skip_first_person_fov_rebuild("WorldRenderModule::setupViews renderView", 1u),
              "1P proj guard: ignores main renderView");
        check(!should_skip_first_person_fov_rebuild("DirectionalShadowModule::drawShadowBufferSlice shadowView", 1u),
              "1P proj guard: ignores shadow views");
        check(!should_skip_first_person_fov_rebuild(nullptr, 1u),
              "1P proj guard: ignores null debug_name");

        // Valid Vision Pro asymmetric perspective projection (row-major Frostbite layout)
        const float valid_asym_proj[16] = {
            0.72f, 0.0f,  0.0f,  0.0f,
            0.0f,  0.90f, 0.0f,  0.0f,
            0.27f, 0.02f, 0.0f, -1.0f,
            0.0f,  0.0f,  0.05f, 0.0f,
        };
        const float zero_proj[16]{};
        const float identity_mat[16] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1
        };
        float nan_proj[16]{};
        std::memcpy(nan_proj, valid_asym_proj, sizeof(nan_proj));
        nan_proj[8] = std::numeric_limits<float>::quiet_NaN();
        check(is_valid_projection_matrix4x4(valid_asym_proj),
              "1P proj guard: accepts valid asymmetric perspective projection matrix");
        check(!is_valid_projection_matrix4x4(zero_proj),
              "1P proj guard: rejects zeroed projection matrix");
        check(!is_valid_projection_matrix4x4(identity_mat),
              "1P proj guard: rejects non-perspective identity matrix");
        check(!is_valid_projection_matrix4x4(nan_proj),
              "1P proj guard: rejects NaN projection matrix");
        check(!is_valid_projection_matrix4x4(nullptr),
              "1P proj guard: rejects null projection pointer");

        // 1b. ModelRenderCache::draw per-eye 1P stereo cache policy
        const auto m_non_fp = decide_mrc_fp_cache_action(true, false, 0.96f, true, true, false);
        check(!m_non_fp.suppress_weapon_fov && !m_non_fp.invalidate_cache,
              "MRC policy: non-1P world mesh is untouched");

        const auto m_vr_stale = decide_mrc_fp_cache_action(true, true, 0.96f, true, true, false);
        check(m_vr_stale.suppress_weapon_fov && m_vr_stale.invalidate_cache,
              "MRC policy: VR mode invalidates stale Theater/single-eye fpProjParams and suppresses weaponFov");

        const auto m_vr_clean = decide_mrc_fp_cache_action(true, true, 0.96f, true, false, true);
        check(m_vr_clean.suppress_weapon_fov && !m_vr_clean.invalidate_cache,
              "MRC policy: VR mode with clean per-eye cache suppresses weaponFov with zero cache churn");

        const auto m_vr_zero_fov = decide_mrc_fp_cache_action(true, true, 0.0f, true, true, false);
        check(!m_vr_zero_fov.suppress_weapon_fov && m_vr_zero_fov.invalidate_cache,
              "MRC policy: VR mode still invalidates stale non-null fpProjParams when fov=0");

        const auto m_theater_restore = decide_mrc_fp_cache_action(false, true, 0.96f, true, false, true);
        check(!m_theater_restore.suppress_weapon_fov && m_theater_restore.invalidate_cache,
              "MRC policy: return to Theater invalidates VR-only null cache once to restore flat 1P FOV");

        const auto m_theater_mixed = decide_mrc_fp_cache_action(false, true, 0.96f, true, true, true);
        check(!m_theater_mixed.suppress_weapon_fov && !m_theater_mixed.invalidate_cache,
              "MRC policy: Theater with main fpProjParams + null shadow pass never re-invalidates");

        // 1c. Auxiliary view (foregroundView / shadowCullView) double-HMD-rotation guard
        const float base_tf[16] = {
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            10.0f, 2.0f, 30.0f, 0,
        };
        float patched_right45[16]{};
        const swbf2vr::math::Quat q_right45 = swbf2vr::math::quat_from_yaw_rad(-0.78539816f);
        swbf2vr::math::compose_vr_camera_transform(base_tf, {0.03f, 0.0f, 0.0f}, q_right45, 1.0f, patched_right45);

        float fg_with_ads_offset[16]{};
        std::memcpy(fg_with_ads_offset, patched_right45, sizeof(fg_with_ads_offset));
        fg_with_ads_offset[12] += 0.015f;  // 15mm ADS/recoil offset (> 1e-3f exact check!)
        fg_with_ads_offset[13] -= 0.008f;

        float out_aux[16]{};
        check(resolve_unpatched_aux_view_transform(fg_with_ads_offset, patched_right45, base_tf, true, out_aux) &&
                  swbf2vr::engine::transforms_nearly_equal(out_aux, base_tf, 1e-5f),
              "aux view guard: un-bakes HMD 45-deg right turn from foregroundView even with 15mm ADS offset");

        check(!resolve_unpatched_aux_view_transform(base_tf, patched_right45, base_tf, true, out_aux) &&
                  swbf2vr::engine::transforms_nearly_equal(out_aux, base_tf, 1e-5f),
              "aux view guard: keeps already-unpatched auxiliary view untouched");

        float independent_tf[16]{};
        const swbf2vr::math::Quat q_left30 = swbf2vr::math::quat_from_yaw_rad(+0.52359878f);
        swbf2vr::math::compose_vr_camera_transform(base_tf, {2.0f, 0.0f, 0.0f}, q_left30, 1.0f, independent_tf);
        check(!resolve_unpatched_aux_view_transform(independent_tf, patched_right45, base_tf, true, out_aux) &&
                  swbf2vr::engine::transforms_nearly_equal(out_aux, independent_tf, 1e-5f),
              "aux view guard: preserves truly independent world-space auxiliary view");

        check(!resolve_unpatched_aux_view_transform(fg_with_ads_offset, patched_right45, base_tf, false, out_aux) &&
                  swbf2vr::engine::transforms_nearly_equal(out_aux, fg_with_ads_offset, 1e-5f),
              "aux view guard: no-op when camera patch was not matched");
    }

    // 2. VR HUD & Defeat/Continue/Pause menu overlay policy
    {
        using namespace swbf2vr::xr;

        BackbufferProbeResult frozen_opaque{};
        frozen_opaque.lit_count = 9u;
        frozen_opaque.corner_lit_count = 1u;
        frozen_opaque.avg_alpha = 1.0f;
        frozen_opaque.is_opaque_scene = true;

        BackbufferProbeResult fullscreen_opaque{};
        fullscreen_opaque.lit_count = 16u;
        fullscreen_opaque.corner_lit_count = 4u;
        fullscreen_opaque.avg_alpha = 1.0f;
        fullscreen_opaque.is_opaque_scene = true;

        BackbufferProbeResult hdr_hud_alpha1{};
        hdr_hud_alpha1.lit_count = 5u;
        hdr_hud_alpha1.corner_lit_count = 1u;
        hdr_hud_alpha1.avg_alpha = 1.0f;
        hdr_hud_alpha1.is_opaque_scene = true;

        BackbufferProbeResult clean_hud{};
        clean_hud.lit_count = 3u;
        clean_hud.corner_lit_count = 0u;
        clean_hud.avg_alpha = 0.2f;
        clean_hud.is_opaque_scene = false;

        // Disabled HUD -> always off
        const auto d_off = decide_vr_hud_overlay(false, false, true, clean_hud, 10u);
        check(!d_off.allow, "vr hud policy: disabled when want_vr_hud=false");

        // Menu / Defeat / Continue / Pause / Error screen (!aim_live): NEVER suppressed!
        const auto d_defeat = decide_vr_hud_overlay(true, false, true, fullscreen_opaque, 0u);
        check(d_defeat.allow && d_defeat.menu_dim > 0.50f,
              "vr hud policy: always shows Defeat/Continue/Pause menus in headset with readable dim backdrop");
        const auto d_menu_early = decide_vr_hud_overlay(true, false, false, frozen_opaque, 0u);
        check(d_menu_early.allow && d_menu_early.menu_dim > 0.50f,
              "vr hud policy: shows menu even before first probe completes");

        // Live gameplay (aim_live=true) with orig WVD MainTexture RTV cleared (>= 2 clears):
        // Allows HDR10_Float HUD (alpha=1.0 over black with 5/16 lit HUD elements)
        const auto d_cleared_hud = decide_vr_hud_overlay(true, true, true, hdr_hud_alpha1, 4u);
        check(d_cleared_hud.allow && near_f(d_cleared_hud.menu_dim, 0.0f),
              "vr hud policy: allows live gameplay HUD when MainTexture RTV is cleared");

        // Live gameplay (aim_live=true) even with orig RTV cleared still blocks full-screen opaque 3D scene
        const auto d_cleared_full = decide_vr_hud_overlay(true, true, true, fullscreen_opaque, 4u);
        check(!d_cleared_full.allow,
              "vr hud policy: still blocks unexpected 16/16 fullscreen opaque scene during gameplay");

        // Live gameplay (aim_live=true) WITHOUT orig RTV clears keeps strict opaque guard (LT3 protection)
        const auto d_uncleared_frozen = decide_vr_hud_overlay(true, true, true, frozen_opaque, 0u);
        check(!d_uncleared_frozen.allow,
              "vr hud policy: suppresses frozen opaque Theater scene during gameplay if MainTexture not cleared");

        // Live gameplay clean transparent HUD allowed even without orig RTV clears
        const auto d_clean = decide_vr_hud_overlay(true, true, true, clean_hud, 0u);
        check(d_clean.allow && near_f(d_clean.menu_dim, 0.0f),
              "vr hud policy: allows clean transparent HUD during gameplay");
    }
}

void test_fp_weapon_mesh_delta_and_skinning() {
    using namespace swbf2vr::math;
    constexpr float kDeg = 0.0174532925f;

    auto mul4 = [](const float a[16], const float b[16], float out[16]) {
        Mat4 ma{}, mb{};
        for (int i = 0; i < 16; ++i) {
            ma.m[i] = a[i];
            mb.m[i] = b[i];
        }
        const Mat4 r = mat4_mul(ma, mb);
        for (int i = 0; i < 16; ++i) {
            out[i] = r.m[i];
        }
    };

    const float world0[16] = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        121.96f, 28.19f, 754.15f, 0,
    };

    // 1. Hand 6DOF placement, turn invariance, lower-than-chin height, and inverse consistency
    {
        const Vec3 anchor{0.40f, 0.05f, 0.10f};
        const Vec3 head{0.58f, 0.03f, 0.06f};  // 18cm off anchor (matches Live Test #10 rel_xr)
        // Player holds right controller naturally at chest height: 18cm right, 32cm below eyes, 35cm forward
        const Vec3 hand{head.x + 0.18f, head.y - 0.32f, head.z - 0.35f};

        for (float turn_deg : {-90.0f, -60.0f, 0.0f, 60.0f, 90.0f}) {
            const float hy = turn_deg * kDeg;
            const float hp = -8.0f * kDeg;
            const float hr = 12.0f * kDeg;
            const Quat q_hand = mul(mul(quat_from_yaw_rad(hy), quat_from_pitch_rad(hp)), quat_from_roll_rad(hr));

            float base_tf[16]{};
            compose_vr_camera_transform(world0, {0, 0, 0},
                                        mul(quat_from_yaw_rad(hy), quat_from_pitch_rad(hp)), 1.0f, base_tf);

            FirstPersonWeaponDelta d{};
            d.head_offset_world = {head.x - anchor.x, head.y - anchor.y, head.z - anchor.z};
            d.hand_offset_from_head = {hand.x - head.x, hand.y - head.y, hand.z - head.z};
            d.aim_yaw_rad = hy;
            d.aim_pitch_rad = hp;
            d.hand_roll_rad = hr;
            d.base_y_offset = -0.12f;
            d.base_z_offset = -0.06f;
            d.cancel_head_translation = true;
            d.apply_hand_6dof = true;
            d.lock_grip_to_hand = true;
            d.hand_orient = q_hand;

            float wd[16]{}, inv_wd[16]{};
            check(compute_first_person_weapon_mesh_delta(base_tf, d, 1.0f, wd, inv_wd),
                  "1P mesh delta: non-identity in Hand 6DOF");

            // wd * inv_wd == Identity (3x3 exact to 1e-5f; translation cancels ~156m float32 terms at 754m world coord)
            float prod[16]{};
            mul4(wd, inv_wd, prod);
            bool is_id = true;
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    const float want = (r == c) ? 1.0f : 0.0f;
                    const float tol = (r == 3 && c < 3) ? 5e-4f : 1e-5f;
                    if (!near_f(prod[r * 4 + c], want, tol)) {
                        is_id = false;
                    }
                }
            }
            check(is_id, "1P mesh delta: world_delta * inv_world_delta == Identity");

            // Transform Frostbite's original grip point (0.15, -0.18, -0.32) in base_tf space to world space
            const float grip_orig[3] = {
                0.15f * base_tf[0] - 0.18f * base_tf[4] - 0.32f * base_tf[8] + base_tf[12],
                0.15f * base_tf[1] - 0.18f * base_tf[5] - 0.32f * base_tf[9] + base_tf[13],
                0.15f * base_tf[2] - 0.18f * base_tf[6] - 0.32f * base_tf[10] + base_tf[14],
            };
            float grip_new[3]{};
            transform_frostbite_point3(grip_orig, wd, grip_new);
            float grip_rt[3]{};
            transform_frostbite_point3(grip_new, inv_wd, grip_rt);
            check(near_f(grip_rt[0], grip_orig[0], 5e-4f) &&
                      near_f(grip_rt[1], grip_orig[1], 5e-4f) &&
                      near_f(grip_rt[2], grip_orig[2], 5e-4f),
                  "1P mesh delta: round-trip transform via world_delta and inv_world_delta matches original point");

            // Live player head in world space is world0.pos + (head - anchor)
            const float head_w[3] = {
                world0[12] + (head.x - anchor.x),
                world0[13] + (head.y - anchor.y),
                world0[14] + (head.z - anchor.z),
            };
            // Expected grip = player hand + world-up bias (-0.06m) + 6cm forward along hand barrel
            const Vec3 fwd_off = rotate_vec3(q_hand, {0.0f, 0.0f, -0.06f});
            const float want_x = world0[12] + (hand.x - anchor.x) + fwd_off.x;
            const float want_y = world0[13] + (hand.y - anchor.y) - 0.06f + fwd_off.y;
            const float want_z = world0[14] + (hand.z - anchor.z) + fwd_off.z;

            check(near_f(grip_new[0], want_x, 1e-3f) &&
                      near_f(grip_new[1], want_y, 1e-3f) &&
                      near_f(grip_new[2], want_z, 1e-3f),
                  "1P mesh delta: grip stays anchored at physical hand across +-90 deg turns");

            // Must sit well below chin height (< -0.25m below eyes) and never pass through head
            const float rel_y = grip_new[1] - head_w[1];
            const float rel_xz = std::hypot(grip_new[0] - head_w[0], grip_new[2] - head_w[2]);
            check(rel_y < -0.25f && rel_xz > 0.25f,
                  "1P mesh delta: weapon sits lower than chin and clear of head on left/right turns");
        }
    }

    // 2. Left-handed Hand 6DOF places grip accurately at the left hand (no right-hand residual offset)
    {
        float base_tf[16]{};
        std::memcpy(base_tf, world0, sizeof(base_tf));
        FirstPersonWeaponDelta d{};
        d.hand_offset_from_head = {-0.20f, -0.32f, -0.35f};  // Left hand
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.06f;
        d.cancel_head_translation = true;
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = true;
        d.left_handed = true;
        d.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};

        float wd[16]{};
        compute_first_person_weapon_mesh_delta(base_tf, d, 1.0f, wd);
        const float grip_orig[3] = {world0[12] + 0.15f, world0[13] - 0.18f, world0[14] - 0.32f};
        float grip_new[3]{};
        transform_frostbite_point3(grip_orig, wd, grip_new);
        check(near_f(grip_new[0] - world0[12], -0.20f, 1e-3f) &&
                  near_f(grip_new[1] - world0[13], -0.38f, 1e-3f) &&
                  near_f(grip_new[2] - world0[14], -0.41f, 1e-3f),
              "1P mesh delta: left-handed grip lands accurately on left hand");
    }

    // 3. Head/chin clearance cylinder pushes inside-skull hand out, while preserving normal ADS
    {
        float base_tf[16]{};
        std::memcpy(base_tf, world0, sizeof(base_tf));
        FirstPersonWeaponDelta d_clip{};
        d_clip.hand_offset_from_head = {0.02f, -0.08f, -0.05f};  // Inside head!
        d_clip.base_y_offset = 0.0f;
        d_clip.base_z_offset = 0.0f;
        d_clip.cancel_head_translation = true;
        d_clip.apply_hand_6dof = true;
        d_clip.lock_grip_to_hand = true;
        d_clip.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};

        float wd_clip[16]{};
        compute_first_person_weapon_mesh_delta(base_tf, d_clip, 1.0f, wd_clip);
        const float grip_orig[3] = {world0[12] + 0.15f, world0[13] - 0.18f, world0[14] - 0.32f};
        float grip_clip[3]{};
        transform_frostbite_point3(grip_orig, wd_clip, grip_clip);
        const float r_clip = std::hypot(grip_clip[0] - world0[12], grip_clip[2] - world0[14]);
        check(r_clip >= 0.219f, "1P mesh delta: head-clearance guard prevents grip from clipping inside head");

        // Normal ADS (~30cm in front of right eye) stays completely unmodified
        FirstPersonWeaponDelta d_ads = d_clip;
        d_ads.hand_offset_from_head = {0.05f, -0.05f, -0.30f};
        float wd_ads[16]{};
        compute_first_person_weapon_mesh_delta(base_tf, d_ads, 1.0f, wd_ads);
        float grip_ads[3]{};
        transform_frostbite_point3(grip_orig, wd_ads, grip_ads);
        check(near_f(grip_ads[0] - world0[12], 0.05f, 1e-4f) &&
                  near_f(grip_ads[1] - world0[13], -0.05f, 1e-4f) &&
                  near_f(grip_ads[2] - world0[14], -0.30f, 1e-4f),
              "1P mesh delta: head-clearance guard does not interfere with ADS sight alignment");
    }

    // 4. Frostbite LinearTransform + Skinned 3x4 bone matrix helpers match p_world * M_world_delta exactly
    {
        float base_tf[16]{};
        compose_vr_camera_transform(world0, {0, 0, 0}, quat_from_yaw_rad(25.0f * kDeg), 1.0f, base_tf);
        FirstPersonWeaponDelta d{};
        d.head_offset_world = {0.10f, -0.05f, 0.08f};
        d.hand_offset_from_head = {0.16f, -0.30f, -0.34f};
        d.aim_yaw_rad = 25.0f * kDeg;
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.06f;
        d.cancel_head_translation = true;
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = true;
        d.hand_orient = mul(mul(quat_from_yaw_rad(32.0f * kDeg), quat_from_pitch_rad(-11.0f * kDeg)),
                            quat_from_roll_rad(18.0f * kDeg));

        float wd[16]{};
        compute_first_person_weapon_mesh_delta(base_tf, d, 1.0f, wd);

        // Rigid LinearTransform preserves w-lane padding and orthonormality
        float rigid_src[16] = {
            0.0f, 0.0f, -1.0f, 7.0f,
            0.0f, 1.0f,  0.0f, 8.0f,
            1.0f, 0.0f,  0.0f, 9.0f,
            122.1f, 28.0f, 753.8f, 1.0f,
        };
        float rigid_dst[16]{};
        transform_frostbite_linear_transform(rigid_src, wd, rigid_dst);
        check(swbf2vr::engine::is_orthonormal_transform4x4(rigid_dst) &&
                  near_f(rigid_dst[3], 7.0f) && near_f(rigid_dst[7], 8.0f) &&
                  near_f(rigid_dst[11], 9.0f) && near_f(rigid_dst[15], 1.0f),
              "1P mesh helper: LinearTransform stays orthonormal and preserves w-lane padding");

        // Skinned 3x4 bone matrix (both absolute world bones and BoneOrigin-relative bones)
        const Quat qb = normalize(mul(quat_from_yaw_rad(-40.0f * kDeg), quat_from_pitch_rad(15.0f * kDeg)));
        const Vec3 bx = rotate_vec3(qb, {1, 0, 0});
        const Vec3 by = rotate_vec3(qb, {0, 1, 0});
        const Vec3 bz = rotate_vec3(qb, {0, 0, 1});
        const float origin_old[3] = {121.9f, 28.1f, 754.0f};
        const float bone_rel[12] = {
            bx.x, by.x, bz.x, 0.14f,
            bx.y, by.y, bz.y, -0.17f,
            bx.z, by.z, bz.z, -0.30f,
        };
        const float bone_abs[12] = {
            bx.x, by.x, bz.x, origin_old[0] + 0.14f,
            bx.y, by.y, bz.y, origin_old[1] - 0.17f,
            bx.z, by.z, bz.z, origin_old[2] - 0.30f,
        };
        const float v[3] = {0.07f, -0.03f, -0.25f};
        auto eval_bone = [](const float b[12], const float pt[3], const float org[3], float out[3]) {
            out[0] = b[0] * pt[0] + b[1] * pt[1] + b[2] * pt[2] + b[3] + (org ? org[0] : 0.0f);
            out[1] = b[4] * pt[0] + b[5] * pt[1] + b[6] * pt[2] + b[7] + (org ? org[1] : 0.0f);
            out[2] = b[8] * pt[0] + b[9] * pt[1] + b[10] * pt[2] + b[11] + (org ? org[2] : 0.0f);
        };

        float p_old[3]{}, p_expected[3]{};
        eval_bone(bone_abs, v, nullptr, p_old);
        transform_frostbite_point3(p_old, wd, p_expected);

        // Case A: absolute world-space bone (boneOriginPtr == nullptr)
        float bone_abs_new[12]{}, p_abs_new[3]{};
        transform_frostbite_bone_3x4(bone_abs, wd, true, bone_abs_new);
        eval_bone(bone_abs_new, v, nullptr, p_abs_new);
        check(near_f(p_abs_new[0], p_expected[0], 1e-4f) &&
                  near_f(p_abs_new[1], p_expected[1], 1e-4f) &&
                  near_f(p_abs_new[2], p_expected[2], 1e-4f),
              "1P mesh helper: absolute 3x4 skinning bone matches p_world * M_world_delta exactly");

        // Case B: origin-relative bone (boneOriginPtr != nullptr)
        float bone_rel_new[12]{}, origin_new[3]{}, p_rel_new[3]{};
        transform_frostbite_bone_3x4(bone_rel, wd, false, bone_rel_new);
        transform_frostbite_point3(origin_old, wd, origin_new);
        eval_bone(bone_rel_new, v, origin_new, p_rel_new);
        check(near_f(p_rel_new[0], p_expected[0], 1e-4f) &&
                  near_f(p_rel_new[1], p_expected[1], 1e-4f) &&
                  near_f(p_rel_new[2], p_expected[2], 1e-4f),
              "1P mesh helper: BoneOrigin-relative 3x4 skinning bone matches p_world * M_world_delta exactly");
    }
}

void test_dx11_shader_guard_validation() {
    using namespace swbf2vr::hooks;

    // 1. Exact corrupted pointers observed in all real crash dumps (LT6, LT11, LT13) are rejected.
    check(!is_canonical_aligned_user_ptr(0x27FE79AED1BB9542ull), "dx11 guard rejects LT11 exit garbage ptr");
    check(!is_canonical_aligned_user_ptr(0xB26C093BF7A73D2Bull), "dx11 guard rejects LT13 startup VS garbage ptr");
    check(!is_canonical_aligned_user_ptr(0xF1D71CA33AA89DE7ull), "dx11 guard rejects non-canonical high ptr");
    check(!is_canonical_aligned_user_ptr(0x00000000E9EBA226ull), "dx11 guard rejects unaligned low ptr");
    check(!is_canonical_aligned_user_ptr(0x0ull), "dx11 guard rejects null as aligned ptr");
    check(!is_canonical_aligned_user_ptr(0x1000ull), "dx11 guard rejects low guard-page ptr");
    check(!is_canonical_aligned_user_ptr(0x00007FFFFFFF0000ull), "dx11 guard rejects upper canonical boundary");
    check(is_canonical_aligned_user_ptr(0x0000000057DA5E98ull), "dx11 guard accepts valid 8-byte-aligned heap ptr");

    // 2. Vtable validation separates real D3D11/wrapper COM shaders from reused game-heap objects & garbage.
    const uintptr_t d3d_b = 0x7FFB9D050000ull, d3d_e = 0x7FFB9D2B0000ull;
    const uintptr_t game_b = 0x140000000ull, game_e = 0x144A00000ull;
    const uintptr_t cached_ps = 0x7FFB9D20C680ull;
    check(is_valid_d3d11_shader_vtable_candidate(cached_ps, cached_ps, d3d_b, d3d_e, game_b, game_e, true),
          "dx11 guard accepts cached d3d11 PS vtable");
    check(is_valid_d3d11_shader_vtable_candidate(0x7FFB9D210000ull, 0, d3d_b, d3d_e, game_b, game_e, true),
          "dx11 guard accepts vtable inside d3d11.dll range");
    check(is_valid_d3d11_shader_vtable_candidate(0x7FFB88101000ull, cached_ps, d3d_b, d3d_e, game_b, game_e, true),
          "dx11 guard allows third-party wrapper DLL vtable");
    check(!is_valid_d3d11_shader_vtable_candidate(0x143015DF8ull, cached_ps, d3d_b, d3d_e, game_b, game_e, true),
          "dx11 guard rejects reused Frostbite game-exe C++ vtable");
    check(!is_valid_d3d11_shader_vtable_candidate(0x0000000049583CA0ull, cached_ps, d3d_b, d3d_e, game_b, game_e, false),
          "dx11 guard rejects non-module heap/garbage value");
    check(!is_valid_d3d11_shader_vtable_candidate(0x0000000013B196C0ull, cached_ps, d3d_b, d3d_e, game_b, game_e, false),
          "dx11 guard rejects LT12 0x30-byte pool freelist chain pointer");

    // 3. Direct COM shader pinning in Pass 2 Dx11StateTransitionBlock eliminates double-deref UAF.
    struct FakeShaderCom {
        uintptr_t vtbl = 0;
    };
    FakeShaderCom com_ps{0x7FFB9D20C680ull};
    FakeShaderCom com_vs{0x7FFB9D20C700ull};
    FakeShaderCom com_hs{0x7FFB9D20C780ull};
    FakeShaderCom com_ds{0x7FFB9D20C800ull};
    FakeShaderCom com_unheld{0x7FFB9D20C880ull};  // Not in Pass 1 held_refs -> must NOT be pinned!

    uintptr_t wrapper_ps_slot = reinterpret_cast<uintptr_t>(&com_ps);
    uintptr_t wrapper_vs_slot = reinterpret_cast<uintptr_t>(&com_vs);
    uintptr_t wrapper_hs_slot = reinterpret_cast<uintptr_t>(&com_hs);
    uintptr_t wrapper_ds_slot = reinterpret_cast<uintptr_t>(&com_ds);
    uintptr_t wrapper_null_slot = 0u;
    uintptr_t wrapper_unheld_slot = reinterpret_cast<uintptr_t>(&com_unheld);

    // Build a synthetic Frostbite Pass-2 command buffer matching exact byte offsets:
    //   Node 0: cmd_PSSetShader (0x20 bytes, slot @ +0x10)
    //   Node 1: non-shader cmd  (0x18 bytes, untouched)
    //   Node 2: cmd_VSSetShader (0x30 bytes, slot @ +0x20, metadata @ +0x10/+0x18/+0x28 preserved)
    //   Node 3: cmd_HSSetShader (0x20 bytes, slot @ +0x10)
    //   Node 4: cmd_DSSetShader (0x20 bytes, slot @ +0x10)
    //   Node 5: cmd_PSSetShader with *slot == nullptr (must remain original fn)
    //   Node 6: cmd_VSSetShader with unheld COM ref (must remain original fn)
    alignas(16) uint8_t block_buf[0x120]{};
    const uintptr_t base = reinterpret_cast<uintptr_t>(block_buf);
    const uintptr_t n0 = base + 0x00u;
    const uintptr_t n1 = base + 0x20u;
    const uintptr_t n2 = base + 0x38u;
    const uintptr_t n3 = base + 0x68u;
    const uintptr_t n4 = base + 0x88u;
    const uintptr_t n5 = base + 0xA8u;
    const uintptr_t n6 = base + 0xC8u;

    Dx11StateBlockRewriteConfig cfg{};
    cfg.cmd_ps_fn = 0x14165D140ull;
    cfg.cmd_vs_fn = 0x14165D100ull;
    cfg.cmd_hs_fn = 0x14165CD30ull;
    cfg.cmd_ds_fn = 0x14165C9F0ull;
    cfg.direct_ps_fn = 0x180001100ull;
    cfg.direct_vs_fn = 0x180001200ull;
    cfg.direct_hs_fn = 0x180001300ull;
    cfg.direct_ds_fn = 0x180001400ull;
    cfg.d3d11_base = d3d_b;
    cfg.d3d11_end = d3d_e;
    cfg.game_base = game_b;
    cfg.game_end = game_e;
    cfg.skip_module_query = true;

    auto w64 = [](uintptr_t addr, uintptr_t val) {
        *reinterpret_cast<uintptr_t*>(addr) = val;
    };
    auto r64 = [](uintptr_t addr) -> uintptr_t {
        return *reinterpret_cast<const uintptr_t*>(addr);
    };

    w64(n0 + 0x00, cfg.cmd_ps_fn); w64(n0 + 0x08, n1); w64(n0 + 0x10, reinterpret_cast<uintptr_t>(&wrapper_ps_slot));
    w64(n1 + 0x00, 0x14165CC60ull); w64(n1 + 0x08, n2); w64(n1 + 0x10, 4u);
    w64(n2 + 0x00, cfg.cmd_vs_fn); w64(n2 + 0x08, n3); w64(n2 + 0x10, 0xAAAA1111ull); w64(n2 + 0x18, 0xBBBB2222ull);
    w64(n2 + 0x20, reinterpret_cast<uintptr_t>(&wrapper_vs_slot)); w64(n2 + 0x28, 0xCCCC3333ull);
    w64(n3 + 0x00, cfg.cmd_hs_fn); w64(n3 + 0x08, n4); w64(n3 + 0x10, reinterpret_cast<uintptr_t>(&wrapper_hs_slot));
    w64(n4 + 0x00, cfg.cmd_ds_fn); w64(n4 + 0x08, n5); w64(n4 + 0x10, reinterpret_cast<uintptr_t>(&wrapper_ds_slot));
    w64(n5 + 0x00, cfg.cmd_ps_fn); w64(n5 + 0x08, n6); w64(n5 + 0x10, reinterpret_cast<uintptr_t>(&wrapper_null_slot));
    w64(n6 + 0x00, cfg.cmd_vs_fn); w64(n6 + 0x08, 0u); w64(n6 + 0x20, reinterpret_cast<uintptr_t>(&wrapper_unheld_slot));

    const uintptr_t held_refs[4] = {
        reinterpret_cast<uintptr_t>(&com_ps),
        reinterpret_cast<uintptr_t>(&com_vs),
        reinterpret_cast<uintptr_t>(&com_hs),
        reinterpret_cast<uintptr_t>(&com_ds),
    };

    const size_t pinned = rewrite_state_block_shader_commands(
        n0, base, base + sizeof(block_buf), held_refs, 4u, cfg);
    check(pinned == 4u, "dx11 state-block rewrite pins exactly the 4 held non-null PS/VS/HS/DS shaders");

    // Simulate Frostbite immediately freeing/corrupting all 4 C++ shader wrappers afterward!
    wrapper_ps_slot = 0x27FE79AED1BB9542ull;
    wrapper_vs_slot = 0xB26C093BF7A73D2Bull;
    wrapper_hs_slot = 0x0000000013B19690ull;
    wrapper_ds_slot = 0xF1D71CA33AA89DE7ull;

    check(r64(n0 + 0x00) == cfg.direct_ps_fn && r64(n0 + 0x10) == reinterpret_cast<uintptr_t>(&com_ps),
          "dx11 state-block rewrite pins direct COM PS ptr immune to freed wrapper");
    check(r64(n1 + 0x00) == 0x14165CC60ull && r64(n1 + 0x10) == 4u,
          "dx11 state-block rewrite leaves non-shader command untouched");
    check(r64(n2 + 0x00) == cfg.direct_vs_fn && r64(n2 + 0x20) == reinterpret_cast<uintptr_t>(&com_vs) &&
              r64(n2 + 0x10) == 0xAAAA1111ull && r64(n2 + 0x18) == 0xBBBB2222ull && r64(n2 + 0x28) == 0xCCCC3333ull,
          "dx11 state-block rewrite pins direct COM VS ptr at +0x20 while preserving surrounding fields");
    check(r64(n3 + 0x00) == cfg.direct_hs_fn && r64(n3 + 0x10) == reinterpret_cast<uintptr_t>(&com_hs),
          "dx11 state-block rewrite pins direct COM HS ptr immune to freed wrapper");
    check(r64(n4 + 0x00) == cfg.direct_ds_fn && r64(n4 + 0x10) == reinterpret_cast<uintptr_t>(&com_ds),
          "dx11 state-block rewrite pins direct COM DS ptr immune to freed wrapper");
    check(r64(n5 + 0x00) == cfg.cmd_ps_fn && r64(n5 + 0x10) == reinterpret_cast<uintptr_t>(&wrapper_null_slot),
          "dx11 state-block rewrite keeps NULL shader slot on original handler");
    check(r64(n6 + 0x00) == cfg.cmd_vs_fn && r64(n6 + 0x20) == reinterpret_cast<uintptr_t>(&wrapper_unheld_slot),
          "dx11 state-block rewrite refuses to pin COM ptr absent from Pass 1 held_refs");

    // 4. EmitStateBlock pre-call sanitization catches freed 0x60-byte slab freelist wrappers
    //    and corrupt COM pointers BEFORE EmitStateSlot calls AddRef() (post-victory menu crash 0x141663FC1).
    {
        struct FakeVtable {
            uintptr_t qi = 0;
            uintptr_t addref = 0x7FFB9D101010ull;
            uintptr_t release = 0x7FFB9D101050ull;
        };
        alignas(16) FakeVtable fake_d3d_vtbls[7]{};
        const uintptr_t fake_d3d_b = reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[0]);
        const uintptr_t fake_d3d_e = fake_d3d_b + sizeof(fake_d3d_vtbls);

        struct FakeComObj {
            uintptr_t vtbl = 0;
        };
        FakeComObj ds_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[0])};
        FakeComObj hs_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[1])};
        FakeComObj vs_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[3])};
        FakeComObj il_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[4])};
        FakeComObj bs_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[5])};
        FakeComObj dss_com{reinterpret_cast<uintptr_t>(&fake_d3d_vtbls[6])};

        // Reproduce exact Frostbite 0x60-byte slab freelist chain from swbf2vr_crash.log:
        //   node0 (0x13B31530) -> node1 (0x13B31590) -> node2 (0x13B315F0), node2+8 = 0x13048B01 (NX data).
        alignas(16) uint8_t slab_pool[3 * 0x60]{};
        const uintptr_t node0 = reinterpret_cast<uintptr_t>(slab_pool + 0x00);
        const uintptr_t node1 = reinterpret_cast<uintptr_t>(slab_pool + 0x60);
        const uintptr_t node2 = reinterpret_cast<uintptr_t>(slab_pool + 0xC0);
        *reinterpret_cast<uintptr_t*>(node0) = node1;
        *reinterpret_cast<uintptr_t*>(node1) = node2;
        *reinterpret_cast<uintptr_t*>(node2 + 0x08) = 0x13048B01ull;

        uintptr_t ds_wrapper = reinterpret_cast<uintptr_t>(&ds_com);
        uintptr_t hs_wrapper = reinterpret_cast<uintptr_t>(&hs_com);
        uintptr_t vs_wrapper_hdr[2] = {reinterpret_cast<uintptr_t>(&vs_com), 0x123456789ABCDEF0ull};

        uintptr_t slot0_ds = reinterpret_cast<uintptr_t>(&ds_wrapper);
        uintptr_t slot1_hs = reinterpret_cast<uintptr_t>(&hs_wrapper);
        uintptr_t slot2_ps_freelist = node0;
        alignas(16) uintptr_t slot3_vs_il[4] = {
            reinterpret_cast<uintptr_t>(&il_com), 0u,
            reinterpret_cast<uintptr_t>(vs_wrapper_hdr), 0u,
        };
        alignas(16) uintptr_t slot4_bs[6] = {reinterpret_cast<uintptr_t>(&bs_com), 0u, 0u, 0u, 0u, 0u};
        alignas(16) uintptr_t slot5_dss[4] = {reinterpret_cast<uintptr_t>(&dss_com), 0u, 0u, 0u};

        uint64_t old_hashes[21]{};
        uint64_t new_hashes[21]{};
        uintptr_t old_slots[21]{};
        uintptr_t new_slots[21]{};
        for (int i = 0; i < 6; ++i) {
            old_hashes[i] = 100u + static_cast<uint64_t>(i);
            new_hashes[i] = 200u + static_cast<uint64_t>(i);
        }
        new_slots[0] = reinterpret_cast<uintptr_t>(&slot0_ds);
        new_slots[1] = reinterpret_cast<uintptr_t>(&slot1_hs);
        new_slots[2] = reinterpret_cast<uintptr_t>(&slot2_ps_freelist);
        new_slots[3] = reinterpret_cast<uintptr_t>(slot3_vs_il);
        new_slots[4] = reinterpret_cast<uintptr_t>(slot4_bs);
        new_slots[5] = reinterpret_cast<uintptr_t>(slot5_dss);
        old_slots[3] = 0x0000000100000000ull;  // Unmapped canonical old_slots[3] must be nulled safely.

        struct FakeEmitDesc {
            uintptr_t old_hashes;
            uintptr_t old_slots;
            uintptr_t new_hashes;
            uintptr_t new_slots;
            uintptr_t cmd_stream;
            uint32_t num_slots;
        } desc{
            reinterpret_cast<uintptr_t>(old_hashes),
            reinterpret_cast<uintptr_t>(old_slots),
            reinterpret_cast<uintptr_t>(new_hashes),
            reinterpret_cast<uintptr_t>(new_slots),
            0u,
            21u,
        };

        Dx11EmitStateBlockSanitizeConfig scfg{};
        scfg.d3d11_base = fake_d3d_b;
        scfg.d3d11_end = fake_d3d_e;
        scfg.game_base = game_b;
        scfg.game_end = game_e;
        scfg.skip_module_query = true;

        Dx11SanitizedSlotReport report{};
        uintptr_t discovered[7]{};
        const size_t n_bad = sanitize_emit_state_block_desc(
            reinterpret_cast<uintptr_t>(&desc), scfg, &report, discovered);
        check(n_bad == 1u, "EmitStateBlock sanitizer catches exactly the freed slab-freelist PS slot");
        check(new_slots[2] == 0u, "EmitStateBlock sanitizer nulls corrupted stack-local new_slots[2]");
        check(new_slots[0] != 0u && new_slots[1] != 0u && new_slots[3] != 0u &&
                  new_slots[4] != 0u && new_slots[5] != 0u,
              "EmitStateBlock sanitizer preserves all valid DS/HS/VS/IL/Blend/DSS slots");
        check(old_slots[3] == 0u, "EmitStateBlock sanitizer safely clears unreadable old_slots[3]");
        check(report.slot_index == 2u && report.wrapper_ptr == node0 &&
                  report.com_ptr == node1 && report.vtbl_ptr == node2,
              "EmitStateBlock sanitizer reports exact freed slab freelist chain");
        check(discovered[0] == ds_com.vtbl && discovered[1] == hs_com.vtbl &&
                  discovered[3] == vs_com.vtbl && discovered[4] == il_com.vtbl &&
                  discovered[5] == bs_com.vtbl && discovered[6] == dss_com.vtbl,
              "EmitStateBlock sanitizer discovers valid D3D11 vtables for caching");

        // Second pass (same ctx_desc after Pass 1 nulled new_slots[2]) must find 0 errors.
        check(sanitize_emit_state_block_desc(reinterpret_cast<uintptr_t>(&desc), scfg) == 0u,
              "EmitStateBlock sanitizer is idempotent on Pass 2");

        // Valid NULL shaders (*wrapper == nullptr) and unchanged-hash bad slots must be allowed/ignored.
        uintptr_t null_shader_wrapper = 0u;
        uintptr_t slot0_null_shader = reinterpret_cast<uintptr_t>(&null_shader_wrapper);
        new_slots[0] = reinterpret_cast<uintptr_t>(&slot0_null_shader);
        old_hashes[2] = new_hashes[2];  // Unchanged hash -> skipped by EmitStateBlock
        new_slots[2] = reinterpret_cast<uintptr_t>(&slot2_ps_freelist);
        check(sanitize_emit_state_block_desc(reinterpret_cast<uintptr_t>(&desc), scfg) == 0u &&
                  new_slots[0] != 0u && new_slots[2] != 0u,
              "EmitStateBlock sanitizer permits valid NULL shader and ignores unchanged-hash slots");

        // Reject NULL wrapper ptr (would deref [0] in EmitStateSlot), reused game-exe vtable in VS,
        // non-canonical BlendState COM ptr, and unmapped canonical DepthStencilState COM ptr.
        uintptr_t null_wrapper_slot = 0u;
        FakeComObj reused_game_obj{0x143015DF8ull};
        uintptr_t bad_vs_hdr[2] = {reinterpret_cast<uintptr_t>(&reused_game_obj), 0u};
        alignas(16) uintptr_t bad_slot3[4] = {
            reinterpret_cast<uintptr_t>(&il_com), 0u,
            reinterpret_cast<uintptr_t>(bad_vs_hdr), 0u,
        };
        alignas(16) uintptr_t bad_slot4[6] = {0x27FE79AED1BB9542ull, 0u, 0u, 0u, 0u, 0u};
        alignas(16) uintptr_t bad_slot5[4] = {0x0000000100000000ull, 0u, 0u, 0u};
        new_slots[0] = reinterpret_cast<uintptr_t>(&null_wrapper_slot);
        new_slots[3] = reinterpret_cast<uintptr_t>(bad_slot3);
        new_slots[4] = reinterpret_cast<uintptr_t>(bad_slot4);
        new_slots[5] = reinterpret_cast<uintptr_t>(bad_slot5);
        const size_t n_multi = sanitize_emit_state_block_desc(reinterpret_cast<uintptr_t>(&desc), scfg);
        check(n_multi == 4u && new_slots[0] == 0u && new_slots[3] == 0u &&
                  new_slots[4] == 0u && new_slots[5] == 0u,
              "EmitStateBlock sanitizer rejects null wrapper, reused game-exe VS, garbage BS, and unmapped DSS");
    }
}

void test_vr_death_camera_comfort_stabilizer() {
    using namespace swbf2vr::math;
    constexpr float kDeg = 0.0174532925f;
    constexpr float kDt = 1.0f / 90.0f;

    auto make_cam_tf = [](float yaw, float pitch, float roll, Vec3 pos, float out[16]) {
        const Quat q = normalize(mul(mul(quat_from_yaw_rad(yaw), quat_from_pitch_rad(pitch)), quat_from_roll_rad(roll)));
        const Vec3 r = rotate_vec3(q, {1, 0, 0});
        const Vec3 u = rotate_vec3(q, {0, 1, 0});
        const Vec3 b = rotate_vec3(q, {0, 0, 1});
        out[0] = r.x;  out[1] = r.y;  out[2] = r.z;  out[3] = 0.0f;
        out[4] = u.x;  out[5] = u.y;  out[6] = u.z;  out[7] = 0.0f;
        out[8] = b.x;  out[9] = b.y;  out[10] = b.z; out[11] = 0.0f;
        out[12] = pos.x; out[13] = pos.y; out[14] = pos.z; out[15] = 0.0f;
    };

    // 1. Normal 1P infantry walking, jumping, and looking sharply up/down (+/-65 deg): 100% pass-through.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        bool any_active = false;
        for (int i = 0; i < 120; ++i) {
            const float t = i * kDt;
            const float y = 28.2f + std::sin(t * 6.0f) * 0.45f;  // Jumping arc while alive & aim_matched
            // Sweep pitch all the way across +/-65 deg (up_g.y drops to cos(65)=0.42 while roll==0!).
            const float pitch = 65.0f * kDeg * std::sin(t * 3.0f);
            make_cam_tf(0.3f + 0.4f * t, pitch, 0.0f, {100.0f + t * 5.0f, y, 500.0f}, raw);
            const auto res = stab.update(raw, kDt, true, true, out);
            if (res.active) any_active = true;
            check(near_f(out[12], raw[12], 1e-5f) && near_f(out[13], raw[13], 1e-5f),
                  "normal 1P infantry X/Y passes through untouched even at +/-65 deg pitch");
        }
        check(!any_active, "normal 1P infantry walking/jumping/looking up-down never triggers death stabilizer");
    }

    // 2. Normal 3P walking (aim_live=1, aim_matched=0, upright calm camera, even pitched +/-45 deg): never falsely triggers.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        make_cam_tf(0.0f, 0.0f, 0.0f, {50.0f, 10.0f, 50.0f}, raw);
        stab.update(raw, kDt, true, true, out);
        bool any_active = false;
        for (int i = 1; i <= 90; ++i) {
            const float t = i * kDt;
            make_cam_tf(0.2f * t, -45.0f * kDeg, 0.0f, {50.0f + t * 3.0f, 10.0f + 0.05f * std::sin(t * 4.0f), 50.0f}, raw);
            if (stab.update(raw, kDt, true, false, out).active) {
                any_active = true;
            }
        }
        check(!any_active, "normal upright 3P walking (even looking down 45 deg) never triggers death stabilizer");
    }

    // 3. Infantry death ragdoll: violent 1.5m drop + rapid up/down floor bounce + 45 deg roll + pitch whip.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        // Prime 30 calm infantry frames at standing eye height y = 28.20 m
        for (int i = 0; i < 30; ++i) {
            make_cam_tf(0.4f, 0.05f, 0.0f, {135.0f, 28.20f, 743.0f}, raw);
            stab.update(raw, kDt, true, true, out);
        }
        // Simulate 10.0s (900 frames) of violent ragdoll collapse + full 180-deg semicircle orbit
        // around the fallen body (exactly matching Frostbite's ~10s SWBF2 death/killer camera).
        float max_roll_out = 0.0f;
        float max_pos_drift = 0.0f;
        float max_yaw_drift = 0.0f;
        float peak_vig = 0.0f;
        bool engaged_on_frame0 = false;
        bool all_locked = true;
        for (int i = 0; i < 900; ++i) {
            const float t = (i + 1) * kDt;
            const float drop = std::min(1.5f, t * 5.0f);
            const float bounce = (t < 1.5f) ? (0.35f * std::sin(t * 28.0f)) : 0.0f;
            const float raw_y = 28.20f - drop + bounce;
            const float arc = std::min(3.14159265f, t * 0.35f);  // Full 180-deg semicircle orbit
            const float raw_x = 135.0f + 3.0f * std::sin(arc);
            const float raw_z = 743.0f + 3.0f * (1.0f - std::cos(arc));
            const float raw_roll = (t < 1.5f) ? (45.0f * kDeg * std::sin(t * 12.0f + 0.8f)) : 0.0f;
            const float raw_pitch = (t < 1.5f) ? (50.0f * kDeg * std::cos(t * 16.0f)) : (-0.35f);
            const float raw_yaw = 0.4f + arc;
            make_cam_tf(raw_yaw, raw_pitch, raw_roll, {raw_x, raw_y, raw_z}, raw);
            const auto res = stab.update(raw, kDt, true, false, out);
            if (i == 0) engaged_on_frame0 = res.active;
            if (!res.locked) all_locked = false;
            check(res.active, "death ragdoll + semicircle orbit keeps comfort stabilization active");
            check(swbf2vr::engine::is_orthonormal_transform4x4(out), "stabilized death camera stays orthonormal");
            max_roll_out = std::max(max_roll_out, std::fabs(out[1]));
            const float dp = std::sqrt(
                (out[12] - 135.0f) * (out[12] - 135.0f) +
                (out[13] - 28.20f) * (out[13] - 28.20f) +
                (out[14] - 743.0f) * (out[14] - 743.0f));
            max_pos_drift = std::max(max_pos_drift, dp);
            const float out_yaw = std::atan2(out[8], out[10]);
            max_yaw_drift = std::max(max_yaw_drift, std::fabs(wrap_angle_pi(out_yaw - 0.4f)));
            peak_vig = std::max(peak_vig, res.vignette_strength);
        }
        check(engaged_on_frame0 && all_locked, "death ragdoll locks world anchor on very first impact frame");
        check(max_roll_out < 1e-4f, "stabilized death camera eliminates 100% of camera roll (horizon level)");
        check(max_pos_drift < 1e-4f,
              "stabilized death camera eliminates 100% of drop, bounce, and 180-deg semicircle orbit translation");
        check(max_yaw_drift < 1e-4f,
              "stabilized death camera eliminates 100% of forced 180-deg semicircle yaw rotation");
        check(peak_vig >= 0.35f && peak_vig <= 0.55f,
              "death ragdoll emits soft brief peripheral comfort vignette on impact");

        // Hard cut (>2.5m) to distant killer-cam snaps cleanly in 1 frame with level horizon
        make_cam_tf(-1.2f, -0.4f, 0.2f, {160.0f, 30.0f, 700.0f}, raw);
        const auto cut_res = stab.update(raw, kDt, true, false, out);
        check(cut_res.active && cut_res.locked && cut_res.hard_cut &&
                  near_f(out[12], 160.0f, 1e-3f) && near_f(out[13], 30.0f, 1e-3f) && near_f(out[1], 0.0f, 1e-4f),
              "distant killer-cam cut snaps cleanly with level horizon");

        // Respawn disengages cleanly immediately
        stab.notify_respawn();
        make_cam_tf(0.1f, 0.0f, 0.0f, {117.5f, 28.2f, 758.5f}, raw);
        const auto resp_res = stab.update(raw, kDt, true, true, out);
        check(!resp_res.active && !resp_res.locked && near_f(resp_res.vignette_strength, 0.0f) &&
                  near_f(out[12], 117.5f, 1e-4f),
              "respawn disengages death comfort stabilization cleanly");
    }

    // 4. Pure flat horizontal 180-deg semicircle death orbit (zero roll, zero vertical drop):
    //    orbit trigger catches it quickly and freezes X/Y/Z and yaw completely stationary.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        for (int i = 0; i < 15; ++i) {
            make_cam_tf(0.0f, 0.0f, 0.0f, {80.0f, 28.20f, 600.0f}, raw);
            stab.update(raw, kDt, true, true, out);
        }
        int engage_frame = -1;
        float anchor_x = 0.0f, anchor_z = 0.0f, anchor_yaw = 0.0f;
        float max_post_drift = 0.0f;
        float max_post_yaw = 0.0f;
        for (int i = 0; i < 450; ++i) {
            const float t = (i + 1) * kDt;
            const float arc = std::min(3.14159265f, t * 0.85f);
            const float rx = 80.0f + 2.5f * std::sin(arc);
            const float rz = 600.0f + 2.5f * (1.0f - std::cos(arc));
            make_cam_tf(arc, 0.0f, 0.0f, {rx, 28.20f, rz}, raw);
            const auto res = stab.update(raw, kDt, true, false, out);
            if (res.active && engage_frame < 0) {
                engage_frame = i;
                anchor_x = out[12];
                anchor_z = out[14];
                anchor_yaw = std::atan2(out[8], out[10]);
            } else if (engage_frame >= 0) {
                check(res.active && res.locked, "flat semicircle orbit stays locked once engaged");
                max_post_drift = std::max(max_post_drift, std::hypot(out[12] - anchor_x, out[14] - anchor_z));
                max_post_yaw = std::max(max_post_yaw, std::fabs(wrap_angle_pi(std::atan2(out[8], out[10]) - anchor_yaw)));
            }
        }
        check(engage_frame >= 0 && engage_frame <= 45,
              "pure flat horizontal 180-deg death orbit engages within 0.5s");
        check(max_post_drift < 1e-4f && max_post_yaw < 1e-4f,
              "pure flat horizontal 180-deg death orbit freezes 100% stationary after engaging");
    }

    // 5. Starfighter 6DOF flight (aim_live=0 continuously): 90 deg barrel roll & 60 deg dive 100% untouched.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        for (int i = 0; i < 60; ++i) {
            const float t = i * kDt;
            make_cam_tf(0.5f * t, -60.0f * kDeg, 90.0f * kDeg * std::sin(t * 4.0f), {0.0f, 200.0f - t * 40.0f, 0.0f}, raw);
            const auto res = stab.update(raw, kDt, false, false, out);
            check(!res.active && near_f(out[1], raw[1], 1e-5f) && near_f(out[13], raw[13], 1e-5f),
                  "Starfighter 6DOF flight passes roll/pitch/dive through 100% untouched");
        }
    }

    // 5. Brief combat roll / knockdown recovers smoothly back to normal infantry control.
    {
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        for (int i = 0; i < 15; ++i) {
            make_cam_tf(0.0f, 0.0f, 0.0f, {10.0f, 2.0f, 10.0f}, raw);
            stab.update(raw, kDt, true, true, out);
        }
        // Tilted knockdown for 20 frames
        for (int i = 0; i < 20; ++i) {
            make_cam_tf(0.0f, -0.3f, 35.0f * kDeg, {10.0f, 1.1f, 10.0f}, raw);
            const auto r = stab.update(raw, kDt, true, false, out);
            check(r.active && near_f(out[1], 0.0f, 1e-4f), "combat roll/knockdown stays horizon-level");
        }
        // Upright infantry control resumes -> blends cleanly back out
        bool recovered = false;
        for (int i = 0; i < 90; ++i) {
            make_cam_tf(0.0f, 0.0f, 0.0f, {10.0f, 2.0f, 10.0f}, raw);
            if (!stab.update(raw, kDt, true, true, out).active) {
                recovered = true;
                break;
            }
        }
        check(recovered, "combat roll/knockdown smoothly recovers back to normal 1P camera");
    }
}

void test_menu_stick_dpad_navigation() {
    using namespace swbf2vr::xr;
    MenuNavigationDetector nav;
    MenuStickDpadProcessor mpad;

    // On-foot infantry gameplay (aim_live=1): strictly OFF even if cursor were visible
    check(!nav.update(true, true, false, true, {10.0f, 28.0f, 50.0f}, 1000ull),
          "menu nav: OFF during on-foot infantry gameplay");

    // Post-match Victory screen (aim_live=0, cursor visible, static level camera): ENGAGES
    check(nav.update(false, true, false, true, {10.0f, 28.0f, 50.0f}, 1100ull),
          "menu nav: ENGAGES on post-match Victory/Pause menu when cursor visible");

    // SWBF2 hides cursor after seeing gamepad input while camera stays static -> STAYS latched!
    check(nav.update(false, false, false, true, {10.0f, 28.0f, 50.0f}, 1500ull),
          "menu nav: stays latched when SWBF2 hides cursor on static menu camera");

    // Main menu diorama (y=-2998) engages even without visible cursor
    nav.reset();
    check(nav.update(false, false, true, true, {0.0f, -2998.4f, 2.2f}, 2000ull),
          "menu nav: ENGAGES on main menu diorama (y < -500) even without cursor");

    // Leaving diorama into a stationary Starfighter/Vehicle (!cursor_visible) releases immediately!
    check(!nav.update(false, false, false, true, {0.0f, 50.0f, 0.0f}, 2100ull),
          "menu nav: releases immediately when leaving diorama into vehicle/starfighter");
    // While in-level Pause (cursor visible -> cursor hidden by stick) still releases on sustained fast motion
    nav.reset();
    check(nav.update(false, true, false, true, {0.0f, 50.0f, 0.0f}, 2150ull),
          "menu nav: latches in-level Pause with cursor");
    check(nav.update(false, false, false, true, {0.0f, 50.0f, 0.0f}, 2200ull),
          "menu nav: stays latched when cursor hides on static Pause camera");
    for (int i = 1; i <= 20; ++i) {
        nav.update(false, false, false, true, {0.0f, 50.0f, -static_cast<float>(i) * 0.8f}, 2200ull + i * 30ull);
    }
    check(!nav.is_menu_active(), "menu nav: releases cleanly during Starfighter/Vehicle motion");

    // Fresh launch straight into Starfighter (cursor hidden, not diorama): stays OFF
    nav.reset();
    check(!nav.update(false, false, false, true, {0.0f, 100.0f, 0.0f}, 3000ull),
          "menu nav: stays OFF when spawning directly into Starfighter/Vehicle");

    // MenuStickDpadProcessor converts Left Stick -> digital DPAD and zeroes analog axis (no double-step)
    ControllerState st{};
    st.active = true;
    st.move_x = 0.85f;
    st.move_y = 0.10f;
    st.look_x = 0.50f;
    const uint16_t edge1 = mpad.process(st, true, false);
    check(edge1 == XINPUT_GAMEPAD_DPAD_RIGHT && st.dpad == XINPUT_GAMEPAD_DPAD_RIGHT,
          "menu stick->dpad: right deflection emits DPAD_RIGHT");
    check(near_f(st.move_x, 0.0f) && near_f(st.move_y, 0.0f),
          "menu stick->dpad: zeroes Left Stick analog axis to prevent double-stepping");
    check(near_f(st.look_x, 0.50f),
          "menu stick->dpad: leaves Right Stick untouched for 3D preview rotation");

    // Held stick keeps DPAD_RIGHT active for native Frostbite repeat, edge=0
    st.dpad = 0;
    st.move_x = 0.80f;
    st.move_y = 0.0f;
    check(mpad.process(st, true, false) == 0u && st.dpad == XINPUT_GAMEPAD_DPAD_RIGHT,
          "menu stick->dpad: holds DPAD_RIGHT while deflected");

    // Release below 0.30 clears DPAD
    st.dpad = 0;
    st.move_x = 0.10f;
    st.move_y = 0.0f;
    check(mpad.process(st, true, false) == 0u && st.dpad == 0u,
          "menu stick->dpad: clears DPAD on recenter");

    // Down deflection emits DPAD_DOWN; when in_game_menu=false, stick passes through untouched
    st.dpad = 0;
    st.move_x = 0.0f;
    st.move_y = -0.90f;
    check(mpad.process(st, true, false) == XINPUT_GAMEPAD_DPAD_DOWN && st.dpad == XINPUT_GAMEPAD_DPAD_DOWN,
          "menu stick->dpad: down deflection emits DPAD_DOWN");
    st.dpad = 0;
    st.move_x = 0.75f;
    st.move_y = -0.60f;
    check(mpad.process(st, false, false) == 0u && st.dpad == 0u &&
              near_f(st.move_x, 0.75f) && near_f(st.move_y, -0.60f),
          "menu stick->dpad: complete pass-through during gameplay");
}

void test_audit_paket_a_b_c() {
    // --- Paket A: 1P weapon vs non-weapon 1P lower-body separation filter ---
    {
        using namespace swbf2vr::hooks;
        check(should_apply_1p_weapon_mesh_6dof(true, 1u, 0.96f),
              "1P mesh filter: applies 6DOF to true 1P weapon/arms (weaponFov ~0.96 rad)");
        check(!should_apply_1p_weapon_mesh_6dof(true, 1u, -1.0f),
              "1P mesh filter: rejects non-weapon 1P lower-body mesh (weaponFov = -1.0f)");
        check(!should_apply_1p_weapon_mesh_6dof(true, 1u, 0.0f),
              "1P mesh filter: rejects weaponFov = 0.0f");
        check(!should_apply_1p_weapon_mesh_6dof(true, 1u, std::numeric_limits<float>::quiet_NaN()),
              "1P mesh filter: rejects NaN weaponFov");
        check(!should_apply_1p_weapon_mesh_6dof(true, 0u, 0.96f),
              "1P mesh filter: rejects world mesh (is_fp = 0)");
        check(!should_apply_1p_weapon_mesh_6dof(false, 1u, 0.96f),
              "1P mesh filter: rejects when 6DOF delta inactive");
    }

    // --- Paket B: XInput Neutral-Release Flush (Frostbite 0x1411EA668 0xFFFF -> 0 reset) ---
    {
        using namespace swbf2vr::hooks;
        bool was_emitting = false;
        uint32_t flush_rem = 0u;
        check(!should_increment_xinput_packet(false, was_emitting, flush_rem),
              "xinput flush: idle before emitting does not increment dwPacketNumber");
        check(should_increment_xinput_packet(true, was_emitting, flush_rem) && was_emitting && flush_rem == 0u,
              "xinput flush: active input increments dwPacketNumber");
        check(should_increment_xinput_packet(false, was_emitting, flush_rem) && !was_emitting && flush_rem == 1u,
              "xinput flush: 1st neutral packet increments (triggers 0xFFFF release edge)");
        check(should_increment_xinput_packet(false, was_emitting, flush_rem) && flush_rem == 0u,
              "xinput flush: 2nd neutral packet increments (completes 0xFFFF -> 0 idle reset)");
        check(!should_increment_xinput_packet(false, was_emitting, flush_rem),
              "xinput flush: 3rd neutral packet settles back to quiet");
        // Re-activation mid-flush clears pending flush cleanly
        check(should_increment_xinput_packet(true, was_emitting, flush_rem), "xinput flush: re-activate");
        check(should_increment_xinput_packet(false, was_emitting, flush_rem) && flush_rem == 1u, "xinput flush: 1st trailing");
        check(should_increment_xinput_packet(true, was_emitting, flush_rem) && flush_rem == 0u,
              "xinput flush: re-activating mid-flush clears flush counter");
    }

    // --- Paket B: AimAssist Engine Pitch Limits (state+0x1BC / state+0x1C0) ---
    {
        using namespace swbf2vr::hooks;
        float lo = 0.0f, hi = 0.0f;
        sanitize_aim_pitch_limits(-1.20f, 1.35f, lo, hi);
        check(near_f(lo, -1.20f) && near_f(hi, 1.35f),
              "aim pitch limits: preserves valid Frostbite asymmetric weapon limits");
        sanitize_aim_pitch_limits(-1.55f, 1.55f, lo, hi);
        check(near_f(lo, -1.50f) && near_f(hi, 1.50f),
              "aim pitch limits: clamps extreme valid limits inside +-1.50 rad gimbal safety");
        sanitize_aim_pitch_limits(0.5f, -0.5f, lo, hi);
        check(near_f(lo, -1.466f) && near_f(hi, 1.466f),
              "aim pitch limits: inverted limits fall back to +-1.466 rad");
        sanitize_aim_pitch_limits(std::numeric_limits<float>::quiet_NaN(), 1.0f, lo, hi);
        check(near_f(lo, -1.466f) && near_f(hi, 1.466f),
              "aim pitch limits: NaN falls back to +-1.466 rad");
        check(near_f(next_aim_pitch_clamped(0.0f, -1.40f, 0.0f, true, 1.0f, true, -0.80f, 1.10f), -0.80f),
              "aim pitch clamped: enforces lower engine weapon limit");
        check(near_f(next_aim_pitch_clamped(0.0f, 1.40f, 0.0f, true, 1.0f, true, -0.80f, 1.10f), 1.10f),
              "aim pitch clamped: enforces upper engine weapon limit");
    }

    // --- Paket B: CompileAndPinStateBlock (0x141658400) Guard ---
    {
        using namespace swbf2vr::hooks;
        alignas(16) uintptr_t fake_d3d_vtbl[4] = {0x140010000ull, 0x140020000ull, 0x140030000ull, 0x140040000ull};
        const uintptr_t d3d_base = reinterpret_cast<uintptr_t>(&fake_d3d_vtbl[0]);
        const uintptr_t d3d_end = d3d_base + sizeof(fake_d3d_vtbl);

        Dx11EmitStateBlockSanitizeConfig cfg{};
        cfg.d3d11_base = d3d_base;
        cfg.d3d11_end = d3d_end;
        cfg.skip_module_query = true;

        alignas(16) uintptr_t valid_ps_com[2] = {d3d_base, 0};
        alignas(16) uintptr_t valid_il_com[2] = {d3d_base, 0};
        alignas(16) uintptr_t valid_bs_com[2] = {d3d_base, 0};
        alignas(16) uintptr_t valid_ps_wrapper[4] = {reinterpret_cast<uintptr_t>(valid_ps_com), 0, 0, 0};
        alignas(16) uintptr_t async_vs_wrapper[4] = {0u, 0, 0, 0};  // Still compiling asynchronously (*wrapper == 0)

        // Freed 0x60-byte slab freelist chain (exactly like post-victory crash 0x13B31530 -> 0x13B31590 -> 0x13B315F0)
        alignas(16) uintptr_t freed_slab_node2[4] = {0x13048B01ull, 0, 0, 0};
        alignas(16) uintptr_t freed_slab_node1[4] = {reinterpret_cast<uintptr_t>(freed_slab_node2), 0, 0, 0};
        alignas(16) uintptr_t freed_ps_wrapper[4] = {reinterpret_cast<uintptr_t>(freed_slab_node1), 0, 0, 0};

        alignas(16) uintptr_t slot_ps_valid = reinterpret_cast<uintptr_t>(valid_ps_wrapper);
        alignas(16) uintptr_t slot_ps_freed = reinterpret_cast<uintptr_t>(freed_ps_wrapper);
        alignas(16) uintptr_t slot_ps_null = 0u;
        alignas(16) uintptr_t slot_vs_async[4] = {
            reinterpret_cast<uintptr_t>(valid_il_com), 0u, reinterpret_cast<uintptr_t>(async_vs_wrapper), 0u};
        alignas(16) uintptr_t slot_bs_valid = reinterpret_cast<uintptr_t>(valid_bs_com);
        alignas(16) uintptr_t slot_bs_null = 0u;

        alignas(16) uintptr_t tbl0[6] = {
            reinterpret_cast<uintptr_t>(&slot_ps_valid),
            reinterpret_cast<uintptr_t>(&slot_vs_async[0]),
            reinterpret_cast<uintptr_t>(&slot_bs_valid),
            reinterpret_cast<uintptr_t>(&slot_bs_null),
            reinterpret_cast<uintptr_t>(&slot_ps_freed),
            reinterpret_cast<uintptr_t>(&slot_ps_null),
        };
        alignas(16) uintptr_t table_ptrs[1] = {reinterpret_cast<uintptr_t>(tbl0)};

        // Case 1: All valid (compiled PS, async-compiling VS+IL, valid Blend, null Blend) -> zero drops
        Dx11CompilePinEntryRaw all_valid[5]{
            {0u, 0x00u, 0u, 2u, 0u},  // PS compiled
            {0u, 0x08u, 0u, 3u, 0u},  // VS async (*wrapper==0) + valid IL
            {0u, 0x10u, 0u, 4u, 0u},  // Blend valid
            {0u, 0x18u, 0u, 4u, 0u},  // Blend null (valid)
            {0xFFFFu, 0u, 0u, 0u, 0u},
        };
        Dx11CompilePinEntryRaw filtered[8]{};
        bool had_corrupt = true;
        const size_t n_ok = filter_compile_and_pin_entries(
            all_valid, reinterpret_cast<uintptr_t>(table_ptrs), cfg, filtered, 8u, had_corrupt);
        check(!had_corrupt && n_ok == 4u && filtered[4].table_idx == 0xFFFFu,
              "CompileAndPin guard: preserves valid compiled, async-compiling, and null-state entries untouched");

        // Case 2: Mix of valid + freed slab PS + null wrapper PS -> drops ONLY the 2 corrupt entries
        Dx11CompilePinEntryRaw mixed[5]{
            {0u, 0x00u, 0u, 2u, 0u},  // valid PS
            {0u, 0x20u, 0u, 2u, 0u},  // freed slab freelist PS (must drop!)
            {0u, 0x28u, 0u, 0u, 0u},  // null DS wrapper (would crash at 0x18 -> must drop!)
            {0u, 0x10u, 0u, 4u, 0u},  // valid Blend
            {0xFFFFu, 0u, 0u, 0u, 0u},
        };
        Dx11SanitizedSlotReport rep{};
        const size_t n_mixed = filter_compile_and_pin_entries(
            mixed, reinterpret_cast<uintptr_t>(table_ptrs), cfg, filtered, 8u, had_corrupt, &rep);
        check(had_corrupt && n_mixed == 2u &&
                  filtered[0].slot_off == 0x00u && filtered[1].slot_off == 0x10u &&
                  filtered[2].table_idx == 0xFFFFu,
              "CompileAndPin guard: drops freed-slab and null-wrapper entries while preserving valid entries");
        check(rep.slot_index == 2u &&
                  rep.wrapper_ptr == reinterpret_cast<uintptr_t>(freed_ps_wrapper) &&
                  rep.com_ptr == reinterpret_cast<uintptr_t>(freed_slab_node1),
              "CompileAndPin guard: reports exact corrupt kind and freed-slab pointer");
    }

    // --- Paket C: Frostbite ClientState enum & lifecycle tracking ---
    {
        using namespace swbf2vr::engine;
        check(client_state_from_u32(3u) == ClientState::WaitingForUnload, "ClientState(3) == WaitingForUnload");
        check(client_state_from_u32(7u) == ClientState::StartLoadingLevel, "ClientState(7) == StartLoadingLevel");
        check(client_state_from_u32(12u) == ClientState::Ingame, "ClientState(12) == Ingame");
        check(client_state_from_u32(13u) == ClientState::LeaveIngame, "ClientState(13) == LeaveIngame");
        check(client_state_from_u32(99u) == ClientState::Unknown, "ClientState(99) == Unknown");

        check(is_client_state_transition_reset(ClientState::LeaveIngame), "ClientState reset on LeaveIngame");
        check(is_client_state_transition_reset(ClientState::WaitingForUnload), "ClientState reset on WaitingForUnload");
        check(is_client_state_transition_reset(ClientState::StartLoadingLevel), "ClientState reset on StartLoadingLevel");
        check(!is_client_state_transition_reset(ClientState::Ingame), "ClientState does not reset on Ingame");
        check(!is_client_state_transition_reset(ClientState::Unknown), "ClientState does not reset on Unknown");

        const uint64_t g0 = get_client_state_generation();
        notify_client_state_transition(0u, 12u, 11u);
        check(get_client_state() == ClientState::Ingame && get_client_state_generation() == g0 + 1u,
              "notify_client_state_transition updates ClientState and generation");
        check(std::strcmp(client_state_name(get_client_state()), "Ingame") == 0,
              "client_state_name(Ingame) == 'Ingame'");
        notify_client_state_transition(0u, 3u, 13u);
        check(get_client_state() == ClientState::WaitingForUnload && get_client_state_generation() == g0 + 2u,
              "notify_client_state_transition tracks LeaveIngame -> WaitingForUnload");
    }
}

void test_stereosbs_five_upgrades() {
    // --- Item 1 & 2: Frostbite VR TAA config defaults & 1-frame TAA module rebuild state machine ---
    {
        using namespace swbf2vr::engine;
        const VrQualityConfig q{};
        check(near_f(q.taa_sharpness, 1.0f) &&
                  near_f(q.taa_motion_sharpening, 0.75f) &&
                  near_f(q.taa_responsiveness, 0.55f) &&
                  near_f(q.taa_antiflicker, 0.35f),
              "TAA VR defaults: postSharpening=1.0, motionSharp=0.75, responsiveness=0.55, antiflicker=0.35");

        // Triggered rebuild with want_taa=true: Idle -> ForceNoneOneFrame -> RestoreTaa -> Idle
        const auto s0 = step_taa_rebuild_state(TaaRebuildPhase::Idle, true, false);
        check(s0.next_phase == TaaRebuildPhase::Idle && !s0.write_none_now && !s0.write_taa_now,
              "TAA rebuild: stays Idle when not triggered");

        const auto s1 = step_taa_rebuild_state(TaaRebuildPhase::Idle, true, true);
        check(s1.next_phase == TaaRebuildPhase::ForceNoneOneFrame && s1.write_none_now && !s1.write_taa_now,
              "TAA rebuild: step 1 writes AA=None for 1 frame to destroy stale Root0 TAA module");

        const auto s2 = step_taa_rebuild_state(s1.next_phase, true, false);
        check(s2.next_phase == TaaRebuildPhase::RestoreTaa && !s2.write_none_now && s2.write_taa_now,
              "TAA rebuild: step 2 restores AA=TAA so Root0 & Root1 allocate identical modules");

        const auto s3 = step_taa_rebuild_state(s2.next_phase, true, false);
        check(s3.next_phase == TaaRebuildPhase::Idle && !s3.write_none_now && !s3.write_taa_now,
              "TAA rebuild: step 3 settles cleanly back to Idle");

        // Non-TAA mode cancels any pending rebuild without writing TAA
        const auto s_non_taa = step_taa_rebuild_state(TaaRebuildPhase::ForceNoneOneFrame, false, true);
        check(s_non_taa.next_phase == TaaRebuildPhase::Idle && !s_non_taa.write_none_now && !s_non_taa.write_taa_now,
              "TAA rebuild: non-TAA mode cancels cleanly without writing");
    }

    // --- Item 3: Shared cyclopean union shadowCullView pose ---
    {
        using namespace swbf2vr::hooks;
        using namespace swbf2vr::math;
        swbf2vr::xr::EyeRenderTargetPose left{};
        left.valid = true;
        left.rel_pos = {-0.032f, 0.01f, -0.02f};
        left.rel_orient = quat_from_yaw_rad(0.10f);
        left.fov = {-0.95f, 0.72f, 0.80f, -0.84f};

        swbf2vr::xr::EyeRenderTargetPose right{};
        right.valid = true;
        right.rel_pos = {0.032f, 0.01f, -0.02f};
        // Negate right quaternion to verify antipodal shortest-arc handling (dot < 0)
        const Quat qr = quat_from_yaw_rad(-0.10f);
        right.rel_orient = {-qr.x, -qr.y, -qr.z, -qr.w};
        right.fov = {-0.70f, 0.96f, 0.82f, -0.83f};

        const auto cyc = make_cyclopean_union_eye_pose(left, right);
        check(cyc.valid, "cyclopean shadow pose is valid");
        check(near_f(cyc.rel_pos.x, 0.0f, 1e-5f) &&
                  near_f(cyc.rel_pos.y, 0.01f, 1e-5f) &&
                  near_f(cyc.rel_pos.z, -0.02f, 1e-5f),
              "cyclopean shadow pose centers exactly between L/R eyes");
        float cyaw = 0.0f, cpitch = 0.0f, croll = 0.0f;
        extract_euler_yxz(cyc.rel_orient, cyaw, cpitch, croll);
        check(near_f(cyaw, 0.0f, 1e-4f) && near_f(cpitch, 0.0f, 1e-4f) && near_f(croll, 0.0f, 1e-4f),
              "cyclopean shadow pose averages canted eyes via shortest-arc (even with flipped q sign)");
        check(near_f(cyc.fov.left, -0.95f) && near_f(cyc.fov.right, 0.96f) &&
                  near_f(cyc.fov.up, 0.82f) && near_f(cyc.fov.down, -0.84f),
              "cyclopean shadow pose takes exact union FOV covering both asymmetric eyes");
    }

    // --- Item 5b: Frame-order-independent StereoSBS exposure sync ---
    {
        using namespace swbf2vr::hooks;
        uint64_t snap_gen = 0;
        uint32_t master_view = 0;

        // Frame 10 normal order: Root0 first -> CaptureAsMaster, Root1 second -> MirrorFromMaster
        check(decide_stereo_exposure_sync(10, 0, snap_gen, master_view, false) == ExposureSyncAction::CaptureAsMaster &&
                  snap_gen == 10 && master_view == 0,
              "exposure sync: Frame 10 Root0 becomes master");
        check(decide_stereo_exposure_sync(10, 1, snap_gen, master_view, true) == ExposureSyncAction::MirrorFromMaster,
              "exposure sync: Frame 10 Root1 mirrors master");

        // Frame 11 reordered worker execution: Root1 first -> CaptureAsMaster, Root0 second -> MirrorFromMaster!
        check(decide_stereo_exposure_sync(11, 1, snap_gen, master_view, true) == ExposureSyncAction::CaptureAsMaster &&
                  snap_gen == 11 && master_view == 1,
              "exposure sync: Frame 11 reordered Root1 becomes master (eliminates 1-frame lag)");
        check(decide_stereo_exposure_sync(11, 0, snap_gen, master_view, true) == ExposureSyncAction::MirrorFromMaster,
              "exposure sync: Frame 11 Root0 mirrors Root1 master");

        // Without snapshot available, secondary must not mirror garbage -> captures instead
        check(decide_stereo_exposure_sync(11, 0, snap_gen, master_view, false) == ExposureSyncAction::CaptureAsMaster,
              "exposure sync: never mirrors when snapshot missing");

        // Non-stereo view indices (>= 2) are ignored
        check(decide_stereo_exposure_sync(12, 2, snap_gen, master_view, true) == ExposureSyncAction::Ignore,
              "exposure sync: view_idx >= 2 ignored");
    }

    // --- Item 4 & 5a: OpenXR view-locked quad geometry, reversed-Z depth conversion & HLSL compilation ---
    {
        using namespace swbf2vr::xr;

        // Exact angular match: width = 2 * half_tan_w * depth_m, height = width / aspect
        const auto qg = compute_view_locked_quad_geom(0.62f, 16.0f / 9.0f, 2.2f);
        check(near_f(qg.depth_m, 2.2f, 1e-5f) &&
                  near_f(qg.width_m, 2.0f * 0.62f * 2.2f, 1e-4f) &&
                  near_f(qg.height_m, (2.0f * 0.62f * 2.2f) / (16.0f / 9.0f), 1e-4f),
              "OpenXR quad geom matches exact angular footprint in XR_REFERENCE_SPACE_TYPE_VIEW");

        const auto qg_bad = compute_view_locked_quad_geom(std::numeric_limits<float>::quiet_NaN(), -1.0f, 0.0f);
        check(std::isfinite(qg_bad.width_m) && qg_bad.width_m > 0.5f &&
                  std::isfinite(qg_bad.height_m) && qg_bad.height_m > 0.3f &&
                  near_f(qg_bad.depth_m, 2.0f),
              "OpenXR quad geom sanitizes NaN and non-positive inputs safely");

        // Reversed-Z exact conversion: 1.0(near)->0.0, 0.0(far)->1.0, 0.25->0.75
        check(near_f(convert_frostbite_depth_to_openxr(1.0f, true), 0.0f, 1e-6f),
              "depth convert: reversed-Z near (1.0) -> OpenXR 0.0");
        check(near_f(convert_frostbite_depth_to_openxr(0.0f, true), 1.0f, 1e-6f),
              "depth convert: reversed-Z far (0.0) -> OpenXR 1.0");
        check(near_f(convert_frostbite_depth_to_openxr(0.25f, true), 0.75f, 1e-6f),
              "depth convert: reversed-Z mid (0.25) -> OpenXR 0.75");
        check(near_f(convert_frostbite_depth_to_openxr(0.35f, false), 0.35f, 1e-6f),
              "depth convert: standard-Z passes through unchanged");
        check(near_f(convert_frostbite_depth_to_openxr(std::numeric_limits<float>::quiet_NaN(), true), 1.0f, 1e-6f),
              "depth convert: NaN falls back to far plane 1.0");
        check(near_f(convert_frostbite_depth_to_openxr(1.5f, true), 0.0f, 1e-6f) &&
                  near_f(convert_frostbite_depth_to_openxr(-0.2f, true), 1.0f, 1e-6f),
              "depth convert: out-of-range depth clamps strictly to [0, 1]");

        // Compile BOTH new HLSL pixel shaders (kHudQuadPS & kDepthBlitPS) via d3dcompiler_47
        using D3DCompileFn = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*,
                                              ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT,
                                              ID3DBlob**, ID3DBlob**);
        HMODULE mod = LoadLibraryW(L"d3dcompiler_47.dll");
        if (mod) {
            auto fn = reinterpret_cast<D3DCompileFn>(GetProcAddress(mod, "D3DCompile"));
            if (fn) {
                auto compile_ps = [&](const char* src, const char* name, const char* msg) {
                    ID3DBlob* blob = nullptr;
                    ID3DBlob* err = nullptr;
                    const HRESULT hr = fn(src, std::strlen(src), name, nullptr, nullptr,
                                          "main", "ps_5_0", 0, 0, &blob, &err);
                    if (FAILED(hr) && err) {
                        std::fprintf(stderr, "%s compile err: %.*s\n", name,
                                     static_cast<int>(err->GetBufferSize()),
                                     static_cast<const char*>(err->GetBufferPointer()));
                    }
                    check(SUCCEEDED(hr) && blob != nullptr, msg);
                    if (blob) blob->Release();
                    if (err) err->Release();
                };
                compile_ps(hud_quad_ps_source(), "hud_quad_ps", "kHudQuadPS compiles cleanly with ps_5_0");
                compile_ps(depth_blit_ps_source(), "depth_blit_ps", "kDepthBlitPS compiles cleanly with ps_5_0");
            }
            FreeLibrary(mod);
        }
    }
}

void test_wall_tether_main_menu_and_vr_quit() {
    // 1. Elastic horizontal gameplay head tether (prevents poking eyes through walls)
    {
        using namespace swbf2vr::xr;
        const swbf2vr::math::Vec3 anchor{0.30f, 0.05f, 0.07f};
        // Within 7cm radius -> anchor stays untouched (1:1 6DOF head turns/tilts)
        const auto a_inside = tether_gameplay_anchor_xz({0.34f, 0.05f, 0.10f}, anchor, 0.07f);
        check(near_f(a_inside.x, anchor.x) && near_f(a_inside.y, anchor.y) && near_f(a_inside.z, anchor.z),
              "wall tether: leaves anchor untouched inside 7cm radius");

        // 60cm drift (observed in live log) -> pulls anchor XZ to stay exactly 7cm behind head, preserving Y
        const swbf2vr::math::Vec3 far_head{0.30f, -0.20f, -0.53f};
        const auto a_pulled = tether_gameplay_anchor_xz(far_head, anchor, 0.07f);
        const float rem_dist = std::hypot(far_head.x - a_pulled.x, far_head.z - a_pulled.z);
        check(near_f(rem_dist, 0.07f, 1e-4f) && near_f(a_pulled.y, anchor.y, 1e-5f),
              "wall tether: clamps 60cm horizontal drift to 7cm without shifting vertical Y anchor");
    }

    // 2. Main Menu diorama dimming vs in-match Pause dimming & scRGB opaque-alpha HUD probe
    {
        using namespace swbf2vr::xr;
        float scrgb_hud[16][4]{};
        for (int i = 0; i < 16; ++i) {
            scrgb_hud[i][3] = 1.0f;  // Frostbite HDR10_Float sets alpha=1.0 across entire backbuffer
        }
        // 5 lit HUD icons on interior/edges, 0 corners lit (exact pattern from live log!)
        for (int idx : {1, 2, 5, 13, 14}) {
            scrgb_hud[idx][0] = 0.9f;
            scrgb_hud[idx][1] = 1.0f;
            scrgb_hud[idx][2] = 1.1f;
        }
        const auto p = analyze_backbuffer_samples(scrgb_hud, true);
        check(p.lit_count == 5u && p.corner_lit_count == 0u && !p.is_opaque_scene,
              "HUD probe: allows 5-sample HDR10_Float gameplay HUD with alpha=1.0 and 0 corners lit");

        const auto dec_main = decide_vr_hud_overlay(true, false, true, p, 0u, true);
        check(dec_main.allow && near_f(dec_main.menu_dim, 0.12f, 1e-4f),
              "HUD decision: Main Menu diorama uses gentle 12% dim instead of crushing studio into black");

        const auto dec_pause = decide_vr_hud_overlay(true, false, true, p, 0u, false);
        check(dec_pause.allow && near_f(dec_pause.menu_dim, 0.62f, 1e-4f),
              "HUD decision: in-match Pause/Defeat menu keeps strong 62% contrast dim");
    }

    // 3. MainMenuEscHelper (Hold B >= 750ms in Main Menu opens native PC Quit dialog) & VrMenu QuitGame item
    {
        using namespace swbf2vr::xr;
        MainMenuEscHelper esc;
        check(!esc.update(true, true, false, 1000ull), "main menu ESC: short B tap does not trigger ESC");
        check(!esc.update(true, true, false, 1500ull), "main menu ESC: 500ms B hold does not trigger ESC yet");
        check(esc.update(true, true, false, 1760ull), "main menu ESC: 760ms B hold fires 1-shot ESC pulse");
        check(!esc.update(true, true, false, 2200ull), "main menu ESC: does not repeat while B stays held");
        check(!esc.update(false, true, false, 3000ull), "main menu ESC: disabled outside Main Menu");
        check(!esc.update(true, true, true, 4000ull), "main menu ESC: suppressed during Menu chord");

        check(std::strcmp(VrMenu::item_label(VrMenuItemId::QuitGame), "Quit Game") == 0,
              "VrMenu exposes Quit Game item for controller-only exit");
    }
}

void test_talzormod_seven_upgrades() {
    // 1. NtWriteVirtualMemory safe_write
    {
        uint32_t target = 0x11223344u;
        const uint32_t next_val = 0x55667788u;
        check(swbf2vr::mem::safe_write(reinterpret_cast<uintptr_t>(&target), &next_val, sizeof(next_val)) &&
                  target == next_val,
              "mem::safe_write writes valid memory cleanly via NtWriteVirtualMemory");
        check(!swbf2vr::mem::safe_write(0u, &next_val, sizeof(next_val)),
              "mem::safe_write rejects null address");
        check(!swbf2vr::mem::safe_write(0x1000u, &next_val, sizeof(next_val)),
              "mem::safe_write fails safely on unmapped low address");
    }

    // 2. Pimax >4096px proportional eye size clamp (fit_eye_size)
    {
        uint32_t w = 0, h = 0;
        const bool shrunk_avp = swbf2vr::math::fit_eye_size(4096u, 3288u, 0.85f, 4096u, 4096u, w, h);
        check(!shrunk_avp && w == 3480u && h == 2792u && (w % 8u) == 0u && (h % 8u) == 0u,
              "fit_eye_size preserves Apple Vision Pro 4096x3288 @ 0.85 without extra shrink");

        const bool shrunk_super = swbf2vr::math::fit_eye_size(6240u, 6280u, 0.85f, 4096u, 4096u, w, h);
        check(shrunk_super && w <= 4096u && h <= 4096u && h == 4096u && (w % 8u) == 0u && (h % 8u) == 0u,
              "fit_eye_size clamps Pimax Crystal Super 6240x6280 @ 0.85 within 4096px Frostbite RT cap");
        const float aspect_orig = 6240.0f / 6280.0f;
        const float aspect_fit = static_cast<float>(w) / static_cast<float>(h);
        check(std::fabs(aspect_orig - aspect_fit) < 0.005f,
              "fit_eye_size preserves aspect ratio when shrinking >4096px eye sizes");

        const bool shrunk_pimax = swbf2vr::math::fit_eye_size(5100u, 4312u, 1.0f, 4096u, 4096u, w, h);
        check(shrunk_pimax && w == 4096u && h == 3464u,
              "fit_eye_size clamps Pimax Crystal 5100x4312 @ 1.00 proportionally to 4096x3464");
    }

    // 3. Steam Frame dedicated physical bumpers & physical D-pad
    {
        using namespace swbf2vr::xr;
        ControllerState st{};
        st.active = true;
        st.left_bumper = true;
        st.right_bumper = true;
        st.left_grip = 1.0f;
        st.right_grip = 1.0f;
        st.raw_dpad = XINPUT_GAMEPAD_DPAD_UP;
        XInputMappingOptions opts{};
        opts.suppress_left_grip = true;
        opts.suppress_right_grip = true;
        const XINPUT_GAMEPAD gp = map_to_xinput(st, opts);
        check((gp.wButtons & XINPUT_GAMEPAD_LEFT_SHOULDER) != 0 &&
                  (gp.wButtons & XINPUT_GAMEPAD_RIGHT_SHOULDER) != 0,
              "Steam Frame physical bumpers stay active even when grip squeeze is suppressed");
        check((gp.wButtons & XINPUT_GAMEPAD_DPAD_UP) != 0,
              "Steam Frame physical raw_dpad maps directly to XInput D-pad");
    }

    // 4. Head-Oriented Locomotion (rotate_move_to_aim_frame)
    {
        constexpr float kHalfPi = 1.57079632679f;
        float x = 0.0f, y = 1.0f;
        swbf2vr::math::rotate_move_to_aim_frame(x, y, 0.5f, 0.5f);
        check(near_f(x, 0.0f, 1e-4f) && near_f(y, 1.0f, 1e-4f),
              "head locomotion: aligned head & hand keeps forward stick unchanged");

        // Head turned +90 deg left of weapon: pushing stick forward moves left in weapon frame (-1, 0)
        x = 0.0f; y = 1.0f;
        swbf2vr::math::rotate_move_to_aim_frame(x, y, kHalfPi, 0.0f);
        check(near_f(x, -1.0f, 1e-4f) && near_f(y, 0.0f, 1e-4f),
              "head locomotion: looking 90 deg left rotates forward stick to -X in aim frame");

        // Head turned -90 deg right of weapon: pushing stick forward moves right in weapon frame (+1, 0)
        x = 0.0f; y = 1.0f;
        swbf2vr::math::rotate_move_to_aim_frame(x, y, -kHalfPi, 0.0f);
        check(near_f(x, 1.0f, 1e-4f) && near_f(y, 0.0f, 1e-4f),
              "head locomotion: looking 90 deg right rotates forward stick to +X in aim frame");
    }

    // 5. Smooth Turn-Speed-Cap (hooks::cap_turn)
    {
        const float dt = 1.0f / 60.0f;
        const float max_rad = 180.0f * 0.0174532925f * dt;
        check(near_f(swbf2vr::hooks::cap_turn(0.50f, dt, 180.0f), max_rad, 1e-5f),
              "cap_turn clamps excessive positive stick yaw speed to max_deg_per_s");
        check(near_f(swbf2vr::hooks::cap_turn(-0.50f, dt, 180.0f), -max_rad, 1e-5f),
              "cap_turn clamps excessive negative stick yaw speed to -max_deg_per_s");
        check(near_f(swbf2vr::hooks::cap_turn(0.01f, dt, 180.0f), 0.01f, 1e-6f),
              "cap_turn leaves gentle turns untouched");
    }

    // 6. compute_muzzle_in_aim_space exact sub-mm parity with compute_first_person_weapon_mesh_delta
    {
        using namespace swbf2vr::math;
        constexpr float kD = 0.0174532925f;
        const float ay = 28.0f * kD;
        const float ap = -17.0f * kD;
        const float ws = 1.15f;
        const float world0[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 120.0f, 45.0f, -210.0f, 0};
        float base_tf[16]{};
        compose_vr_camera_transform(world0, {0, 0, 0}, mul(quat_from_yaw_rad(ay), quat_from_pitch_rad(ap)), 1.0f, base_tf);

        FirstPersonWeaponDelta d{};
        d.head_offset_world = {0.06f, -0.04f, -0.05f};
        d.hand_offset_from_head = {0.22f, -0.25f, -0.38f};
        d.aim_yaw_rad = ay;
        d.aim_pitch_rad = ap;
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.06f;
        d.cancel_head_translation = true;
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = true;
        d.hand_orient = mul(mul(quat_from_yaw_rad(ay + 8.0f * kD), quat_from_pitch_rad(ap - 6.0f * kD)),
                            quat_from_roll_rad(18.0f * kD));
        d.grip_offset = {0.04f, -0.02f, 0.05f};

        const float right_m = -0.05f;
        const float up_m = 0.12f;
        const float fwd_m = 0.85f;

        float mesh_delta[16]{};
        check(compute_first_person_weapon_mesh_delta(base_tf, d, ws, mesh_delta),
              "mesh_delta computed for muzzle parity test");

        // Native muzzle vertex in base_tf local space before mesh_delta:
        const Vec3 v_local{0.15f + right_m * ws, -0.18f + up_m * ws, -0.32f - fwd_m * ws};
        const float v_world[3] = {
            v_local.x * base_tf[0] + v_local.y * base_tf[4] + v_local.z * base_tf[8] + base_tf[12],
            v_local.x * base_tf[1] + v_local.y * base_tf[5] + v_local.z * base_tf[9] + base_tf[13],
            v_local.x * base_tf[2] + v_local.y * base_tf[6] + v_local.z * base_tf[10] + base_tf[14],
        };
        float v_moved_w[3]{};
        transform_frostbite_point3(v_world, mesh_delta, v_moved_w);
        const float dw[3] = {v_moved_w[0] - base_tf[12], v_moved_w[1] - base_tf[13], v_moved_w[2] - base_tf[14]};
        const Vec3 rendered_muzzle_aim{
            dw[0] * base_tf[0] + dw[1] * base_tf[1] + dw[2] * base_tf[2],
            dw[0] * base_tf[4] + dw[1] * base_tf[5] + dw[2] * base_tf[6],
            dw[0] * base_tf[8] + dw[1] * base_tf[9] + dw[2] * base_tf[10],
        };
        const Vec3 calc_muzzle_aim = compute_muzzle_in_aim_space(d, right_m, up_m, fwd_m, ws);
        const float err_m = std::sqrt(
            (rendered_muzzle_aim.x - calc_muzzle_aim.x) * (rendered_muzzle_aim.x - calc_muzzle_aim.x) +
            (rendered_muzzle_aim.y - calc_muzzle_aim.y) * (rendered_muzzle_aim.y - calc_muzzle_aim.y) +
            (rendered_muzzle_aim.z - calc_muzzle_aim.z) * (rendered_muzzle_aim.z - calc_muzzle_aim.z));
        check(err_m < 1e-4f,
              "compute_muzzle_in_aim_space matches compute_first_person_weapon_mesh_delta to <0.1mm");
    }

    // 7. Firing helpers, WeaponOffsetSwitcher, [weapons] INI round-trip & new VrMenu items
    {
        using namespace swbf2vr::engine::firing;
        check(short_weapon_name("Gameplay/Weapons/Blasters/U_E11") == "E11", "short_weapon_name strips path + U_");
        check(short_weapon_name("Weapons/SWBP_CR2") == "CR2", "short_weapon_name strips SWBP_");
        Shot good{};
        good.position[2] = 0.25f;
        good.speed[2] = 350.0f;
        good.visual_at_bone = 1;
        good.force_to_camera = 0;
        check(is_plausible(good), "firing::is_plausible accepts realistic ShotConfigData");
        Shot bad = good;
        bad.visual_at_bone = 7;
        check(!is_plausible(bad), "firing::is_plausible rejects corrupted bool flag");

        using namespace swbf2vr::config;
        Config cfg{};
        cfg.locomotion_mode = "hand";
        cfg.turn_speed_deg = 220.0f;
        cfg.fire_from_gun = false;
        cfg.muzzle_forward_m = 0.75f;
        cfg.muzzle_up_m = 0.08f;
        cfg.muzzle_right_m = -0.03f;
        WeaponOffsetSwitcher sw;
        sw.select(cfg, "Gameplay/Weapons/E11");
        cfg.grip_forward_m = 0.07f;
        cfg.muzzle_forward_m = 0.90f;
        sw.select(cfg, "Gameplay/Weapons/DC15A");
        check(near_f(cfg.grip_forward_m, 0.0f, 1e-4f) && near_f(cfg.muzzle_forward_m, 0.75f, 1e-4f),
              "WeaponOffsetSwitcher restores shared offsets on untouched second weapon");
        sw.select(cfg, "Gameplay/Weapons/E11");
        check(near_f(cfg.grip_forward_m, 0.07f, 1e-4f) && near_f(cfg.muzzle_forward_m, 0.90f, 1e-4f),
              "WeaponOffsetSwitcher recalls per-weapon offsets when switching back");
        check(sw.set_own(cfg, false) && near_f(cfg.grip_forward_m, 0.0f, 1e-4f),
              "WeaponOffsetSwitcher set_own(false) switches weapon back to shared offsets");
        check(sw.set_own(cfg, true) && near_f(cfg.grip_forward_m, 0.07f, 1e-4f),
              "WeaponOffsetSwitcher set_own(true) re-enables saved per-weapon offsets");

        const Config saved = sw.for_saving(cfg);
        check(near_f(saved.grip_forward_m, 0.0f, 1e-4f) && saved.weapons.count("Gameplay/Weapons/E11") == 1u,
              "WeaponOffsetSwitcher for_saving keeps shared offsets in plain fields and weapon in [weapons]");

        const std::string ini_text = format_default_ini(saved);
        Config reloaded{};
        parse_ini(ini_text, reloaded);
        check(reloaded.locomotion_mode == "hand" && near_f(reloaded.turn_speed_deg, 220.0f) &&
                  !reloaded.fire_from_gun && near_f(reloaded.muzzle_forward_m, 0.75f) &&
                  reloaded.weapons.count("Gameplay/Weapons/E11") == 1u &&
                  near_f(reloaded.weapons["Gameplay/Weapons/E11"].grip_forward_m, 0.07f) &&
                  near_f(reloaded.weapons["Gameplay/Weapons/E11"].muzzle_forward_m, 0.90f),
              "[weapons] + locomotion_mode + turn_speed_deg + fire_from_gun INI round-trip");

        using namespace swbf2vr::xr;
        check(std::strcmp(VrMenu::item_label(VrMenuItemId::LocomotionMode), "Move Dir") == 0 &&
                  std::strcmp(VrMenu::item_label(VrMenuItemId::TurnSpeed), "Max Turn Speed") == 0 &&
                  std::strcmp(VrMenu::item_label(VrMenuItemId::WeaponOwn), "Offsets For") == 0 &&
                  std::strcmp(VrMenu::item_label(VrMenuItemId::FireFromGun), "Fire From Gun") == 0 &&
                  std::strcmp(VrMenu::item_label(VrMenuItemId::VrHudScale), "HUD Scale") == 0 &&
                  std::strcmp(VrMenu::item_label(VrMenuItemId::QuitGame), "Quit Game") == 0,
              "VrMenu exposes all 7 upgraded settings plus Quit Game");
    }
}

void test_post_match_fixes_three_bugs() {
    // 1. Bug #1: Loose camera-to-aim coupling prevents live sprinting/turning from false-triggering
    //    VrCameraComfortStabilizer (body walking out of frozen VR camera), while real death orbit still locks.
    {
        using namespace swbf2vr::hooks;
        using namespace swbf2vr::math;
        constexpr float kDeg = 0.0174532925f;
        constexpr float kDt = 1.0f / 90.0f;

        constexpr float kPi = 3.14159265f;
        const AimRecord recs[3] = {
            {0.50f, 0.10f, 0.50f, 0.10f},
            {0.35f, 0.08f, 0.35f, 0.08f},
            {0.20f, 0.05f, 0.20f, 0.05f},
        };
        AimRecord matched_out{};
        // Frostbite AimAssist yaw = pi - cam_yaw.
        // 3.5 deg recoil/hand-aim offset misses tight 0.3 deg render-sync, yet MUST remain coupled!
        check(match_aim_record(recs, 3, (kPi - 0.50f) + 3.5f * kDeg, 0.10f - 2.0f * kDeg, matched_out) == AimMatch::None,
              "aim coupling: 3.5 deg offset misses tight 0.3 deg render-sync as intended");
        check(is_camera_coupled_to_aim(recs, 3, (kPi - 0.50f) + 3.5f * kDeg, 0.10f - 2.0f * kDeg),
              "aim coupling: 3.5 deg recoil/hand-aim offset stays coupled (blocks false death-cam lock)");
        // Interpolated midpoint during a quick 20-deg turn stays coupled
        check(is_camera_coupled_to_aim(recs, 3, (kPi - 0.425f) + 2.5f * kDeg, 0.09f, 0.14f),
              "aim coupling: interpolated mid-turn camera stays coupled");
        // True 25 deg death-orbit divergence decouples cleanly
        check(!is_camera_coupled_to_aim(recs, 3, (kPi - 0.50f) + 25.0f * kDeg, 0.10f),
              "aim coupling: 25 deg death-cam orbit cleanly reports decoupled");
        // Wrap-around across +/-pi stays coupled (game_yaw=3.12 -> cam_yaw = pi - 3.12 = +0.0216, vs -0.0216)
        const AimRecord wrap_rec[1] = {{3.12f, 0.0f, 3.12f, 0.0f}};
        check(is_camera_coupled_to_aim(wrap_rec, 1, -0.02f, 0.0f),
              "aim coupling: +/-pi angle wrap-around stays coupled");

        // Live sprinting + turning with brief 0.20s unmatched yaw jitter (< 0.48 rad) must NOT freeze camera!
        VrCameraComfortStabilizer stab;
        auto make_tf = [](float yaw, Vec3 pos, float out[16]) {
            const Quat q = quat_from_yaw_rad(yaw);
            const Vec3 r = rotate_vec3(q, {1, 0, 0});
            const Vec3 u = rotate_vec3(q, {0, 1, 0});
            const Vec3 b = rotate_vec3(q, {0, 0, 1});
            out[0] = r.x; out[1] = r.y; out[2] = r.z; out[3] = 0.0f;
            out[4] = u.x; out[5] = u.y; out[6] = u.z; out[7] = 0.0f;
            out[8] = b.x; out[9] = b.y; out[10] = b.z; out[11] = 0.0f;
            out[12] = pos.x; out[13] = pos.y; out[14] = pos.z; out[15] = 0.0f;
        };
        float raw[16]{}, out[16]{};
        for (int i = 0; i < 15; ++i) {
            make_tf(0.0f, {100.0f, 28.20f, 700.0f}, raw);
            stab.update(raw, kDt, true, true, out);
        }
        bool false_locked = false;
        for (int i = 1; i <= 20; ++i) {  // 222ms (< 280ms) fast sprint + gentle turn
            const float t = i * kDt;
            make_tf(0.22f * (t / 0.22f), {100.0f + t * 5.0f, 28.20f, 700.0f}, raw);
            if (stab.update(raw, kDt, true, false, out).active) false_locked = true;
        }
        check(!false_locked, "comfort stabilizer: brief sprinting/turning mismatch never freezes camera");
    }

    // 2. Bug #2: AimAssist embedded at ClientSoldierAimingSimulation + 0x3B0 holder targets & throttled scan
    {
        using namespace swbf2vr::engine::firing;
        const uintptr_t aimer = 0x4D645600ull;
        const auto tgts = aimer_holder_targets(aimer);
        check(tgts.size() == 2u &&
                  tgts[0] == hide(aimer - kAimAssistOffsetInAimSim) &&
                  tgts[1] == hide(aimer),
              "firing::aimer_holder_targets returns hidden {AimSim (aimer-0x3B0), AimAssist (aimer)}");
        check(aimer_holder_targets(0u).empty(), "firing::aimer_holder_targets(0) is empty");
        const auto small = aimer_holder_targets(0x100ull);
        check(small.size() == 1u && small[0] == hide(0x100ull),
              "firing::aimer_holder_targets handles small address without underflow");

        // Verify find_values works identically with throttle_ms=0 on a local synthetic span
        alignas(16) uintptr_t buf[8]{0, 0, aimer - kAimAssistOffsetInAimSim, 0, aimer, 0, 0, 0};
        const Span sp{reinterpret_cast<uintptr_t>(buf), sizeof(buf)};
        const auto hits = find_values({sp}, tgts, 16, true, 0u);
        check(hits.size() == 2u, "firing::find_values locates both AimSim and AimAssist holder refs");
    }

    // 3. Bug #3: FrontEnd fresh-level MenuNavigationDetector & idle cursor parking guard
    {
        using namespace swbf2vr::xr;
        using namespace swbf2vr::hooks;

        MenuNavigationDetector nav;
        // Fresh FrontEnd Main Menu entry (ClientState::Ingame) with hidden cursor & non-diorama Y
        nav.notify_level_entered();
        check(nav.update(false, false, false, true, {109.4f, 28.2f, 632.8f}, 1000ull),
              "menu nav: notify_level_entered latches FrontEnd Main Menu even when cursor is hidden");
        check(nav.update(false, false, false, true, {109.4f, 28.2f, 632.8f}, 1500ull),
              "menu nav: stays latched on static FrontEnd camera");
        // Infantry spawn releases immediately on first aim_live=true frame
        check(!nav.update(true, false, false, true, {109.4f, 28.2f, 632.8f}, 1600ull),
              "menu nav: releases immediately when infantry aim_live turns true");
        // Starfighter/Vehicle spawn after notify_level_entered releases on sustained >1.5 m/s motion
        nav.notify_level_entered();
        for (int i = 0; i <= 15; ++i) {
            nav.update(false, false, false, true, {0.0f, 80.0f, -static_cast<float>(i) * 1.0f}, 2000ull + i * 30ull);
        }
        check(!nav.is_menu_active(),
              "menu nav: notify_level_entered still releases cleanly on Starfighter/Vehicle motion");

        // Idle cursor park guard: parks only when focused + visible + in active area + idle >= 800ms
        check(should_park_cursor_for_gamepad(true, true, true, 900ull),
              "cursor park: parks idle visible cursor in focused FrontEnd window");
        check(!should_park_cursor_for_gamepad(true, true, true, 300ull),
              "cursor park: never fights active mouse user (idle < 800ms)");
        check(!should_park_cursor_for_gamepad(false, true, true, 2000ull),
              "cursor park: never moves cursor when game window is unfocused");
        check(!should_park_cursor_for_gamepad(true, false, true, 2000ull),
              "cursor park: skips when cursor is already hidden");
        check(!should_park_cursor_for_gamepad(true, true, false, 2000ull),
              "cursor park: skips when cursor is already parked in corner");
    }
}

void test_respawn_victory_ui_6dof_reach_and_menu_input() {
    // 1. Bug #1 & #3a: Respawn/Victory/Pause/Main menus ALWAYS render in VR even when vr_hud=0
    {
        using namespace swbf2vr::xr;
        check(!should_capture_vr_ui_overlay(true, false, true, false),
              "ui overlay: honors vr_hud=0 during live gameplay (aim_live=1, !diorama)");
        check(should_capture_vr_ui_overlay(true, true, true, false),
              "ui overlay: enables gameplay HUD when vr_hud=1");
        check(should_capture_vr_ui_overlay(true, false, false, false),
              "ui overlay: ALWAYS enables Victory/Pause/Defeat menu when aim_live=0 even with vr_hud=0");
        check(should_capture_vr_ui_overlay(true, false, true, true),
              "ui overlay: ALWAYS enables Respawn/Class-Select diorama even before aim_live drops");
        check(should_capture_vr_ui_overlay(true, false, false, true),
              "ui overlay: ALWAYS enables Main Menu diorama with vr_hud=0");
        check(!should_capture_vr_ui_overlay(false, true, false, true),
              "ui overlay: stays off when native eye RTs are inactive");

        const BackbufferProbeResult empty_pr{};
        const auto d_victory = decide_vr_hud_overlay(true, false, false, empty_pr, 0u, false);
        check(d_victory.allow && near_f(d_victory.menu_dim, 0.62f, 1e-3f),
              "ui overlay decision: Victory/Pause screen allowed immediately with strong backdrop dim");
        const auto d_respawn = decide_vr_hud_overlay(true, true, false, empty_pr, 0u, true);
        check(d_respawn.allow && near_f(d_respawn.menu_dim, 0.12f, 1e-3f),
              "ui overlay decision: Respawn diorama allowed immediately even while aim_live still true");
    }

    // 2. Bug #2: Locked 6DOF hand reach clamp prevents 141-bone 1P torso clipping on full arm stretch,
    //    preserves sub-0.1mm Fire-From-Gun parity, and suppresses post-respawn zoom-in false locks.
    {
        using namespace swbf2vr::math;
        constexpr float kDeg = 0.0174532925f;
        constexpr float kDt = 1.0f / 90.0f;

        // Normal hip/chest/ADS pose stays 1:1 untouched
        const Vec3 normal_clamped = clamp_locked_hand_offset({0.18f, -0.22f, -0.30f}, -0.06f, 1.0f);
        check(near_f(normal_clamped.x, 0.18f, 1e-5f) &&
                  near_f(normal_clamped.y, -0.28f, 1e-5f) &&
                  near_f(normal_clamped.z, -0.30f, 1e-5f),
              "6DOF reach clamp: normal hip/chest/ADS pose passes through 1:1");

        // Fully extended arm (78 cm forward, 65 cm right) is safely capped to prevent torso pull-out
        const Vec3 stretched = clamp_locked_hand_offset({0.65f, 0.35f, -0.78f}, -0.06f, 1.0f);
        check(near_f(stretched.x, 0.40f, 1e-5f) &&
                  near_f(stretched.y, 0.06f, 1e-5f) &&
                  near_f(stretched.z, -0.40f, 1e-5f),
              "6DOF reach clamp: full arm extension clamps x<=0.40, y_raw<=0.12 (+bias=-0.06 -> 0.06), z>=-0.40");

        // weapon_delta_for drops the extra -6 cm chin offset in locked 6DOF Hand-Aim (keeps -6 cm in Head-Aim)
        {
            swbf2vr::xr::WeaponHandPose wp_hand{};
            wp_hand.valid = true;
            wp_hand.is_hand_aim = true;
            wp_hand.head_valid = true;
            const auto d_hand = swbf2vr::hooks::weapon_delta_for(wp_hand);
            check(d_hand.apply_hand_6dof && d_hand.lock_grip_to_hand && near_f(d_hand.base_z_offset, 0.0f, 1e-6f),
                  "weapon_delta_for: locked 6DOF Hand-Aim uses 0.0m base_z_offset (no extra 6cm torso pull-out)");

            swbf2vr::xr::WeaponHandPose wp_head{};
            wp_head.valid = false;
            wp_head.is_hand_aim = false;
            wp_head.head_valid = true;
            const auto d_head = swbf2vr::hooks::weapon_delta_for(wp_head);
            check(!d_head.apply_hand_6dof && near_f(d_head.base_z_offset, -0.06f, 1e-6f),
                  "weapon_delta_for: Head-Aim retains -0.06m chin clearance offset");
        }

        // Head/chin clearance still pushes hands near eye height outward to r_xz >= 0.22m
        const Vec3 near_head = clamp_locked_hand_offset({0.05f, 0.0f, -0.08f}, -0.06f, 1.0f);
        check(std::hypot(near_head.x, near_head.z) >= 0.219f,
              "6DOF reach clamp: preserves 22cm head/chin clearance cylinder");

        // Exact sub-0.1mm Fire-From-Gun parity EVEN at extreme stretched arm + 65 deg wrist roll
        const float ay = -34.0f * kDeg;
        const float ap = 14.0f * kDeg;
        const float ws = 1.05f;
        const float world0[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 95.0f, 66.5f, 44.0f, 0};
        float base_tf[16]{};
        compose_vr_camera_transform(world0, {0, 0, 0}, mul(quat_from_yaw_rad(ay), quat_from_pitch_rad(ap)), 1.0f, base_tf);

        FirstPersonWeaponDelta d{};
        d.head_offset_world = {0.04f, -0.03f, 0.05f};
        d.hand_offset_from_head = {0.55f, 0.25f, -0.75f};  // Extreme stretched arm
        d.aim_yaw_rad = ay;
        d.aim_pitch_rad = ap;
        d.base_y_offset = -0.12f;
        d.base_z_offset = -0.06f;
        d.cancel_head_translation = true;
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = true;
        d.hand_orient = mul(mul(quat_from_yaw_rad(ay - 12.0f * kDeg), quat_from_pitch_rad(ap + 9.0f * kDeg)),
                            quat_from_roll_rad(65.0f * kDeg));  // Exceeds 0.75 rad roll cap
        d.grip_offset = {0.02f, -0.03f, 0.04f};

        const float right_m = -0.05f, up_m = 0.12f, fwd_m = 0.85f;
        float mesh_delta[16]{};
        check(compute_first_person_weapon_mesh_delta(base_tf, d, ws, mesh_delta),
              "6DOF reach clamp: mesh_delta succeeds on extreme stretched arm");

        const Vec3 v_local{0.15f + right_m * ws, -0.18f + up_m * ws, -0.32f - fwd_m * ws};
        const float v_world[3] = {
            v_local.x * base_tf[0] + v_local.y * base_tf[4] + v_local.z * base_tf[8] + base_tf[12],
            v_local.x * base_tf[1] + v_local.y * base_tf[5] + v_local.z * base_tf[9] + base_tf[13],
            v_local.x * base_tf[2] + v_local.y * base_tf[6] + v_local.z * base_tf[10] + base_tf[14],
        };
        float v_moved_w[3]{};
        transform_frostbite_point3(v_world, mesh_delta, v_moved_w);
        const float dw[3] = {v_moved_w[0] - base_tf[12], v_moved_w[1] - base_tf[13], v_moved_w[2] - base_tf[14]};
        const Vec3 rendered_muzzle{
            dw[0] * base_tf[0] + dw[1] * base_tf[1] + dw[2] * base_tf[2],
            dw[0] * base_tf[4] + dw[1] * base_tf[5] + dw[2] * base_tf[6],
            dw[0] * base_tf[8] + dw[1] * base_tf[9] + dw[2] * base_tf[10],
        };
        const Vec3 calc_muzzle = compute_muzzle_in_aim_space(d, right_m, up_m, fwd_m, ws);
        const float err_m = std::sqrt(
            (rendered_muzzle.x - calc_muzzle.x) * (rendered_muzzle.x - calc_muzzle.x) +
            (rendered_muzzle.y - calc_muzzle.y) * (rendered_muzzle.y - calc_muzzle.y) +
            (rendered_muzzle.z - calc_muzzle.z) * (rendered_muzzle.z - calc_muzzle.z));
        check(err_m < 1e-4f,
              "6DOF reach clamp: compute_muzzle_in_aim_space matches mesh_delta to <0.1mm at full arm stretch + 65deg roll");

        // VrCameraComfortStabilizer post-respawn grace suppresses non-tilted spawn zoom-in false locks
        auto make_tf = [](float yaw, float pitch, float roll, Vec3 pos, float out[16]) {
            const Quat q = normalize(mul(mul(quat_from_yaw_rad(yaw), quat_from_pitch_rad(pitch)), quat_from_roll_rad(roll)));
            const Vec3 r = rotate_vec3(q, {1, 0, 0});
            const Vec3 u = rotate_vec3(q, {0, 1, 0});
            const Vec3 b = rotate_vec3(q, {0, 0, 1});
            out[0] = r.x; out[1] = r.y; out[2] = r.z; out[3] = 0.0f;
            out[4] = u.x; out[5] = u.y; out[6] = u.z; out[7] = 0.0f;
            out[8] = b.x; out[9] = b.y; out[10] = b.z; out[11] = 0.0f;
            out[12] = pos.x; out[13] = pos.y; out[14] = pos.z; out[15] = 0.0f;
        };
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        stab.notify_respawn();
        // Frame 0 primes at spawn height 67.20m
        make_tf(0.0f, 0.0f, 0.0f, {95.37f, 67.20f, 43.86f}, raw);
        stab.update(raw, kDt, true, false, out);
        bool false_lock_on_spawn = false;
        // 80 frames (~0.89s, inside 1.2s grace): level upright camera drops 0.70m during spawn-in zoom
        for (int i = 1; i <= 80; ++i) {
            const float y = 67.20f - 0.70f * (static_cast<float>(i) / 80.0f);
            make_tf(0.0f, 0.0f, 0.0f, {95.37f, y, 43.86f}, raw);
            if (stab.update(raw, kDt, true, false, out).active) {
                false_lock_on_spawn = true;
            }
        }
        check(!false_lock_on_spawn,
              "comfort stabilizer: post-respawn 1.2s grace suppresses upright spawn zoom-in false lock");

        // Real tilted death ragdoll DURING grace window still locks immediately with reason="tilt"
        stab.notify_respawn();
        make_tf(0.0f, 0.0f, 0.0f, {95.37f, 66.50f, 43.86f}, raw);
        stab.update(raw, kDt, true, true, out);
        make_tf(0.0f, -0.2f, 35.0f * kDeg, {95.37f, 65.80f, 43.86f}, raw);
        const auto tilt_res = stab.update(raw, kDt, true, false, out);
        check(tilt_res.active && std::strcmp(tilt_res.trigger_reason, "tilt") == 0,
              "comfort stabilizer: real tilted death ragdoll still locks immediately during respawn grace");
    }

    // 3. Bug #3b: Pure-Gamepad aim_live true->false menu latch & key-up pass-through (prevents stuck F6/F8)
    {
        using namespace swbf2vr::xr;
        using namespace swbf2vr::hooks;

        MenuNavigationDetector nav;
        check(!nav.update(true, false, false, true, {50.0f, 28.2f, 640.0f}, 1000ull),
              "menu nav pure-gamepad: OFF while aim_live=true");
        // Win match / press Pause in pure Gamepad Mode (cursor_visible=false, !diorama): latches immediately!
        check(nav.update(false, false, false, true, {50.0f, 28.2f, 640.0f}, 1100ull),
              "menu nav pure-gamepad: aim_live true->false latches Victory/Pause menu even when cursor hidden");
        check(nav.update(false, false, false, true, {50.0f, 28.2f, 640.0f}, 2500ull),
              "menu nav pure-gamepad: stays latched on static Victory/Pause camera");
        // If aim_live true->false was actually entering a moving Starfighter/Vehicle, sustained motion releases it
        for (int i = 1; i <= 25; ++i) {
            nav.update(false, false, false, true, {50.0f, 28.2f, 640.0f - static_cast<float>(i) * 0.9f}, 3200ull + i * 30ull);
        }
        check(!nav.is_menu_active(),
              "menu nav pure-gamepad: releases cleanly when player enters moving Vehicle/Starfighter");

        // Verify F6/F8 release after WndProc latch is NEVER dropped (prevents Frostbite 0x141CD4D70 stuck-key thrash)
        check(!should_block_raw_keyboard_input(0x42u, VK_F8, RI_KEY_BREAK, true, true) &&
                  !should_block_raw_keyboard_input(0x40u, VK_F6, RI_KEY_BREAK, true, false) &&
                  !should_block_game_window_message(WM_KEYUP, VK_F8, 0, true, true) &&
                  !should_block_game_window_message(WM_KEYUP, VK_F6, 0, true, false),
              "menu nav stuck-key guard: F6/F8 key-ups always pass through to Frostbite KeyboardDevice");
    }
    // 4. KRVR PSVR2 Sense stick fix: thumbrest runtime policy, StickDpadProcessor quick-release, VrMenu D-Pad
    {
        using namespace swbf2vr::xr;

        // KRVR disables unbound thumbrest actions/bindings; Quest/VDXR/Meta/SteamVR keep them
        check(!should_enable_thumbrest_actions("KRVR XR Runtime 2.0.0"),
              "KRVR runtime disables unbound thumbrest actions/bindings");
        check(should_enable_thumbrest_actions("VirtualDesktopXR 1.0.0") &&
                  should_enable_thumbrest_actions("Oculus 1.98.0") &&
                  should_enable_thumbrest_actions("SteamVR/OpenXR 2.8.0") &&
                  should_enable_thumbrest_actions(nullptr),
              "Non-KRVR runtimes keep thumbrest actions enabled");

        // StickDpadProcessor quick-release: brushing modifier while centered then deflecting without modifier
        // immediately hands the stick back (dir_ == 0 && !modifier -> owned_ = false)
        StickDpadProcessor sd;
        ControllerState st{};
        st.active = true;
        st.menu = true;
        sd.process(st, true, false);  // centered + modifier -> owned_ = true, dir_ = 0
        st = ControllerState{};
        st.active = true;
        st.menu = false;
        st.look_x = 0.85f;
        check(sd.process(st, true, false) == 0 && near_f(st.look_x, 0.85f) && st.dpad == 0,
              "StickDpadProcessor: brushing modifier releases stick immediately when deflected without modifier");

        // Once a D-pad direction HAS fired (dir_ != 0), slipping off modifier keeps holding D-pad until recenter
        st = ControllerState{};
        st.active = true;
        st.menu = true;
        sd.process(st, true, false);
        st = ControllerState{};
        st.active = true;
        st.menu = true;
        st.look_y = -0.90f;
        check(sd.process(st, true, false) == XINPUT_GAMEPAD_DPAD_DOWN && near_f(st.look_y, 0.0f),
              "StickDpadProcessor: Menu + stick down engages D-pad down");
        st = ControllerState{};
        st.active = true;
        st.menu = false;
        st.look_y = -0.85f;
        check(sd.process(st, true, false) == 0 && st.dpad == XINPUT_GAMEPAD_DPAD_DOWN && near_f(st.look_y, 0.0f),
              "StickDpadProcessor: active D-pad direction stays latched after modifier slip until recenter");

        // VrMenu::update_input handles both virtual ctrl.dpad and physical ctrl.raw_dpad
        VrMenu menu;
        menu.set_open(true, 1000ull);
        ControllerState dc{};
        dc.active = true;
        dc.dpad = XINPUT_GAMEPAD_DPAD_DOWN;
        const auto m_down = menu.update_input(dc, {}, 1250ull);
        check(m_down.navigated && menu.selected_index() == 1,
              "VrMenu: ctrl.dpad DOWN navigates menu selection");
        dc.dpad = 0;
        dc.raw_dpad = XINPUT_GAMEPAD_DPAD_RIGHT;
        const auto m_right = menu.update_input(dc, {}, 1300ull);
        check(m_right.adjust && m_right.item == VrMenuItemId::AimMode && m_right.delta == 1,
              "VrMenu: ctrl.raw_dpad RIGHT adjusts AimMode");
        dc.raw_dpad = XINPUT_GAMEPAD_DPAD_UP;
        const auto m_up = menu.update_input(dc, {}, 1350ull);
        check(m_up.navigated && menu.selected_index() == 0,
              "VrMenu: ctrl.raw_dpad UP navigates back to top item");
    }
}

void test_hud_opacity_and_muzzle_reticle() {
    // 1. vr_hud_opacity config default, clamping, INI round-trip, and VrMenu re-render
    {
        swbf2vr::config::Config def{};
        check(near_f(def.vr_hud_opacity, 1.0f, 1e-4f), "Default vr_hud_opacity is 1.0");
        def.vr_hud_opacity = 0.60f;
        const std::string ini = swbf2vr::config::format_default_ini(def);
        swbf2vr::config::Config reloaded{};
        swbf2vr::config::parse_ini(ini, reloaded);
        check(near_f(reloaded.vr_hud_opacity, 0.60f, 1e-4f), "INI round-trip preserves vr_hud_opacity=0.60");

        swbf2vr::config::Config clamped_lo{};
        swbf2vr::config::parse_ini("vr_hud_opacity = 0.05\n", clamped_lo);
        check(near_f(clamped_lo.vr_hud_opacity, 0.20f, 1e-4f), "vr_hud_opacity clamps lower bound to 0.20");

        swbf2vr::config::Config clamped_hi{};
        swbf2vr::config::parse_ini("vr_hud_opacity = 1.80\n", clamped_hi);
        check(near_f(clamped_hi.vr_hud_opacity, 1.00f, 1e-4f), "vr_hud_opacity clamps upper bound to 1.00");

        swbf2vr::xr::VrMenu menu;
        menu.set_open(true, 1000ull);
        swbf2vr::xr::VrMenuDisplayState disp{};
        disp.cfg = def;
        check(std::strcmp(swbf2vr::xr::VrMenu::item_label(swbf2vr::xr::VrMenuItemId::VrHudOpacity), "HUD Opacity") == 0,
              "VrMenu exposes HUD Opacity item");
        check(menu.render_if_needed(disp, 1000ull) && menu.texture_version() == 1u,
              "VrMenu renders initial frame with vr_hud_opacity");
        check(!menu.render_if_needed(disp, 1100ull) && menu.texture_version() == 1u,
              "VrMenu skips redundant render when vr_hud_opacity unchanged");
        disp.cfg.vr_hud_opacity = 0.40f;
        check(menu.render_if_needed(disp, 1200ull) && menu.texture_version() == 2u,
              "VrMenu re-renders immediately when vr_hud_opacity changes");
    }

    // 2. Fire From Gun 3D reticle origin projection (roomscale step, hip-fire parallax & world_scale)
    {
        swbf2vr::math::Vec3 inactive_off{};
        check(!swbf2vr::hooks::muzzle::get_active_muzzle_offset(inactive_off),
              "muzzle::get_active_muzzle_offset returns false when no weapon is patched");

        const swbf2vr::math::Vec3 anchor{0.0f, 0.0f, 0.0f};
        const swbf2vr::math::Vec3 eye{0.60f, 0.0f, 0.0f};  // Player stepped 60 cm right in roomscale
        const swbf2vr::math::Vec3 aim_dir{0.0f, 0.0f, -1.0f};
        const swbf2vr::math::Quat eye_q{0.0f, 0.0f, 0.0f, 1.0f};
        const float sym_l = -0.85f, sym_r = 0.85f, sym_u = 0.80f, sym_d = -0.80f;

        // Drawn gun muzzle sits 10 cm right and 25 cm below eye (hip-fire right of stepped body)
        const swbf2vr::math::Vec3 muzzle_off{0.70f, -0.25f, -0.50f};
        const swbf2vr::math::Vec3 gun_origin{
            anchor.x + muzzle_off.x, anchor.y + muzzle_off.y, anchor.z + muzzle_off.z};
        const swbf2vr::math::Vec3 pt_muzzle = swbf2vr::math::compute_gun_reticle_world_point(
            gun_origin, eye, aim_dir, 12.0f, 1.0f);
        check(near_f(pt_muzzle.x, 0.70f, 1e-5f) && near_f(pt_muzzle.y, -0.25f, 1e-5f) &&
                  near_f(pt_muzzle.z, -12.0f, 1e-5f),
              "Fire-From-Gun reticle stays strictly on live 3D muzzle ray at 12m eye depth");

        float u_m = 0.0f, v_m = 0.0f;
        check(swbf2vr::math::project_world_point_to_eye_uv(
                  pt_muzzle, eye, eye_q, sym_l, sym_r, sym_u, sym_d, u_m, v_m) &&
                  u_m > 0.503f && v_m > 0.508f,
              "Muzzle-origin reticle projects onto true barrel ray right/down of eye");

        // Control: anchor-origin reticle would falsely drift left of eye (u < 0.48) during roomscale step right
        const swbf2vr::math::Vec3 pt_anchor = swbf2vr::math::compute_gun_reticle_world_point(
            anchor, eye, aim_dir, 12.0f, 1.0f);
        float u_a = 0.0f, v_a = 0.0f;
        check(swbf2vr::math::project_world_point_to_eye_uv(
                  pt_anchor, eye, eye_q, sym_l, sym_r, sym_u, sym_d, u_a, v_a) &&
                  u_a < 0.485f,
              "Control: anchor-origin reticle drifts left when stepping right in roomscale");

        // Scaled world_scale = 2.0 converts muzzle offset cleanly into tracking space
        const float ws = 2.0f;
        const swbf2vr::math::Vec3 gun_origin_ws{
            anchor.x + muzzle_off.x / ws, anchor.y + muzzle_off.y / ws, anchor.z + muzzle_off.z / ws};
        const swbf2vr::math::Vec3 pt_ws = swbf2vr::math::compute_gun_reticle_world_point(
            gun_origin_ws, eye, aim_dir, 12.0f, ws);
        check(near_f(pt_ws.x, 0.35f, 1e-5f) && near_f(pt_ws.y, -0.125f, 1e-5f) &&
                  near_f(pt_ws.z, -6.0f, 1e-5f),
              "Fire-From-Gun reticle respects world_scale when converting muzzle offset");
    }
}

void test_display_keep_awake_and_sdr_pq_color() {
    // 1. VR display keep-awake state machine (prevents Windows monitor sleep / HDR->SDR drop)
    {
        using swbf2vr::xr::DisplayKeepAwakeAction;
        using swbf2vr::xr::DisplayKeepAwakeTracker;
        DisplayKeepAwakeTracker t;
        check(!t.is_engaged(), "DisplayKeepAwake starts disengaged");
        check(t.update(false, 1000ull) == DisplayKeepAwakeAction::None,
              "Theater mode does not assert display keep-awake");
        check(t.update(true, 2000ull) == DisplayKeepAwakeAction::Engage && t.is_engaged(),
              "Entering VR engages display keep-awake immediately");
        check(t.update(true, 2000ull + DisplayKeepAwakeTracker::kRefreshIntervalMs - 1ull) ==
                  DisplayKeepAwakeAction::None,
              "No redundant SetThreadExecutionState before refresh interval");
        check(t.update(true, 2000ull + DisplayKeepAwakeTracker::kRefreshIntervalMs) ==
                  DisplayKeepAwakeAction::Refresh && t.is_engaged(),
              "Periodic keep-awake refresh fires at 30s interval during active VR");
        check(t.update(false, 40000ull) == DisplayKeepAwakeAction::Release && !t.is_engaged(),
              "Returning to Theater releases display keep-awake");
        check(t.update(false, 41000ull) == DisplayKeepAwakeAction::None,
              "Repeated Theater ticks do not re-emit release");
        check(t.update(true, 50000ull) == DisplayKeepAwakeAction::Engage && t.is_engaged(),
              "Re-entering VR engages display keep-awake again");
        t.reset();
        check(!t.is_engaged(), "Reset clears keep-awake state");
    }

    // 2. Frostbite ViewParams (+0x1026/+0x102C) world output color space classification
    {
        using swbf2vr::hooks::WorldOutputColorSpace;
        using swbf2vr::hooks::classify_view_params_output_space;
        using swbf2vr::hooks::decide_native_eye_color_mode;

        check(swbf2vr::engine::offsets::kViewParamsDisplayMappingEnable == 0x1026u &&
                  swbf2vr::engine::offsets::kViewParamsOutputSpace == 0x102Cu,
              "Frostbite ViewParams DisplayMapping/OutputSpace offsets match disassembly");
        check(classify_view_params_output_space(0u, 0u) == WorldOutputColorSpace::SdrSrgb &&
                  classify_view_params_output_space(0u, 1u) == WorldOutputColorSpace::SdrSrgb,
              "DisplayMapping disabled always classifies as SDR sRGB");
        check(classify_view_params_output_space(1u, 0u) == WorldOutputColorSpace::St2084Pq &&
                  classify_view_params_output_space(1u, 1u) == WorldOutputColorSpace::St2084Pq,
              "DisplayMapping enabled with output mode 0/1 classifies as ST.2084 PQ");
        check(classify_view_params_output_space(1u, 2u) == WorldOutputColorSpace::SdrSrgb &&
                  classify_view_params_output_space(1u, 3u) == WorldOutputColorSpace::SdrSrgb,
              "DisplayMapping enabled with output mode 2/3 classifies as direct SDR sRGB");
        check(classify_view_params_output_space(1u, 9u) == WorldOutputColorSpace::Unknown,
              "Out-of-range output mode classifies as Unknown");

        // Regression for monitor-sleep HDR->SDR drop & SDR monitors: Frostbite still writes PQ!
        const auto sdr_pq = decide_native_eye_color_mode(false, WorldOutputColorSpace::St2084Pq);
        check(sdr_pq.use_fp16_rt && sdr_pq.src_is_pq,
              "SDR swapchain + Frostbite ST.2084 PQ keeps FP16 eye RTs and PQ decode active");

        const auto hdr_pq = decide_native_eye_color_mode(true, WorldOutputColorSpace::St2084Pq);
        check(hdr_pq.use_fp16_rt && hdr_pq.src_is_pq,
              "HDR swapchain + Frostbite ST.2084 PQ uses FP16 eye RTs and PQ decode");

        const auto sdr_srgb = decide_native_eye_color_mode(false, WorldOutputColorSpace::SdrSrgb);
        check(!sdr_srgb.use_fp16_rt && !sdr_srgb.src_is_pq,
              "Genuine direct SDR sRGB skips PQ decode");

        const auto fallback_hdr = decide_native_eye_color_mode(true, WorldOutputColorSpace::Unknown);
        const auto fallback_sdr = decide_native_eye_color_mode(false, WorldOutputColorSpace::Unknown);
        check(fallback_hdr.use_fp16_rt && fallback_hdr.src_is_pq &&
                  !fallback_sdr.use_fp16_rt && !fallback_sdr.src_is_pq,
              "Unknown pre-setupViews fallback tracks DXGI swapchain HDR format");
    }

    // 3. Blit SRV & color-mode selection (PQ must NEVER use sRGB SRV and must decode even on UNORM fallback)
    {
        using swbf2vr::xr::select_blit_source_mode;
        using swbf2vr::xr::should_bind_srgb_srv;

        check(!should_bind_srgb_srv(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, true),
              "PQ source never binds hardware sRGB SRV (avoids double-gamma)");
        check(should_bind_srgb_srv(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, false),
              "Non-PQ sRGB source binds hardware sRGB SRV for sRGB swapchain");
        check(!should_bind_srgb_srv(DXGI_FORMAT_R8G8B8A8_UNORM, false),
              "Non-PQ UNORM target does not bind sRGB SRV");

        check(near_f(select_blit_source_mode(true, DXGI_FORMAT_R16G16B16A16_FLOAT, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB), 2.0f),
              "PQ FP16 -> sRGB selects PQ->SDR mode (2.0)");
        check(near_f(select_blit_source_mode(true, DXGI_FORMAT_R8G8B8A8_UNORM, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB), 2.0f),
              "PQ UNORM fallback -> sRGB STILL selects PQ->SDR mode (2.0)");
        check(near_f(select_blit_source_mode(true, DXGI_FORMAT_R16G16B16A16_FLOAT, DXGI_FORMAT_R16G16B16A16_FLOAT), 3.0f),
              "PQ FP16 -> FP16 HDR mirror selects PQ->scRGB mode (3.0)");
        check(near_f(select_blit_source_mode(false, DXGI_FORMAT_R16G16B16A16_FLOAT, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB), 1.0f),
              "Non-PQ scRGB FP16 -> sRGB selects scRGB->SDR mode (1.0)");
        check(near_f(select_blit_source_mode(false, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB), 0.0f),
              "Non-PQ SDR sRGB -> sRGB selects passthrough mode (0.0)");

        // 100-nit SDR white encoded as ST.2084 PQ (~0.508, matching log ceiling 0.506..0.510)
        // must decode to bright linear white (~0.88 linear -> ~0.94 sRGB), not dark 0.508 sRGB.
        float out_r = 0.0f, out_g = 0.0f, out_b = 0.0f;
        swbf2vr::xr::tonemap_pq_to_sdr(0.50808f, 0.50808f, 0.50808f, out_r, out_g, out_b);
        check(out_r > 0.85f && near_f(out_r, out_g, 1e-4f) && near_f(out_g, out_b, 1e-4f),
              "100-nit ST.2084 PQ white (0.508) decodes to bright SDR white (>0.85 linear)");
    }
}

void test_pre_release_audit_fixes() {
    // 1. Starfighter / Vehicle menu separation: no 62% dim box, vr_hud=0 respected, instant AT-ST stick release
    {
        using namespace swbf2vr::xr;

        MenuNavigationDetector nav;
        // Spawn from Respawn diorama into stationary AT-ST (cursor hidden, speed = 0) -> immediate release!
        check(nav.update(false, false, true, true, {0.0f, -2998.0f, 0.0f}, 1000ull),
              "audit vehicle: diorama engages menu nav");
        check(!nav.update(false, false, false, true, {10.0f, 28.0f, 10.0f}, 1020ull, false),
              "audit vehicle: leaving diorama into stationary AT-ST releases left-stick lock immediately");

        // Pause inside stationary AT-ST -> unpause (cursor hidden) -> brief stray trigger does NOT dismiss,
        // while sustained trigger press (>= 350ms after release, outside grace) releases stationary AT-ST softlock.
        check(nav.update(false, true, false, true, {10.0f, 28.0f, 10.0f}, 5000ull, false),
              "audit vehicle: Pause menu engages menu nav");
        check(nav.update(false, false, false, true, {10.0f, 28.0f, 10.0f}, 5050ull, false),
              "audit vehicle: Pause menu stays latched while navigating without triggers");
        check(nav.update(false, false, false, true, {10.0f, 28.0f, 10.0f}, 5100ull, true),
              "audit vehicle: brief stray trigger contact (<350ms) does NOT dismiss Defeat/Pause menu");
        check(!nav.update(false, false, false, true, {10.0f, 28.0f, 10.0f}, 5500ull, true),
              "audit vehicle: sustained trigger press (>=350ms) releases stationary AT-ST softlock");

        // Regression for Defeat/End-of-Round screen with vr_hud=0: slow camera pan (2.5 m/s) or trigger
        // held across level-enter must NEVER dismiss the Defeat menu during the 2.0s grace window!
        nav.notify_level_entered(10000ull);
        for (int i = 0; i <= 20; ++i) {
            check(nav.update(false, false, false, true,
                             {46.0f + i * 0.08f, 75.0f, 60.0f}, 10000ull + i * 30ull, true),
                  "audit defeat: slow Defeat/End-of-Round camera pan & held trigger never dismiss menu");
        }
        // Hard camera cut (>8m) from vehicle gameplay to static Defeat screen re-engages menu mode automatically!
        nav.reset();
        nav.update(false, false, false, true, {0.0f, 50.0f, 0.0f}, 20000ull, false);
        nav.update(false, false, false, true, {50.0f, 80.0f, 50.0f}, 20030ull, false);  // >8m cut
        for (int i = 1; i <= 15; ++i) {
            nav.update(false, false, false, true, {50.0f, 80.0f, 50.0f}, 20030ull + i * 30ull, false);
        }
        check(nav.is_menu_active(),
              "audit defeat: hard cut from vehicle/hero to static Defeat screen automatically re-engages menu");

        // HUD overlay policy in Starfighter/Vehicle (aim_live=false, in_menu_diorama=false, in_game_menu=false)
        check(!should_capture_vr_ui_overlay(true, false, false, false, false),
              "audit vehicle HUD: vr_hud=0 is respected in Starfighter/Vehicle gameplay");
        check(should_capture_vr_ui_overlay(true, false, false, false, true),
              "audit vehicle HUD: Pause/Victory menu still forces UI capture when vr_hud=0");

        BackbufferProbeResult hud_probe{};
        hud_probe.lit_count = 3u;
        hud_probe.corner_lit_count = 0u;
        const VrHudOverlayDecision veh_dec = decide_vr_hud_overlay(
            true, false, true, hud_probe, 10u, false, false);
        check(veh_dec.allow && near_f(veh_dec.menu_dim, 0.0f),
              "audit vehicle HUD: Starfighter/Vehicle gets 0.0 menu_dim (no 62% dark box over cockpit)");

        const VrHudOverlayDecision pause_dec = decide_vr_hud_overlay(
            true, false, true, hud_probe, 10u, false, true);
        check(pause_dec.allow && near_f(pause_dec.menu_dim, 0.62f),
              "audit vehicle HUD: real Pause/Defeat menu still dims 3D background to 0.62");
    }

    // 2. Comfort Stabilizer fast vehicle cruise release after infantry exit
    {
        using namespace swbf2vr::math;
        constexpr float kDeg = 0.0174532925f;
        constexpr float kDt = 1.0f / 90.0f;
        auto make_tf = [](float roll, Vec3 pos, float out[16]) {
            const Quat q = quat_from_roll_rad(roll);
            const Vec3 r = rotate_vec3(q, {1, 0, 0});
            const Vec3 u = rotate_vec3(q, {0, 1, 0});
            const Vec3 b = rotate_vec3(q, {0, 0, 1});
            out[0] = r.x; out[1] = r.y; out[2] = r.z; out[3] = 0.0f;
            out[4] = u.x; out[5] = u.y; out[6] = u.z; out[7] = 0.0f;
            out[8] = b.x; out[9] = b.y; out[10] = b.z; out[11] = 0.0f;
            out[12] = pos.x; out[13] = pos.y; out[14] = pos.z; out[15] = 0.0f;
        };
        VrCameraComfortStabilizer stab;
        float raw[16]{}, out[16]{};
        // Prime on-foot infantry state
        for (int i = 0; i < 10; ++i) {
            make_tf(0.0f, {0.0f, 2.0f, 0.0f}, raw);
            stab.update(raw, kDt, true, true, out);
        }
        // Enter speeder bike immediately (aim_live=false, horizontal cruise > 10 m/s, upright then banked 25 deg)
        make_tf(0.0f, {0.0f, 2.0f, 0.25f}, raw);
        stab.update(raw, kDt, false, false, out);
        make_tf(25.0f * kDeg, {0.0f, 2.0f, 0.50f}, raw);
        const auto veh_res = stab.update(raw, kDt, false, false, out);
        check(!veh_res.active,
              "audit stabilizer: fast horizontal vehicle cruise immediately clears infantry gate (no speeder freeze)");
    }

    // 3. Offline guard: ignore exe directory path substrings (-mp / -server in folder names)
    {
        check(!swbf2vr::safety::has_blocked_online_flag(
                  R"("C:\Games\swbf2-mp-offline\starwarsbattlefrontii.exe" -novid)"),
              "audit offline_guard: ignores '-mp' inside quoted exe path");
        check(!swbf2vr::safety::has_blocked_online_flag(
                  R"(D:\my-server-backup\starwarsbattlefrontii.exe -windowed)"),
              "audit offline_guard: ignores '-server' inside unquoted exe path");
        check(swbf2vr::safety::has_blocked_online_flag(
                  R"("C:\Games\swbf2\starwarsbattlefrontii.exe" -mp)"),
              "audit offline_guard: still blocks real '-mp' launch argument");
        check(swbf2vr::safety::has_blocked_online_flag("-online"),
              "audit offline_guard: still blocks bare '-online' token");
    }

    // 4. XInput left-handed rumble separation (swap ONLY Frostbite game motors, NOT mod physical pulses)
    {
        using namespace swbf2vr::hooks;
        reset_virtual_gamepad_pulses();
        // Trigger physical LEFT-hand mod pulse (hand_mask=1) with zero game rumble
        trigger_haptic_pulse(1, 0.80f, 200);
        const RumbleState rh = get_virtual_rumble(false);
        const RumbleState lh = get_virtual_rumble(true);
        check(near_f(rh.left, 0.80f, 0.02f) && near_f(rh.right, 0.0f, 0.02f),
              "audit haptics: RH mode delivers hand_mask=1 pulse to physical left hand");
        check(near_f(lh.left, 0.80f, 0.02f) && near_f(lh.right, 0.0f, 0.02f),
              "audit haptics: LH mode keeps hand_mask=1 physical pulse on physical left hand (no double swap)");
        reset_virtual_gamepad_pulses();
    }

    // 5. Config safety: NaN/Inf rejected, ';' inline comments stripped, classic decimal output
    {
        swbf2vr::config::Config cfg{};
        swbf2vr::config::parse_ini(
            "vr_scale = NaN\nworld_scale = inf\nvr_hud_scale = 1.25 ; semicolon comment\n", cfg);
        check(near_f(cfg.vr_scale, 0.85f), "audit config: NaN float rejected safely");
        check(near_f(cfg.world_scale, 1.0f), "audit config: Inf float rejected safely");
        check(near_f(cfg.vr_hud_scale, 1.25f), "audit config: semicolon inline comment stripped");
        const std::string text = swbf2vr::config::format_default_ini(cfg);
        check(text.find("vr_hud_scale = 1.25") != std::string::npos &&
                  text.find("aim_mode = hand") != std::string::npos,
              "audit config: classic decimal formatting and default aim_mode=hand persisted");
    }

    // 6. OpenXR swapchain format priority (BGRA8_SRGB > RGBA8_UNORM), shader OETF flag, and HLSL compile
    {
        using namespace swbf2vr::xr;
        const int64_t bgra_srgb_and_rgba_unorm[2] = {
            static_cast<int64_t>(DXGI_FORMAT_R8G8B8A8_UNORM),
            static_cast<int64_t>(DXGI_FORMAT_B8G8R8A8_UNORM_SRGB),
        };
        check(select_preferred_swapchain_format(bgra_srgb_and_rgba_unorm, 2u) == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB,
              "audit xr: BGRA8_UNORM_SRGB outranks RGBA8_UNORM");
        check(!should_encode_srgb_in_shader(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, true) &&
                  !should_encode_srgb_in_shader(DXGI_FORMAT_R16G16B16A16_FLOAT, true) &&
                  should_encode_srgb_in_shader(DXGI_FORMAT_R8G8B8A8_UNORM, true) &&
                  !should_encode_srgb_in_shader(DXGI_FORMAT_R8G8B8A8_UNORM, false),
              "audit xr: software Linear->sRGB OETF triggers strictly for linear -> non-sRGB UNORM targets");

        // Verify updated kBlitPS & kHudQuadPS HLSL (with encodeSrgb & linear_to_srgb) compile cleanly!
        HMODULE d3dc = LoadLibraryW(L"d3dcompiler_47.dll");
        if (d3dc != nullptr) {
            using D3DCompileFn = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*,
                                                  ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT,
                                                  ID3DBlob**, ID3DBlob**);
            auto compile = reinterpret_cast<D3DCompileFn>(GetProcAddress(d3dc, "D3DCompile"));
            if (compile != nullptr) {
                ID3DBlob* blob = nullptr;
                ID3DBlob* err = nullptr;
                const char* ps_src = blit_ps_source();
                const HRESULT hr1 = compile(ps_src, std::strlen(ps_src), "blit_ps_audit", nullptr, nullptr,
                                            "main", "ps_5_0", 0, 0, &blob, &err);
                check(SUCCEEDED(hr1) && blob != nullptr, "audit hlsl: updated kBlitPS compiles cleanly");
                if (blob) { blob->Release(); blob = nullptr; }
                if (err) { err->Release(); err = nullptr; }

                const char* hq_src = hud_quad_ps_source();
                const HRESULT hr2 = compile(hq_src, std::strlen(hq_src), "hud_quad_ps_audit", nullptr, nullptr,
                                            "main", "ps_5_0", 0, 0, &blob, &err);
                check(SUCCEEDED(hr2) && blob != nullptr, "audit hlsl: updated kHudQuadPS compiles cleanly");
                if (blob) { blob->Release(); blob = nullptr; }
                if (err) { err->Release(); err = nullptr; }
            }
            FreeLibrary(d3dc);
        }
    }
}

void test_v101_volumetric_cutscene_and_hero_1p() {
    // 1. Auto 2D cutscene detection (Bink campaign videos without 3D setupViews calls)
    {
        using namespace swbf2vr::xr;
        check(!should_use_auto_2d_cutscene(RenderMode::Theater, 20u, false, false),
              "v1.0.1 cutscene: Theater mode never re-triggers auto_2d_cutscene");
        check(!should_use_auto_2d_cutscene(RenderMode::StereoSBS, 5u, false, false),
              "v1.0.1 cutscene: requires >= 6 stale 3D frames before engaging");
        check(should_use_auto_2d_cutscene(RenderMode::StereoSBS, 6u, false, false),
              "v1.0.1 cutscene: engages cleanly in StereoSBS when 3D world pauses");
        check(should_use_auto_2d_cutscene(RenderMode::Mono6DOF, 12u, false, false),
              "v1.0.1 cutscene: engages cleanly in Mono6DOF when 3D world pauses");
        check(!should_use_auto_2d_cutscene(RenderMode::StereoSBS, 20u, true, false),
              "v1.0.1 cutscene: never triggers during live infantry aiming");
        check(!should_use_auto_2d_cutscene(RenderMode::StereoSBS, 20u, false, true),
              "v1.0.1 cutscene: never triggers in Main Menu diorama");

        // Fullscreen opaque 2D cutscene/splash frame during !aim_live && in_game_menu uses 1.0 opaque backing
        BackbufferProbeResult full2d{};
        full2d.lit_count = 16u;
        full2d.corner_lit_count = 4u;
        full2d.is_opaque_scene = true;
        const VrHudOverlayDecision opaque_dec =
            decide_vr_hud_overlay(true, false, true, full2d, 0u, false, true);
        check(opaque_dec.allow && near_f(opaque_dec.menu_dim, 1.0f),
              "v1.0.1 cutscene: fullscreen opaque 2D frame uses solid 1.0 backing (no transparency)");

        // Sparse pause/defeat menu still uses 0.62 dim
        BackbufferProbeResult sparse_menu{};
        sparse_menu.lit_count = 6u;
        sparse_menu.corner_lit_count = 1u;
        const VrHudOverlayDecision sparse_dec =
            decide_vr_hud_overlay(true, false, true, sparse_menu, 0u, false, true);
        check(sparse_dec.allow && near_f(sparse_dec.menu_dim, 0.62f),
              "v1.0.1 cutscene: sparse 2D pause menu keeps 0.62 dim");
    }

    // 2. Hero / Reinforcement 3P -> 1P eye camera math (Frostbite row-major basis: fwd = -row2, up = row1)
    {
        // Identity Frostbite transform: right=(1,0,0), up=(0,1,0), back=(0,0,1) -> forward=(0,0,-1)
        const float id_tf[16] = {
            1.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f, 0.0f,
            10.0f, 2.0f, 22.0f, 1.0f,
        };
        const float target[3] = {10.0f, 2.0f, 20.0f};
        float out_pos[3]{};
        check(swbf2vr::math::compute_third_person_to_first_person_pos(id_tf, target, 0.22f, 0.08f, out_pos) &&
                  near_f(out_pos[0], 10.0f) &&
                  near_f(out_pos[1], 2.08f) &&
                  near_f(out_pos[2], 19.78f),
              "v1.0.1 hero1p: identity basis offsets +0.22m along -Z and +0.08m along +Y");

        // 90 deg yaw left: back = (-1, 0, 0) -> forward = (+1, 0, 0)
        const float rot_tf[16] = {
            0.0f, 0.0f, -1.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            -1.0f, 0.0f, 0.0f, 0.0f,
            5.0f, 1.0f, 3.0f, 1.0f,
        };
        check(swbf2vr::math::compute_third_person_to_first_person_pos(rot_tf, target, 0.30f, -0.05f, out_pos) &&
                  near_f(out_pos[0], 10.30f) &&
                  near_f(out_pos[1], 1.95f) &&
                  near_f(out_pos[2], 20.0f),
              "v1.0.1 hero1p: rotated basis projects forward along -row2");

        // Clamps extreme offsets safely
        check(swbf2vr::math::compute_third_person_to_first_person_pos(id_tf, target, 9.0f, -9.0f, out_pos) &&
                  near_f(out_pos[1], 1.70f) &&
                  near_f(out_pos[2], 19.40f),
              "v1.0.1 hero1p: clamps extreme fwd/up offsets to safe bounds");

        // 2b. Over-the-shoulder horizontal pivot removal (aimSim+0x460 - aimSim+0x230)
        // Right shoulder (+0.40m X) -> dead-center X while preserving exact eye height Y
        const float shoulder_r[3] = {51.88f, 28.20f, 672.46f};
        float centered[3]{};
        swbf2vr::math::remove_third_person_shoulder_offset(shoulder_r, 0.40f, 0.0f, 0.0f, 0.0f, centered);
        check(near_f(centered[0], 51.48f) && near_f(centered[1], 28.20f) && near_f(centered[2], 672.46f),
              "v1.0.1 hero1p: removes right-shoulder offset while preserving exact eye height Y");

        // Left shoulder swap (-0.40m X) -> same dead-center X with zero lateral jump
        const float shoulder_l[3] = {51.08f, 28.20f, 672.46f};
        swbf2vr::math::remove_third_person_shoulder_offset(shoulder_l, -0.40f, 0.0f, 0.0f, 0.0f, centered);
        check(near_f(centered[0], 51.48f) && near_f(centered[1], 28.20f) && near_f(centered[2], 672.46f),
              "v1.0.1 hero1p: removes left-shoulder offset cleanly on shoulder swap");

        // Render-frame yaw advance (+0.20 rad) rotates horizontal shift per Frostbite 0x1416DF51C basis
        const float dyaw = 0.20f;
        const float exp_dx = 0.40f * std::cos(dyaw);
        const float exp_dz = 0.40f * std::sin(dyaw);
        const float shifted_rot[3] = {50.0f + exp_dx, 28.20f, 670.0f + exp_dz};
        swbf2vr::math::remove_third_person_shoulder_offset(shifted_rot, 0.40f, 0.0f, 1.0f, 1.0f + dyaw, centered);
        check(near_f(centered[0], 50.0f, 1e-4f) && near_f(centered[1], 28.20f) && near_f(centered[2], 670.0f, 1e-4f),
              "v1.0.1 hero1p: rotates shoulder shift cleanly across render-frame yaw delta");

        // Oversized (>1.5m) or NaN shift safely falls back to untouched target_pos
        swbf2vr::math::remove_third_person_shoulder_offset(shoulder_r, 3.0f, 0.0f, 0.0f, 0.0f, centered);
        check(near_f(centered[0], shoulder_r[0]) && near_f(centered[2], shoulder_r[2]),
              "v1.0.1 hero1p: rejects oversized >1.5m shoulder shift safely");
    }

    // 3. Config defaults, clamping, INI roundtrip, and VR menu signature for Hero 1P settings
    {
        swbf2vr::config::Config cfg{};
        check(cfg.vr_force_1p_heroes && near_f(cfg.hero_1p_fwd_m, 0.13f) && near_f(cfg.hero_1p_up_m, 0.02f),
              "v1.0.1 config: default vr_force_1p_heroes=1, fwd=0.13, up=0.02");
        swbf2vr::config::parse_ini("vr_force_1p_heroes = 0\nhero_1p_fwd_m = 5.0\nhero_1p_up_m = -5.0\n", cfg);
        check(!cfg.vr_force_1p_heroes && near_f(cfg.hero_1p_fwd_m, 0.60f) && near_f(cfg.hero_1p_up_m, -0.30f),
              "v1.0.1 config: parses & clamps hero_1p offsets");

        swbf2vr::config::Config rt{};
        swbf2vr::config::parse_ini(swbf2vr::config::format_default_ini(cfg), rt);
        check(!rt.vr_force_1p_heroes && near_f(rt.hero_1p_fwd_m, 0.60f) && near_f(rt.hero_1p_up_m, -0.30f),
              "v1.0.1 config: INI roundtrip preserves hero_1p settings");

        swbf2vr::xr::VrMenu menu;
        menu.set_open(true, 1000ull);
        swbf2vr::xr::VrMenuDisplayState ds{};
        ds.cfg = rt;
        check(menu.render_if_needed(ds, 1000ull), "v1.0.1 menu: initial render succeeds");
        ds.cfg.vr_force_1p_heroes = true;
        check(menu.render_if_needed(ds, 1010ull), "v1.0.1 menu: toggling vr_force_1p_heroes triggers re-render");
        ds.cfg.hero_1p_fwd_m = 0.26f;
        check(menu.render_if_needed(ds, 1020ull), "v1.0.1 menu: changing hero_1p_fwd_m triggers re-render");
    }

    // 3b. Dynamic VR NearPlane policy (0.04m for 1P troopers vs 0.12m capsule-safe head-clip when Hero/3P -> 1P is active)
    {
        using swbf2vr::hooks::compute_vr_near_plane;
        using swbf2vr::hooks::should_activate_hero_1p_camera;
        check(near_f(compute_vr_near_plane(0.06f, true, false), 0.040f),
              "v1.0.1 near_plane: 1P troopers tighten 0.06m -> 0.04m for close 6DOF weapons");
        check(near_f(compute_vr_near_plane(0.06f, true, true), 0.120f),
              "v1.0.1 near_plane: Hero/3P 1P lifts 0.06m -> 0.12m to clip 3P head without wall clipping");
        check(near_f(compute_vr_near_plane(0.20f, true, true), 0.200f),
              "v1.0.1 near_plane: Hero/3P 1P preserves already larger 0.20m near plane");
        check(near_f(compute_vr_near_plane(0.06f, false, true), 0.060f),
              "v1.0.1 near_plane: non-Reversed-Z views left untouched");
        check(near_f(compute_vr_near_plane(0.50f, true, true), 0.500f),
              "v1.0.1 near_plane: distant >0.25m sky/overview near planes left untouched");

        // 3c. Hero/3P -> 1P gameplay gate (disengages cleanly on Victory/Defeat/Pre-Spawn/Diorama!)
        const float valid_pos[3] = {122.0f, 28.2f, 754.1f};
        const float zero_pos[3] = {0.0f, 0.0f, 0.0f};
        const float diorama_pos[3] = {0.0f, -2998.0f, 2.2f};
        check(should_activate_hero_1p_camera(true, true, false, true, valid_pos, 2.25f, true),
              "v1.0.1 hero1p gate: activates during live Hero gameplay");
        check(!should_activate_hero_1p_camera(true, true, false, false, valid_pos, 2.25f, true),
              "v1.0.1 hero1p gate: disengages on Victory/Defeat/Pause when gameplay_active=false");
        check(!should_activate_hero_1p_camera(true, true, false, true, zero_pos, 4.27f, true),
              "v1.0.1 hero1p gate: rejects uninitialized (0,0,0) pre-spawn pivot");
        check(!should_activate_hero_1p_camera(true, true, false, true, diorama_pos, 2.25f, true),
              "v1.0.1 hero1p gate: rejects Main Menu diorama (y < -400)");
        check(!should_activate_hero_1p_camera(true, true, true, true, valid_pos, 2.25f, true),
              "v1.0.1 hero1p gate: disengages while death comfort stabilization is active");
    }

    // 4. Frostbite VrQualityConfig smooth VR TAA + separated HBAO vs volumetric temporal flags
    {
        swbf2vr::engine::VrQualityConfig q{};
        check(near_f(q.taa_responsiveness, 0.55f) && near_f(q.taa_antiflicker, 0.35f) &&
                  q.allow_temporal_ao && q.allow_temporal_volumetrics,
              "v1.0.1 frostbite: smooth VR TAA (resp=0.55, antiflicker=0.35) + independent HBAO/volumetric temporal flags");
    }

    // 5. Theater-mode / aim_mode=off gameplay releases MenuNavigationDetector immediately
    {
        using namespace swbf2vr::xr;
        MenuNavigationDetector nav;
        MenuStickDpadProcessor mpad;
        nav.notify_level_entered(1000ull);
        // On spawn in Theater mode (cursor hidden, diorama exited OR raw AimAssist gameplay_active=true):
        // Left stick must NOT be hijacked into D-Pad (prevents Emote Wheel popup & movement lock).
        check(!nav.update(true, false, false, true, {10.0f, 5.0f, 20.0f}, 1050ull, false),
              "v1.0.1 theater menu guard: gameplay_active immediately releases level_enter menu latch");
        ControllerState st{};
        st.active = true;
        st.move_x = -0.8f;
        st.move_y = 0.7f;
        check(mpad.process(st, false, false) == 0u && near_f(st.move_x, -0.8f) && near_f(st.move_y, 0.7f) && st.dpad == 0u,
              "v1.0.1 theater menu guard: Left Stick movement passes through untouched after release");

        // Diorama -> gameplay transition without AimAssist (e.g. Theater vehicle/starfighter/saber spawn)
        nav.reset();
        nav.notify_level_entered(2000ull);
        check(nav.update(false, false, true, true, {0.0f, -900.0f, 0.0f}, 2050ull, false),
              "v1.0.1 theater menu guard: stays engaged in class-select diorama");
        check(!nav.update(false, false, false, true, {15.0f, 12.0f, -30.0f}, 2100ull, false),
              "v1.0.1 theater menu guard: leaving diorama immediately releases menu mode even without AimAssist");
    }

    // 6. Frostbite chunked ModelHandle pool bit-scan slot math (0x140D405F0)
    {
        using swbf2vr::math::compute_frostbite_handle_pool_slot;
        uint32_t b = 99u, idx = 99u;
        check(!compute_frostbite_handle_pool_slot(0u, b, idx) &&
                  !compute_frostbite_handle_pool_slot(1u, b, idx) &&
                  !compute_frostbite_handle_pool_slot(0x01000000u, b, idx),
              "v1.0.1 handle pool: rejects invalid handles (<2 or >=16M)");
        check(compute_frostbite_handle_pool_slot(2u, b, idx) && b == 0u && idx == 0u,
              "v1.0.1 handle pool: handle=2 -> bucket=0 local=0");
        check(compute_frostbite_handle_pool_slot(17u, b, idx) && b == 0u && idx == 15u,
              "v1.0.1 handle pool: handle=17 -> bucket=0 local=15");
        check(compute_frostbite_handle_pool_slot(18u, b, idx) && b == 1u && idx == 0u,
              "v1.0.1 handle pool: handle=18 -> bucket=1 local=0");
        check(compute_frostbite_handle_pool_slot(49u, b, idx) && b == 1u && idx == 31u,
              "v1.0.1 handle pool: handle=49 -> bucket=1 local=31");
        check(compute_frostbite_handle_pool_slot(50u, b, idx) && b == 2u && idx == 0u,
              "v1.0.1 handle pool: handle=50 -> bucket=2 local=0");
        check(compute_frostbite_handle_pool_slot(113u, b, idx) && b == 2u && idx == 63u,
              "v1.0.1 handle pool: handle=113 -> bucket=2 local=63");
        check(compute_frostbite_handle_pool_slot(114u, b, idx) && b == 3u && idx == 0u,
              "v1.0.1 handle pool: handle=114 -> bucket=3 local=0");
    }

    // 7. 3P Hero / Reinforcement 6DOF weapon mesh & socket delta (blasters + lightsabers)
    {
        using namespace swbf2vr::math;
        constexpr float kDeg = 3.1415926535f / 180.0f;
        const float world0[16] = {
            1.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f, 0.0f,
            122.5f, 28.49f, 755.75f, 1.0f,
        };

        // 7a. 6DOF Hand-Aim lifts hip-level 3P blaster directly to live VR hand across +-90 deg turns
        for (float yaw_deg : {-90.0f, 0.0f, 90.0f}) {
            const float yaw = yaw_deg * kDeg;
            float base_tf[16]{};
            compose_vr_camera_transform(world0, {0, 0, 0}, quat_from_yaw_rad(yaw), 1.0f, base_tf);
            const Vec3 head_rel = rotate_vec3(quat_from_yaw_rad(yaw), {0.06f, -0.04f, -0.05f});
            const Vec3 hand_rel = rotate_vec3(quat_from_yaw_rad(yaw), {0.18f, -0.22f, -0.38f});
            FirstPersonWeaponDelta d{};
            d.head_offset_world = head_rel;
            d.hand_offset_from_head = hand_rel;
            d.aim_yaw_rad = yaw;
            d.aim_pitch_rad = 0.0f;
            d.base_y_offset = -0.12f;
            d.cancel_head_translation = true;
            d.apply_hand_6dof = true;
            d.lock_grip_to_hand = true;
            d.hand_orient = mul(quat_from_yaw_rad(yaw), quat_from_roll_rad(20.0f * kDeg));

            // Leia's 3P Defender pistol originally down at her right hip (~45cm below eyes, ~20cm fwd)
            const Vec3 hip_off = rotate_vec3(quat_from_yaw_rad(yaw), {0.22f, -0.45f, -0.20f});
            const float orig_hip[3] = {
                base_tf[12] + hip_off.x,
                base_tf[13] + hip_off.y,
                base_tf[14] + hip_off.z,
            };
            float wd[16]{};
            float target_pos[3]{};
            check(compute_third_person_weapon_mesh_delta(base_tf, d, orig_hip, 1.0f, wd, target_pos),
                  "v1.0.1 3P weapon 6DOF: computes valid rigid delta");

            float new_grip[3]{};
            transform_frostbite_point3(orig_hip, wd, new_grip);
            check(near_f(new_grip[0], target_pos[0], 1e-4f) &&
                      near_f(new_grip[1], target_pos[1], 1e-4f) &&
                      near_f(new_grip[2], target_pos[2], 1e-4f),
                  "v1.0.1 3P weapon 6DOF: hip-level weapon grip lands exactly at VR hand target_pos");

            // Attached lightsaber blade / scope 0.80m above grip preserves exact rigid distance after roll
            const float blade_tip_orig[3] = {orig_hip[0], orig_hip[1] + 0.80f, orig_hip[2]};
            float blade_tip_new[3]{};
            transform_frostbite_point3(blade_tip_orig, wd, blade_tip_new);
            const float blade_len = std::sqrt(
                (blade_tip_new[0] - new_grip[0]) * (blade_tip_new[0] - new_grip[0]) +
                (blade_tip_new[1] - new_grip[1]) * (blade_tip_new[1] - new_grip[1]) +
                (blade_tip_new[2] - new_grip[2]) * (blade_tip_new[2] - new_grip[2]));
            check(near_f(blade_len, 0.80f, 1e-4f),
                  "v1.0.1 3P weapon 6DOF: attached saber blade / scope preserves exact rigid offset");
        }

        // 7b. Head-Aim fallback raises 3P Hero weapon cleanly into lower-right / lower-left 1P view
        {
            FirstPersonWeaponDelta d_head{};
            d_head.cancel_head_translation = true;
            d_head.apply_hand_6dof = false;
            d_head.base_y_offset = -0.12f;
            d_head.left_handed = false;
            const float orig_hip[3] = {world0[12] + 0.25f, world0[13] - 0.50f, world0[14] - 0.15f};
            float wd[16]{};
            float target_r[3]{};
            check(compute_third_person_weapon_mesh_delta(world0, d_head, orig_hip, 1.0f, wd, target_r),
                  "v1.0.1 3P weapon head-aim: computes valid delta");
            check(near_f(target_r[0] - world0[12], 0.18f, 1e-4f) &&
                      near_f(target_r[1] - world0[13], -0.26f, 1e-4f) &&
                      near_f(target_r[2] - world0[14], -0.38f, 1e-4f),
                  "v1.0.1 3P weapon head-aim: raises right-handed Hero weapon into visible 1P lower-right view");

            d_head.left_handed = true;
            float target_l[3]{};
            check(compute_third_person_weapon_mesh_delta(world0, d_head, orig_hip, 1.0f, wd, target_l) &&
                      near_f(target_l[0] - world0[12], -0.18f, 1e-4f),
                  "v1.0.1 3P weapon head-aim: left-handed mirrors cleanly to lower-left 1P view");
        }

        // 7c. Eye-clearance guard keeps 3P Hero weapon outside the 0.12m Hero near plane
        {
            FirstPersonWeaponDelta d_eye{};
            d_eye.apply_hand_6dof = true;
            d_eye.hand_offset_from_head = {0.01f, -0.02f, -0.03f};  // Inside eyeball
            d_eye.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};
            const float orig_hip[3] = {world0[12], world0[13] - 0.45f, world0[14] - 0.20f};
            float wd[16]{};
            float target_pos[3]{};
            check(compute_third_person_weapon_mesh_delta(world0, d_eye, orig_hip, 1.0f, wd, target_pos),
                  "v1.0.1 3P weapon eye-clear: succeeds");
            const float r_xz = std::hypot(target_pos[0] - world0[12], target_pos[2] - world0[14]);
            check(r_xz >= 0.159f, "v1.0.1 3P weapon eye-clear: pushes grip outside 0.12m Hero near plane");
        }

        // 7d. Frostbite MeshModelManager slot_type (0=Model, 1=CompositeModel, 2=non-Model)
        //     and SocketAttachment visSlot (0/1=3P, 2=1P-only) filters
        {
            check(swbf2vr::hooks::is_frostbite_model_slot_type(0u),
                  "v1.0.1 3P weapon slotType: accepts standard Model (slot_type=0)");
            check(swbf2vr::hooks::is_frostbite_model_slot_type(1u),
                  "v1.0.1 3P weapon slotType: accepts CompositeModel (slot_type=1)");
            check(!swbf2vr::hooks::is_frostbite_model_slot_type(2u) &&
                      !swbf2vr::hooks::is_frostbite_model_slot_type(0xFFFFFFFFu),
                  "v1.0.1 3P weapon slotType: rejects non-Model entity (slot_type>=2)");

            check(swbf2vr::hooks::is_frostbite_socket_3p_vis_slot(0) &&
                      swbf2vr::hooks::is_frostbite_socket_3p_vis_slot(1),
                  "v1.0.1 3P weapon socket visSlot: accepts active/secondary 3P slots (0 & 1)");
            check(!swbf2vr::hooks::is_frostbite_socket_3p_vis_slot(2) &&
                      !swbf2vr::hooks::is_frostbite_socket_3p_vis_slot(-1),
                  "v1.0.1 3P weapon socket visSlot: rejects 1P-only (2) and invalid slots");

            // 7e. Per-MeshModel filtering on shared character+weapon ModelRenderCache
            const uintptr_t fake_model = 0x10000000ull;
            const uintptr_t fake_mrc = fake_model + swbf2vr::engine::offsets::kModelToMrcOffset;
            const uintptr_t body_root_mm = fake_model + 0x60ull;  // mrc - 0x280
            const uintptr_t blaster_child_mm = 0x10005000ull;
            const uintptr_t cape_child_mm = 0x10006000ull;
            const uintptr_t filters[1] = {blaster_child_mm};
            check(swbf2vr::hooks::should_transform_hero_3p_mesh_entry(
                      fake_mrc, blaster_child_mm, 3u, 0u, 0u, false, filters, 1u),
                  "v1.0.1 3P weapon filter: transforms exact weapon MeshModel inside shared character MRC");
            check(!swbf2vr::hooks::should_transform_hero_3p_mesh_entry(
                      fake_mrc, body_root_mm, 3u, 1u, 128u, false, filters, 1u) &&
                      !swbf2vr::hooks::should_transform_hero_3p_mesh_entry(
                          fake_mrc, cape_child_mm, 3u, 1u, 16u, false, filters, 1u),
                  "v1.0.1 3P weapon filter: leaves character body & cape untouched inside shared MRC");
            check(!swbf2vr::hooks::should_transform_hero_3p_mesh_entry(
                      fake_mrc, body_root_mm, 3u, 1u, 128u, true, nullptr, 0u),
                  "v1.0.1 3P weapon filter: body-skeleton guard blocks humanoid root (>64 bones) even in wildcard mode");
            check(swbf2vr::hooks::should_transform_hero_3p_mesh_entry(
                      fake_mrc, body_root_mm, 1u, 0u, 0u, true, nullptr, 0u),
                  "v1.0.1 3P weapon filter: standalone 1-entry rigid weapon Model allowed in wildcard mode");

            // 7f. MeshInstance live local AABB -> exact world pivot (fixes skinned weapon CurTransform-at-feet bug)
            const float leia_feet_tf[16] = {
                1.0f, 0.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f, 0.0f,
                0.0f, 0.0f, 1.0f, 0.0f,
                122.04f, 26.63f, 754.13f, 1.0f,
            };
            const float pistol_min[3] = {0.10f, 1.05f, 0.10f};
            const float pistol_max[3] = {0.30f, 1.25f, 0.40f};
            float wpn_world[3]{};
            float wpn_sz[3]{};
            check(compute_mesh_instance_aabb_world_center(pistol_min, pistol_max, leia_feet_tf, wpn_world, wpn_sz),
                  "v1.0.1 3P weapon AABB: computes exact hand-height world center from local AABB + CurTransform");
            check(near_f(wpn_world[0], 122.24f, 1e-3f) &&
                      near_f(wpn_world[1], 27.78f, 1e-3f) &&
                      near_f(wpn_world[2], 754.38f, 1e-3f) &&
                      near_f(wpn_sz[1], 0.20f, 1e-3f),
                  "v1.0.1 3P weapon AABB: pistol pivot sits at right hand (y=27.78m), NOT at character feet (y=26.63m)");

            const float uninit_min[3] = {1e30f, 1e30f, 1e30f};
            const float uninit_max[3] = {-1e30f, -1e30f, -1e30f};
            const float zero_aabb[3] = {0.0f, 0.0f, 0.0f};
            check(!compute_mesh_instance_aabb_world_center(uninit_min, uninit_max, leia_feet_tf, wpn_world) &&
                      !compute_mesh_instance_aabb_world_center(zero_aabb, zero_aabb, leia_feet_tf, wpn_world),
                  "v1.0.1 3P weapon AABB: rejects uninitialized inverted and zero-volume AABBs");

            // 7g. Exact MeshSetLod bone-part AABB transform by Frostbite 3x4 skinning matrix
            //     (90 deg yaw around +Y + translation to Leia's right hand at (121.80, 27.75, 754.00))
            const float bone_yaw90_3x4[12] = {
                0.0f, 0.0f, 1.0f, 121.80f,
                0.0f, 1.0f, 0.0f, 27.75f,
                -1.0f, 0.0f, 0.0f, 754.00f,
            };
            const float bmin[3] = {-0.05f, -0.10f, 0.00f};
            const float bmax[3] = {0.05f, 0.10f, 0.30f};
            float wmin[3]{}, wmax[3]{};
            check(transform_aabb_by_frostbite_bone_3x4(bmin, bmax, bone_yaw90_3x4, nullptr, wmin, wmax),
                  "v1.0.1 3P bone-part AABB: transforms bind-pose AABB by 3x4 skinning matrix");
            check(near_f(wmin[0], 121.80f, 1e-4f) && near_f(wmax[0], 122.10f, 1e-4f) &&
                      near_f(wmin[1], 27.65f, 1e-4f) && near_f(wmax[1], 27.85f, 1e-4f) &&
                      near_f(wmin[2], 753.95f, 1e-4f) && near_f(wmax[2], 754.05f, 1e-4f),
                  "v1.0.1 3P bone-part AABB: rotated weapon box lands accurately at world right hand");
            const float zero_bone[12]{};
            check(!transform_aabb_by_frostbite_bone_3x4(bmin, bmax, zero_bone, nullptr, wmin, wmax),
                  "v1.0.1 3P bone-part AABB: rejects collapsed zero skinning matrix");

            // 7h. Resting lap/hip hand clamp keeps short 3P blasters inside -50 deg lower FOV
            FirstPersonWeaponDelta d_lap{};
            d_lap.apply_hand_6dof = true;
            d_lap.hand_offset_from_head = {0.18f, -0.58f, -0.15f};
            d_lap.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};
            float wd_lap[16]{};
            float tgt_lap[3]{};
            const float orig_pistol[3] = {world0[12] + 0.20f, world0[13] - 0.45f, world0[14] - 0.20f};
            check(compute_third_person_weapon_mesh_delta(world0, d_lap, orig_pistol, 1.0f, wd_lap, tgt_lap),
                  "v1.0.1 3P weapon lap clamp: succeeds");
            check((tgt_lap[1] - world0[13]) >= -0.381f && (tgt_lap[2] - world0[14]) <= -0.259f,
                  "v1.0.1 3P weapon lap clamp: keeps low resting hand inside visible -50 deg FOV envelope");

            // 7i. Selective camera-proximity view un-exclude: un-excludes ONLY weapon MeshModel
            //     (and direct weapon child attachments) while keeping the Hero's body camera-culled
            const uintptr_t scope_mrc = fake_mrc;
            const uintptr_t other_mrc = fake_mrc + 0x4000ull;
            const uintptr_t weapon_scope_child_mm = 0x10007000ull;
            check(swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                      scope_mrc, scope_mrc, blaster_child_mm, body_root_mm, filters, 1u),
                  "v1.0.1 3P weapon un-exclude: un-excludes exact active weapon MeshModel");
            check(swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                      scope_mrc, scope_mrc, weapon_scope_child_mm, blaster_child_mm, filters, 1u),
                  "v1.0.1 3P weapon un-exclude: un-excludes direct weapon attachment child MeshModel");
            check(!swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                      scope_mrc, scope_mrc, body_root_mm, 0u, filters, 1u) &&
                      !swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                          scope_mrc, scope_mrc, cape_child_mm, body_root_mm, filters, 1u),
                  "v1.0.1 3P weapon un-exclude: keeps Hero body root and non-weapon cape camera-culled");
            check(!swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                      scope_mrc, other_mrc, blaster_child_mm, body_root_mm, filters, 1u) &&
                      !swbf2vr::hooks::should_unexclude_hero_3p_weapon_mesh_model(
                          scope_mrc, scope_mrc, blaster_child_mm, body_root_mm, nullptr, 0u),
                  "v1.0.1 3P weapon un-exclude: rejects mismatched MRC and empty filter list");

            // 7j. Hero 3P forearm+hand+finger bone mask (Right & Left arm, excludes Head/Torso/UpperArm/IK)
            const char* hero_bones[] = {
                "Reference",         // 0
                "Hips",              // 1
                "Spine",             // 2
                "Spine2",            // 3
                "Neck",              // 4
                "Head",              // 5
                "RightShoulder",     // 6
                "RightArm",          // 7
                "RightArmRoll",      // 8
                "RightForeArm",      // 9
                "RightForeArmRoll",  // 10 (parented to RightArm like Frostbite twist bones)
                "RightHand",         // 11
                "RightHandIndex1",   // 12
                "RightHandThumb1",   // 13
                "IKRightHand",       // 14 (IK helper - must NOT steal RightHand)
                "LeftShoulder",      // 15
                "LeftArm",           // 16
                "LeftForeArm",       // 17
                "LeftHand",          // 18
                "LeftHandIndex1",    // 19
                "Cape_01",           // 20
            };
            const int32_t hero_hier[] = {
                -1, 0, 1, 2, 3, 4,
                3, 6, 7, 7, 7, 9, 11, 11, 0,
                3, 15, 16, 17, 18, 3,
            };
            constexpr uint32_t kNumHeroBones = 21u;
            uint8_t keep_r[kNumHeroBones]{};
            const auto rm = swbf2vr::hooks::build_hero_arm_bone_mask(
                hero_bones, hero_hier, kNumHeroBones, false, keep_r, kNumHeroBones);
            check(rm.valid && rm.upper_arm_idx == 7u && rm.forearm_idx == 9u && rm.hand_idx == 11u &&
                      rm.upper_kept_count == 2u && rm.fore_kept_count == 2u && rm.hand_kept_count == 3u &&
                      rm.kept_count == 7u,
                  "v1.0.1 3P arm mask: resolves RightArm+Roll (Upper), RightForeArm+Roll (Fore), RightHand+fingers (Hand)");
            check(keep_r[7] == kHeroBoneUpperArm && keep_r[8] == kHeroBoneUpperArm &&
                      keep_r[9] == kHeroBoneForeArm && keep_r[10] == kHeroBoneForeArm &&
                      keep_r[11] == kHeroBoneHand && keep_r[12] == kHeroBoneHand && keep_r[13] == kHeroBoneHand,
                  "v1.0.1 3P arm mask: assigns exact 4-state bone roles across full right arm");
            check(!keep_r[0] && !keep_r[3] && !keep_r[4] && !keep_r[5] &&
                      !keep_r[6] && !keep_r[14] && !keep_r[16] &&
                      !keep_r[17] && !keep_r[18] && !keep_r[20],
                  "v1.0.1 3P arm mask: excludes Head, Neck, Spine, Clavicle/Shoulder, IK helper, LeftArm, Cape");

            uint8_t keep_l[kNumHeroBones]{};
            const auto lm = swbf2vr::hooks::build_hero_arm_bone_mask(
                hero_bones, hero_hier, kNumHeroBones, true, keep_l, kNumHeroBones);
            check(lm.valid && lm.upper_arm_idx == 16u && lm.forearm_idx == 17u && lm.hand_idx == 18u &&
                      lm.upper_kept_count == 1u && lm.fore_kept_count == 1u && lm.hand_kept_count == 2u &&
                      lm.kept_count == 4u &&
                      keep_l[16] == kHeroBoneUpperArm && keep_l[17] == kHeroBoneForeArm &&
                      keep_l[18] == kHeroBoneHand && keep_l[19] == kHeroBoneHand &&
                      !keep_l[7] && !keep_l[9] && !keep_l[11],
                  "v1.0.1 3P arm mask: left-arm selection cleanly isolates LeftArm+LeftForeArm+LeftHand+fingers");

            // Non-humanoid droid skeleton gracefully disables arm reveal
            const char* droid_bones[] = {"Root", "SphereBody", "HeadDome", "Antenna"};
            const int32_t droid_hier[] = {-1, 0, 1, 2};
            uint8_t keep_d[4]{};
            check(!swbf2vr::hooks::build_hero_arm_bone_mask(droid_bones, droid_hier, 4u, false, keep_d, 4u).valid,
                  "v1.0.1 3P arm mask: non-humanoid droid skeleton falls back gracefully");

            // 7k. MeshSetLod bone-part filter: un-excludes Body/Arm MeshInstance, leaves Head/Hair culled
            const uint16_t head_parts[] = {4u, 5u};
            const uint16_t body_parts[] = {1u, 2u, 3u, 7u, 9u, 11u, 12u};
            check(!swbf2vr::hooks::mesh_lod_uses_any_kept_bone(head_parts, 2u, keep_r, kNumHeroBones),
                  "v1.0.1 3P arm inst filter: keeps Head/Hair MeshInstance excluded");
            check(swbf2vr::hooks::mesh_lod_uses_any_kept_bone(body_parts, 7u, keep_r, kNumHeroBones),
                  "v1.0.1 3P arm inst filter: reveals Body/Arm/Glove MeshInstance");

            // 7l. Hero arm-only GPU skinning matrix builder with non-zero boneOrigin + rotation + translation
            const float bone_org[3] = {100.0f, 20.0f, 700.0f};
            // Bone 0 (Head): identity rotation at world (122.0, 28.4, 755.0) => local trans = (22.0, 8.4, 55.0)
            // Bone 1 (ForeArm/Elbow): identity rotation at world (122.3, 27.6, 754.8) => local trans = (22.3, 7.6, 54.8)
            // Bone 2 (Hand): identity rotation at world (122.4, 27.7, 754.5) => local trans = (22.4, 7.7, 54.5)
            const float src_bones[36] = {
                1, 0, 0, 22.0f,   0, 1, 0, 8.4f,   0, 0, 1, 55.0f,
                1, 0, 0, 22.3f,   0, 1, 0, 7.6f,   0, 0, 1, 54.8f,
                1, 0, 0, 22.4f,   0, 1, 0, 7.7f,   0, 0, 1, 54.5f,
            };
            const uint8_t mini_mask[3] = {0u, 1u, 1u};
            const float elbow_bind[3] = {0.10f, 0.0f, 0.0f};
            float elbow_world[3]{};
            check(transform_point_by_frostbite_bone_3x4(elbow_bind, src_bones + 12, bone_org, elbow_world) &&
                      near_f(elbow_world[0], 122.4f, 1e-4f) &&
                      near_f(elbow_world[1], 27.6f, 1e-4f) &&
                      near_f(elbow_world[2], 754.8f, 1e-4f),
                  "v1.0.1 3P arm skinning: recovers exact world elbow joint with non-zero boneOrigin");

            // 90-deg yaw around +Y + shift to VR hand
            const float wd_rot90[16] = {
                0, 0, -1, 0,
                0, 1,  0, 0,
                1, 0,  0, 0,
                877.0f, 0.5f, 632.0f, 1.0f,
            };
            float dst_bones[36]{};
            check(build_hero_arm_only_skinning_matrices(
                      src_bones, 3u, mini_mask, wd_rot90, elbow_world, bone_org, dst_bones),
                  "v1.0.1 3P arm skinning: builds arm-only skinning buffer cleanly");

            // Kept Hand bone (bone 2) maps a finger vertex identically to transform_frostbite_point3(orig, wd_rot90)
            const float finger_bind[3] = {0.02f, -0.03f, 0.08f};
            float finger_orig_w[3]{};
            float finger_expected_w[3]{};
            float finger_actual_w[3]{};
            check(transform_point_by_frostbite_bone_3x4(finger_bind, src_bones + 24, bone_org, finger_orig_w),
                  "v1.0.1 3P arm skinning: orig finger world pos");
            transform_frostbite_point3(finger_orig_w, wd_rot90, finger_expected_w);
            check(transform_point_by_frostbite_bone_3x4(finger_bind, dst_bones + 24, bone_org, finger_actual_w) &&
                      near_f(finger_actual_w[0], finger_expected_w[0], 1e-3f) &&
                      near_f(finger_actual_w[1], finger_expected_w[1], 1e-3f) &&
                      near_f(finger_actual_w[2], finger_expected_w[2], 1e-3f),
                  "v1.0.1 3P arm skinning: kept hand/finger vertices lock millimeter-exact onto 6DOF weapon");

            // Collapsed Head bone (bone 0) has zero 3x3 and maps ANY bind vertex to exact transformed elbow_new
            float elbow_expected_w[3]{};
            transform_frostbite_point3(elbow_world, wd_rot90, elbow_expected_w);
            const float head_v[3] = {0.5f, 1.8f, -0.3f};
            const float head_actual_x = dst_bones[0] * head_v[0] + dst_bones[1] * head_v[1] + dst_bones[2] * head_v[2] + dst_bones[3] + bone_org[0];
            const float head_actual_y = dst_bones[4] * head_v[0] + dst_bones[5] * head_v[1] + dst_bones[6] * head_v[2] + dst_bones[7] + bone_org[1];
            const float head_actual_z = dst_bones[8] * head_v[0] + dst_bones[9] * head_v[1] + dst_bones[10] * head_v[2] + dst_bones[11] + bone_org[2];
            check(near_f(dst_bones[0], 0.0f, 1e-6f) && near_f(dst_bones[5], 0.0f, 1e-6f) && near_f(dst_bones[10], 0.0f, 1e-6f) &&
                      near_f(head_actual_x, elbow_expected_w[0], 1e-3f) &&
                      near_f(head_actual_y, elbow_expected_w[1], 1e-3f) &&
                      near_f(head_actual_z, elbow_expected_w[2], 1e-3f),
                  "v1.0.1 3P arm skinning: collapsed head/torso/leg bones converge cleanly to elbow_new (zero stretch)");

            // 7m. Frostbite FNV-1 32-bit bone name hash (verified against 0x14084B780 -> 0x140808D14)
            check(swbf2vr::hooks::frostbite_bone_name_hash("SpineX") == 0xE63FE97Au &&
                      swbf2vr::hooks::frostbite_bone_name_hash("RightForeArm") == 0x13C48AABu &&
                      swbf2vr::hooks::frostbite_bone_name_hash("RightHand") == 0xD8D7B6B6u &&
                      swbf2vr::hooks::frostbite_bone_name_hash("LeftForeArm") == 0xC284D726u &&
                      swbf2vr::hooks::frostbite_bone_name_hash("LeftHand") == 0xC7E96519u &&
                      swbf2vr::hooks::frostbite_bone_name_hash("Head") == 0x30131667u,
                  "v1.0.1 3P render skeleton hash: exact Frostbite FNV-1 32-bit bone hashes");

            // 7n. 248-bone visual render skeleton with 107 extra facial/hair bones under Head
            //     (exact reproduction of Leia skelBones=141 vs bodyBones=248 shift: indices #34..#62 are Hair,
            //      while RightForeArm/RightHand live at #165/#167 — hash-based lookup must reveal ONLY Body/Arm
            //      and keep Hair/Head MeshInstances 100% excluded!)
            constexpr uint32_t kRenderBones = 248u;
            std::vector<uint32_t> r_hashes(kRenderBones, 0u);
            std::vector<int32_t> r_hier(kRenderBones, 0);
            r_hashes[0] = swbf2vr::hooks::frostbite_bone_name_hash("Reference"); r_hier[0] = -1;
            r_hashes[1] = swbf2vr::hooks::frostbite_bone_name_hash("Hips");      r_hier[1] = 0;
            r_hashes[2] = swbf2vr::hooks::frostbite_bone_name_hash("Spine");     r_hier[2] = 1;
            r_hashes[3] = swbf2vr::hooks::frostbite_bone_name_hash("Neck");      r_hier[3] = 2;
            r_hashes[4] = swbf2vr::hooks::frostbite_bone_name_hash("Head");      r_hier[4] = 3;
            // Indices 5..111: 107 facial/lip/eyelid/hair bones under Head (so #34..#62 are Hair!)
            for (uint32_t i = 5u; i <= 111u; ++i) {
                char bname[32]{};
                std::snprintf(bname, sizeof(bname), "HairFace_%u", i);
                r_hashes[i] = swbf2vr::hooks::frostbite_bone_name_hash(bname);
                r_hier[i] = (i == 5u) ? 4 : static_cast<int32_t>(i - 1u);
            }
            // Right arm shifted past facial/hair block to #163..#172
            r_hashes[163] = swbf2vr::hooks::frostbite_bone_name_hash("RightShoulder");    r_hier[163] = 2;
            r_hashes[164] = swbf2vr::hooks::frostbite_bone_name_hash("RightArm");         r_hier[164] = 163;
            r_hashes[165] = swbf2vr::hooks::frostbite_bone_name_hash("RightForeArm");     r_hier[165] = 164;
            r_hashes[166] = swbf2vr::hooks::frostbite_bone_name_hash("RightForeArmRoll"); r_hier[166] = 164;
            r_hashes[167] = swbf2vr::hooks::frostbite_bone_name_hash("RightHand");        r_hier[167] = 165;
            r_hashes[168] = swbf2vr::hooks::frostbite_bone_name_hash("RightHandThumb1");  r_hier[168] = 167;
            r_hashes[169] = swbf2vr::hooks::frostbite_bone_name_hash("RightHandIndex1");  r_hier[169] = 167;
            // Left arm at #200..#204
            r_hashes[200] = swbf2vr::hooks::frostbite_bone_name_hash("LeftShoulder");     r_hier[200] = 2;
            r_hashes[201] = swbf2vr::hooks::frostbite_bone_name_hash("LeftArm");          r_hier[201] = 200;
            r_hashes[202] = swbf2vr::hooks::frostbite_bone_name_hash("LeftForeArm");      r_hier[202] = 201;
            r_hashes[203] = swbf2vr::hooks::frostbite_bone_name_hash("LeftHand");         r_hier[203] = 202;
            r_hashes[204] = swbf2vr::hooks::frostbite_bone_name_hash("LeftHandIndex1");   r_hier[204] = 203;

            std::array<uint8_t, kRenderBones> r_keep{};
            const auto r_res = swbf2vr::hooks::build_hero_arm_bone_mask_by_hashes(
                r_hashes.data(), r_hier.data(), kRenderBones, false,
                swbf2vr::hooks::frostbite_bone_name_hash("RightForeArm"),
                swbf2vr::hooks::frostbite_bone_name_hash("RightHand"),
                nullptr, 0u, r_keep.data(), r_keep.size());
            check(r_res.valid && r_res.upper_arm_idx == 164u && r_res.forearm_idx == 165u && r_res.hand_idx == 167u &&
                      r_res.upper_kept_count == 1u && r_res.fore_kept_count == 2u && r_res.hand_kept_count == 3u &&
                      r_res.kept_count == 6u,
                  "v1.0.1 248-bone render mask: resolves true RightArm(#164)+RightForeArm(#165)+RightHand(#167) past facial/hair bones");
            check(r_keep[164] == kHeroBoneUpperArm &&
                      r_keep[165] == kHeroBoneForeArm && r_keep[166] == kHeroBoneForeArm &&
                      r_keep[167] == kHeroBoneHand && r_keep[168] == kHeroBoneHand && r_keep[169] == kHeroBoneHand,
                  "v1.0.1 248-bone render mask: assigns exact UpperArm/ForeArm/Hand roles across 248-bone skeleton");
            bool any_hair_kept = false;
            for (uint32_t i = 0; i <= 111u; ++i) {
                if (r_keep[i] != 0u) any_hair_kept = true;
            }
            check(!any_hair_kept && !r_keep[163] && !r_keep[201] && !r_keep[202] && !r_keep[203],
                  "v1.0.1 248-bone render mask: zero Head/Hair/Face/Clavicle/LeftArm bones ever kept");

            const uint16_t leia_hair_parts[] = {4u, 34u, 35u, 36u, 37u, 45u, 60u};
            const uint16_t leia_body_parts[] = {1u, 2u, 164u, 165u, 166u, 167u, 168u, 169u, 202u};
            check(!swbf2vr::hooks::mesh_lod_uses_any_kept_bone(leia_hair_parts, 7u, r_keep.data(), kRenderBones) &&
                      swbf2vr::hooks::mesh_lod_uses_any_kept_bone(leia_body_parts, 9u, r_keep.data(), kRenderBones),
                  "v1.0.1 248-bone render mask: Hair MeshInstance(#34..#60) stays 100% excluded, Body/Arm MeshInstance revealed");

            // 7o. MeshAsset::Name + bonePart classifier reveals Body/Arm/Hands/Jacket meshes even when
            //     MeshSetLod::bonePartCount == 0 while strictly excluding Head/Hair/Eyes/Teeth/Cape/Vest
            using swbf2vr::hooks::HeroBodyMeshClass;
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/Leia/Leia_01/Leia_01_Body_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::IncludeArm,
                  "v1.0.1 3P mesh classifier: includes Body mesh with bonePartCount=0 as IncludeArm");
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/Leia/Leia_01/Leia_01_Hands_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::IncludeArm,
                  "v1.0.1 3P mesh classifier: includes Hands mesh with bonePartCount=0 as IncludeArm");
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/HanSolo/HanSolo_01/hansolo_01_jacket_mesh", 2u, 0u, 0u, false) == HeroBodyMeshClass::IncludeArm,
                  "v1.0.1 3P mesh classifier: keeps Jacket mesh as IncludeArm (cloth stream suppressed to armOff in main views)");
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/Leia/Leia_01/leia_orig_nab_01_vest_mesh", 1u, 0u, 0u, false) == HeroBodyMeshClass::Exclude,
                  "v1.0.1 3P mesh classifier: excludes sleeveless cloth Vest mesh to prevent hollow chest view");
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/Leia/Leia_01/Leia_01_Hair_Mesh", 12u, 0u, 12u, false) == HeroBodyMeshClass::Exclude &&
                      swbf2vr::hooks::classify_hero_body_mesh_instance(
                          "Characters/Hero/Leia/Leia_01/Leia_01_Head_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::Exclude &&
                      swbf2vr::hooks::classify_hero_body_mesh_instance(
                          "Characters/Hero/Leia/Leia_01/Leia_01_Eyes_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::Exclude &&
                      swbf2vr::hooks::classify_hero_body_mesh_instance(
                          "Characters/Hero/DarthVader/Vader_Cape_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::Exclude,
                  "v1.0.1 3P mesh classifier: strictly excludes Hair, Head, Eyes, and Cape meshes");
            check(swbf2vr::hooks::classify_hero_body_mesh_instance(
                      "Characters/Hero/CustomHero_01_Mesh", 0u, 0u, 0u, false) == HeroBodyMeshClass::IncludeFallback &&
                      swbf2vr::hooks::classify_hero_body_mesh_instance(
                          "Characters/Hero/UnknownPart_Mesh", 8u, 0u, 8u, false) == HeroBodyMeshClass::Exclude,
                  "v1.0.1 3P mesh classifier: uses fallback only for unlabeled non-head skinned meshes");

            // 7p. Right-arm primary preference: prevents spawn-in/hip-idle AABB geometry (Leia R=0.28m vs L=0.19m)
            //     from locking LeftForeArm and collapsing the weapon-holding RightForeArm+RightHand!
            check(!swbf2vr::hooks::should_prefer_hero_left_arm(true, 0.28f, true, 0.19f),
                  "v1.0.1 3P arm side: Leia frame-0 (R=0.28m, L=0.19m) locks primary Right arm");
            check(!swbf2vr::hooks::should_prefer_hero_left_arm(true, 0.14f, true, 0.45f),
                  "v1.0.1 3P arm side: standard right-handed hero locks Right arm");
            check(swbf2vr::hooks::should_prefer_hero_left_arm(true, 0.62f, true, 0.14f),
                  "v1.0.1 3P arm side: switches to Left arm only when Right is far (>0.50m) and Left grips (<0.20m)");
            check(swbf2vr::hooks::should_prefer_hero_left_arm(false, 99.0f, true, 0.25f),
                  "v1.0.1 3P arm side: falls back to Left arm if Right arm unavailable");
            check(!swbf2vr::hooks::should_prefer_hero_left_arm(true, 0.40f, false, 99.0f),
                  "v1.0.1 3P arm side: keeps Right arm when Left arm unavailable");

            // 7q. 2-bone analytical UpperArm + ForeArm + Hand IK: seamless shoulder-to-elbow-to-wrist bridge
            {
                // Eye at (100, 22, 700), facing -Z (right=+X, back=+Z).
                // Roomscale step (+0.10, 0, -0.15): eye_world = (100.10, 22.00, 699.85).
                const float eye_w[3] = {100.10f, 22.00f, 699.85f};
                const float right_h[3] = {1.0f, 0.0f, 0.0f};
                const float back_h[3] = {0.0f, 0.0f, 1.0f};
                const float head_shift[3] = {0.10f, 0.0f, -0.15f};
                const float sh_orig_wild[3] = {100.20f, 21.95f, 699.80f};  // Too high & forward in extreme 3P anim
                float sh_vr[3]{};
                compute_hero_shoulder_anchor_vr(sh_orig_wild, eye_w, right_h, back_h, head_shift, 0.28f, false, sh_vr);
                check(sh_vr[0] >= eye_w[0] + 0.159f && sh_vr[0] <= eye_w[0] + 0.251f &&
                          sh_vr[1] <= eye_w[1] - 0.199f && sh_vr[1] >= eye_w[1] - 0.301f &&
                          sh_vr[2] >= eye_w[2] + 0.119f && sh_vr[2] <= eye_w[2] + 0.211f,
                      "v1.0.1 2-bone IK shoulder anchor: clamps extreme 3P shoulder cleanly behind/below eye (chin-on-chest safe)");

                // 4-bone test rig with non-zero boneOrigin (100, 20, 700):
                //   bone 0 = Head/Clavicle (Collapse)
                //   bone 1 = RightArm      (UpperArm): shoulder at world (100.18, 21.78, 700.10)
                //   bone 2 = RightForeArm  (ForeArm):  elbow    at world (100.20, 21.50, 700.10) -> L_upper = 0.28m
                //   bone 3 = RightHand     (Hand):     wrist    at world (100.20, 21.50, 699.84) -> L_fore  = 0.26m
                const float ik_org[3] = {100.0f, 20.0f, 700.0f};
                const float ik_src[48] = {
                    1, 0, 0, 0.00f,   0, 1, 0, 2.00f,   0, 0, 1, 0.00f,
                    1, 0, 0, 0.18f,   0, 1, 0, 1.78f,   0, 0, 1, 0.10f,
                    1, 0, 0, 0.20f,   0, 1, 0, 1.50f,   0, 0, 1, 0.10f,
                    1, 0, 0, 0.20f,   0, 1, 0, 1.50f,   0, 0, 1, -0.16f,
                };
                const uint8_t ik_roles[4] = {
                    kHeroBoneCollapse, kHeroBoneUpperArm, kHeroBoneForeArm, kHeroBoneHand
                };
                const float sh_orig[3] = {100.18f, 21.78f, 700.10f};
                const float el_orig[3] = {100.20f, 21.50f, 700.10f};
                const float hd_orig[3] = {100.20f, 21.50f, 699.84f};
                const float l_upper_orig = std::sqrt(0.02f * 0.02f + 0.28f * 0.28f);
                const float l_fore_orig = 0.26f;

                // Aim weapon forward & slightly up (+0.28m up, -0.20m forward) with 25-deg yaw/pitch world_delta
                const float ca = std::cos(0.35f), sa = std::sin(0.35f);
                const float wd_aim[16] = {
                    ca, 0, -sa, 0,
                    0,  1,  0,  0,
                    sa, 0,  ca, 0,
                    // Shift hd_orig -> (100.14, 21.76, 699.64) (~0.46m from shoulder -> natural bent elbow!)
                    100.14f - (hd_orig[0] * ca + hd_orig[2] * sa),
                    21.76f - hd_orig[1],
                    699.64f - (-hd_orig[0] * sa + hd_orig[2] * ca),
                    1.0f,
                };
                const float sh_target[3] = {100.18f, 21.78f, 700.10f};
                const float pole_r[3] = {0.55f, -0.75f, 0.35f};

                float ik_dst[48]{};
                HeroTwoBoneIkDebug dbg{};
                check(build_hero_two_bone_ik_arm_skinning_matrices(
                          ik_src, 4u, ik_roles, wd_aim,
                          sh_orig, el_orig, hd_orig, sh_target, pole_r, ik_org, ik_dst, &dbg),
                      "v1.0.1 2-bone IK: builds full UpperArm+ForeArm+Hand skinning buffer cleanly");

                // 1) Hand & finger vertex stays millimeter-locked to world_delta
                const float f_bind[3] = {0.01f, -0.02f, -0.07f};
                float f_orig_w[3]{}, f_exp_w[3]{}, f_act_w[3]{};
                check(transform_point_by_frostbite_bone_3x4(f_bind, ik_src + 36, ik_org, f_orig_w),
                      "v1.0.1 2-bone IK: finger orig world pos");
                transform_frostbite_point3(f_orig_w, wd_aim, f_exp_w);
                check(transform_point_by_frostbite_bone_3x4(f_bind, ik_dst + 36, ik_org, f_act_w) &&
                          near_f(f_act_w[0], f_exp_w[0], 1e-3f) &&
                          near_f(f_act_w[1], f_exp_w[1], 1e-3f) &&
                          near_f(f_act_w[2], f_exp_w[2], 1e-3f),
                      "v1.0.1 2-bone IK: hand/finger vertices remain millimeter-locked to 6DOF weapon");

                // 2) Wrist seam exactness: wrist joint (bind 0,0,-0.26 on ForeArm == 0,0,0 on Hand) matches to <1mm
                const float wrist_on_fore_bind[3] = {0.0f, 0.0f, -0.26f};
                const float zero_bind[3] = {0.0f, 0.0f, 0.0f};
                float w_fore_w[3]{}, w_hand_w[3]{};
                check(transform_point_by_frostbite_bone_3x4(wrist_on_fore_bind, ik_dst + 24, ik_org, w_fore_w) &&
                          transform_point_by_frostbite_bone_3x4(zero_bind, ik_dst + 36, ik_org, w_hand_w) &&
                          near_f(w_fore_w[0], w_hand_w[0], 1e-3f) &&
                          near_f(w_fore_w[1], w_hand_w[1], 1e-3f) &&
                          near_f(w_fore_w[2], w_hand_w[2], 1e-3f),
                      "v1.0.1 2-bone IK: zero gap/seam at wrist between ForeArm and Hand");

                // 3) Elbow seam exactness: elbow joint (bind 0.02,-0.28,0 on UpperArm == 0,0,0 on ForeArm) matches E_ik
                const float elbow_on_upper_bind[3] = {0.02f, -0.28f, 0.0f};
                float el_upper_w[3]{}, el_fore_w[3]{};
                check(transform_point_by_frostbite_bone_3x4(elbow_on_upper_bind, ik_dst + 12, ik_org, el_upper_w) &&
                          transform_point_by_frostbite_bone_3x4(zero_bind, ik_dst + 24, ik_org, el_fore_w) &&
                          near_f(el_upper_w[0], el_fore_w[0], 1e-3f) &&
                          near_f(el_upper_w[1], el_fore_w[1], 1e-3f) &&
                          near_f(el_upper_w[2], el_fore_w[2], 1e-3f) &&
                          near_f(el_fore_w[0], dbg.elbow_ik[0], 1e-3f) &&
                          near_f(el_fore_w[1], dbg.elbow_ik[1], 1e-3f) &&
                          near_f(el_fore_w[2], dbg.elbow_ik[2], 1e-3f),
                      "v1.0.1 2-bone IK: zero gap/seam at elbow between UpperArm and ForeArm");

                // 4) Shoulder anchor exactness + unstretched anatomical lengths + downward-outward elbow bend
                float sh_upper_w[3]{};
                check(transform_point_by_frostbite_bone_3x4(zero_bind, ik_dst + 12, ik_org, sh_upper_w) &&
                          near_f(sh_upper_w[0], sh_target[0], 1e-3f) &&
                          near_f(sh_upper_w[1], sh_target[1], 1e-3f) &&
                          near_f(sh_upper_w[2], sh_target[2], 1e-3f),
                      "v1.0.1 2-bone IK: UpperArm stays locked to VR shoulder socket");
                const float len_u_actual = std::sqrt(
                    (el_upper_w[0] - sh_upper_w[0]) * (el_upper_w[0] - sh_upper_w[0]) +
                    (el_upper_w[1] - sh_upper_w[1]) * (el_upper_w[1] - sh_upper_w[1]) +
                    (el_upper_w[2] - sh_upper_w[2]) * (el_upper_w[2] - sh_upper_w[2]));
                const float len_f_actual = std::sqrt(
                    (w_fore_w[0] - el_fore_w[0]) * (w_fore_w[0] - el_fore_w[0]) +
                    (w_fore_w[1] - el_fore_w[1]) * (w_fore_w[1] - el_fore_w[1]) +
                    (w_fore_w[2] - el_fore_w[2]) * (w_fore_w[2] - el_fore_w[2]));
                check(near_f(len_u_actual, l_upper_orig, 2e-3f) &&
                          near_f(len_f_actual, l_fore_orig, 2e-3f) &&
                          near_f(dbg.scale_upper, 1.0f, 1e-3f) &&
                          near_f(dbg.scale_fore, 1.0f, 1e-3f) &&
                          dbg.elbow_ik[1] < sh_target[1] - 0.05f &&
                          dbg.elbow_ik[0] > sh_target[0] + 0.02f,
                      "v1.0.1 2-bone IK: exact unstretched lengths & natural downward-outward right elbow bend");

                // 5) Collapsed Head/Clavicle bone converges cleanly to shoulder S_eff (zero stretch at shoulder)
                const float any_v[3] = {0.4f, 1.7f, -0.5f};
                const float col_x = ik_dst[0] * any_v[0] + ik_dst[1] * any_v[1] + ik_dst[2] * any_v[2] + ik_dst[3] + ik_org[0];
                const float col_y = ik_dst[4] * any_v[0] + ik_dst[5] * any_v[1] + ik_dst[6] * any_v[2] + ik_dst[7] + ik_org[1];
                const float col_z = ik_dst[8] * any_v[0] + ik_dst[9] * any_v[1] + ik_dst[10] * any_v[2] + ik_dst[11] + ik_org[2];
                check(near_f(col_x, dbg.shoulder_eff[0], 1e-3f) &&
                          near_f(col_y, dbg.shoulder_eff[1], 1e-3f) &&
                          near_f(col_z, dbg.shoulder_eff[2], 1e-3f),
                      "v1.0.1 2-bone IK: collapsed torso/head/clavicle converge to shoulder socket (zero stretch)");

                // 6) Full over-extension reach (0.66m > 0.54m) shares gentle stretch smoothly without detaching shoulder
                const float wd_reach[16] = {
                    1, 0, 0, 0,
                    0, 1, 0, 0,
                    0, 0, 1, 0,
                    sh_target[0] - hd_orig[0],
                    sh_target[1] - hd_orig[1],
                    (sh_target[2] - 0.66f) - hd_orig[2],
                    1.0f,
                };
                HeroTwoBoneIkDebug dbg_reach{};
                check(build_hero_two_bone_ik_arm_skinning_matrices(
                          ik_src, 4u, ik_roles, wd_reach,
                          sh_orig, el_orig, hd_orig, sh_target, pole_r, ik_org, ik_dst, &dbg_reach) &&
                          near_f(dbg_reach.shoulder_eff[0], sh_target[0], 2e-3f) &&
                          near_f(dbg_reach.shoulder_eff[2], sh_target[2], 2e-3f) &&
                          dbg_reach.scale_upper > 1.10f && dbg_reach.scale_upper < 1.35f &&
                          dbg_reach.scale_fore > 1.10f && dbg_reach.scale_fore < 1.35f,
                      "v1.0.1 2-bone IK: extended 0.66m reach shares gentle stretch and keeps shoulder anchored");

                // 7) Distal wrist/cuff bridge (kHeroBoneForeArmDistal) on extreme 90-deg Han-Solo gunslinger bend:
                //    3P forearm points straight DOWN (-Y), VR IK forearm points straight FORWARD (-Z) -> ~90 deg swing.
                const float g_src[60] = {
                    1, 0, 0, 0.00f,   0, 1, 0, 2.00f,   0, 0, 1, 0.00f,   // 0: Collapse
                    1, 0, 0, 0.18f,   0, 1, 0, 1.78f,   0, 0, 1, 0.12f,   // 1: UpperArm (shoulder)
                    1, 0, 0, 0.18f,   0, 1, 0, 1.50f,   0, 0, 1, 0.12f,   // 2: ForeArm (elbow)
                    1, 0, 0, 0.18f,   0, 1, 0, 1.24f,   0, 0, 1, 0.12f,   // 3: ForeArmDistal (cuff at wrist)
                    1, 0, 0, 0.18f,   0, 1, 0, 1.24f,   0, 0, 1, 0.12f,   // 4: Hand (bare wrist/hand)
                };
                const uint8_t g_roles[5] = {
                    kHeroBoneCollapse, kHeroBoneUpperArm, kHeroBoneForeArm, kHeroBoneForeArmDistal, kHeroBoneHand
                };
                const float g_sh[3] = {100.18f, 21.78f, 700.12f};
                const float g_el[3] = {100.18f, 21.50f, 700.12f};
                const float g_hd[3] = {100.18f, 21.24f, 700.12f};  // 3P forearm points straight -Y!
                // Translate hand forward & up to (100.18, 21.50, 699.86) with identity rotation so IK forearm points straight -Z!
                const float wd_gunslinger[16] = {
                    1, 0, 0, 0,
                    0, 1, 0, 0,
                    0, 0, 1, 0,
                    0.0f, 21.50f - 21.24f, 699.86f - 700.12f, 1.0f,
                };
                const float pole_down[3] = {0.0f, -1.0f, 0.0f};
                float g_dst[60]{};
                HeroTwoBoneIkDebug dbg_g{};
                check(build_hero_two_bone_ik_arm_skinning_matrices(
                          g_src, 5u, g_roles, wd_gunslinger,
                          g_sh, g_el, g_hd, g_sh, pole_down, ik_org, g_dst, &dbg_g),
                      "v1.0.1 2-bone IK distal wrist bridge: builds 5-role Han Solo gunslinger arm cleanly");
                float g_distal_w[3]{}, g_hand_w[3]{};
                check(transform_point_by_frostbite_bone_3x4(zero_bind, g_dst + 36, ik_org, g_distal_w) &&
                          transform_point_by_frostbite_bone_3x4(zero_bind, g_dst + 48, ik_org, g_hand_w) &&
                          near_f(g_distal_w[0], g_hand_w[0], 1e-3f) &&
                          near_f(g_distal_w[1], g_hand_w[1], 1e-3f) &&
                          near_f(g_distal_w[2], g_hand_w[2], 1e-3f),
                      "v1.0.1 2-bone IK distal wrist bridge: exact 0mm wrist seam between ForeArmDistal cuff and Hand");
                // Verify ForeArmDistal bisects the ~90-deg swing (~45 deg from Hand's -Y axis toward ForeArm's -Z axis)
                const float hand_axis_y[3] = {g_dst[48 + 1], g_dst[48 + 5], g_dst[48 + 9]};
                const float distal_axis_y[3] = {g_dst[36 + 1], g_dst[36 + 5], g_dst[36 + 9]};
                const float fore_axis_y[3] = {g_dst[24 + 1], g_dst[24 + 5], g_dst[24 + 9]};
                const float dot_hd = hand_axis_y[0] * distal_axis_y[0] + hand_axis_y[1] * distal_axis_y[1] + hand_axis_y[2] * distal_axis_y[2];
                const float dot_df = distal_axis_y[0] * fore_axis_y[0] + distal_axis_y[1] * fore_axis_y[1] + distal_axis_y[2] * fore_axis_y[2];
                check(dbg_g.wrist_swing_deg > 80.0f && dbg_g.wrist_swing_deg < 100.0f &&
                          dot_hd > 0.65f && dot_hd < 0.77f &&
                          dot_df > 0.65f && dot_df < 0.77f,
                      "v1.0.1 2-bone IK distal wrist bridge: cleanly bisects 90-deg wrist kink into 45+45 deg");

                // 8) Extra unnamed/helper descendant of RightArm (#145) is kept instead of collapsed to shoulder
                std::array<uint32_t, 12> uh{};
                std::array<int32_t, 12> up{};
                up.fill(0);
                uh[0] = swbf2vr::hooks::frostbite_bone_name_hash("Hips");          up[0] = -1;
                uh[1] = swbf2vr::hooks::frostbite_bone_name_hash("RightShoulder"); up[1] = 0;
                uh[2] = swbf2vr::hooks::frostbite_bone_name_hash("RightArm");      up[2] = 1;
                uh[3] = swbf2vr::hooks::frostbite_bone_name_hash("RightArmHelperSleeve"); up[3] = 2;
                uh[4] = swbf2vr::hooks::frostbite_bone_name_hash("RightForeArm");  up[4] = 2;
                uh[5] = swbf2vr::hooks::frostbite_bone_name_hash("RightHand");     up[5] = 4;
                std::array<uint8_t, 12> umask{};
                const auto ures = swbf2vr::hooks::build_hero_arm_bone_mask_by_hashes(
                    uh.data(), up.data(), 6u, false, 0u, 0u, nullptr, 0u, umask.data(), umask.size());
                check(ures.valid && umask[1] == kHeroBoneCollapse &&
                          umask[2] == kHeroBoneUpperArm && umask[3] == kHeroBoneUpperArm &&
                          umask[4] == kHeroBoneForeArm && umask[5] == kHeroBoneHand,
                      "v1.0.1 248-bone render mask: captures custom UpperArm helper descendants while keeping Shoulder collapsed");

                // 9) Non-cloth GPU-skinned LOD fallback selector for cloth meshes (e.g. hansolo_01_jacket_mesh)
                const uint32_t all_skinned[6] = {1u, 1u, 1u, 1u, 1u, 1u};
                const uint32_t gap_skinned[6] = {1u, 0xFFFFFFFFu, 0u, 1u, 1u, 1u};
                check(swbf2vr::hooks::select_hero_non_cloth_skinned_lod(1u, 6u, all_skinned) == 1 &&
                          swbf2vr::hooks::select_hero_non_cloth_skinned_lod(2u, 6u, all_skinned) == 2 &&
                          swbf2vr::hooks::select_hero_non_cloth_skinned_lod(5u, 6u, all_skinned) == 5 &&
                          swbf2vr::hooks::select_hero_non_cloth_skinned_lod(1u, 6u, gap_skinned) == 3 &&
                          swbf2vr::hooks::select_hero_non_cloth_skinned_lod(6u, 6u, all_skinned) == -1 &&
                          swbf2vr::hooks::select_hero_non_cloth_skinned_lod(0u, 6u, all_skinned) == -1,
                      "v1.0.1 cloth LOD fallback: picks highest-detail non-cloth GPU-skinned LOD cleanly");

                // 10) ClothWrappingGPU skinning-only override (routes Han Solo's 6-LOD jacket to queue 3+mode)
                const auto cg_mode2 = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 2u, 1u, true);
                const auto cg_mode0 = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 0u, 1u, true);
                const auto cg_mode1 = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 1u, 1u, true);
                const auto cg_nobones = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 2u, 0u, true);
                const auto cg_cpu = swbf2vr::hooks::decide_hero_cloth_gpu_override(false, 2u, 1u, true);
                const auto cg_noarm = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 2u, 1u, false);
                const auto cg_badmode = swbf2vr::hooks::decide_hero_cloth_gpu_override(true, 3u, 1u, true);
                check(cg_mode2.use_gpu_arm_skinning && cg_mode2.target_queue_index == 5u &&
                          cg_mode0.use_gpu_arm_skinning && cg_mode0.target_queue_index == 3u &&
                          !cg_mode1.use_gpu_arm_skinning && !cg_nobones.use_gpu_arm_skinning &&
                          !cg_cpu.use_gpu_arm_skinning && !cg_noarm.use_gpu_arm_skinning &&
                          !cg_badmode.use_gpu_arm_skinning,
                      "v1.0.1 ClothWrappingGPU override: routes skinned GPU cloth mode 0/2 to queue 3/5 and rejects anchor/CPU/boneless");

                // 11) Typeless MainTexture -> concrete typed RTV format mapping for GameRenderer::merge HUD clear
                check(swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R16G16B16A16_TYPELESS) == DXGI_FORMAT_R16G16B16A16_FLOAT &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R10G10B10A2_TYPELESS) == DXGI_FORMAT_R10G10B10A2_UNORM &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R8G8B8A8_TYPELESS) == DXGI_FORMAT_R8G8B8A8_UNORM &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_B8G8R8A8_TYPELESS) == DXGI_FORMAT_B8G8R8A8_UNORM &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R32G32B32A32_TYPELESS) == DXGI_FORMAT_R32G32B32A32_FLOAT &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R11G11B10_FLOAT) == DXGI_FORMAT_R11G11B10_FLOAT &&
                          swbf2vr::xr::make_rtv_format(DXGI_FORMAT_R16G16B16A16_FLOAT) == DXGI_FORMAT_R16G16B16A16_FLOAT,
                      "v1.0.1 HUD MainTexture RTV clear: maps typeless Frostbite render targets to concrete RTV formats");

                // 12) Lightsaber / melee Hero mesh discovery + RightHand grip pivot policy
                check(swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("Characters/Hero/Luke/luke_lightsaber_01_mesh") &&
                          swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("weapons/darthmaul_saber_hilt_mesh") &&
                          swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("kylo_crossguard_blade_mesh") &&
                          swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("wep_melee_electrostaff_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("Characters/Hero/Luke/luke_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("luke_01_tunic_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("heads_luke_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("hair_luke_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("vader_cape_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name("yavin_tree_trunk_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_or_weapon_mesh_name(nullptr),
                      "v1.0.1 lightsaber/melee Hero weapon mesh classifier matches sabers/hilts/blades and rejects body/env");

                const float han_blaster_sz[3] = {0.34f, 0.36f, 0.28f};
                const float saber_sz[3] = {0.12f, 1.25f, 0.14f};
                const float zero_sz[3] = {0.0f, 0.0f, 0.0f};
                check(!swbf2vr::hooks::should_use_hero_hand_as_weapon_pivot(false, han_blaster_sz) &&
                          swbf2vr::hooks::should_use_hero_hand_as_weapon_pivot(false, saber_sz) &&
                          swbf2vr::hooks::should_use_hero_hand_as_weapon_pivot(true, zero_sz) &&
                          swbf2vr::hooks::should_use_hero_hand_as_weapon_pivot(true, han_blaster_sz),
                      "v1.0.1 Hero grip pivot policy keeps compact blasters on AABB and switches body-only/lightsabers (>0.70m) to RightHand");

                check(swbf2vr::hooks::classify_hero_body_mesh_instance("luke_01_tunic_mesh", 2u, 0u, 0u, false) ==
                              swbf2vr::hooks::HeroBodyMeshClass::IncludeArm &&
                          swbf2vr::hooks::classify_hero_body_mesh_instance("luke_lightsaber_hilt_mesh", 1u, 0u, 0u, false) ==
                              swbf2vr::hooks::HeroBodyMeshClass::IncludeArm &&
                          swbf2vr::hooks::classify_hero_body_mesh_instance("heads_luke_01_mesh", 1u, 0u, 1u, false) ==
                              swbf2vr::hooks::HeroBodyMeshClass::Exclude &&
                          swbf2vr::hooks::classify_hero_body_mesh_instance("hair_luke_01_mesh", 1u, 0u, 1u, false) ==
                              swbf2vr::hooks::HeroBodyMeshClass::Exclude,
                      "v1.0.1 Hero body mesh classifier reveals Luke tunic/saber-in-body while keeping head/hair culled");

                // 13) Lightsaber / melee Hero bone-attachment classifier & transform gate (TransformManager + GameAnimatable)
                using BoneCls = swbf2vr::hooks::HeroAttachBoneClass;
                check(swbf2vr::engine::offsets::kSoldierEntityAnim3pCompOffset == 0x0418u &&
                          swbf2vr::engine::offsets::kTransformInstanceParentOffset == 0x0018u,
                      "v1.0.1 Frostbite 3P anim component (0x418) and TransformInstance parent (0x18) offsets match static RE");

                // Right-handed Hero (default)
                check(swbf2vr::hooks::classify_hero_attached_bone_name("RightHand", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightHandAttach", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Wep_Root", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("WeaponRoot", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Lightsaber", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Saber_Hilt", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightWrist", false) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Head", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Neck", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Spine1", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Hips", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Root", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Trajectory", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Cape", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightArm", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightForeArm", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightShoulder", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("LeftHand", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("LeftHandAttach", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Holster_Wep", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Back_Weapon", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Belt_Saber", false) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Attach_01", false) == BoneCls::Unknown &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Props_Custom", false) == BoneCls::Unknown &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("", false) == BoneCls::Unknown &&
                          swbf2vr::hooks::classify_hero_attached_bone_name(nullptr, false) == BoneCls::Unknown,
                      "v1.0.1 Hero bone-attachment classifier (right-handed) separates held saber/hand from body/holster/opposite");

                // Left-handed Hero
                check(swbf2vr::hooks::classify_hero_attached_bone_name("LeftHand", true) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("LeftHandAttach", true) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Wep_Root", true) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Weapon_Root", true) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Saber_Attach", true) == BoneCls::WeaponOrHand &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightHand", true) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightHandAttach", true) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("RightWeapon", true) == BoneCls::ExcludedBody &&
                          swbf2vr::hooks::classify_hero_attached_bone_name("Wep_R_01", true) == BoneCls::ExcludedBody,
                      "v1.0.1 Hero bone-attachment classifier (left-handed) mirrors hand/opposite exclusions cleanly");

                // Transform gate (hand proximity + non-degenerate affine including Yoda uniform scale)
                const float hand_pos[3] = {10.0f, 1.4f, -3.0f};
                auto make_bone_tf = [](float scale, float x, float y, float z) {
                    return std::array<float, 16>{
                        scale, 0.0f,  0.0f,  0.0f,
                        0.0f,  scale, 0.0f,  0.0f,
                        0.0f,  0.0f,  scale, 0.0f,
                        x,     y,     z,     1.0f,
                    };
                };
                const auto tf_near = make_bone_tf(1.0f, 10.15f, 1.4f, -3.0f);    // 0.15m
                const auto tf_mid = make_bone_tf(1.0f, 10.85f, 1.4f, -3.0f);     // 0.85m
                const auto tf_far = make_bone_tf(1.0f, 12.00f, 1.4f, -3.0f);     // 2.00m
                const auto tf_unk_ok = make_bone_tf(1.0f, 10.20f, 1.4f, -3.0f);  // 0.20m (<= 0.35m)
                const auto tf_unk_far = make_bone_tf(1.0f, 10.50f, 1.4f, -3.0f); // 0.50m (> 0.35m)
                const auto tf_excl = make_bone_tf(1.0f, 10.05f, 1.4f, -3.0f);    // 0.05m
                const auto tf_yoda = make_bone_tf(0.70f, 10.10f, 1.4f, -3.0f);   // 0.7x scaled affine
                const auto tf_zero = make_bone_tf(0.0f, 10.05f, 1.4f, -3.0f);    // degenerate zero basis
                auto tf_nan = make_bone_tf(1.0f, 10.05f, 1.4f, -3.0f);
                tf_nan[12] = std::numeric_limits<float>::quiet_NaN();
                check(swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_near.data(), hand_pos) &&
                          swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_mid.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_far.data(), hand_pos) &&
                          swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::Unknown, tf_unk_ok.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::Unknown, tf_unk_far.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::ExcludedBody, tf_excl.data(), hand_pos) &&
                          swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_yoda.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_zero.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_nan.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, nullptr, hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_attached_bone_transform(BoneCls::WeaponOrHand, tf_near.data(), nullptr),
                      "v1.0.1 Hero bone-attachment transform gate validates proximity, uniform scale (Yoda), and rejects degenerate/far/excluded");

                // 14) Multi-path Darth Maul / throwable lightsaber support: SubsetTransform offsets,
                //     AntAnimatable scoped vs unscoped gate, strict saber asset matcher, & unparented MRC gate
                check(swbf2vr::engine::offsets::kTransformInstanceChildrenOffset == 0x0048u &&
                          swbf2vr::engine::offsets::kTransformInstanceStaticStateOffset == 0x0020u &&
                          swbf2vr::engine::offsets::kSubsetTransformOriginOffset == 0x00D0u &&
                          swbf2vr::engine::offsets::kSubsetTransformOutBonesOffset == 0x00E8u &&
                          swbf2vr::engine::offsets::kSubsetTransformOutBoneCountOffset == 0x00F0u &&
                          swbf2vr::engine::offsets::kSubsetTransformHasOriginOffset == 0x00F6u,
                      "v1.0.1 Frostbite TransformInstance/SubsetTransform offsets match static RE");

                // AntAnimatable scoped vs unscoped bone output gate:
                // - inside updateBoneOutputs/updateBoundEntity (scoped=true): allows WeaponOrHand AND Unknown <= 0.35m
                // - outside those scopes (scoped=false, e.g. GameAnimatable::getBoneTransform 0x140D04D00):
                //   strictly requires explicit WeaponOrHand (never Unknown/ExcludedBody)
                check(swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::WeaponOrHand, true, tf_near.data(), hand_pos) &&
                          swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::Unknown, true, tf_unk_ok.data(), hand_pos) &&
                          swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::WeaponOrHand, false, tf_near.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::Unknown, false, tf_unk_ok.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::ExcludedBody, true, tf_excl.data(), hand_pos) &&
                          !swbf2vr::hooks::should_transform_hero_anim_bone_output(BoneCls::ExcludedBody, false, tf_excl.data(), hand_pos),
                      "v1.0.1 AntAnimatable bone gate allows WeaponOrHand unscoped while keeping Unknown restricted to bone-output scopes");

                // Strict lightsaber/melee asset name matcher (accepts Darth Maul saber/handle/hilt, rejects blasters/body/env)
                check(swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("Weapons/Heroes/darthmaul_lightsaber_01_mesh") &&
                          swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("maul_saber_handle_mesh") &&
                          swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("vader_saber_body_mesh") &&
                          swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("kylo_crossguard_blade_mesh") &&
                          swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("darthmaul_weapon_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("wep_e11_blaster_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("wep_dl44_pistol_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("darthmaul_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("heads_darthmaul_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("darthmaul_01_skirt_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("holster_lightsaber_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("gameplay/kits/hero/darthvader/projectile_darthvader_saberthrow_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name("stormtrooper_01_mesh") &&
                          !swbf2vr::hooks::is_hero_melee_saber_strict_mesh_name(nullptr),
                      "v1.0.1 strict saber mesh matcher accepts Maul/Vader/Kylo saber hilts/handles and rejects blasters/body/holsters");

                // Stateless unparented Hero lightsaber MRC gate (Pipeline C)
                const uintptr_t kCharMrc = 0x100000ull;
                const uintptr_t kSaberMrc = 0x200000ull;
                const uintptr_t kLocalPp = 0x300000ull;
                const uintptr_t kEnemyPp = 0x400000ull;
                check(swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, true, 0.25f) &&
                      swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, kLocalPp, -1, 0u, true, 0.80f) &&
                      // Reject when direct bone-attach already active (Luke -> no double transform)
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 1ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, true, 0.25f) &&
                      // Reject bone-attached child of local_pp (already handled by MultiTransform::getBoneTransform)
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, kLocalPp, 184, 0u, true, 0.25f) &&
                      // Reject enemy-parented weapon strictly
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, kEnemyPp, -1, 4u, true, 0.25f) &&
                      // Auto-release on Furious Throw (> 1.35m from hand)
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, true, 2.50f) &&
                      // Reject humanoid character skeletons (> 32 bones), Hero's own body MRC, blaster Heroes, non-saber names
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 248u, true, 0.25f) &&
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kCharMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, true, 0.25f) &&
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          false, 0ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, true, 0.25f) &&
                      !swbf2vr::hooks::should_accept_unparented_hero_saber_mrc(
                          true, 0ull, kSaberMrc, kCharMrc, kLocalPp, 0ull, -1, 4u, false, 0.25f),
                      "v1.0.1 unparented saber MRC gate accepts held Maul saber, auto-releases on throw, and blocks Luke/enemies/blasters/bodies");
            }

            // 7u. Lightsaber/melee Hero fist-basis alignment + anatomical 90-deg upper-arm/forearm IK
            {
                // 1) Standard upright Right hand: wrist=(0,0,0), elbow=(0,0,+0.26), middle=(0,0,-0.08),
                //    index=(0,+0.035,-0.08), pinky=(0,-0.035,-0.08), thumb=(-0.03,+0.04,-0.05).
                const float r_hand[3]  = {0.0f, 0.0f, 0.0f};
                const float r_elbow[3] = {0.0f, 0.0f, 0.26f};
                const float r_idx[3]   = {0.0f, 0.035f, -0.08f};
                const float r_mid[3]   = {0.0f, 0.0f, -0.08f};
                const float r_pnk[3]   = {0.0f, -0.035f, -0.08f};
                const float r_thb[3]   = {-0.03f, 0.04f, -0.05f};
                float b_right[9]{};
                check(compute_hero_hand_fist_basis(r_hand, r_elbow, r_idx, r_mid, r_pnk, r_thb, b_right) &&
                          near_f(b_right[0], 1.0f, 1e-3f) && near_f(b_right[1], 0.0f, 1e-3f) && near_f(b_right[2], 0.0f, 1e-3f) &&
                          near_f(b_right[3], 0.0f, 1e-3f) && near_f(b_right[4], 1.0f, 1e-3f) && near_f(b_right[5], 0.0f, 1e-3f) &&
                          near_f(b_right[6], 0.0f, 1e-3f) && near_f(b_right[7], 0.0f, 1e-3f) && near_f(b_right[8], 1.0f, 1e-3f),
                      "v1.0.1 fist basis: upright right-hand fist yields exact identity SO(3) [right=+X, up=+Y, back=+Z]");

                // 2) Upright Left hand (palm faces +X, thumb still +Y): yields exact same right-handed basis!
                const float l_thb[3] = {0.03f, 0.04f, -0.05f};
                float b_left[9]{};
                check(compute_hero_hand_fist_basis(r_hand, r_elbow, r_idx, r_mid, r_pnk, l_thb, b_left) &&
                          near_f(b_left[0], 1.0f, 1e-3f) && near_f(b_left[4], 1.0f, 1e-3f) && near_f(b_left[8], 1.0f, 1e-3f),
                      "v1.0.1 fist basis: upright left-hand fist yields identical right-handed SO(3) without sign flip");

                // 3) Fallbacks & rejection guards
                float b_nomid[9]{};
                float b_thb_only[9]{};
                float b_fail[9]{};
                const float bad_elbow[3] = {0.0f, 0.0f, 0.03f};
                check(compute_hero_hand_fist_basis(r_hand, r_elbow, r_idx, nullptr, r_pnk, nullptr, b_nomid) &&
                          near_f(b_nomid[4], 1.0f, 1e-3f) && near_f(b_nomid[8], 1.0f, 1e-3f) &&
                          compute_hero_hand_fist_basis(r_hand, r_elbow, nullptr, nullptr, r_pnk, r_thb, b_thb_only) &&
                          b_thb_only[4] > 0.90f &&
                          !compute_hero_hand_fist_basis(r_hand, r_elbow, nullptr, nullptr, nullptr, nullptr, b_fail) &&
                          !compute_hero_hand_fist_basis(r_hand, bad_elbow, r_idx, r_mid, r_pnk, r_thb, b_fail),
                      "v1.0.1 fist basis: handles missing middle/index fallbacks and rejects missing knuckles or bogus elbow");

                // 4) Darth Vader 3P downward-hanging twisted idle stance -> natural 90-deg VR saber pose:
                //    Eye at (120, 28, 750), facing -Z; 3P arm hangs straight DOWN (-Y) with fist rolled
                //    sideways (thumb pointing +X instead of +Y, palm pointing -Y instead of -Z).
                const float base_eye[16] = {
                    1, 0, 0, 0,
                    0, 1, 0, 0,
                    0, 0, 1, 0,
                    120.0f, 28.0f, 750.0f, 1.0f,
                };
                const float v_org[3] = {120.0f, 26.0f, 750.0f};
                const float v_sh[3]  = {120.20f, 27.68f, 750.25f};  // slouched 3P shoulder (dyE=-0.32, fwd=-0.25)
                const float v_el[3]  = {120.22f, 27.40f, 750.25f};  // L_upper ~= 0.28m
                const float v_hd[3]  = {120.22f, 27.14f, 750.25f};  // L_fore  = 0.26m pointing straight DOWN (-Y)!
                // 3P fist: middle knuckle straight down (-Y), index at +X, pinky at -X (thumb pointing +X!)
                const float v_mid[3] = {120.22f, 27.06f, 750.25f};
                const float v_idx[3] = {120.255f, 27.06f, 750.25f};
                const float v_pnk[3] = {120.185f, 27.06f, 750.25f};
                const float v_thb[3] = {120.26f, 27.09f, 750.22f};
                // Saber emitter tip sits 0.30m past the thumb-side of the fist (+X in Vader's 3P idle)
                const float v_tip[3] = {120.52f, 27.14f, 750.25f};

                float v_fist_basis[9]{};
                check(compute_hero_hand_fist_basis(v_hd, v_el, v_idx, v_mid, v_pnk, v_thb, v_fist_basis) &&
                          near_f(v_fist_basis[3], 1.0f, 1e-3f) && near_f(v_fist_basis[7], 1.0f, 1e-3f),
                      "v1.0.1 Vader 3P fist basis: accurately recovers sideways thumb-up (+X) and downward palm (-Y)");

                // Player holds VR controller naturally at 90-deg elbow height: right=+0.20, dyE=-0.46, fwd=+0.20
                FirstPersonWeaponDelta d_saber{};
                d_saber.apply_hand_6dof = true;
                d_saber.hand_offset_from_head = {0.20f, -0.46f, -0.20f};
                d_saber.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};  // level forward -Z, thumb strictly UP +Y

                float wd_no_align[16]{};
                float tgt_no_align[3]{};
                float wd_aligned[16]{};
                float tgt_aligned[3]{};
                check(compute_third_person_weapon_mesh_delta(
                          base_eye, d_saber, v_hd, 1.0f, wd_no_align, tgt_no_align, nullptr) &&
                      compute_third_person_weapon_mesh_delta(
                          base_eye, d_saber, v_hd, 1.0f, wd_aligned, tgt_aligned, v_fist_basis),
                      "v1.0.1 Vader 3P mesh delta: computes both unaligned (blaster) and fist-aligned (saber) deltas");

                // Blaster path (nullptr) stays clamped to y >= -0.38, z <= -0.26; saber path allows natural -0.46 / -0.20!
                check(near_f(tgt_no_align[1] - 28.0f, -0.38f, 1e-3f) &&
                          near_f(tgt_no_align[2] - 750.0f, -0.26f, 1e-3f) &&
                          near_f(tgt_aligned[1] - 28.0f, -0.46f, 1e-3f) &&
                          near_f(tgt_aligned[2] - 750.0f, -0.20f, 1e-3f),
                      "v1.0.1 saber hand clamp: allows natural 90-deg elbow height (-0.46m/-0.20m) while preserving blaster clamp (-0.38m/-0.26m)");

                // Verify aligned fist rotates thumb-up -> +Y, middle knuckle -> -Z, and saber blade -> straight UP (+Y) rigidly!
                float mid_new[3]{}, idx_new[3]{}, pnk_new[3]{}, hd_new[3]{}, tip_new[3]{};
                transform_frostbite_point3(v_hd,  wd_aligned, hd_new);
                transform_frostbite_point3(v_mid, wd_aligned, mid_new);
                transform_frostbite_point3(v_idx, wd_aligned, idx_new);
                transform_frostbite_point3(v_pnk, wd_aligned, pnk_new);
                transform_frostbite_point3(v_tip, wd_aligned, tip_new);
                const float f_fwd_z = (mid_new[2] - hd_new[2]) / 0.08f;
                const float f_up_y  = (idx_new[1] - pnk_new[1]) / 0.07f;
                const float blade_dx = tip_new[0] - hd_new[0];
                const float blade_dy = tip_new[1] - hd_new[1];
                const float blade_dz = tip_new[2] - hd_new[2];
                const float blade_len = std::sqrt(blade_dx * blade_dx + blade_dy * blade_dy + blade_dz * blade_dz);
                check(f_fwd_z < -0.999f && f_up_y > 0.999f &&
                          blade_dy > 0.299f && near_f(blade_len, 0.30f, 1e-3f),
                      "v1.0.1 saber fist alignment: fist points straight forward (-Z), thumb strictly ON TOP (+Y), and blade rises rigidly upright (+Y)");

                // Verify ergonomic shoulder anchor + downward elbow pole + 2-bone IK:
                //   - Shoulder sits anatomically at dyE in [-0.24,-0.20] and s_back in [0.12,0.16] (chin-on-chest safe)
                //   - Without fist alignment: wSwing > 70 deg (the broken Vader wrist kink!)
                //   - With fist alignment: wSwing < 15 deg, upper arm hangs steeply down (u_dir.y < -0.80),
                //     and elbow bends cleanly at ~90 deg (80..105 deg)!
                const float eye_pos[3] = {120.0f, 28.0f, 750.0f};
                const float rh[3] = {1.0f, 0.0f, 0.0f};
                const float bh[3] = {0.0f, 0.0f, 1.0f};
                const float zero_shift[3] = {0.0f, 0.0f, 0.0f};
                float sh_vr[3]{};
                compute_hero_shoulder_anchor_vr(v_sh, eye_pos, rh, bh, zero_shift, 0.28f, false, sh_vr);
                check(sh_vr[1] <= eye_pos[1] - 0.199f && sh_vr[1] >= eye_pos[1] - 0.241f &&
                          sh_vr[2] >= eye_pos[2] + 0.119f && sh_vr[2] <= eye_pos[2] + 0.161f &&
                          sh_vr[0] >= eye_pos[0] + 0.159f && sh_vr[0] <= eye_pos[0] + 0.231f,
                      "v1.0.1 ergonomic shoulder anchor: lifts slouched 3P shoulder to anatomical height (-0.24..-0.20m) and keeps chin-on-chest clearance (0.12..0.16m)");

                const float v_bones[48] = {
                    1, 0, 0, 0.00f,   0, 1, 0, 2.00f,   0, 0, 1, 0.00f,
                    1, 0, 0, 0.20f,   0, 1, 0, 1.68f,   0, 0, 1, 0.25f,
                    1, 0, 0, 0.22f,   0, 1, 0, 1.40f,   0, 0, 1, 0.25f,
                    1, 0, 0, 0.22f,   0, 1, 0, 1.14f,   0, 0, 1, 0.25f,
                };
                const uint8_t v_roles[4] = {
                    kHeroBoneCollapse, kHeroBoneUpperArm, kHeroBoneForeArm, kHeroBoneHand
                };
                const float pole_ergo[3] = {0.18f, -0.94f, 0.30f};
                float dst_bad[48]{}, dst_good[48]{};
                HeroTwoBoneIkDebug dbg_bad{}, dbg_good{};
                check(build_hero_two_bone_ik_arm_skinning_matrices(
                          v_bones, 4u, v_roles, wd_no_align, v_sh, v_el, v_hd, sh_vr, pole_ergo, v_org, dst_bad, &dbg_bad) &&
                      build_hero_two_bone_ik_arm_skinning_matrices(
                          v_bones, 4u, v_roles, wd_aligned, v_sh, v_el, v_hd, sh_vr, pole_ergo, v_org, dst_good, &dbg_good),
                      "v1.0.1 Vader 2-bone IK: builds both unaligned baseline and fist-aligned arm matrices");

                const float ux = dbg_good.elbow_ik[0] - dbg_good.shoulder_eff[0];
                const float uy = dbg_good.elbow_ik[1] - dbg_good.shoulder_eff[1];
                const float uz = dbg_good.elbow_ik[2] - dbg_good.shoulder_eff[2];
                const float ulen = std::sqrt(ux * ux + uy * uy + uz * uz);
                const float fx = dbg_good.hand_new[0] - dbg_good.elbow_ik[0];
                const float fy = dbg_good.hand_new[1] - dbg_good.elbow_ik[1];
                const float fz = dbg_good.hand_new[2] - dbg_good.elbow_ik[2];
                const float flen = std::sqrt(fx * fx + fy * fy + fz * fz);
                const float u_dir_y = uy / ulen;
                const float f_dir_z = fz / flen;
                const float cos_elbow = std::clamp(
                    ((-ux * fx) + (-uy * fy) + (-uz * fz)) / (ulen * flen), -1.0f, 1.0f);
                const float elbow_deg = std::acos(cos_elbow) * (180.0f / 3.14159265f);
                check(dbg_bad.wrist_swing_deg > 70.0f &&
                          dbg_good.wrist_swing_deg < 15.0f &&
                          u_dir_y < -0.80f &&
                          f_dir_z < -0.90f &&
                          elbow_deg >= 80.0f && elbow_deg <= 105.0f &&
                          near_f(dbg_good.scale_upper, 1.0f, 0.02f) &&
                          near_f(dbg_good.scale_fore, 1.0f, 0.02f),
                      "v1.0.1 Vader 90-deg saber arm biomechanics: drops wSwing from >70deg to <15deg, upper arm hangs down (u_y<-0.80), forearm horizontal forward at ~90deg");

                // 5) Same-snapshot compose_rigid_delta_from_bases eliminates (R_w - I)*delta detachment
                //    when Vader/Luke walks (+15cm) + swings 3P arm (+12cm, 35deg wrist roll) between
                //    Render Frame N-1 (setupViews) and Sim/MultiTransform Frame N (Wep_Root)!
                {
                    float vr_rows_n1[9]{};
                    float wd_n1[16]{};
                    float tgt_n1[3]{};
                    check(compute_third_person_weapon_mesh_delta(
                              base_eye, d_saber, v_hd, 1.0f, wd_n1, tgt_n1, v_fist_basis, vr_rows_n1),
                          "v1.0.1 same-snapshot sync: outputs target vr_hand_rows");

                    // Frame N: Vader walks -0.15m in Z (forward), camera/hips move -0.15m in Z,
                    // AND 3P animation swings hand (+0.08, +0.12, -0.15) with a 35-deg wrist roll around Y!
                    const float walk_z = -0.15f;
                    const float hips_n1[3] = {120.0f, 27.0f, 750.0f};
                    const float hips_n[3]  = {120.0f, 27.0f, 750.0f + walk_z};
                    float base_eye_n[16]{};
                    std::memcpy(base_eye_n, base_eye, sizeof(base_eye_n));
                    base_eye_n[14] += walk_z;

                    const float hd_n[3] = {v_hd[0] + 0.08f, v_hd[1] + 0.12f, v_hd[2] + walk_z};
                    const float el_n[3] = {v_el[0] + 0.08f, v_el[1] + 0.12f, v_el[2] + walk_z};
                    const float cr = std::cos(0.61f), sr = std::sin(0.61f);  // 35 deg roll
                    const float mid_n[3] = {hd_n[0], hd_n[1] - 0.08f, hd_n[2]};
                    const float idx_n[3] = {hd_n[0] + 0.035f * cr, hd_n[1] - 0.08f, hd_n[2] + 0.035f * sr};
                    const float pnk_n[3] = {hd_n[0] - 0.035f * cr, hd_n[1] - 0.08f, hd_n[2] - 0.035f * sr};
                    // Wep_Root sits rigidly inside the Frame-N palm: +0.09m along palm (-Y), +0.04m along thumb (+cr, 0, +sr)
                    const float wep_n[3] = {
                        hd_n[0] + 0.04f * cr,
                        hd_n[1] - 0.09f,
                        hd_n[2] + 0.04f * sr,
                    };

                    float basis_n[9]{};
                    check(compute_hero_hand_fist_basis(hd_n, el_n, idx_n, mid_n, pnk_n, nullptr, basis_n),
                          "v1.0.1 same-snapshot sync: computes Frame-N fist basis");

                    // Frame-N render ground truth (where the Hero's hand + fingers render on Frame N)
                    float wd_n_true[16]{};
                    float tgt_n_true[3]{};
                    check(compute_third_person_weapon_mesh_delta(
                              base_eye_n, d_saber, hd_n, 1.0f, wd_n_true, tgt_n_true, basis_n),
                          "v1.0.1 same-snapshot sync: computes Frame-N ground-truth render delta");
                    float wep_true[3]{};
                    transform_frostbite_point3(wep_n, wd_n_true, wep_true);

                    // Old stale path: apply Frame N-1 world_delta to Frame N Wep_Root -> huge detachment!
                    float wep_stale[3]{};
                    transform_frostbite_point3(wep_n, wd_n1, wep_stale);
                    const float stale_err = std::sqrt(
                        (wep_stale[0] - wep_true[0]) * (wep_stale[0] - wep_true[0]) +
                        (wep_stale[1] - wep_true[1]) * (wep_stale[1] - wep_true[1]) +
                        (wep_stale[2] - wep_true[2]) * (wep_stale[2] - wep_true[2]));

                    // New same-snapshot path: Frame-N (hd_n, basis_n) -> (tgt_n1 + dHips, vr_rows_n1)
                    const float dst_n_pred[3] = {
                        tgt_n1[0] + (hips_n[0] - hips_n1[0]),
                        tgt_n1[1] + (hips_n[1] - hips_n1[1]),
                        tgt_n1[2] + (hips_n[2] - hips_n1[2]),
                    };
                    float wd_same_snap[16]{};
                    check(compose_rigid_delta_from_bases(hd_n, basis_n, dst_n_pred, vr_rows_n1, wd_same_snap),
                          "v1.0.1 same-snapshot sync: compose_rigid_delta_from_bases succeeds");
                    float wep_synced[3]{};
                    transform_frostbite_point3(wep_n, wd_same_snap, wep_synced);
                    const float synced_err = std::sqrt(
                        (wep_synced[0] - wep_true[0]) * (wep_synced[0] - wep_true[0]) +
                        (wep_synced[1] - wep_true[1]) * (wep_synced[1] - wep_true[1]) +
                        (wep_synced[2] - wep_true[2]) * (wep_synced[2] - wep_true[2]));

                    // Reject degenerate / left-handed basis inputs
                    const float bad_lh[9] = {-1, 0, 0,  0, 1, 0,  0, 0, 1};
                    float wd_bad[16]{};
                    check(stale_err > 0.20f &&
                              synced_err < 0.001f &&
                              !compose_rigid_delta_from_bases(hd_n, bad_lh, dst_n_pred, vr_rows_n1, wd_bad),
                          "v1.0.1 same-snapshot sync: cuts Vader 117-deg walk+swing saber detachment from >20cm down to <1mm and rejects left-handed basis");
                }

                // 6) 90 Hz Render-Time Saber Catch-Up (Darth Vader AnimBoneOutput Sim-to-Render lag)
                //    + Unconditional Main-Eye-View Masking for excluded Hero body meshes (Cape/Head/Hair)
                {
                    using swbf2vr::hooks::HeroSaberStampRecord;
                    using swbf2vr::hooks::compute_hero_saber_catchup_delta;
                    using swbf2vr::hooks::mask_hero_excluded_mesh_views;

                    const uintptr_t kCharMrc = 0x1C740EBD0ull;
                    const uintptr_t kSaberMrc = 0x1C7998100ull;
                    const uintptr_t kBladeMrc = 0x1C7998500ull;
                    const uintptr_t kLocalPp = 0x4DA4DB60ull;
                    const uintptr_t kCatchupPp = 0x4DA4F000ull;
                    const uintptr_t kEnemyPp = 0x4DA4EEEEull;

                    // Sim Tick S-1 (t=1000ms): VR hand at (122.00, 28.00, 755.50), identity VR basis;
                    // saber hilt sits rigidly at (+0.00, +0.02, -0.09) relative to hand, blade tip +0.80m up (+Y).
                    const float hand_s1[3] = {122.00f, 28.00f, 755.50f};
                    const float rows_s1[9] = {1, 0, 0,  0, 1, 0,  0, 0, 1};
                    const float wep_s1[3]  = {122.00f, 28.02f, 755.41f};
                    const float tip_s1[3]  = {122.00f, 28.82f, 755.41f};
                    const float sph_s1[3]  = {122.00f, 28.42f, 755.41f};  // bounding sphere 40cm up the blade

                    // Sim Tick S (t=1016ms): newer stamp pushed by Sim thread while Render still draws S-1!
                    const float hand_s2[3] = {122.15f, 28.08f, 755.40f};
                    const float wep_s2[3]  = {122.15f, 28.10f, 755.31f};

                    // Render Frame N (t=1022ms): Player rapidly swung hand +25cm & rotated wrist 35 deg around Y!
                    const float hand_n[3] = {122.25f, 28.15f, 755.30f};
                    const float c35 = std::cos(0.610865f), s35 = std::sin(0.610865f);
                    // Rotate right/back around Y by +35 deg: right'=(c,0,-s), up'=(0,1,0), back'=(s,0,c)
                    const float rows_n[9] = {c35, 0.0f, -s35,  0.0f, 1.0f, 0.0f,  s35, 0.0f, c35};

                    HeroSaberStampRecord ring[3]{};
                    ring[0].valid = true;
                    ring[0].tick_ms = 1000ull;
                    std::memcpy(ring[0].wep_world_pos, wep_s1, sizeof(wep_s1));
                    std::memcpy(ring[0].hand_dst_pos, hand_s1, sizeof(hand_s1));
                    std::memcpy(ring[0].hand_vr_rows, rows_s1, sizeof(rows_s1));

                    ring[1].valid = true;
                    ring[1].tick_ms = 1016ull;
                    std::memcpy(ring[1].wep_world_pos, wep_s2, sizeof(wep_s2));
                    std::memcpy(ring[1].hand_dst_pos, hand_s2, sizeof(hand_s2));
                    std::memcpy(ring[1].hand_vr_rows, rows_s1, sizeof(rows_s1));

                    // a) Standing still (cur == S-1): exact Identity matrix (0mm shift)
                    float cu_id[16]{};
                    float err_id = 999.0f;
                    check(compute_hero_saber_catchup_delta(
                              ring, 3u, 1020ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 4u, true, wep_s1, sph_s1, hand_s1, rows_s1, cu_id, &err_id) &&
                              err_id < 1e-4f &&
                              near_f(cu_id[0], 1.0f, 1e-5f) && near_f(cu_id[5], 1.0f, 1e-5f) &&
                              near_f(cu_id[10], 1.0f, 1e-5f) &&
                              near_f(cu_id[12], 0.0f, 1e-5f) && near_f(cu_id[13], 0.0f, 1e-5f) &&
                              near_f(cu_id[14], 0.0f, 1e-5f),
                          "v1.0.1 saber catch-up: standing still yields exact Identity (0mm shift)");

                    // b) Fast VR hand swing (+25cm, 35deg yaw) on 44-bone Frostbite 3 Hero weapon rig:
                    //    ring selects S-1 over newer S-2 and snaps hilt+tip <1mm!
                    float cu_move[16]{};
                    float err_move = 999.0f;
                    check(compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 44u, true, wep_s1, sph_s1, hand_n, rows_n, cu_move, &err_move) &&
                              err_move < 1e-4f,
                          "v1.0.1 saber catch-up: matches 44-bone Frostbite Hero weapon rig on Render-stale S-1 stamp even after newer Sim tick S-2 arrived");
                    float wep_caught[3]{}, tip_caught[3]{};
                    transform_frostbite_point3(wep_s1, cu_move, wep_caught);
                    transform_frostbite_point3(tip_s1, cu_move, tip_caught);
                    // Expected Frame-N hilt: hand_n + (0.00)*right_n + (0.02)*up_n + (-0.09)*back_n
                    const float exp_wep[3] = {
                        hand_n[0] - 0.09f * s35,
                        hand_n[1] + 0.02f,
                        hand_n[2] - 0.09f * c35,
                    };
                    const float exp_tip[3] = {exp_wep[0], exp_wep[1] + 0.80f, exp_wep[2]};
                    check(near_f(wep_caught[0], exp_wep[0], 1e-3f) &&
                              near_f(wep_caught[1], exp_wep[1], 1e-3f) &&
                              near_f(wep_caught[2], exp_wep[2], 1e-3f) &&
                              near_f(tip_caught[0], exp_tip[0], 1e-3f) &&
                              near_f(tip_caught[1], exp_tip[1], 1e-3f) &&
                              near_f(tip_caught[2], exp_tip[2], 1e-3f),
                          "v1.0.1 saber catch-up: locks Vader hilt + 0.8m blade tip onto Render Frame N VR hand to <1mm");

                    // c) Vader's Blueprint-rooted saber (ti_parent == blueprint_root, bone == -1) & blade child
                    const uintptr_t kBpRootPp = 0x4DA4CCCCull;
                    const float far_prop_cur[3] = {122.50f, 28.02f, 755.41f};  // 50cm away -> rejected even if sph overlaps!
                    float cu_bp[16]{};
                    float cu_blade[16]{};
                    check(compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              kBpRootPp, -1, 44u, false, wep_s1, sph_s1, hand_n, rows_n, cu_bp) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              kBpRootPp, -1, 0u, false, far_prop_cur, sph_s1, hand_n, rows_n, cu_bp) &&
                          compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kBladeMrc, kCharMrc, kLocalPp, kCatchupPp,
                              kCatchupPp, -1, 0u, false, nullptr, sph_s1, hand_n, rows_n, cu_blade),
                          "v1.0.1 saber catch-up: accepts Blueprint-rooted Vader saber (bone=-1, dCur<=8cm) & blade child while rejecting distant props");

                    // d) Lightsaber Throw auto-release + strict safety rejections
                    const float thrown_pos[3] = {122.00f, 28.02f, 753.80f};  // 1.61m thrown forward
                    const float teleport_hand[3] = {125.00f, 28.00f, 755.50f};  // >1.20m jump
                    float cu_rej[16]{};
                    check(!compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 4u, true, thrown_pos, thrown_pos, hand_n, rows_n, cu_rej) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1250ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 4u, true, wep_s1, sph_s1, hand_n, rows_n, cu_rej) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, kCatchupPp,
                              kEnemyPp, 184, 4u, true, wep_s1, sph_s1, hand_n, rows_n, cu_rej) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kCharMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 4u, true, wep_s1, sph_s1, hand_n, rows_n, cu_rej) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 248u, true, wep_s1, sph_s1, hand_n, rows_n, cu_rej) &&
                          !compute_hero_saber_catchup_delta(
                              ring, 3u, 1022ull, kSaberMrc, kCharMrc, kLocalPp, 0ull,
                              0ull, -1, 4u, true, wep_s1, sph_s1, teleport_hand, rows_n, cu_rej),
                          "v1.0.1 saber catch-up: auto-releases on Lightsaber Throw/stale stamps and rejects enemies/body/248-bone/teleports");

                    // e) Unconditional Main-Eye-View masking for Hero cape/head/hair/helmet MeshInstances
                    check(mask_hero_excluded_mesh_views(0x3Full, 0x3ull) == 0x3Cull &&
                              mask_hero_excluded_mesh_views(0x3Eull, 0x3ull) == 0x3Cull &&
                              mask_hero_excluded_mesh_views(0xFFFFFFFFFFFFFFFFull, 0x3ull) == 0xFFFFFFFFFFFFFFFCull &&
                              mask_hero_excluded_mesh_views(0x3Cull, 0x3ull) == 0x3Cull &&
                              mask_hero_excluded_mesh_views(0x3Full, 0x0ull) == 0x3Full,
                          "v1.0.1 Hero cape/head view mask: clears Root0+Root1 (0x3F -> 0x3C) while preserving all 4 shadow cascades");

                    // f) Smooth 90 Hz camera-velocity saber prediction + latest-seq arm-to-saber lock
                    {
                        // 1) Smooth 90 Hz camera-velocity extrapolation (replaces discrete 60 Hz Trajectory steps)
                        const float base_tgt[3] = {50.90f, 28.20f, 671.60f};
                        const float run_vel[3]  = {0.0f, 0.0f, -6.0f};  // 6 m/s forward sprint along -Z
                        const float zero_vel[3] = {0.0f, 0.0f, 0.0f};
                        const float huge_vel[3] = {0.0f, 0.0f, -20.0f};
                        float pred_run[3]{}, pred_zero_el[3]{}, pred_still[3]{}, pred_cap[3]{};
                        float sh_run = 0.0f, sh_zero_el = 0.0f, sh_still = 0.0f, sh_cap = 0.0f;
                        // Compensates ONLY exact elapsed_s (clamped 0..15ms) with zero artificial fdt overshoot.
                        swbf2vr::hooks::predict_hero_saber_hand_target(base_tgt, run_vel, 0.009f, 0.01111f, pred_run, &sh_run);
                        swbf2vr::hooks::predict_hero_saber_hand_target(base_tgt, run_vel, 0.000f, 0.01111f, pred_zero_el, &sh_zero_el);
                        swbf2vr::hooks::predict_hero_saber_hand_target(base_tgt, zero_vel, 0.009f, 0.01111f, pred_still, &sh_still);
                        swbf2vr::hooks::predict_hero_saber_hand_target(base_tgt, huge_vel, 0.050f, 0.025f, pred_cap, &sh_cap);
                        check(near_f(pred_run[2], base_tgt[2] - 0.054f, 1e-3f) &&
                                  near_f(sh_run, 0.054f, 1e-3f) &&
                                  near_f(pred_zero_el[2], base_tgt[2], 1e-6f) &&
                                  near_f(sh_zero_el, 0.0f, 1e-6f) &&
                                  near_f(pred_still[2], base_tgt[2], 1e-6f) &&
                                  near_f(sh_still, 0.0f, 1e-6f) &&
                                  sh_cap <= 0.3001f,
                              "v1.0.1 smooth saber predictor: compensates only exact elapsed_s (zero overshoot at el=0, zero at standstill, capped <=30cm)");

                        // 2) Latest-seq arm-to-saber lock (0% miss rate even during fast running+swinging >12cm)
                        const float orig_a1[3] = {50.91f, 27.58f, 672.25f};
                        const float orig_a2[3] = {50.92f, 27.68f, 672.27f};
                        const float orig_fast_swing[3] = {51.10f, 27.80f, 672.27f};  // 21cm swing offset -> still locks!
                        const float dst_a1[3]  = {50.97f, 28.07f, 671.70f};
                        const float dst_a2[3]  = {50.97f, 28.10f, 671.63f};
                        const float dst_a2_newer[3] = {50.95f, 28.14f, 671.61f};
                        const float frame_n_tgt[3]  = {50.90f, 28.22f, 671.67f};
                        const float far_teleport[3] = {55.00f, 28.22f, 671.67f};

                        HeroSaberStampRecord aring[3]{};
                        aring[0].valid = true;
                        aring[0].has_orig_hand_pos = true;
                        aring[0].tick_ms = 2000ull;
                        aring[0].seq = 10ull;
                        std::memcpy(aring[0].orig_hand_pos, orig_a1, sizeof(orig_a1));
                        std::memcpy(aring[0].hand_dst_pos, dst_a1, sizeof(dst_a1));
                        std::memcpy(aring[0].hand_vr_rows, rows_s1, sizeof(rows_s1));

                        aring[1].valid = true;
                        aring[1].has_orig_hand_pos = true;
                        aring[1].tick_ms = 2011ull;
                        aring[1].seq = 11ull;
                        std::memcpy(aring[1].orig_hand_pos, orig_a2, sizeof(orig_a2));
                        std::memcpy(aring[1].hand_dst_pos, dst_a2, sizeof(dst_a2));
                        std::memcpy(aring[1].hand_vr_rows, rows_s1, sizeof(rows_s1));

                        float out_p[3]{}, out_r[9]{};
                        float perr = 999.0f, pshift = 0.0f;
                        check(match_hero_arm_to_saber_stamp(
                                  aring, 3u, 2020ull, orig_fast_swing, frame_n_tgt, out_p, out_r, &perr, &pshift) &&
                                  near_f(out_p[0], dst_a2[0], 1e-5f) &&
                                  near_f(out_p[1], dst_a2[1], 1e-5f) &&
                                  near_f(out_p[2], dst_a2[2], 1e-5f),
                              "v1.0.1 arm-to-saber lock: picks latest seq=11 stamp with 0% miss even during >12cm fast sprint+swing");

                        aring[2] = aring[1];
                        aring[2].seq = 12ull;
                        std::memcpy(aring[2].hand_dst_pos, dst_a2_newer, sizeof(dst_a2_newer));
                        std::memcpy(aring[2].hand_vr_rows, rows_n, sizeof(rows_n));
                        check(match_hero_arm_to_saber_stamp(
                                  aring, 3u, 2020ull, orig_a2, frame_n_tgt, out_p, out_r, &perr, &pshift) &&
                                  near_f(out_p[0], dst_a2_newer[0], 1e-5f) &&
                                  near_f(out_r[0], rows_n[0], 1e-5f),
                              "v1.0.1 arm-to-saber lock: monotonic seq=12 always tracks newest Wep_Root stamp");

                        // Rejects stale (>150ms), respawn teleports (>45cm), missing orig_hand, or seq==0
                        HeroSaberStampRecord no_orig = aring[1];
                        no_orig.has_orig_hand_pos = false;
                        HeroSaberStampRecord no_seq = aring[1];
                        no_seq.seq = 0ull;
                        check(!match_hero_arm_to_saber_stamp(aring, 3u, 2250ull, orig_a2, frame_n_tgt, out_p, out_r) &&
                                  !match_hero_arm_to_saber_stamp(aring, 3u, 2020ull, orig_a2, far_teleport, out_p, out_r) &&
                                  !match_hero_arm_to_saber_stamp(&no_orig, 1u, 2020ull, orig_a2, frame_n_tgt, out_p, out_r) &&
                                  !match_hero_arm_to_saber_stamp(&no_seq, 1u, 2020ull, orig_a2, frame_n_tgt, out_p, out_r),
                              "v1.0.1 arm-to-saber lock: rejects stale stamps, >45cm teleports, missing orig_hand, and seq==0");

                        // 3) QPC freshness gate (<18ms) blocks 30 Hz multi-frame arm freezing / triple-ghosting
                        //    while accepting fresh 90 Hz ClientLevel::updatePostFrame stamps (~2ms old)
                        const int64_t kQpcHz = 10000000ll;  // 10 MHz
                        HeroSaberStampRecord fresh_90 = aring[2];
                        fresh_90.stamp_qpc = 100000000ll;
                        fresh_90.from_90hz_pump = true;
                        const int64_t qpc_2ms_later  = fresh_90.stamp_qpc + 20000ll;   // 2.0 ms -> accept
                        const int64_t qpc_25ms_later = fresh_90.stamp_qpc + 250000ll;  // 25.0 ms (30 Hz frame 3) -> reject!
                        check(match_hero_arm_to_saber_stamp(&fresh_90, 1u, 2020ull, orig_a2, frame_n_tgt,
                                                            out_p, out_r, &perr, &pshift, qpc_2ms_later, kQpcHz) &&
                                  !match_hero_arm_to_saber_stamp(&fresh_90, 1u, 2020ull, orig_a2, frame_n_tgt,
                                                                 out_p, out_r, &perr, &pshift, qpc_25ms_later, kQpcHz),
                              "v1.0.1 QPC freshness gate: accepts 2ms 90Hz PostFrame stamp and rejects 25ms stale 30Hz stamp");

                        // 4) Pure 90 Hz TransformQueryEntity pump safety gate
                        using swbf2vr::hooks::should_pump_hero_wep_tqe;
                        const uintptr_t kSelf = 0x1BB401030ull;
                        const uintptr_t kVtbl = 0x142E09470ull;
                        const uintptr_t kData = 0x1BB402000ull;
                        const uintptr_t kBq   = 0x1BB403000ull;
                        const uintptr_t kAnim = 0x1BB40F5F0ull;
                        check(should_pump_hero_wep_tqe(true, true, true, true,
                                                       kSelf, kVtbl, kVtbl, 0x40u, kData, kBq,
                                                       kAnim, kAnim, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(false, true, true, true,
                                                            kSelf, kVtbl, kVtbl, 0x40u, kData, kBq,
                                                            kAnim, kAnim, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(true, true, false, true,
                                                            kSelf, kVtbl, kVtbl, 0x40u, kData, kBq,
                                                            kAnim, kAnim, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(true, true, true, true,
                                                            kSelf, kVtbl, kVtbl + 8u, 0x40u, kData, kBq,
                                                            kAnim, kAnim, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(true, true, true, true,
                                                            kSelf, kVtbl, kVtbl, 0u, kData, kBq,
                                                            kAnim, kAnim, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(true, true, true, true,
                                                            kSelf, kVtbl, kVtbl, 0x40u, kData, kBq,
                                                            kAnim, kAnim + 0x100u, 5050ull, 5000ull) &&
                                  !should_pump_hero_wep_tqe(true, true, true, true,
                                                            kSelf, kVtbl, kVtbl, 0x40u, kData, kBq,
                                                            kAnim, kAnim, 5350ull, 5000ull),
                              "v1.0.1 90Hz TransformQueryEntity pump gate: allows active live Hero entity and rejects stale/disabled/wrong-vtbl/wrong-Hero/non-VR");

                        // 5) 90 Hz EmitterMesh (hilt) + EmitterGraph/GpuEmitter (blade/glow) saber catch-up
                        {
                            using swbf2vr::hooks::compute_hero_emitter_saber_catchup_transform;
                            // Sim Tick T_k (seq=20, t=3000ms): Darth Vader hand at (122.11, 28.04, 755.73),
                            // EmitterMesh hilt at +0.01m (-Z) and Emitter[A90] blade shroud at +0.06m (-X).
                            const float h_k0[3] = {122.17f, 28.04f, 755.73f};  // Prior tick T_{k-1} (+6cm behind along +X)
                            const float h_k1[3] = {122.11f, 28.04f, 755.73f};  // Active tick T_k (Vader moving -X)
                            const float h_k2[3] = {121.95f, 28.04f, 755.73f};  // Brand-new Sim tick T_{k+1} (-16cm ahead)
                            const float h_live[3] = {121.93f, 28.09f, 755.65f};  // Render Frame N live 90Hz VR hand (+18cm + swing)

                            HeroSaberStampRecord ering[3]{};
                            ering[0].valid = true;
                            ering[0].tick_ms = 2967ull;
                            ering[0].seq = 19ull;
                            std::memcpy(ering[0].wep_world_pos, h_k0, sizeof(h_k0));
                            std::memcpy(ering[0].hand_dst_pos, h_k0, sizeof(h_k0));
                            std::memcpy(ering[0].hand_vr_rows, rows_s1, sizeof(rows_s1));

                            ering[1].valid = true;
                            ering[1].tick_ms = 3000ull;
                            ering[1].seq = 20ull;
                            std::memcpy(ering[1].wep_world_pos, h_k1, sizeof(h_k1));
                            std::memcpy(ering[1].hand_dst_pos, h_k1, sizeof(h_k1));
                            std::memcpy(ering[1].hand_vr_rows, rows_s1, sizeof(rows_s1));

                            // EmitterMesh hilt at T_k: 1cm from Wep_Root, .w lanes = 0.0f
                            const float hilt_orig[16] = {
                                1.0f, 0.0f, 0.0f, 0.0f,
                                0.0f, 1.0f, 0.0f, 0.0f,
                                0.0f, 0.0f, 1.0f, 0.0f,
                                122.11f, 28.03f, 755.72f, 0.0f,
                            };
                            // Emitter[A90] glowing red blade at T_k: 6cm forward (+X -> right near T_{k-1}!)
                            // Note: blade_orig is 0.00m from T_{k-1} (seq=19) and 0.06m from T_k (seq=20)!
                            const float blade_orig[16] = {
                                1.0f, 0.0f, 0.0f, 0.0f,
                                0.0f, 1.0f, 0.0f, 0.0f,
                                0.0f, 0.0f, 1.0f, 0.0f,
                                122.17f, 28.04f, 755.73f, 0.0f,
                            };

                            // a) Standing still (cur == T_k): exact Identity, preserves .w lanes = 0.0f
                            float out_still[16]{};
                            uint64_t mseq = 0ull, mseq_b = 0ull;
                            float merr = 999.0f, msh = 0.0f, malpha = 0.0f;
                            check(compute_hero_emitter_saber_catchup_transform(
                                      ering, 2u, 3011ull, hilt_orig, 0.15f, 0.035f, 0ull,
                                      h_k1, rows_s1, out_still, &mseq, &merr, &msh,
                                      nullptr, 0ull, 0.0f, &mseq_b, &malpha) &&
                                      ((mseq == 20ull && mseq_b == 0ull) || (mseq == 19ull && mseq_b == 20ull && malpha > 0.99f)) &&
                                      merr < 0.02f && msh < 1e-5f &&
                                      near_f(out_still[12], hilt_orig[12], 1e-5f) &&
                                      near_f(out_still[13], hilt_orig[13], 1e-5f) &&
                                      near_f(out_still[14], hilt_orig[14], 1e-5f) &&
                                      near_f(out_still[15], 0.0f, 1e-6f),
                                  "v1.0.1 emitter catch-up: standing still yields 0.00mm shift and preserves +0x5C=0.0");

                            // b) Running + 35deg wrist swing: EmitterMesh catches up to h_live, AND Emitter[A90]
                            //    (both via companion preferred_seq/seq_b/alpha AND standalone tight_lock=0) picks seq=20
                            //    (NOT stale seq=19 even though blade_orig sits on top of seq=19!) and preserves exact 6cm shroud offset!
                            float hilt_live[16]{}, blade_live_pref[16]{}, blade_live_solo[16]{};
                            uint64_t seq_h = 0ull, seq_hb = 0ull, seq_bp = 0ull, seq_bs = 0ull;
                            float alpha_h = 0.0f;
                            check(compute_hero_emitter_saber_catchup_transform(
                                      ering, 2u, 3022ull, hilt_orig, 0.15f, 0.035f, 0ull,
                                      h_live, rows_n, hilt_live, &seq_h, nullptr, nullptr,
                                      nullptr, 0ull, 0.0f, &seq_hb, &alpha_h) &&
                                      ((seq_h == 20ull) || (seq_hb == 20ull && alpha_h > 0.99f)) &&
                                  compute_hero_emitter_saber_catchup_transform(
                                      ering, 2u, 3022ull, blade_orig, 0.20f, 0.0f, seq_h,
                                      h_live, rows_n, blade_live_pref, &seq_bp, nullptr, nullptr,
                                      nullptr, seq_hb, alpha_h) &&
                                  compute_hero_emitter_saber_catchup_transform(
                                      ering, 2u, 3022ull, blade_orig, 0.20f, 0.0f, 0ull,
                                      h_live, rows_n, blade_live_solo, &seq_bs) &&
                                      seq_bs == 20ull,
                                  "v1.0.1 emitter catch-up: locks both EmitterMesh hilt & Emitter[A90] blade onto seq=20 (ignoring stale closer seq=19)");

                            // Expected blade position in Frame N: h_live + (+0.06, 0, 0) * rows_n = h_live + 0.06*(c35, 0, -s35)
                            const float exp_blade[3] = {
                                h_live[0] + 0.06f * c35,
                                h_live[1],
                                h_live[2] - 0.06f * s35,
                            };
                            check(near_f(blade_live_pref[12], exp_blade[0], 1e-4f) &&
                                      near_f(blade_live_pref[13], exp_blade[1], 1e-4f) &&
                                      near_f(blade_live_pref[14], exp_blade[2], 1e-4f) &&
                                      near_f(blade_live_solo[12], exp_blade[0], 1e-4f) &&
                                      near_f(blade_live_solo[13], exp_blade[1], 1e-4f) &&
                                      near_f(blade_live_solo[14], exp_blade[2], 1e-4f),
                                  "v1.0.1 emitter catch-up: preserves exact 6cm hilt-to-blade emitter shroud offset through +18cm sprint + 35deg swing (<0.1mm)");

                            // c) Rare 1ms Sim race (seq=21 already entered ring while Emitter still holds seq=20):
                            //    Segment projection lands at alpha=0 on [20, 21] (or alpha=1 on [19, 20]), both giving exact h_live!
                            ering[2].valid = true;
                            ering[2].tick_ms = 3033ull;
                            ering[2].seq = 21ull;
                            std::memcpy(ering[2].wep_world_pos, h_k2, sizeof(h_k2));
                            std::memcpy(ering[2].hand_dst_pos, h_k2, sizeof(h_k2));
                            std::memcpy(ering[2].hand_vr_rows, rows_s1, sizeof(rows_s1));
                            uint64_t seq_race_h = 0ull, seq_race_hb = 0ull, seq_race_b = 0ull;
                            float alpha_race = 0.0f;
                            check(compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3034ull, hilt_orig, 0.15f, 0.035f, 0ull,
                                      h_live, rows_n, hilt_live, &seq_race_h, nullptr, nullptr,
                                      nullptr, 0ull, 0.0f, &seq_race_hb, &alpha_race) &&
                                  compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3034ull, blade_orig, 0.20f, 0.0f, seq_race_h,
                                      h_live, rows_n, blade_live_pref, &seq_race_b, nullptr, nullptr,
                                      nullptr, seq_race_hb, alpha_race) &&
                                      near_f(blade_live_pref[12], exp_blade[0], 1e-4f) &&
                                      near_f(blade_live_pref[13], exp_blade[1], 1e-4f) &&
                                      near_f(blade_live_pref[14], exp_blade[2], 1e-4f),
                                  "v1.0.1 emitter catch-up: handles Sim-ahead race (seq=21 in ring while emitters still at seq=20)");

                            // d) Auto-release on Lightsaber Throw (>0.15m/0.20m), stale (>85ms), teleport (>0.55m), and degenerate basis
                            float thrown_tf[16]{};
                            std::memcpy(thrown_tf, hilt_orig, sizeof(thrown_tf));
                            thrown_tf[14] -= 1.20f;  // Thrown 1.2m forward
                            float zero_tf[16]{};
                            const float tele_hand[3] = {122.75f, 28.04f, 755.73f};  // 0.64m > 0.55m clamp
                            float out_rej[16]{};
                            check(!compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3022ull, thrown_tf, 0.15f, 0.035f, 0ull, h_live, rows_n, out_rej) &&
                                  !compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3125ull, hilt_orig, 0.15f, 0.035f, 0ull, h_live, rows_n, out_rej) &&
                                  !compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3022ull, hilt_orig, 0.15f, 0.035f, 0ull, tele_hand, rows_n, out_rej) &&
                                  !compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3022ull, zero_tf, 0.15f, 0.035f, 0ull, h_live, rows_n, out_rej),
                                  "v1.0.1 emitter catch-up: auto-releases on Lightsaber Throw, >85ms stale stamps, >0.55m teleports, and zero basis");

                            // e) Continuous 6DOF segment interpolation along [seq=20, seq=21] (eliminates 30Hz sawtooth vibration!):
                            //    When Frostbite interpolates EmitterMesh 37.5% from seq=20 (122.11) to seq=21 (121.95) -> 122.05,
                            //    segment projection recovers alpha=0.375 (err=0.0mm) and maps hilt+blade to exact h_live (<0.1mm)!
                            float hilt_interp[16]{};
                            std::memcpy(hilt_interp, hilt_orig, sizeof(hilt_interp));
                            hilt_interp[12] = 122.05f;  // Exact lerp(122.11, 121.95, 0.375)
                            hilt_interp[13] = 28.04f;
                            hilt_interp[14] = 755.73f;
                            float blade_interp[16]{};
                            std::memcpy(blade_interp, blade_orig, sizeof(blade_interp));
                            blade_interp[12] = 122.05f + 0.06f;  // Blade 6cm offset from interpolated hilt
                            uint64_t seq_i_a = 0ull, seq_i_b = 0ull;
                            float err_i = 999.0f, alpha_i = 0.0f;
                            check(compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3034ull, hilt_interp, 0.15f, 0.035f, 0ull,
                                      h_live, rows_n, hilt_live, &seq_i_a, &err_i, nullptr,
                                      nullptr, 0ull, 0.0f, &seq_i_b, &alpha_i) &&
                                      seq_i_a == 20ull && seq_i_b == 21ull &&
                                      near_f(alpha_i, 0.375f, 1e-3f) && err_i < 1e-4f &&
                                      near_f(hilt_live[12], h_live[0], 1e-4f) &&
                                      near_f(hilt_live[13], h_live[1], 1e-4f) &&
                                      near_f(hilt_live[14], h_live[2], 1e-4f) &&
                                  compute_hero_emitter_saber_catchup_transform(
                                      ering, 3u, 3034ull, blade_interp, 0.20f, 0.0f, seq_i_a,
                                      h_live, rows_n, blade_live_pref, nullptr, nullptr, nullptr,
                                      nullptr, seq_i_b, alpha_i) &&
                                      near_f(blade_live_pref[12], exp_blade[0], 1e-4f) &&
                                      near_f(blade_live_pref[13], exp_blade[1], 1e-4f) &&
                                      near_f(blade_live_pref[14], exp_blade[2], 1e-4f),
                                  "v1.0.1 emitter catch-up: segment interpolation eliminates 30Hz sawtooth on both hilt & blade (<0.1mm)");

                            // f) Pure in-place wrist rotation interpolation (0mm translation, 35deg rotation along [20, 21]):
                            //    With learned local_rot=I, recovers alpha=0.50 from slerp(rows_s1, rows_n, 0.50) and locks to rows_n!
                            HeroSaberStampRecord rring[2]{};
                            rring[0].valid = true; rring[0].has_wep_rows = true; rring[0].tick_ms = 3000ull; rring[0].seq = 20ull;
                            std::memcpy(rring[0].wep_world_pos, h_k1, sizeof(h_k1));
                            std::memcpy(rring[0].hand_dst_pos, h_k1, sizeof(h_k1));
                            std::memcpy(rring[0].wep_rows, rows_s1, sizeof(rows_s1));
                            std::memcpy(rring[0].hand_vr_rows, rows_s1, sizeof(rows_s1));
                            rring[1].valid = true; rring[1].has_wep_rows = true; rring[1].tick_ms = 3033ull; rring[1].seq = 21ull;
                            std::memcpy(rring[1].wep_world_pos, h_k1, sizeof(h_k1));
                            std::memcpy(rring[1].hand_dst_pos, h_k1, sizeof(h_k1));
                            std::memcpy(rring[1].wep_rows, rows_n, sizeof(rows_n));
                            std::memcpy(rring[1].hand_vr_rows, rows_n, sizeof(rows_n));
                            const float ang_mid = 0.5f * 0.61086524f;
                            const float cm = std::cos(ang_mid), sm = std::sin(ang_mid);
                            const float hilt_rot_mid[16] = {
                                cm, 0.0f, -sm, 0.0f,
                                0.0f, 1.0f, 0.0f, 0.0f,
                                sm, 0.0f, cm, 0.0f,
                                h_k1[0], h_k1[1], h_k1[2], 0.0f,
                            };
                            const float id_rot[9] = {1,0,0, 0,1,0, 0,0,1};
                            uint64_t rseq_a = 0ull, rseq_b = 0ull;
                            float ralpha = 0.0f;
                            float out_rot[16]{};
                            check(compute_hero_emitter_saber_catchup_transform(
                                      rring, 2u, 3045ull, hilt_rot_mid, 0.15f, 0.035f, 0ull,
                                      h_k1, rows_n, out_rot, &rseq_a, nullptr, nullptr,
                                      nullptr, 0ull, 0.0f, &rseq_b, &ralpha, id_rot) &&
                                      rseq_a == 20ull && rseq_b == 21ull && near_f(ralpha, 0.50f, 1e-2f) &&
                                      near_f(out_rot[0], c35, 1e-3f) && near_f(out_rot[2], -s35, 1e-3f),
                                  "v1.0.1 emitter catch-up: pure in-place wrist rotation recovers alpha=0.50 via quaternion projection");

                            // g) Calibrated EmitterGraph local shroud offset (+0.06m in Wep_Root local frame):
                            //    During a slow walk + 1-tick Sim skew (preferred_seq=0), matches seq=20 to <0.1mm
                            //    while rejecting both seq=19 and seq=21.
                            HeroSaberStampRecord cring[3]{};
                            const float slow_k0[3] = {122.16f, 28.04f, 755.73f};  // T_{k-1} (+5cm behind)
                            const float slow_k1[3] = {122.11f, 28.04f, 755.73f};  // T_k
                            const float slow_k2[3] = {122.06f, 28.04f, 755.73f};  // T_{k+1} (-5cm ahead)
                            for (int ci = 0; ci < 3; ++ci) {
                                cring[ci].valid = true;
                                cring[ci].has_wep_rows = true;
                                std::memcpy(cring[ci].wep_rows, rows_s1, sizeof(rows_s1));
                                std::memcpy(cring[ci].hand_vr_rows, rows_s1, sizeof(rows_s1));
                            }
                            cring[0].tick_ms = 2967ull; cring[0].seq = 19ull;
                            std::memcpy(cring[0].wep_world_pos, slow_k0, sizeof(slow_k0));
                            std::memcpy(cring[0].hand_dst_pos, slow_k0, sizeof(slow_k0));
                            cring[1].tick_ms = 3000ull; cring[1].seq = 20ull;
                            std::memcpy(cring[1].wep_world_pos, slow_k1, sizeof(slow_k1));
                            std::memcpy(cring[1].hand_dst_pos, slow_k1, sizeof(slow_k1));
                            cring[2].tick_ms = 3033ull; cring[2].seq = 21ull;
                            std::memcpy(cring[2].wep_world_pos, slow_k2, sizeof(slow_k2));
                            std::memcpy(cring[2].hand_dst_pos, slow_k2, sizeof(slow_k2));
                            const float local_shroud_off[3] = {0.06f, 0.0f, 0.0f};
                            uint64_t seq_cal = 0ull, seq_cal_b = 0ull;
                            float err_cal = 999.0f, alpha_cal = 0.0f;
                            check(compute_hero_emitter_saber_catchup_transform(
                                      cring, 3u, 3034ull, blade_orig, 0.045f, 0.035f, 0ull,
                                      h_live, rows_n, blade_live_solo, &seq_cal, &err_cal, nullptr,
                                      local_shroud_off, 0ull, 0.0f, &seq_cal_b, &alpha_cal) &&
                                      err_cal < 1e-4f &&
                                      near_f(blade_live_solo[12], exp_blade[0], 1e-4f) &&
                                      near_f(blade_live_solo[13], exp_blade[1], 1e-4f) &&
                                      near_f(blade_live_solo[14], exp_blade[2], 1e-4f),
                                  "v1.0.1 emitter catch-up: calibrated local shroud offset locks EmitterGraph to seq=20 (<0.1mm) during slow walk + Sim skew");
                        }

                        // 6) Startup MinHook TrampolineHoleGuard & cached rare-byte AOB scanner
                        {
                            using namespace swbf2vr::mem;
                            const ModuleInfo self_mod = get_main_module_info();
                            TrampolineHoleGuard holes;
                            const size_t n_res = holes.reserve_near(self_mod.base, 2u, 0x20000000ull);
                            check(n_res >= 1u && holes.address(0) != 0u,
                                  "v1.0.1 TrampolineHoleGuard: reserves >=1 64KB hole within +-512MB of module");
                            const uintptr_t h0 = holes.address(0);
                            const uintptr_t dist0 = (h0 >= self_mod.base) ? (h0 - self_mod.base) : (self_mod.base - h0);
                            MEMORY_BASIC_INFORMATION mbi_res{};
                            check(dist0 <= 0x20000000ull &&
                                      VirtualQuery(reinterpret_cast<LPCVOID>(h0), &mbi_res, sizeof(mbi_res)) != 0 &&
                                      mbi_res.State == MEM_RESERVE,
                                  "v1.0.1 TrampolineHoleGuard: reserved hole sits inside +-512MB and is MEM_RESERVE");
                            holes.release_all();
                            MEMORY_BASIC_INFORMATION mbi_free{};
                            check(holes.count() == 0u &&
                                      VirtualQuery(reinterpret_cast<LPCVOID>(h0), &mbi_free, sizeof(mbi_free)) != 0 &&
                                      mbi_free.State == MEM_FREE,
                                  "v1.0.1 TrampolineHoleGuard: release_all cleanly returns hole to MEM_FREE for MinHook");

                            // Rare-byte anchor selection matches both uncommon-byte and all-common-byte x64 patterns
                            const uint8_t code_buf[] = {
                                0x48, 0x8B, 0xC4, 0x55, 0x48, 0x89, 0x5C, 0x24,
                                0x08, 0x48, 0x8B, 0x05, 0x11, 0x22, 0x33, 0x44,
                                0x48, 0x8B, 0xC4, 0x55, 0x56, 0x57,
                            };
                            const auto hit_rare = aob_scan(code_buf, sizeof(code_buf), "48 89 5C 24 08 48 8B 05 ?? ?? ?? ??");
                            const auto hit_common = aob_scan(code_buf, sizeof(code_buf), "48 8B C4 55 56 57");
                            check(hit_rare.has_value() && *hit_rare == 4u &&
                                      hit_common.has_value() && *hit_common == 16u,
                                  "v1.0.1 AOB rare-byte anchor: matches both rare-byte and all-common-byte patterns accurately");

                            // SectionScanCacheScope matches non-cached section scan cleanly and releases on scope exit
                            {
                                SectionScanCacheScope cache_scope;
                                const auto s_hit = aob_scan_section(".text", "48 8B");
                                check(s_hit.has_value() && *s_hit >= self_mod.base,
                                      "v1.0.1 SectionScanCacheScope: cached .text scan returns valid module VA");
                            }
                        }
                    }
                }
            }
        }
    }
}

void test_v101_pre_release_audit_fixes() {
    using namespace swbf2vr::math;
    using namespace swbf2vr::xr;
    using namespace swbf2vr::hooks;

    // 1. P1-1: weapon_delta_for preserves left_handed & grip_offset in Head-Aim (no early return drop)
    {
        WeaponHandPose wp{};
        wp.valid = false;
        wp.is_hand_aim = false;
        wp.left_handed = true;
        wp.grip_offset = {0.04f, -0.02f, 0.07f};
        const FirstPersonWeaponDelta d = weapon_delta_for(wp);
        check(!d.apply_hand_6dof && d.left_handed &&
                  near_f(d.grip_offset.x, 0.04f, 1e-5f) &&
                  near_f(d.grip_offset.y, -0.02f, 1e-5f) &&
                  near_f(d.grip_offset.z, 0.07f, 1e-5f),
              "Audit P1-1: weapon_delta_for preserves left_handed and grip_offset in Head-Aim");
    }

    // 2. P1-1: StickDpadProcessor routes Menu + Right Stick cleanly on non-thumbrest left-handed swap (KRVR PSVR2)
    {
        StickDpadProcessor sd;
        ControllerState st{};
        st.active = true;
        st.thumbrest_supported = false;
        st.menu = true;
        st.look_y = 0.0f;
        st.move_x = 0.85f;  // Walking with left stick while tapping Menu
        sd.process(st, true, true);
        st.look_y = -0.90f;  // Flick right stick down while holding Menu
        const uint16_t pressed = sd.process(st, true, true);
        check(pressed == XINPUT_GAMEPAD_DPAD_DOWN && st.dpad == XINPUT_GAMEPAD_DPAD_DOWN &&
                  near_f(st.look_y, 0.0f, 1e-5f) && near_f(st.move_x, 0.85f, 1e-5f),
              "Audit P1-1: StickDpadProcessor uses Menu + Right Stick on swapped non-thumbrest controllers");

        // On thumbrest-capable controllers (Quest/Index), right thumbrest + left stick still works when swapped
        sd.reset();
        ControllerState st2{};
        st2.active = true;
        st2.thumbrest_supported = true;
        st2.thumbrest[1] = true;
        sd.process(st2, true, true);
        st2.move_y = 0.90f;
        const uint16_t pressed2 = sd.process(st2, true, true);
        check(pressed2 == XINPUT_GAMEPAD_DPAD_UP && st2.dpad == XINPUT_GAMEPAD_DPAD_UP &&
                  near_f(st2.move_y, 0.0f, 1e-5f),
              "Audit P1-1: StickDpadProcessor preserves Right Thumbrest + Left Stick when thumbrest is supported");
    }

    // 3. P1-4: Yoda compact arm dimensions (0.08m forearm/upper arm) pass fist-basis & shoulder scaling cleanly
    {
        const float elbow[3]  = {0.0f, 0.40f, 0.0f};
        const float hand[3]   = {0.0f, 0.40f, -0.085f};
        const float index[3]  = {-0.015f, 0.415f, -0.115f};
        const float middle[3] = {0.000f, 0.410f, -0.120f};
        const float pinky[3]  = {0.018f, 0.398f, -0.112f};
        const float thumb[3]  = {-0.020f, 0.425f, -0.100f};
        float basis[9]{};
        check(compute_hero_hand_fist_basis(hand, elbow, index, middle, pinky, thumb, basis),
              "Audit P1-4: compute_hero_hand_fist_basis supports Yoda-scale 8.5cm forearm");

        const float sh_orig[3] = {0.10f, 0.48f, 0.08f};
        const float eye_w[3]   = {0.00f, 0.56f, 0.00f};
        const float right_h[3] = {1.0f, 0.0f, 0.0f};
        const float back_h[3]  = {0.0f, 0.0f, 1.0f};
        const float hshift[3]  = {0.0f, 0.0f, 0.0f};
        float sh_vr[3]{};
        compute_hero_shoulder_anchor_vr(sh_orig, eye_w, right_h, back_h, hshift, 0.10f, false, sh_vr);
        check(sh_vr[0] > 0.05f && sh_vr[0] < 0.10f && (eye_w[1] - sh_vr[1]) < 0.10f,
              "Audit P1-4: compute_hero_shoulder_anchor_vr scales down cleanly to 0.35x for Yoda");
    }

    // 4. P1-3: Darth Maul double-bladed saber EmitterGraph offset (0.30m along hilt axis) catches up to <0.1mm
    {
        HeroSaberStampRecord ring[2]{};
        const float vr_rows[9] = {1,0,0, 0,1,0, 0,0,1};
        const float wep_rows[9] = {1,0,0, 0,1,0, 0,0,1};
        ring[0].valid = true; ring[0].tick_ms = 1000; ring[0].seq = 10; ring[0].has_wep_rows = true;
        ring[0].wep_world_pos[0] = 1.0f; ring[0].wep_world_pos[1] = 1.2f; ring[0].wep_world_pos[2] = 2.0f;
        ring[0].hand_dst_pos[0]  = 1.0f; ring[0].hand_dst_pos[1]  = 1.2f; ring[0].hand_dst_pos[2]  = 2.0f;
        std::memcpy(ring[0].hand_vr_rows, vr_rows, sizeof(vr_rows));
        std::memcpy(ring[0].wep_rows, wep_rows, sizeof(wep_rows));
        ring[1] = ring[0];
        ring[1].tick_ms = 1033; ring[1].seq = 11;
        ring[1].wep_world_pos[2] = 2.20f;
        ring[1].hand_dst_pos[2]  = 2.20f;

        // Blade emitter sits 0.30m ahead of Wep_Root along local +Z, interpolated at alpha = 0.50 (z = 2.10 + 0.30 = 2.40)
        const float orig_maul_blade[16] = {
            1,0,0,0,  0,1,0,0,  0,0,1,0,  1.0f, 1.2f, 2.40f, 1.0f
        };
        const float cur_tgt[3] = {1.0f, 1.2f, 2.35f};
        const float maul_local_off[3] = {0.0f, 0.0f, 0.30f};
        float patched[16]{};
        float match_err = 999.0f;
        const bool ok = compute_hero_emitter_saber_catchup_transform(
            ring, 2u, 1050ull, orig_maul_blade,
            0.045f, 0.035f, 0ull, cur_tgt, vr_rows,
            patched, nullptr, &match_err, nullptr, maul_local_off);
        check(ok && match_err < 1e-4f && near_f(patched[14], 2.65f, 1e-3f),
              "Audit P1-3: Darth Maul 30cm double-bladed EmitterGraph tracks smoothly to <0.1mm");
    }

    // 5. P1-6: compute_muzzle_in_aim_space Hero 1P blaster mode omits 1P trooper -6cm hand_y_bias
    {
        FirstPersonWeaponDelta d{};
        d.apply_hand_6dof = true;
        d.lock_grip_to_hand = true;
        d.base_y_offset = -0.12f;
        d.base_z_offset = 0.0f;
        d.hand_offset_from_head = {0.15f, -0.10f, -0.45f};
        d.hand_orient = {0.0f, 0.0f, 0.0f, 1.0f};
        const Vec3 m_1p = compute_muzzle_in_aim_space(d, 0.0f, 0.0f, 0.50f, 1.0f, false);
        const Vec3 m_hero = compute_muzzle_in_aim_space(d, 0.0f, 0.0f, 0.50f, 1.0f, true);
        check(near_f(m_hero.y - m_1p.y, 0.06f, 1e-3f),
              "Audit P1-6: Hero 1P blaster muzzle removes 1P trooper -6cm hand_y_bias");
    }

    // 6. P1-8: VrMenu signature updates for hero_1p_up_m, weapon_pending when weapon_own=true, and paginates to #39 QuitGame
    {
        VrMenu menu;
        menu.set_open(true, 1000ull);
        VrMenuDisplayState st{};
        st.cfg = swbf2vr::config::Config{};
        st.weapon = "DH17";
        st.weapon_own = true;
        st.weapon_pending = false;
        check(menu.render_if_needed(st, 1000ull), "Audit P1-8: VrMenu initial render");
        check(!menu.render_if_needed(st, 1010ull), "Audit P1-8: VrMenu static skip");
        st.weapon_pending = true;
        check(menu.render_if_needed(st, 1020ull),
              "Audit P1-8: VrMenu re-renders immediately when weapon_pending flips true with weapon_own=true");
        st.weapon_pending = false;
        menu.render_if_needed(st, 1030ull);
        st.cfg.hero_1p_up_m = 0.14f;
        check(menu.render_if_needed(st, 1040ull),
              "Audit P1-8: VrMenu re-renders immediately when hero_1p_up_m changes");
        st.cfg.reticle_scale = 0.20f;
        check(menu.render_if_needed(st, 1050ull),
              "v1.0.1: VrMenu re-renders immediately when reticle_scale changes");
        check(std::strcmp(VrMenu::item_label(VrMenuItemId::ReticleScale), "Reticle Scale") == 0,
              "v1.0.1: VrMenu exposes Reticle Scale item");

        // Scroll down through all 40 items to QuitGame (index 39) and verify activation + final-page render
        constexpr int kCount = static_cast<int>(VrMenuItemId::Count);
        check(kCount == 40, "Audit P3: VrMenuItemId::Count equals 40");
        ControllerState c{};
        c.active = true;
        VrMenuKeyInput k_down{};
        k_down.down = true;
        VrMenuKeyInput k_none{};
        VrMenuKeyInput k_accept{};
        k_accept.accept = true;
        uint64_t t = 2000ull;
        menu.update_input(c, k_none, t);  // Clear initial open-grace / prev_key_accept latch
        t += 200ull;
        for (int i = 0; i < kCount - 1; ++i) {
            menu.update_input(c, k_down, t);
            t += 200ull;
            menu.update_input(c, k_none, t);
            t += 200ull;
        }
        const VrMenuAction act_quit = menu.update_input(c, k_accept, t);
        check(act_quit.adjust && act_quit.item == VrMenuItemId::QuitGame &&
                  menu.render_if_needed(st, t + 10ull),
              "Audit P1-8: VrMenu scrolls cleanly across all pages to item #40 (QuitGame)");
        swbf2vr::config::Config r_lo{};
        swbf2vr::config::parse_ini("reticle_scale = 0.05\n", r_lo);
        swbf2vr::config::Config r_ok{};
        swbf2vr::config::parse_ini("reticle_scale = 0.15\n", r_ok);
        check(near_f(r_lo.reticle_scale, 0.15f) && near_f(r_ok.reticle_scale, 0.15f),
              "v1.0.1: reticle_scale clamps cleanly down to 0.15 (15%)");
    }

    // 7. P0-6: get_base_game_transform expires stale Main Menu diorama Y and resets on notify_camera_respawn
    {
        reset_camera_patch_history();
        const float diorama_tf[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0.0f, -2998.0f, 0.0f, 1.0f};
        const HeadAimTracking aim{};
        const uint64_t now = GetTickCount64();
        record_camera_patch(diorama_tf, diorama_tf, aim, now);
        float out_tf[16]{};
        check(get_base_game_transform(out_tf, 250ull) && near_f(out_tf[13], -2998.0f, 1e-3f),
              "Audit P0-6: fresh base transform returned within 250ms window");
        notify_camera_respawn();
        check(!get_base_game_transform(out_tf, 250ull),
              "Audit P0-6: notify_camera_respawn clears stale Main Menu diorama transform");
        // Simulate aged stamp (>250ms old)
        record_camera_patch(diorama_tf, diorama_tf, aim, (now > 1000ull) ? (now - 1000ull) : 1ull);
        check(!get_base_game_transform(out_tf, 250ull),
              "Audit P0-6: aged Main Menu diorama transform (>250ms) expires cleanly for auto_2d_cutscene");
        reset_camera_patch_history();
    }
}

}  // namespace

int main() {
    test_config_parsing();
    test_aob_scanner_and_rip_rel32();
    test_safety_online_flags();
    test_vr_math();
    test_controller_xinput_map();
    test_logger();
    test_orthonormal_matrix();
    test_stereo_math();
    test_swbf2017_engine_offsets();
    test_safe_resolution_scale();
    test_projective_sky_rays();
    test_camera_patch_ring_buffer();
    test_sbs_aim_cancellation_and_reticle();
    test_controller_shortcuts();
    test_stick_dpad();
    test_first_person_weapon_6dof_math();
    test_weapon_grip_and_sync();
    test_frostbite_quality_controls();
    test_comfort_twohanded_gestures_and_menu();
    test_hdr_scrgb_and_hud_probe();
    test_dual_aimer_lock();
    test_stereo_eye_lock_state();
    test_wndproc_input_guard();
    test_fp_weapon_proj_and_vr_menu_hud_policy();
    test_fp_weapon_mesh_delta_and_skinning();
    test_dx11_shader_guard_validation();
    test_vr_death_camera_comfort_stabilizer();
    test_menu_stick_dpad_navigation();
    test_audit_paket_a_b_c();
    test_stereosbs_five_upgrades();
    test_wall_tether_main_menu_and_vr_quit();
    test_talzormod_seven_upgrades();
    test_post_match_fixes_three_bugs();
    test_respawn_victory_ui_6dof_reach_and_menu_input();
    test_hud_opacity_and_muzzle_reticle();
    test_display_keep_awake_and_sdr_pq_color();
    test_pre_release_audit_fixes();
    test_v101_volumetric_cutscene_and_hero_1p();
    test_v101_pre_release_audit_fixes();

    if (g_failures != 0) {
        std::fprintf(stderr, "FAILED %d unit tests\n", g_failures);
        return 1;
    }
    std::printf("ALL SWBF2017-VR UNIT TESTS PASSED\n");
    return 0;
}
