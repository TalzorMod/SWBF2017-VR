#include "hooks/aim_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"
#include "hooks/camera_hook.hpp"
#include "hooks/muzzle.hpp"

#include <MinHook.h>
#include <windows.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace swbf2vr::hooks {

namespace {

// SWBF2 2017 AimAssist::update signature (verified at 0x1416DEEC0):
//   xmm0 = dt (float), rdx = SoldierAimAssistState*, r8 = AimAssist* (m_fpsAimer)
//   writes yaw to [aimer + 0x68] and pitch to [aimer + 0x6C].
using AimAssistUpdateFn = void (*)(float dt, uintptr_t state, uintptr_t aimer);

AimAssistUpdateFn g_orig_aim_update = nullptr;
void* g_aim_target = nullptr;
bool g_installed = false;

std::mutex g_provider_mutex;
AimPoseProvider g_provider;

std::atomic<bool> g_active{false};
std::atomic<bool> g_process_exiting{false};
std::atomic<bool> g_state_needs_clear{false};
std::atomic<bool> g_recenter_pending{false};
std::atomic<bool> g_horizon_lock{true};
std::atomic<float> g_max_turn{180.0f};
std::atomic<float> g_turn_peak{0.0f};
std::atomic<uint32_t> g_turn_capped{0};

constexpr float kMaxPitchRad = 1.466f;  // ~84 deg (AimAssist clamps to ~85 deg)
std::atomic<uint64_t> g_hits{0};
std::atomic<uint64_t> g_last_raw_aim_tick_ms{0};
std::atomic<bool> g_logged_first_aim_tick{false};

std::mutex g_state_mutex;
bool g_has_prev = false;
bool g_live_valid = false;
bool g_prev_is_hand = false;
bool g_last_is_hand = false;
bool g_last_hand_tracked = false;
float g_prev_hmd_yaw = 0.0f;
float g_prev_hmd_pitch = 0.0f;
float g_applied_yaw = 0.0f;
float g_applied_pitch = 0.0f;
float g_last_game_yaw = 0.0f;
float g_last_game_pitch = 0.0f;
float g_last_min_pitch = -kMaxPitchRad;
float g_last_max_pitch = kMaxPitchRad;
bool g_last_override_dist = false;
float g_yaw_sign = -1.0f;
float g_pitch_sign = 1.0f;
float g_pending_snap_yaw = 0.0f;
uint64_t g_last_tick_ms = 0;
uintptr_t g_last_aimer = 0;
uintptr_t g_last_ignored_aimer = 0;
uint64_t g_respawn_count = 0;

constexpr size_t kHistory = 8;
AimRecord g_history[kHistory]{};  // Newest first, under g_state_mutex
size_t g_history_count = 0;
std::atomic<uint64_t> g_match_counts[4]{};
thread_local bool tl_have_match = false;
thread_local AimRecord tl_match{};

bool write_verified_float(uintptr_t addr, float value) {
    // Target address was already validated by mem::safe_read on this thread right after
    // g_orig_aim_update wrote to aimer; direct store avoids a per-tick WriteProcessMemory syscall.
    if (addr < 0x10000ull || addr >= 0x00007FFFFFFF0000ull || (addr & 3ull) != 0ull) {
        return false;
    }
    std::memcpy(reinterpret_cast<void*>(addr), &value, sizeof(value));
    return true;
}

void detour_aim_assist_update(float dt, uintptr_t state, uintptr_t aimer) {
    if (g_process_exiting.load(std::memory_order_acquire)) {
        g_orig_aim_update(dt, state, aimer);
        return;
    }
    crash::Scope crash_scope(crash::Step::AimUpdate);
    float yaw_before = 0.0f;
    const bool have_before = aimer != 0 &&
                             mem::safe_read(aimer + engine::offsets::kAimAssistYaw, &yaw_before, sizeof(yaw_before)) &&
                             std::isfinite(yaw_before);
    g_orig_aim_update(dt, state, aimer);

    g_hits.fetch_add(1, std::memory_order_relaxed);
    const uint64_t now = GetTickCount64();
    if (aimer != 0) {
        g_last_raw_aim_tick_ms.store(now, std::memory_order_relaxed);
        if (!g_logged_first_aim_tick.exchange(true, std::memory_order_relaxed)) {
            log::write("aim_hook: first AimAssist::update tick observed (vr_aim_active=%d aimer=0x%llX)",
                       g_active.load(std::memory_order_relaxed) ? 1 : 0,
                       static_cast<unsigned long long>(aimer));
        }
    }

    if (!g_active.load(std::memory_order_relaxed) || aimer == 0) {
        if (g_state_needs_clear.exchange(false, std::memory_order_acq_rel)) {
            std::lock_guard<std::mutex> lock(g_state_mutex);
            g_has_prev = false;
            g_live_valid = false;
            g_pending_snap_yaw = 0.0f;
        }
        return;
    }
    g_state_needs_clear.store(true, std::memory_order_relaxed);

    AimPoseProvider provider_copy;
    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        provider_copy = g_provider;
    }
    AimSourceSample src{};
    if (!provider_copy || !provider_copy(src) ||
        !std::isfinite(src.yaw_rad) || !std::isfinite(src.pitch_rad) ||
        !std::isfinite(src.head_yaw_rad)) {
        return;
    }

    bool notify_muzzle = false;
    {
        std::lock_guard<std::mutex> lock(g_state_mutex);
        float cur_yaw = 0.0f;
        float cur_pitch = 0.0f;
        if (!mem::safe_read(aimer + engine::offsets::kAimAssistYaw, &cur_yaw, sizeof(cur_yaw)) ||
            !mem::safe_read(aimer + engine::offsets::kAimAssistPitch, &cur_pitch, sizeof(cur_pitch)) ||
            !std::isfinite(cur_yaw) || !std::isfinite(cur_pitch)) {
            return;
        }

        float eff_min_pitch = -kMaxPitchRad;
        float eff_max_pitch = kMaxPitchRad;
        bool override_dist = false;
        if (state >= 0x10000ull && state < 0x00007FFFFFFF0000ull) {
            float raw_min = -kMaxPitchRad;
            float raw_max = kMaxPitchRad;
            if (mem::safe_read(state + engine::offsets::kAimStateMinPitch, &raw_min, sizeof(raw_min)) &&
                mem::safe_read(state + engine::offsets::kAimStateMaxPitch, &raw_max, sizeof(raw_max))) {
                sanitize_aim_pitch_limits(raw_min, raw_max, eff_min_pitch, eff_max_pitch);
            }
            uint8_t ov = 0u;
            if (mem::safe_read(state + engine::offsets::kAimStateOverrideDist, &ov, sizeof(ov))) {
                override_dist = (ov != 0u);
            }
        }

        const uint64_t elapsed_ms = (now >= g_last_tick_ms) ? (now - g_last_tick_ms) : 0ull;
        bool has_cam = false;
        float cam_yaw = 0.0f;
        float cam_pitch = 0.0f;
        if (g_has_prev && aimer != g_last_aimer && elapsed_ms <= 250ull) {
            float base_tf[16]{};
            if (get_base_game_transform(base_tf)) {
                cam_yaw = std::atan2(base_tf[8], base_tf[10]);
                cam_pitch = std::atan2(-base_tf[9], std::hypot(base_tf[8], base_tf[10]));
                has_cam = std::isfinite(cam_yaw) && std::isfinite(cam_pitch);
            }
        }

        const AimerDecision decision = evaluate_aimer_candidate(
            g_has_prev, g_last_aimer, elapsed_ms, aimer,
            has_cam, cam_yaw, cam_pitch,
            g_last_game_yaw, g_last_game_pitch,
            cur_yaw, cur_pitch);

        if (decision == AimerDecision::IgnoreSecondary) {
            if (aimer != g_last_ignored_aimer) {
                g_last_ignored_aimer = aimer;
                log::write("aim_hook: ignoring secondary aimer 0x%llX (locked=0x%llX gap=%llums)",
                           static_cast<unsigned long long>(aimer),
                           static_cast<unsigned long long>(g_last_aimer),
                           static_cast<unsigned long long>(elapsed_ms));
            }
            return;
        }

        bool capped = false;
        if (have_before && decision == AimerDecision::KeepSame && std::isfinite(dt) && dt > 0.0005f && dt < 0.2f) {
            const float turned = math::wrap_angle_pi(cur_yaw - yaw_before);
            const float allowed = cap_turn(turned, dt, g_max_turn.load(std::memory_order_relaxed));
            const float turn_deg_s = std::fabs(turned) / dt * 57.2957795f;
            float prev_peak = g_turn_peak.load(std::memory_order_relaxed);
            while (turn_deg_s > prev_peak &&
                   !g_turn_peak.compare_exchange_weak(prev_peak, turn_deg_s, std::memory_order_relaxed)) {
            }
            if (allowed != turned) {
                cur_yaw = math::wrap_angle_2pi(yaw_before + allowed);
                capped = true;
                g_turn_capped.fetch_add(1, std::memory_order_relaxed);
            }
        }

        const bool recenter = g_recenter_pending.exchange(false, std::memory_order_relaxed);
        const bool gap_or_new = (decision == AimerDecision::AcquireNew || decision == AimerDecision::SwitchCameraMatch);
        if (g_has_prev && decision == AimerDecision::AcquireNew) {
            g_last_ignored_aimer = 0;
            ++g_respawn_count;
            log::write("aim_hook: respawn/resume detected (#%llu gap=%llums aimer=0x%llX->0x%llX)",
                       static_cast<unsigned long long>(g_respawn_count),
                       static_cast<unsigned long long>(elapsed_ms),
                       static_cast<unsigned long long>(g_last_aimer),
                       static_cast<unsigned long long>(aimer));
        } else if (decision == AimerDecision::SwitchCameraMatch) {
            g_last_ignored_aimer = g_last_aimer;
            ++g_respawn_count;
            log::write("aim_hook: switched lock to camera-matched aimer (#%llu aimer=0x%llX->0x%llX)",
                       static_cast<unsigned long long>(g_respawn_count),
                       static_cast<unsigned long long>(g_last_aimer),
                       static_cast<unsigned long long>(aimer));
        }

        const bool mode_switched = g_has_prev && (src.is_hand != g_prev_is_hand);

        const float snap_yaw = g_pending_snap_yaw;
        g_pending_snap_yaw = 0.0f;

        if (gap_or_new || recenter) {
            g_history_count = 0;
            if (gap_or_new && src.is_hand && src.hand_tracked) {
                const float rel_hand_yaw = math::wrap_angle_pi(src.yaw_rad - src.head_yaw_rad);
                cur_yaw = math::wrap_angle_2pi(cur_yaw + g_yaw_sign * rel_hand_yaw);
                write_verified_float(aimer + engine::offsets::kAimAssistYaw, cur_yaw);
            }
            const float target_pitch = std::clamp(g_pitch_sign * src.pitch_rad, eff_min_pitch, eff_max_pitch);
            write_verified_float(aimer + engine::offsets::kAimAssistPitch, target_pitch);
            cur_pitch = target_pitch;
            g_prev_hmd_yaw = src.yaw_rad;
            g_prev_hmd_pitch = src.pitch_rad;
            g_has_prev = true;
        } else if (mode_switched) {
            const float align_dyaw = math::wrap_angle_pi(src.yaw_rad - g_applied_yaw);
            cur_yaw = math::wrap_angle_2pi(cur_yaw + g_yaw_sign * (align_dyaw + snap_yaw));
            const float target_pitch = std::clamp(g_pitch_sign * src.pitch_rad, eff_min_pitch, eff_max_pitch);
            write_verified_float(aimer + engine::offsets::kAimAssistYaw, cur_yaw);
            write_verified_float(aimer + engine::offsets::kAimAssistPitch, target_pitch);
            cur_pitch = target_pitch;
            g_prev_hmd_yaw = src.yaw_rad;
            g_prev_hmd_pitch = src.pitch_rad;
        } else {
            const float dyaw = math::wrap_angle_pi(src.yaw_rad - g_prev_hmd_yaw);
            const float dpitch = src.pitch_rad - g_prev_hmd_pitch;
            const bool valid_hmd = (std::fabs(dyaw) < 1.5f && std::fabs(dpitch) < 1.5f);
            const bool locked = g_horizon_lock.load(std::memory_order_relaxed);
            if (valid_hmd || locked || capped || std::fabs(snap_yaw) > 1e-5f) {
                const float eff_dyaw = (valid_hmd ? dyaw : 0.0f) + snap_yaw;
                cur_yaw = math::wrap_angle_2pi(cur_yaw + g_yaw_sign * eff_dyaw);
                cur_pitch = next_aim_pitch_clamped(
                    cur_pitch, src.pitch_rad, dpitch, valid_hmd, g_pitch_sign, locked,
                    eff_min_pitch, eff_max_pitch);
                write_verified_float(aimer + engine::offsets::kAimAssistYaw, cur_yaw);
                write_verified_float(aimer + engine::offsets::kAimAssistPitch, cur_pitch);
            }
            g_prev_hmd_yaw = src.yaw_rad;
            g_prev_hmd_pitch = src.pitch_rad;
        }

        const float eff_applied_pitch =
            (gap_or_new || recenter || mode_switched || g_horizon_lock.load(std::memory_order_relaxed))
                ? (g_pitch_sign * cur_pitch)
                : src.pitch_rad;
        g_last_aimer = aimer;
        g_prev_is_hand = src.is_hand;
        g_last_is_hand = src.is_hand;
        g_last_hand_tracked = src.hand_tracked;
        g_applied_yaw = src.yaw_rad;
        g_applied_pitch = eff_applied_pitch;
        g_last_game_yaw = cur_yaw;
        g_last_game_pitch = cur_pitch;
        g_last_min_pitch = eff_min_pitch;
        g_last_max_pitch = eff_max_pitch;
        g_last_override_dist = override_dist;
        g_last_tick_ms = now;
        g_live_valid = true;
        for (size_t i = kHistory - 1; i > 0; --i) g_history[i] = g_history[i - 1];
        g_history[0] = {cur_yaw, cur_pitch, src.yaw_rad, eff_applied_pitch};
        g_history_count = std::min(g_history_count + 1, kHistory);
        notify_muzzle = true;
    }

    if (notify_muzzle) {
        muzzle::on_aim_update(aimer, src.yaw_rad, src.pitch_rad, src.is_hand && src.hand_tracked);
    }
}

}  // namespace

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
                                       float cand_game_pitch) {
    if (!has_prev || locked_aimer == 0 || elapsed_ms > 250ull) {
        return AimerDecision::AcquireNew;
    }
    if (candidate_aimer == locked_aimer) {
        return AimerDecision::KeepSame;
    }
    if (has_camera) {
        constexpr float kPi = 3.14159265f;
        const float want_yaw = kPi - cam_yaw;
        const float cos_p = std::cos(cam_pitch);
        const float locked_err = std::hypot(
            math::wrap_angle_pi(want_yaw - locked_game_yaw) * cos_p,
            cam_pitch - locked_game_pitch);
        const float cand_err = std::hypot(
            math::wrap_angle_pi(want_yaw - cand_game_yaw) * cos_p,
            cam_pitch - cand_game_pitch);
        if (locked_err > 0.08f && cand_err < 0.05f) {
            return AimerDecision::SwitchCameraMatch;
        }
    }
    return AimerDecision::IgnoreSecondary;
}

AimMatch match_aim_record(const AimRecord* records, size_t count, float cam_yaw, float cam_pitch, AimRecord& out) {
    constexpr float kPi = 3.14159265f;
    constexpr float kMaxError = 0.0052f;     // 0.3 deg: beyond this the camera isn't following the aimer
    constexpr float kMaxSegment = 0.35f;     // Don't blend across snap turns
    constexpr float kClearlyBetter = 2e-5f;  // Prefer the newest when the aim is still
    const float want_yaw = kPi - cam_yaw;
    float best = 1e9f;
    AimMatch kind = AimMatch::None;
    auto consider = [&](const AimRecord& r, AimMatch k) {
        const float dy = math::wrap_angle_pi(want_yaw - r.game_yaw) * std::cos(cam_pitch);
        const float err = std::hypot(dy, cam_pitch - r.game_pitch);
        if (err + kClearlyBetter < best) {
            best = err;
            out = r;
            kind = k;
        }
    };
    for (size_t i = 0; i < count; ++i) consider(records[i], i == 0 ? AimMatch::Newest : AimMatch::Older);
    for (size_t i = 0; i + 1 < count; ++i) {
        const AimRecord& a = records[i];
        const AimRecord& b = records[i + 1];
        const float sy = math::wrap_angle_pi(b.game_yaw - a.game_yaw);
        const float sp = b.game_pitch - a.game_pitch;
        const float len2 = sy * sy + sp * sp;
        if (len2 < 1e-10f || len2 > kMaxSegment * kMaxSegment) continue;
        const float t = (math::wrap_angle_pi(want_yaw - a.game_yaw) * sy + (cam_pitch - a.game_pitch) * sp) / len2;
        if (t <= 0.0f || t >= 1.0f) continue;
        consider({a.game_yaw + t * sy, a.game_pitch + t * sp,
                  a.applied_yaw + t * math::wrap_angle_pi(b.applied_yaw - a.applied_yaw),
                  a.applied_pitch + t * (b.applied_pitch - a.applied_pitch)}, AimMatch::Between);
    }
    return best <= kMaxError ? kind : AimMatch::None;
}

bool is_camera_coupled_to_aim(const AimRecord* records,
                              size_t count,
                              float cam_yaw,
                              float cam_pitch,
                              float max_err_rad) {
    if (!records || count == 0 || !std::isfinite(cam_yaw) || !std::isfinite(cam_pitch) || max_err_rad <= 0.0f) {
        return false;
    }
    constexpr float kPi = 3.14159265f;
    constexpr float kMaxSegment = 0.50f;
    const float want_yaw = kPi - cam_yaw;
    const float cos_p = std::cos(cam_pitch);
    float best = 1e9f;
    auto check = [&](float gy, float gp) {
        const float dy = math::wrap_angle_pi(want_yaw - gy) * cos_p;
        const float err = std::hypot(dy, cam_pitch - gp);
        if (err < best) {
            best = err;
        }
    };
    for (size_t i = 0; i < count; ++i) {
        check(records[i].game_yaw, records[i].game_pitch);
    }
    for (size_t i = 0; i + 1 < count; ++i) {
        const AimRecord& a = records[i];
        const AimRecord& b = records[i + 1];
        const float sy = math::wrap_angle_pi(b.game_yaw - a.game_yaw);
        const float sp = b.game_pitch - a.game_pitch;
        const float len2 = sy * sy + sp * sp;
        if (len2 < 1e-10f || len2 > kMaxSegment * kMaxSegment) continue;
        const float t = std::clamp(
            (math::wrap_angle_pi(want_yaw - a.game_yaw) * sy + (cam_pitch - a.game_pitch) * sp) / len2,
            0.0f, 1.0f);
        check(a.game_yaw + t * sy, a.game_pitch + t * sp);
    }
    return best <= max_err_rad;
}

CameraAimScope::CameraAimScope(const float tf[16]) {
    const float yaw = std::atan2(tf[8], tf[10]);
    const float pitch = std::atan2(-tf[9], std::hypot(tf[8], tf[10]));
    std::lock_guard<std::mutex> lock(g_state_mutex);
    const uint64_t now = GetTickCount64();
    const uint64_t age = (now >= g_last_tick_ms) ? (now - g_last_tick_ms) : 0ull;
    if (!g_live_valid || g_history_count == 0 || age > 150ull) return;
    const AimMatch k = match_aim_record(g_history, g_history_count, yaw, pitch, tl_match);
    g_match_counts[static_cast<int>(k)].fetch_add(1, std::memory_order_relaxed);
    tl_have_match = (k != AimMatch::None);
    matched_ = tl_have_match;
    camera_coupled_ = matched_ || is_camera_coupled_to_aim(g_history, g_history_count, yaw, pitch, 0.14f);
}

CameraAimScope::~CameraAimScope() { tl_have_match = false; }

std::string format_aim_sync() {
    char b[96]{};
    std::snprintf(b, sizeof(b), "aim_sync=new:%llu/old:%llu/mid:%llu/none:%llu",
                  static_cast<unsigned long long>(g_match_counts[1].load()),
                  static_cast<unsigned long long>(g_match_counts[2].load()),
                  static_cast<unsigned long long>(g_match_counts[3].load()),
                  static_cast<unsigned long long>(g_match_counts[0].load()));
    return b;
}

void set_max_turn_speed(float deg_per_s) {
    g_max_turn.store(std::clamp(deg_per_s, 30.0f, 360.0f), std::memory_order_relaxed);
}

float cap_turn(float yaw_delta, float dt_s, float max_deg_per_s) {
    if (!std::isfinite(yaw_delta) || !std::isfinite(dt_s) || !std::isfinite(max_deg_per_s) || dt_s <= 0.0f) {
        return yaw_delta;
    }
    const float limit = std::max(0.0f, max_deg_per_s) * 0.0174532925f * dt_s;
    return std::clamp(yaw_delta, -limit, limit);
}

std::string format_turning() {
    char b[64]{};
    std::snprintf(b, sizeof(b), "turn_peak=%.0f capped=%u", g_turn_peak.exchange(0.0f), g_turn_capped.exchange(0));
    return b;
}

void set_horizon_lock(bool enabled) { g_horizon_lock.store(enabled, std::memory_order_relaxed); }

void sanitize_aim_pitch_limits(float raw_min, float raw_max, float& out_min, float& out_max) {
    out_min = -kMaxPitchRad;
    out_max = kMaxPitchRad;
    if (!std::isfinite(raw_min) || !std::isfinite(raw_max)) {
        return;
    }
    if (raw_min >= -1.56f && raw_min <= -0.10f &&
        raw_max >= 0.10f && raw_max <= 1.56f &&
        raw_min < raw_max) {
        out_min = std::clamp(raw_min, -1.50f, -0.10f);
        out_max = std::clamp(raw_max, 0.10f, 1.50f);
    }
}

float next_aim_pitch_clamped(float current,
                             float source,
                             float source_delta,
                             bool delta_valid,
                             float sign,
                             bool locked,
                             float min_pitch_rad,
                             float max_pitch_rad) {
    const float next = locked ? sign * source : current + (delta_valid ? sign * source_delta : 0.0f);
    return std::clamp(next, min_pitch_rad, max_pitch_rad);
}

float next_aim_pitch(float current, float source, float source_delta, bool delta_valid, float sign, bool locked) {
    return next_aim_pitch_clamped(
        current, source, source_delta, delta_valid, sign, locked, -kMaxPitchRad, kMaxPitchRad);
}

const char* aim_mode_name(AimMode m) {
    switch (m) {
        case AimMode::Off: return "off";
        case AimMode::Head: return "head";
        case AimMode::Hand: return "hand";
    }
    return "head";
}

bool install_aim_hook(AimPoseProvider provider) {
    if (g_installed) {
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        g_provider = std::move(provider);
    }

    const uintptr_t target_va = engine::symbols().aim_assist_update_fn;
    if (target_va == 0) {
        log::write("aim_hook: skipped (AimAssist::update AOB not resolved)");
        return false;
    }

    g_aim_target = reinterpret_cast<void*>(target_va);
    const MH_STATUS st_c = MH_CreateHook(g_aim_target, reinterpret_cast<void*>(&detour_aim_assist_update),
                                         reinterpret_cast<void**>(&g_orig_aim_update));
    const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(g_aim_target) : st_c;
    if (st_c != MH_OK || st_e != MH_OK) {
        log::write("aim_hook: MinHook failed at %p (create=%s enable=%s)",
                   g_aim_target, MH_StatusToString(st_c), MH_StatusToString(st_e));
        return false;
    }

    g_installed = true;
    log::write("aim_hook: installed AimAssist::update hook at %p", g_aim_target);
    return true;
}

void remove_aim_hook() {
    if (!g_installed) {
        return;
    }
    if (g_aim_target) {
        MH_DisableHook(g_aim_target);
        MH_RemoveHook(g_aim_target);
    }
    g_installed = false;
}

void set_head_aim_active(bool active) {
    const bool prev = g_active.exchange(active, std::memory_order_relaxed);
    if (active && !prev) {
        g_recenter_pending.store(true, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(g_state_mutex);
        g_has_prev = false;
    } else if (!active) {
        std::lock_guard<std::mutex> lock(g_state_mutex);
        g_has_prev = false;
        g_live_valid = false;
        g_last_aimer = 0;
        g_last_ignored_aimer = 0;
    }
}

void disable_aim_for_process_exit_lockfree() {
    g_process_exiting.store(true, std::memory_order_release);
    g_active.store(false, std::memory_order_release);
    g_last_raw_aim_tick_ms.store(0, std::memory_order_relaxed);
}

bool is_gameplay_aim_active(uint64_t max_age_ms) {
    const uint64_t raw_ms = g_last_raw_aim_tick_ms.load(std::memory_order_relaxed);
    if (raw_ms == 0) {
        return false;
    }
    const uint64_t now = GetTickCount64();
    return now >= raw_ms && (now - raw_ms) <= max_age_ms;
}

void request_aim_recenter() {
    g_recenter_pending.store(true, std::memory_order_relaxed);
}

void add_snap_turn_yaw(float openxr_yaw_delta_rad) {
    if (!std::isfinite(openxr_yaw_delta_rad)) {
        return;
    }
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_pending_snap_yaw = std::clamp(g_pending_snap_yaw + openxr_yaw_delta_rad, -3.14159265f, 3.14159265f);
}

void set_head_aim_signs(float yaw_sign, float pitch_sign) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_yaw_sign = (yaw_sign < 0.0f) ? -1.0f : 1.0f;
    g_pitch_sign = (pitch_sign < 0.0f) ? -1.0f : 1.0f;
}

HeadAimState get_head_aim_state() {
    HeadAimState st{};
    st.active = g_active.load(std::memory_order_relaxed);
    st.hits = g_hits.load(std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(g_state_mutex);
    const uint64_t now = GetTickCount64();
    const uint64_t age = (now >= g_last_tick_ms) ? (now - g_last_tick_ms) : 0ull;
    const uint64_t raw_ms = g_last_raw_aim_tick_ms.load(std::memory_order_relaxed);
    const uint64_t raw_age = (raw_ms != 0 && now >= raw_ms) ? (now - raw_ms) : 1000ull;
    st.live = st.active && g_live_valid && age <= 150ull;
    st.gameplay_active = (raw_ms != 0 && raw_age <= 150ull);
    st.is_hand = g_last_is_hand;
    st.hand_tracked = g_last_hand_tracked;
    st.applied_yaw = g_applied_yaw;
    st.applied_pitch = g_applied_pitch;
    if (tl_have_match) {
        st.applied_yaw = tl_match.applied_yaw;
        st.applied_pitch = tl_match.applied_pitch;
    }
    st.last_game_yaw = g_last_game_yaw;
    st.last_game_pitch = g_last_game_pitch;
    st.yaw_sign = g_yaw_sign;
    st.pitch_sign = g_pitch_sign;
    st.min_pitch_rad = g_last_min_pitch;
    st.max_pitch_rad = g_last_max_pitch;
    st.override_dist_active = g_last_override_dist;
    st.respawn_count = g_respawn_count;
    return st;
}

std::string format_aim_status() {
    const HeadAimState st = get_head_aim_state();
    constexpr float kRadToDeg = 57.2957795f;
    char buf[340]{};
    std::snprintf(buf, sizeof(buf),
                  "head_aim=%d live=%d src=%s tracked=%d hits=%llu respawns=%llu aim=(%.1f,%.1f)deg game=(%.1f,%.1f)deg pitch_lim=(%.0f,%.0f)deg ov_dist=%d signs=(%.0f,%.0f)",
                  st.active ? 1 : 0, st.live ? 1 : 0,
                  st.is_hand ? "hand" : "head",
                  st.hand_tracked ? 1 : 0,
                  static_cast<unsigned long long>(st.hits),
                  static_cast<unsigned long long>(st.respawn_count),
                  st.applied_yaw * kRadToDeg, st.applied_pitch * kRadToDeg,
                  st.last_game_yaw * kRadToDeg, st.last_game_pitch * kRadToDeg,
                  st.min_pitch_rad * kRadToDeg, st.max_pitch_rad * kRadToDeg,
                  st.override_dist_active ? 1 : 0,
                  st.yaw_sign, st.pitch_sign);
    return buf;
}

}  // namespace swbf2vr::hooks
