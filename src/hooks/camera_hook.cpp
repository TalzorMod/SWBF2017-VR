#include "hooks/camera_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"
#include "hooks/aim_hook.hpp"

#include <MinHook.h>
#include <windows.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sstream>
#include <vector>

namespace swbf2vr::hooks {

namespace {

// SWBF2 2017 signature: void RenderView::update(RenderView* rv, const char* debugName, uint32_t mask)
using RenderViewUpdateFn = void (*)(uintptr_t rv, const char* debug_name, uint32_t mask);
// SWBF2 2017 signature: void ModelRenderCache::draw(ModelRenderCache* mrc, DrawContext* ctx)
using ModelRenderCacheDrawFn = void (*)(uintptr_t mrc, uintptr_t draw_ctx);

RenderViewUpdateFn g_orig_rv_update = nullptr;
void* g_rv_target = nullptr;
ModelRenderCacheDrawFn g_orig_mrc_draw = nullptr;
void* g_mrc_draw_target = nullptr;
bool g_installed = false;

std::mutex g_provider_mutex;
CameraPoseProvider g_provider;
std::atomic<bool> g_override_active{false};
std::atomic<uint64_t> g_total_calls{0};
std::atomic<uint64_t> g_main_hits{0};
std::atomic<uint64_t> g_eye0_hits{0};
std::atomic<uint64_t> g_eye1_hits{0};
std::atomic<uint64_t> g_asym_frustum_fixes{0};
std::atomic<bool> g_logged_asym_frustum{false};
std::atomic<uint64_t> g_fp_proj_fixes{0};
std::atomic<uint64_t> g_fp_cache_invalidations{0};
std::atomic<uint64_t> g_fp_mesh_transforms{0};
std::atomic<uint64_t> g_fp_non_weapon_skipped{0};
std::atomic<bool> g_logged_fp_proj_fix{false};
std::atomic<bool> g_logged_mrc_fp_fix{false};
std::atomic<bool> g_logged_mrc_cache_inv{false};
std::atomic<bool> g_logged_mrc_mesh_6dof{false};
std::atomic<bool> g_logged_mrc_non_wpn_skip{false};
std::atomic<const char*> g_cached_fp_debug_name{nullptr};

// Serializes in-place 1P MeshModel mutation across Frostbite's parallel render worker pool
// (0x1410BF751: lock xadd +0x10). >99.5% of world meshes return on is_fp == 0 before locking.
std::mutex g_mrc_1p_draw_mutex;

struct FpMeshDeltaState {
    bool active = false;
    float world_delta[16]{};
    float prev_world_delta[16]{};
    float anchor_base_pos[3]{};
};

std::mutex g_fp_mesh_mutex;
FpMeshDeltaState g_fp_mesh_state{};
std::atomic<bool> g_fp_mesh_active_atomic{false};
std::atomic<uint32_t> g_fp_mesh_restore_countdown{0};

bool is_user_ptr(uintptr_t p) {
    return p >= 0x10000ull && p < 0x000F000000000000ull;
}

void mark_mrc_entries_dirty(uintptr_t mrc) {
    uintptr_t entries_begin = 0;
    uintptr_t entries_end = 0;
    if (!mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &entries_begin, sizeof(entries_begin)) ||
        !mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &entries_end, sizeof(entries_end)) ||
        !is_user_ptr(entries_begin) || entries_end <= entries_begin) {
        return;
    }
    const size_t bytes = static_cast<size_t>(entries_end - entries_begin);
    const size_t count = bytes / engine::offsets::kMrcEntrySize;
    if ((bytes % engine::offsets::kMrcEntrySize) != 0u || count == 0u || count > 32u) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        auto* ef = reinterpret_cast<uint8_t*>(
            entries_begin + i * engine::offsets::kMrcEntrySize + engine::offsets::kMrcEntryFlagsOffset);
        *ef |= engine::offsets::kMrcEntryDirtyTransformFlag;
    }
}

void detour_mrc_draw(uintptr_t mrc, uintptr_t draw_ctx) {
    if (!is_user_ptr(mrc)) {
        g_orig_mrc_draw(mrc, draw_ctx);
        return;
    }

    // Fast path for the 99.5% of world meshes that are not first-person weapon models:
    // ModelRenderCache sits at model+0x2E0, so isFirstPerson is at mrc-0x14 (model+0x2CC).
    const uint8_t is_fp = *reinterpret_cast<const uint8_t*>(
        static_cast<uintptr_t>(static_cast<intptr_t>(mrc) + engine::offsets::kMrcIsFirstPersonOffset));
    if (is_fp == 0u) {
        g_orig_mrc_draw(mrc, draw_ctx);
        return;
    }

    crash::Scope crash_scope(crash::Step::MrcDraw);
    // Lock strictly around 1P models (~1-3 per view) so concurrent render worker threads
    // never double-transform MeshModel or capture a sibling thread's stack temp_origin pointer.
    std::lock_guard<std::mutex> mrc_1p_lock(g_mrc_1p_draw_mutex);
    const bool vr_active = g_override_active.load(std::memory_order_acquire);
    auto* fov_ptr = reinterpret_cast<float*>(
        static_cast<uintptr_t>(static_cast<intptr_t>(mrc) + engine::offsets::kMrcWeaponFovOffset));
    const float orig_fov = *fov_ptr;

    uintptr_t params_begin = 0;
    uintptr_t params_end = 0;
    bool has_entries = false;
    bool has_non_null_fp_proj = false;
    bool has_null_fp_proj = false;
    if (mem::safe_read(mrc + engine::offsets::kMrcParamsBeginOffset, &params_begin, sizeof(params_begin)) &&
        mem::safe_read(mrc + engine::offsets::kMrcParamsEndOffset, &params_end, sizeof(params_end)) &&
        is_user_ptr(params_begin) && params_end > params_begin) {
        const size_t bytes = static_cast<size_t>(params_end - params_begin);
        const size_t count = bytes / engine::offsets::kMrcParamsEntrySize;
        if ((bytes % engine::offsets::kMrcParamsEntrySize) == 0u && count <= 64u) {
            has_entries = (count > 0u);
            for (size_t i = 0; i < count; ++i) {
                uintptr_t fp_proj_cb = 0;
                if (mem::safe_read(params_begin + i * engine::offsets::kMrcParamsEntrySize +
                                       engine::offsets::kMrcParamsFpProjOffset,
                                   &fp_proj_cb, sizeof(fp_proj_cb))) {
                    if (fp_proj_cb != 0u) {
                        has_non_null_fp_proj = true;
                    } else {
                        has_null_fp_proj = true;
                    }
                }
            }
        }
    }

    const MrcFpCacheAction act = decide_mrc_fp_cache_action(
        vr_active, true, orig_fov, has_entries, has_non_null_fp_proj, has_null_fp_proj);

    auto* mrc_flags_ptr = reinterpret_cast<uint8_t*>(mrc + engine::offsets::kMrcFlagsOffset);
    const uint8_t mrc_flags_before = *mrc_flags_ptr;
    if (act.invalidate_cache) {
        // Bit 0x10 tells ModelRenderCache::draw (0x140F57D1A) to safely destroy & rebuild both
        // ViewState (+0x8D0) and fpProjParams (+0x1080) caches on this frame.
        *mrc_flags_ptr |= engine::offsets::kMrcDirtyCacheFlag;
        g_fp_cache_invalidations.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_mrc_cache_inv.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: invalidated cached 1P ModelRenderCache ViewState (vr=%d orig_fov=%.3f non_null=%d null=%d)",
                       vr_active ? 1 : 0, orig_fov,
                       has_non_null_fp_proj ? 1 : 0, has_null_fp_proj ? 1 : 0);
        }
    }

    // Snapshot the world-space 1P weapon mesh delta published by WorldRenderModule::setupViews.
    // Note: SWBF2 (2017) only reads WVD+0x2D10 (firstPersonTransform) in DirectionalShadowModule;
    // the actual 1P blaster + 1P arm geometry is uploaded from MeshModel transforms & skinning bones
    // inside ModelRenderCache::draw (0x140F5BC10 + 0x140F598B0). Transforming them temporarily around
    // g_orig_mrc_draw moves the real rendered 1P weapon in true 3D world space for both eyes & Mono6DOF
    // while leaving game simulation, animation, and bullet origin untouched.
    FpMeshDeltaState fp_mesh{};
    if (vr_active && g_fp_mesh_active_atomic.load(std::memory_order_acquire) &&
        (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
        std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
        fp_mesh = g_fp_mesh_state;
    }

    constexpr size_t kMaxMeshEntries = 32u;
    struct SavedMeshState {
        uintptr_t entry_addr = 0;
        uintptr_t mesh_addr = 0;
        uint32_t mesh_type = 0;
        uint32_t bone_count = 0;
        uint8_t bones_are_local = 0;
        bool saved_transforms = false;
        bool swapped_origin_ptr = false;
        bool swapped_bones_ptr = false;
        float orig_cur_tf[16]{};
        float orig_prev_tf[16]{};
        uintptr_t orig_bone_origin_ptr = 0;
        uintptr_t orig_bones_ptr = 0;
        alignas(16) float temp_origin[4]{};
    };

    std::array<SavedMeshState, kMaxMeshEntries> saved_meshes{};
    size_t saved_mesh_count = 0u;
    bool saved_sphere = false;
    float orig_sphere[4]{};
    float new_sphere[4]{};
    const uintptr_t sphere_addr = static_cast<uintptr_t>(
        static_cast<intptr_t>(mrc) + engine::offsets::kMrcBoundingSphereOffset);

    thread_local std::vector<float> tl_bone_scratch;

    // Frostbite sets isFirstPerson (model+0x2CC) independently of weaponFov (model+0x2C8,
    // 0x140E7CC2D..0x140E7CC5C). Non-weapon 1P meshes such as the player's 1P lower body/legs
    // carry weaponFov == -1.0f; only real 1P weapon/arm viewmodels carry weaponFov >= 0.0002f.
    const bool apply_6dof_mesh = should_apply_1p_weapon_mesh_6dof(fp_mesh.active, is_fp, orig_fov);
    if (fp_mesh.active && !apply_6dof_mesh) {
        g_fp_non_weapon_skipped.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_mrc_non_wpn_skip.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: skipped 6DOF shift on non-weapon 1P mesh (orig_fov=%.3f rad < %.4f; prevents lower-body separation)",
                       orig_fov, engine::offsets::kMrcMinWeaponFovRad);
        }
    }

    if (apply_6dof_mesh) {
        if (mem::safe_read(sphere_addr, orig_sphere, sizeof(orig_sphere)) &&
            std::isfinite(orig_sphere[0]) && std::isfinite(orig_sphere[1]) &&
            std::isfinite(orig_sphere[2]) && std::isfinite(orig_sphere[3])) {
            const float dx = orig_sphere[0] - fp_mesh.anchor_base_pos[0];
            const float dy = orig_sphere[1] - fp_mesh.anchor_base_pos[1];
            const float dz = orig_sphere[2] - fp_mesh.anchor_base_pos[2];
            const float dist_sq = dx * dx + dy * dy + dz * dz;
            uintptr_t entries_begin = 0;
            uintptr_t entries_end = 0;
            if (dist_sq <= 9.0f &&
                mem::safe_read(mrc + engine::offsets::kMrcEntriesBeginOffset, &entries_begin, sizeof(entries_begin)) &&
                mem::safe_read(mrc + engine::offsets::kMrcEntriesEndOffset, &entries_end, sizeof(entries_end)) &&
                is_user_ptr(entries_begin) && entries_end > entries_begin) {
                const size_t bytes = static_cast<size_t>(entries_end - entries_begin);
                const size_t count = bytes / engine::offsets::kMrcEntrySize;
                if ((bytes % engine::offsets::kMrcEntrySize) == 0u && count > 0u && count <= kMaxMeshEntries) {
                    // Pass 1: validate entries & tally world-space skinned bones so tl_bone_scratch never reallocates.
                    size_t total_world_bones = 0u;
                    for (size_t i = 0; i < count; ++i) {
                        const uintptr_t entry_addr = entries_begin + i * engine::offsets::kMrcEntrySize;
                        uintptr_t mesh_addr = 0;
                        if (!mem::safe_read(entry_addr + engine::offsets::kMrcEntryMeshModelOffset,
                                            &mesh_addr, sizeof(mesh_addr)) ||
                            !is_user_ptr(mesh_addr)) {
                            continue;
                        }
                        auto& st = saved_meshes[saved_mesh_count];
                        st = SavedMeshState{};
                        st.entry_addr = entry_addr;
                        st.mesh_addr = mesh_addr;
                        if (!mem::safe_read(mesh_addr + engine::offsets::kMeshModelTypeOffset,
                                            &st.mesh_type, sizeof(st.mesh_type)) ||
                            !mem::safe_read(mesh_addr + engine::offsets::kMeshModelCurTransformOffset,
                                            st.orig_cur_tf, sizeof(st.orig_cur_tf)) ||
                            !mem::safe_read(mesh_addr + engine::offsets::kMeshModelPrevTransformOffset,
                                            st.orig_prev_tf, sizeof(st.orig_prev_tf))) {
                            continue;
                        }
                        st.saved_transforms = true;
                        if (st.mesh_type == 1u) {
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset,
                                           &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBonesAreLocalOffset,
                                           &st.bones_are_local, sizeof(st.bones_are_local));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset,
                                           &st.orig_bones_ptr, sizeof(st.orig_bones_ptr));
                            mem::safe_read(mesh_addr + engine::offsets::kMeshModelBoneCountOffset,
                                           &st.bone_count, sizeof(st.bone_count));
                            if (st.bones_are_local == 0u && is_user_ptr(st.orig_bones_ptr) &&
                                st.bone_count > 0u && st.bone_count <= 512u) {
                                total_world_bones += st.bone_count;
                            }
                        }
                        ++saved_mesh_count;
                    }

                    if (saved_mesh_count > 0u) {
                        if (total_world_bones > 0u) {
                            tl_bone_scratch.resize(total_world_bones * 12u);
                        }
                        size_t bone_cursor = 0u;
                        for (size_t i = 0; i < saved_mesh_count; ++i) {
                            auto& st = saved_meshes[i];
                            float new_cur[16]{};
                            float new_prev[16]{};
                            math::transform_frostbite_linear_transform(st.orig_cur_tf, fp_mesh.world_delta, new_cur);
                            math::transform_frostbite_linear_transform(st.orig_prev_tf, fp_mesh.prev_world_delta, new_prev);
                            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelCurTransformOffset),
                                        new_cur, sizeof(new_cur));
                            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelPrevTransformOffset),
                                        new_prev, sizeof(new_prev));

                            if (st.mesh_type == 1u) {
                                const bool has_origin_ptr = is_user_ptr(st.orig_bone_origin_ptr);
                                if (has_origin_ptr) {
                                    float orig_org[4]{};
                                    if (mem::safe_read(st.orig_bone_origin_ptr, orig_org, sizeof(orig_org)) &&
                                        std::isfinite(orig_org[0]) && std::isfinite(orig_org[1]) && std::isfinite(orig_org[2])) {
                                        math::transform_frostbite_point3(orig_org, fp_mesh.world_delta, st.temp_origin);
                                        st.temp_origin[3] = orig_org[3];
                                        const uintptr_t tmp_ptr = reinterpret_cast<uintptr_t>(st.temp_origin);
                                        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset),
                                                    &tmp_ptr, sizeof(tmp_ptr));
                                        st.swapped_origin_ptr = true;
                                    }
                                }
                                if (st.bones_are_local == 0u && is_user_ptr(st.orig_bones_ptr) &&
                                    st.bone_count > 0u && st.bone_count <= 512u &&
                                    (bone_cursor + st.bone_count) * 12u <= tl_bone_scratch.size()) {
                                    const auto* src_bones = reinterpret_cast<const float*>(st.orig_bones_ptr);
                                    float* dst_bones = tl_bone_scratch.data() + bone_cursor * 12u;
                                    const bool add_trans = !st.swapped_origin_ptr;
                                    for (uint32_t b = 0; b < st.bone_count; ++b) {
                                        math::transform_frostbite_bone_3x4(
                                            src_bones + b * 12u, fp_mesh.world_delta, add_trans, dst_bones + b * 12u);
                                    }
                                    const uintptr_t tmp_bones_ptr = reinterpret_cast<uintptr_t>(dst_bones);
                                    std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset),
                                                &tmp_bones_ptr, sizeof(tmp_bones_ptr));
                                    st.swapped_bones_ptr = true;
                                    bone_cursor += st.bone_count;
                                }
                            }

                            auto* ef = reinterpret_cast<uint8_t*>(st.entry_addr + engine::offsets::kMrcEntryFlagsOffset);
                            *ef |= engine::offsets::kMrcEntryDirtyTransformFlag;
                        }

                        math::transform_frostbite_point3(orig_sphere, fp_mesh.world_delta, new_sphere);
                        new_sphere[3] = std::max(orig_sphere[3], orig_sphere[3] + 0.60f);
                        std::memcpy(reinterpret_cast<void*>(sphere_addr), new_sphere, sizeof(new_sphere));
                        saved_sphere = true;
                        g_fp_mesh_transforms.fetch_add(1, std::memory_order_relaxed);
                        g_fp_mesh_restore_countdown.store(8u, std::memory_order_relaxed);

                        if (!g_logged_mrc_mesh_6dof.exchange(true, std::memory_order_relaxed)) {
                            const auto& s0 = saved_meshes[0];
                            if (saved_mesh_count >= 2u) {
                                const auto& s1 = saved_meshes[1];
                                log::write("camera_hook: 1P mesh 6DOF active: entries=%zu e0(type=%u bones=%u local=%u orgPtr=%d) e1(type=%u bones=%u local=%u orgPtr=%d) sphere=(%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                                           saved_mesh_count,
                                           s0.mesh_type, s0.bone_count, static_cast<unsigned>(s0.bones_are_local), s0.swapped_origin_ptr ? 1 : 0,
                                           s1.mesh_type, s1.bone_count, static_cast<unsigned>(s1.bones_are_local), s1.swapped_origin_ptr ? 1 : 0,
                                           orig_sphere[0], orig_sphere[1], orig_sphere[2],
                                           new_sphere[0], new_sphere[1], new_sphere[2]);
                            } else {
                                log::write("camera_hook: 1P mesh 6DOF active: entries=%zu type0=%u bones0=%u local0=%u orgPtr0=%d sphere=(%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
                                           saved_mesh_count, s0.mesh_type, s0.bone_count,
                                           static_cast<unsigned>(s0.bones_are_local),
                                           s0.swapped_origin_ptr ? 1 : 0,
                                           orig_sphere[0], orig_sphere[1], orig_sphere[2],
                                           new_sphere[0], new_sphere[1], new_sphere[2]);
                            }
                        }
                    }
                }
            }
        }
    } else if (!fp_mesh.active &&
               orig_fov >= engine::offsets::kMrcMinWeaponFovRad &&
               (mrc_flags_before & engine::offsets::kMrcRebuildEntriesFlag) == 0u) {
        uint32_t rem = g_fp_mesh_restore_countdown.load(std::memory_order_relaxed);
        if (rem > 0u && g_fp_mesh_restore_countdown.compare_exchange_weak(rem, rem - 1u, std::memory_order_relaxed)) {
            mark_mrc_entries_dirty(mrc);
        }
    }

    if (act.suppress_weapon_fov) {
        // Temporarily zero weaponFov (<0.0002f at 0x140F5C84E) so rebuildViewState skips creating
        // the single-eye shared fpProjParams override CB. Both Root0 (Left Eye, ox=+0.2679) and
        // Root1 (Right Eye, ox=-0.2679) then render 1P weapons with each eye's own ViewConstants.
        *fov_ptr = 0.0f;
    }

    g_orig_mrc_draw(mrc, draw_ctx);

    if (act.suppress_weapon_fov) {
        *fov_ptr = orig_fov;
        g_fp_proj_fixes.fetch_add(1, std::memory_order_relaxed);
        if (!g_logged_mrc_fp_fix.exchange(true, std::memory_order_relaxed)) {
            log::write("camera_hook: 1P weapon per-eye stereo projection active via ModelRenderCache::draw (skipped shared single-eye fpProjParams, orig_fov=%.3f rad)",
                       orig_fov);
        }
    }

    // Restore original MeshModel CPU state & bounding sphere immediately after draw so game
    // simulation, next-frame animation, and Theater exit see untouched Frostbite memory.
    if (saved_sphere) {
        std::memcpy(reinterpret_cast<void*>(sphere_addr), orig_sphere, sizeof(orig_sphere));
    }
    for (size_t i = 0; i < saved_mesh_count; ++i) {
        const auto& st = saved_meshes[i];
        if (!st.saved_transforms) {
            continue;
        }
        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelCurTransformOffset),
                    st.orig_cur_tf, sizeof(st.orig_cur_tf));
        std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelPrevTransformOffset),
                    st.orig_prev_tf, sizeof(st.orig_prev_tf));
        if (st.swapped_origin_ptr) {
            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneOriginPtrOffset),
                        &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
            // Also ensure MeshModelEntry::cachedOriginPtr (+0x40) never retains a stack pointer.
            uintptr_t cached_ptr = 0;
            const uintptr_t tmp_ptr = reinterpret_cast<uintptr_t>(st.temp_origin);
            if (mem::safe_read(st.entry_addr + engine::offsets::kMrcEntryCachedOriginPtrOffset,
                               &cached_ptr, sizeof(cached_ptr)) &&
                cached_ptr == tmp_ptr) {
                std::memcpy(reinterpret_cast<void*>(st.entry_addr + engine::offsets::kMrcEntryCachedOriginPtrOffset),
                            &st.orig_bone_origin_ptr, sizeof(st.orig_bone_origin_ptr));
            }
        }
        if (st.swapped_bones_ptr) {
            std::memcpy(reinterpret_cast<void*>(st.mesh_addr + engine::offsets::kMeshModelBoneMatricesOffset),
                        &st.orig_bones_ptr, sizeof(st.orig_bones_ptr));
        }
    }
}

std::mutex g_trace_mutex;
std::array<uintptr_t, 16> g_recent_rvs{};
size_t g_recent_count = 0;
int g_last_eye = 0;
float g_last_pos[3]{};
float g_last_sx = 0.0f;
float g_last_sy = 0.0f;
float g_last_ox = 0.0f;
float g_last_oy = 0.0f;

struct CameraPatchEntry {
    float base_game_tf[16]{};
    float patched_out[16]{};
    xr::HeadAimTracking aim{};
    uint64_t timestamp_ms = 0;
    bool valid = false;
};

constexpr size_t kPatchRingSize = 16;

std::mutex g_patch_mutex;
bool g_has_patched = false;
uintptr_t g_last_patched_rv = 0;
float g_base_game_transform[16]{};       // Raw unpatched game camera (for aim_hook switching)
float g_stabilized_base_transform[16]{}; // Comfort-stabilized base camera (for VR eyes & repeats)
float g_last_patched_out[16]{};
std::array<CameraPatchEntry, kPatchRingSize> g_patch_ring{};
size_t g_patch_ring_head = 0;
size_t g_patch_ring_count = 0;
math::VrCameraComfortStabilizer g_comfort_stabilizer{};
uint64_t g_last_comfort_tick_ms = 0;
bool g_prev_comfort_active = false;
std::atomic<bool> g_comfort_active_flag{false};
std::atomic<bool> g_comfort_aim_lock_active{false};
std::atomic<float> g_comfort_aim_lock_yaw{0.0f};
std::atomic<float> g_comfort_aim_lock_pitch{0.0f};
std::atomic<float> g_comfort_vignette{0.0f};
std::atomic<uint64_t> g_death_stabilize_events{0};
std::atomic<uint64_t> g_match_hits{0};
std::atomic<uint64_t> g_match_aged_hits{0};
std::atomic<uint64_t> g_match_misses{0};

void push_patch_ring_locked(const float raw_base_tf[16],
                            const float stabilized_base_tf[16],
                            const float patched_tf[16],
                            const xr::HeadAimTracking& aim,
                            uint64_t now_ms,
                            bool update_latest_in_place) {
    const bool can_update_in_place =
        update_latest_in_place && g_patch_ring_count > 0 &&
        engine::transforms_nearly_equal(patched_tf, g_patch_ring[g_patch_ring_head].patched_out, 1e-5f);
    if (can_update_in_place) {
        auto& entry = g_patch_ring[g_patch_ring_head];
        std::memcpy(entry.base_game_tf, stabilized_base_tf, sizeof(entry.base_game_tf));
        std::memcpy(entry.patched_out, patched_tf, sizeof(entry.patched_out));
        entry.aim = aim;
        entry.timestamp_ms = now_ms;
        entry.valid = true;
    } else {
        if (g_patch_ring_count > 0) {
            g_patch_ring_head = (g_patch_ring_head + 1u) % kPatchRingSize;
        } else {
            g_patch_ring_head = 0;
        }
        auto& entry = g_patch_ring[g_patch_ring_head];
        std::memcpy(entry.base_game_tf, stabilized_base_tf, sizeof(entry.base_game_tf));
        std::memcpy(entry.patched_out, patched_tf, sizeof(entry.patched_out));
        entry.aim = aim;
        entry.timestamp_ms = now_ms;
        entry.valid = true;
        if (g_patch_ring_count < kPatchRingSize) {
            ++g_patch_ring_count;
        }
    }
    std::memcpy(g_base_game_transform, raw_base_tf, sizeof(g_base_game_transform));
    std::memcpy(g_stabilized_base_transform, stabilized_base_tf, sizeof(g_stabilized_base_transform));
    std::memcpy(g_last_patched_out, patched_tf, sizeof(g_last_patched_out));
    g_has_patched = true;
}

void record_rv(uintptr_t rv) {
    std::lock_guard<std::mutex> lock(g_trace_mutex);
    for (size_t i = 0; i < g_recent_count; ++i) {
        if (g_recent_rvs[i] == rv) return;
    }
    if (g_recent_count < g_recent_rvs.size()) {
        g_recent_rvs[g_recent_count++] = rv;
    }
}

void invoke_rv_update_with_asym_frustum(uintptr_t rv, const char* debug_name, uint32_t mask) {
    if (rv == 0) {
        return;
    }
    RenderViewUpdateFn orig_fn = g_orig_rv_update
        ? g_orig_rv_update
        : reinterpret_cast<RenderViewUpdateFn>(engine::symbols().render_view_update_fn);
    if (!orig_fn) {
        return;
    }

    uint32_t dirty = 0;
    uint32_t proj_mode = 1;
    uint8_t inf_far = 0;
    uint8_t custom_proj = 0;
    float near_p = 0.0f;
    float far_p = 0.0f;
    float vp_off[2]{};

    const bool apply_asym_fix =
        ((mask & 0x8u) != 0) &&
        mem::safe_read(rv + engine::offsets::kRvDirtyFlags, &dirty, sizeof(dirty)) &&
        ((dirty & 0x8u) != 0) &&
        mem::safe_read(rv + engine::offsets::kRvProjectionMode, &proj_mode, sizeof(proj_mode)) &&
        (proj_mode == 0) &&
        mem::safe_read(rv + engine::offsets::kRvInfiniteFarPlane, &inf_far, sizeof(inf_far)) &&
        (inf_far != 0) &&
        mem::safe_read(rv + engine::offsets::kRvUseCustomProj, &custom_proj, sizeof(custom_proj)) &&
        mem::safe_read(rv + engine::offsets::kRvNearPlane, &near_p, sizeof(near_p)) &&
        mem::safe_read(rv + engine::offsets::kRvFarPlane, &far_p, sizeof(far_p)) &&
        std::isfinite(near_p) && std::isfinite(far_p) && near_p > 0.0f && far_p > near_p * 2.0f &&
        mem::safe_read(rv + engine::offsets::kRvViewportOffset, vp_off, sizeof(vp_off)) &&
        (std::fabs(vp_off[0]) > 1e-5f || std::fabs(vp_off[1]) > 1e-5f);

    if (!apply_asym_fix) {
        orig_fn(rv, debug_name, mask);
        return;
    }

    // Run projection/viewProj/fovScale updates with the real infinite-far state first and ensure
    // dirty bit 0x1 is cleared so the finite asymmetric frustum pass doesn't overwrite proj matrices.
    const uint32_t pre_mask = (mask & ~0x8u) | (dirty & 0x1u);
    if (pre_mask != 0) {
        orig_fn(rv, debug_name, pre_mask);
    }

    const uint8_t zero = 0u;
    const uint8_t one = 1u;
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvInfiniteFarPlane), &zero, sizeof(zero));
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvUseCustomProj), &one, sizeof(one));
    orig_fn(rv, debug_name, 0x8u);
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvInfiniteFarPlane), &inf_far, sizeof(inf_far));
    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvUseCustomProj), &custom_proj, sizeof(custom_proj));

    g_asym_frustum_fixes.fetch_add(1, std::memory_order_relaxed);
    if (!g_logged_asym_frustum.exchange(true, std::memory_order_relaxed)) {
        log::write("camera_hook: asymmetric frustum fix active (inf_far=%u cust_proj=%u near=%.3f far=%.1f off=(%.4f,%.4f))",
                   static_cast<unsigned>(inf_far), static_cast<unsigned>(custom_proj),
                   near_p, far_p, vp_off[0], vp_off[1]);
    }
}

void detour_rv_update(uintptr_t rv, const char* debug_name, uint32_t mask) {
    g_total_calls.fetch_add(1, std::memory_order_relaxed);
    record_rv(rv);

    if (!g_override_active.load(std::memory_order_relaxed) || rv == 0) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    const uintptr_t main_rv = engine::get_render_view_fast();
    if (main_rv == 0 || rv != main_rv) {
        // ModelRenderCache::rebuildViewState copies WVD[eye]->mainView (which already holds our
        // exact VR eye projectionMatrix at +0x330), overwrites fovY with the weapon asset's narrow
        // flat-screen FOV (~45-55 deg), and calls RenderView::update(&fpView, "...isFirstPerson)", 1).
        // Rebuilding the projection at ~50 deg doubles binocular IPD disparity on close 1P weapons,
        // producing un-fuseable double weapons in StereoSBS. Preserve WVD[eye]->mainView's projection.
        if (mask == 1u && debug_name != nullptr) {
            const char* cached = g_cached_fp_debug_name.load(std::memory_order_acquire);
            bool is_fp_rebuild = (cached != nullptr && debug_name == cached);
            if (!is_fp_rebuild) {
                const uintptr_t name_va = reinterpret_cast<uintptr_t>(debug_name);
                if (name_va >= 0x10000ull && name_va < 0x000F000000000000ull &&
                    should_skip_first_person_fov_rebuild(debug_name, mask)) {
                    g_cached_fp_debug_name.store(debug_name, std::memory_order_release);
                    is_fp_rebuild = true;
                }
            }
            if (is_fp_rebuild) {
                float existing_proj[16]{};
                if (mem::safe_read(rv + engine::offsets::kRvProjectionMatrix, existing_proj, sizeof(existing_proj)) &&
                    is_valid_projection_matrix4x4(existing_proj)) {
                    uint32_t dirty = 0;
                    if (mem::safe_read(rv + engine::offsets::kRvDirtyFlags, &dirty, sizeof(dirty))) {
                        const uint32_t cleared = dirty & ~mask;
                        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvDirtyFlags),
                                    &cleared, sizeof(cleared));
                    }
                    g_fp_proj_fixes.fetch_add(1, std::memory_order_relaxed);
                    if (!g_logged_fp_proj_fix.exchange(true, std::memory_order_relaxed)) {
                        float skipped_fov = 0.0f;
                        mem::safe_read(rv + engine::offsets::kRvFovY, &skipped_fov, sizeof(skipped_fov));
                        log::write("camera_hook: 1P weapon stereo projection fix active (kept VR eye proj sx=%.3f sy=%.3f ox=%.4f, skipped flat 1P fov=%.3f rad)",
                                   existing_proj[0], existing_proj[5], existing_proj[8], skipped_fov);
                    }
                    return;
                }
            }
        }
        invoke_rv_update_with_asym_frustum(rv, debug_name, mask);
        return;
    }

    crash::Scope crash_scope(crash::Step::RvUpdateMain);
    float cur_tf[16]{};
    if (!mem::safe_read(rv + engine::offsets::kRvTransform, cur_tf, sizeof(cur_tf))) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    float game_transform[16]{};
    float stabilized_transform[16]{};
    bool is_repeat = false;
    {
        std::lock_guard<std::mutex> lock(g_patch_mutex);
        is_repeat = (g_has_patched && g_last_patched_rv == rv &&
                     engine::transforms_nearly_equal(cur_tf, g_last_patched_out, 1e-5f));
        if (is_repeat) {
            std::memcpy(game_transform, g_base_game_transform, sizeof(game_transform));
            std::memcpy(stabilized_transform, g_stabilized_base_transform, sizeof(stabilized_transform));
        } else {
            std::memcpy(game_transform, cur_tf, sizeof(game_transform));
            std::memcpy(stabilized_transform, cur_tf, sizeof(stabilized_transform));
        }
    }

    if (!engine::is_orthonormal_transform4x4(game_transform)) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    xr::EyeRenderTargetPose eye{};
    xr::HeadAimTracking aim_at_patch{};
    float world_scale = 1.0f;
    int eye_idx = 0;
    bool have_pose = false;
    bool aim_matched = false;
    bool aim_coupled = false;
    CameraPoseProvider provider_copy;
    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        provider_copy = g_provider;
    }
    if (provider_copy) {
        CameraAimScope aim_scope(game_transform);
        aim_matched = aim_scope.matched();
        aim_coupled = aim_scope.camera_coupled();
        have_pose = provider_copy(!is_repeat, eye_idx, eye, world_scale, aim_at_patch);
    }
    if (!have_pose || !eye.valid) {
        g_orig_rv_update(rv, debug_name, mask);
        return;
    }

    const uint64_t now_ms = GetTickCount64();
    if (!is_repeat) {
        bool log_engage = false;
        bool log_release = false;
        const char* dbg_why = "none";
        float dbg_roll = 0.0f;
        float dbg_up_y = 1.0f;
        float dbg_raw_y = 0.0f;
        float dbg_stab_y = 0.0f;
        {
            std::lock_guard<std::mutex> lock(g_patch_mutex);
            const float dt_s = (g_last_comfort_tick_ms > 0 && now_ms > g_last_comfort_tick_ms)
                ? std::clamp(static_cast<float>(now_ms - g_last_comfort_tick_ms) * 0.001f, 0.001f, 0.10f)
                : 0.0111f;
            g_last_comfort_tick_ms = now_ms;
            const math::CameraComfortOutput c_out = g_comfort_stabilizer.update(
                game_transform, dt_s, aim_at_patch.live, aim_coupled, stabilized_transform);
            g_comfort_active_flag.store(c_out.active, std::memory_order_relaxed);
            g_comfort_vignette.store(c_out.vignette_strength, std::memory_order_relaxed);
            if (c_out.locked) {
                if (!g_comfort_aim_lock_active.load(std::memory_order_relaxed)) {
                    g_comfort_aim_lock_yaw.store(aim_at_patch.applied_yaw, std::memory_order_relaxed);
                    g_comfort_aim_lock_pitch.store(
                        c_out.hard_cut ? 0.0f : aim_at_patch.applied_pitch, std::memory_order_relaxed);
                    g_comfort_aim_lock_active.store(true, std::memory_order_release);
                } else if (c_out.hard_cut) {
                    g_comfort_aim_lock_pitch.store(0.0f, std::memory_order_relaxed);
                }
            } else {
                g_comfort_aim_lock_active.store(false, std::memory_order_release);
            }
            if (c_out.active && !g_prev_comfort_active) {
                g_death_stabilize_events.fetch_add(1, std::memory_order_relaxed);
                log_engage = true;
                dbg_why = c_out.trigger_reason ? c_out.trigger_reason : "none";
                dbg_roll = game_transform[1];
                dbg_up_y = game_transform[5];
                dbg_raw_y = game_transform[13];
                dbg_stab_y = stabilized_transform[13];
            } else if (!c_out.active && g_prev_comfort_active) {
                log_release = true;
            }
            g_prev_comfort_active = c_out.active;
        }
        if (log_engage) {
            log::write("camera_hook: VR death/ragdoll comfort stabilization ENGAGED (why=%s roll=%.3f upY=%.3f rawY=%.2f->holdY=%.2f aim_live=%d coupled=%d match=%d)",
                       dbg_why, dbg_roll, dbg_up_y, dbg_raw_y, dbg_stab_y,
                       aim_at_patch.live ? 1 : 0, aim_coupled ? 1 : 0, aim_matched ? 1 : 0);
        } else if (log_release) {
            log::write("camera_hook: VR death/ragdoll comfort stabilization released (normal camera resumed)");
        }
    }

    const uint64_t hit_count = g_main_hits.fetch_add(1, std::memory_order_relaxed) + 1;
    if (eye_idx == 0) {
        g_eye0_hits.fetch_add(1, std::memory_order_relaxed);
    } else {
        g_eye1_hits.fetch_add(1, std::memory_order_relaxed);
    }

    float patched[16]{};
    math::compose_vr_camera_transform(stabilized_transform, eye.rel_pos, eye.rel_orient, world_scale, patched);
    {
        std::lock_guard<std::mutex> lock(g_patch_mutex);
        g_last_patched_rv = rv;
        push_patch_ring_locked(game_transform, stabilized_transform, patched, aim_at_patch, now_ms, is_repeat);
    }

    std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvTransform), patched, sizeof(patched));

    uint32_t proj_mode = 1;
    if (mem::safe_read(rv + engine::offsets::kRvProjectionMode, &proj_mode, sizeof(proj_mode)) &&
        proj_mode == 0) {
        const math::FrostbiteProjParams pp = math::compute_frostbite_proj_params(
            eye.fov.left, eye.fov.right, eye.fov.up, eye.fov.down);
        const float vp_off[2] = {pp.off_x, pp.off_y};
        const float vp_scale[2] = {1.0f, 1.0f};
        const float subpixel_zero[2] = {0.0f, 0.0f};
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvViewportOffset), vp_off, sizeof(vp_off));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvViewportScale), vp_scale, sizeof(vp_scale));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvSubpixelOffset), subpixel_zero, sizeof(subpixel_zero));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvFovY), &pp.fov_y_rad, sizeof(pp.fov_y_rad));
        std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvAspect), &pp.aspect, sizeof(pp.aspect));
        float cur_near = 0.0f;
        uint8_t rev_z = 0u;
        if (mem::safe_read(rv + engine::offsets::kRvNearPlane, &cur_near, sizeof(cur_near)) &&
            mem::safe_read(rv + engine::offsets::kRvReversedZ, &rev_z, sizeof(rev_z)) &&
            rev_z != 0u && std::isfinite(cur_near) && cur_near > 0.040f && cur_near <= 0.25f) {
            const float tight_near = 0.040f;
            std::memcpy(reinterpret_cast<void*>(rv + engine::offsets::kRvNearPlane),
                        &tight_near, sizeof(tight_near));
        }
    }

    auto* dirty_flags = reinterpret_cast<uint32_t*>(rv + engine::offsets::kRvDirtyFlags);
    *dirty_flags |= 0xFu;

    invoke_rv_update_with_asym_frustum(rv, debug_name, mask | 0xFu);

    math::Mat4 actual_proj{};
    const bool have_proj = mem::safe_read(
        rv + engine::offsets::kRvProjectionMatrix, actual_proj.m.data(), sizeof(actual_proj.m));

    if (hit_count > 0) {
        std::lock_guard<std::mutex> lock(g_trace_mutex);
        g_last_eye = eye_idx;
        g_last_pos[0] = patched[12];
        g_last_pos[1] = patched[13];
        g_last_pos[2] = patched[14];
        if (have_proj) {
            g_last_sx = actual_proj.m[0];
            g_last_sy = actual_proj.m[5];
            g_last_ox = actual_proj.m[8];
            g_last_oy = actual_proj.m[9];
        }
    }
}

}  // namespace

bool install_camera_hook(CameraPoseProvider provider) {
    if (g_installed) {
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(g_provider_mutex);
        g_provider = std::move(provider);
    }

    const uintptr_t target_va = engine::symbols().render_view_update_fn;
    if (target_va == 0) {
        log::write("camera_hook: skipped (RenderView::update AOB not resolved)");
        return false;
    }

    g_rv_target = reinterpret_cast<void*>(target_va);
    if (MH_CreateHook(g_rv_target, reinterpret_cast<void*>(&detour_rv_update),
                      reinterpret_cast<void**>(&g_orig_rv_update)) != MH_OK ||
        MH_EnableHook(g_rv_target) != MH_OK) {
        log::write("camera_hook: MinHook failed at %p", g_rv_target);
        return false;
    }

    g_installed = true;
    log::write("camera_hook: installed RenderView::update hook at %p", g_rv_target);

    const uintptr_t mrc_va = engine::symbols().model_render_cache_draw_fn;
    if (mrc_va != 0) {
        void* mrc_tgt = reinterpret_cast<void*>(mrc_va);
        if (MH_CreateHook(mrc_tgt, reinterpret_cast<void*>(&detour_mrc_draw),
                          reinterpret_cast<void**>(&g_orig_mrc_draw)) == MH_OK &&
            MH_EnableHook(mrc_tgt) == MH_OK) {
            g_mrc_draw_target = mrc_tgt;
            log::write("camera_hook: installed ModelRenderCache::draw hook at %p (per-eye 1P stereo fix)",
                       g_mrc_draw_target);
        } else {
            log::write("camera_hook: ModelRenderCache::draw MinHook failed at %p (using RenderView fallback)",
                       mrc_tgt);
        }
    } else {
        log::write("camera_hook: ModelRenderCache::draw AOB not resolved (using RenderView fallback)");
    }
    return true;
}

void remove_camera_hook() {
    if (!g_installed) return;
    if (g_mrc_draw_target) {
        MH_DisableHook(g_mrc_draw_target);
        MH_RemoveHook(g_mrc_draw_target);
        g_mrc_draw_target = nullptr;
    }
    if (g_rv_target) {
        MH_DisableHook(g_rv_target);
        MH_RemoveHook(g_rv_target);
        g_rv_target = nullptr;
    }
    g_installed = false;
}

void set_camera_override_active(bool active) {
    g_override_active.store(active, std::memory_order_relaxed);
    if (!active) {
        reset_camera_patch_history();
    }
}

void disable_camera_for_process_exit_lockfree() {
    g_override_active.store(false, std::memory_order_release);
    g_fp_mesh_active_atomic.store(false, std::memory_order_release);
    g_fp_mesh_restore_countdown.store(0u, std::memory_order_relaxed);
}

void call_original_rv_update(uintptr_t rv, uint32_t mask, const char* debug_name) {
    invoke_rv_update_with_asym_frustum(rv, debug_name ? debug_name : "SWBF2VR", mask);
}

void record_camera_patch(const float base_tf[16],
                         const float patched_tf[16],
                         const xr::HeadAimTracking& aim,
                         uint64_t now_ms) {
    if (!base_tf || !patched_tf) return;
    const uint64_t ts = (now_ms != 0) ? now_ms : GetTickCount64();
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    push_patch_ring_locked(base_tf, base_tf, patched_tf, aim, ts, false);
}

void reset_camera_patch_history() {
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    g_has_patched = false;
    g_last_patched_rv = 0;
    g_patch_ring_head = 0;
    g_patch_ring_count = 0;
    g_comfort_stabilizer.reset();
    g_last_comfort_tick_ms = 0;
    g_prev_comfort_active = false;
    g_comfort_active_flag.store(false, std::memory_order_relaxed);
    g_comfort_aim_lock_active.store(false, std::memory_order_release);
    g_comfort_vignette.store(0.0f, std::memory_order_relaxed);
    for (auto& e : g_patch_ring) {
        e = CameraPatchEntry{};
    }
    g_match_hits.store(0, std::memory_order_relaxed);
    g_match_aged_hits.store(0, std::memory_order_relaxed);
    g_match_misses.store(0, std::memory_order_relaxed);
}

void notify_camera_respawn() {
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    g_comfort_stabilizer.notify_respawn();
    g_prev_comfort_active = false;
    g_comfort_active_flag.store(false, std::memory_order_relaxed);
    g_comfort_aim_lock_active.store(false, std::memory_order_release);
    g_comfort_vignette.store(0.0f, std::memory_order_relaxed);
}

bool is_death_camera_stabilized() {
    return g_comfort_active_flag.load(std::memory_order_relaxed);
}

bool get_camera_comfort_aim_lock(float& out_yaw, float& out_pitch) {
    if (!g_comfort_aim_lock_active.load(std::memory_order_acquire)) {
        return false;
    }
    out_yaw = g_comfort_aim_lock_yaw.load(std::memory_order_relaxed);
    out_pitch = g_comfort_aim_lock_pitch.load(std::memory_order_relaxed);
    return true;
}

float get_camera_comfort_vignette() {
    return g_comfort_vignette.load(std::memory_order_relaxed);
}

uint64_t get_death_stabilize_count() {
    return g_death_stabilize_events.load(std::memory_order_relaxed);
}

bool get_base_game_transform(float out_tf[16]) {
    if (!out_tf) return false;
    std::lock_guard<std::mutex> lock(g_patch_mutex);
    if (!g_has_patched) return false;
    std::memcpy(out_tf, g_base_game_transform, sizeof(g_base_game_transform));
    return true;
}

bool match_camera_patch(const float cur_tf[16],
                        CameraPatchMatch& out_match,
                        uint64_t now_ms) {
    if (!cur_tf) return false;
    const uint64_t now = (now_ms != 0) ? now_ms : GetTickCount64();

    std::lock_guard<std::mutex> lock(g_patch_mutex);
    if (g_patch_ring_count == 0) {
        g_match_misses.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    bool found = false;
    size_t best_slot = 0;
    uint32_t best_age = 0;
    float best_diff = 1e9f;

    for (size_t age = 0; age < g_patch_ring_count; ++age) {
        const size_t slot = (g_patch_ring_head + kPatchRingSize - age) % kPatchRingSize;
        const auto& entry = g_patch_ring[slot];
        if (!entry.valid || now < entry.timestamp_ms || (now - entry.timestamp_ms) > 500ull) {
            continue;
        }
        static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
        float max_diff = 0.0f;
        bool valid_cmp = true;
        for (int idx : kActiveIdx) {
            if (!std::isfinite(cur_tf[idx]) || !std::isfinite(entry.patched_out[idx])) {
                valid_cmp = false;
                break;
            }
            const float d = std::fabs(cur_tf[idx] - entry.patched_out[idx]);
            if (d > max_diff) {
                max_diff = d;
            }
        }
        if (!valid_cmp) {
            continue;
        }
        if (max_diff == 0.0f) {
            found = true;
            best_slot = slot;
            best_age = static_cast<uint32_t>(age);
            best_diff = 0.0f;
            break;
        }
        if (max_diff < best_diff) {
            found = true;
            best_slot = slot;
            best_age = static_cast<uint32_t>(age);
            best_diff = max_diff;
        }
    }

    if (!found || best_diff > 1e-2f) {
        g_match_misses.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    const auto& winner = g_patch_ring[best_slot];
    std::memcpy(out_match.base_transform, winner.base_game_tf, sizeof(out_match.base_transform));
    out_match.aim = winner.aim;
    out_match.age = best_age;
    g_match_hits.fetch_add(1, std::memory_order_relaxed);
    if (best_age > 0) {
        g_match_aged_hits.fetch_add(1, std::memory_order_relaxed);
    }
    return true;
}

bool get_base_game_transform_if_matching(const float cur_tf[16], float out_tf[16]) {
    if (!cur_tf || !out_tf) return false;
    CameraPatchMatch m{};
    if (!match_camera_patch(cur_tf, m)) {
        return false;
    }
    std::memcpy(out_tf, m.base_transform, sizeof(m.base_transform));
    return true;
}

CameraMatchStats get_camera_match_stats() {
    CameraMatchStats s{};
    s.hits = g_match_hits.load(std::memory_order_relaxed);
    s.aged_hits = g_match_aged_hits.load(std::memory_order_relaxed);
    s.misses = g_match_misses.load(std::memory_order_relaxed);
    return s;
}

uint64_t get_camera_hook_hits() {
    return g_main_hits.load(std::memory_order_relaxed);
}

uint64_t get_fp_proj_fix_count() {
    return g_fp_proj_fixes.load(std::memory_order_relaxed);
}

uint64_t get_fp_cache_invalidations() {
    return g_fp_cache_invalidations.load(std::memory_order_relaxed);
}

uint64_t get_fp_mesh_transform_count() {
    return g_fp_mesh_transforms.load(std::memory_order_relaxed);
}

uint64_t get_fp_non_weapon_skipped_count() {
    return g_fp_non_weapon_skipped.load(std::memory_order_relaxed);
}

bool should_apply_1p_weapon_mesh_6dof(bool fp_mesh_active, uint8_t is_first_person, float orig_weapon_fov) {
    return fp_mesh_active &&
           is_first_person != 0u &&
           std::isfinite(orig_weapon_fov) &&
           orig_weapon_fov >= engine::offsets::kMrcMinWeaponFovRad;
}

void set_fp_weapon_mesh_delta(const float world_delta[16],
                              const float prev_world_delta[16],
                              const float anchor_base_pos[3]) {
    if (!world_delta || !anchor_base_pos) {
        clear_fp_weapon_mesh_delta();
        return;
    }
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    std::memcpy(g_fp_mesh_state.world_delta, world_delta, sizeof(g_fp_mesh_state.world_delta));
    if (prev_world_delta) {
        std::memcpy(g_fp_mesh_state.prev_world_delta, prev_world_delta, sizeof(g_fp_mesh_state.prev_world_delta));
    } else {
        std::memcpy(g_fp_mesh_state.prev_world_delta, world_delta, sizeof(g_fp_mesh_state.prev_world_delta));
    }
    std::memcpy(g_fp_mesh_state.anchor_base_pos, anchor_base_pos, sizeof(g_fp_mesh_state.anchor_base_pos));
    g_fp_mesh_state.active = true;
    g_fp_mesh_active_atomic.store(true, std::memory_order_release);
}

void clear_fp_weapon_mesh_delta() {
    g_fp_mesh_active_atomic.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> lock(g_fp_mesh_mutex);
    g_fp_mesh_state.active = false;
}

MrcFpCacheAction decide_mrc_fp_cache_action(bool vr_active,
                                            bool is_first_person,
                                            float weapon_fov,
                                            bool has_entries,
                                            bool has_non_null_fp_proj,
                                            bool has_null_fp_proj) {
    MrcFpCacheAction out{};
    if (!is_first_person) {
        return out;
    }
    const bool has_custom_fov = std::isfinite(weapon_fov) && (weapon_fov >= engine::offsets::kMrcMinWeaponFovRad);
    if (vr_active) {
        out.suppress_weapon_fov = has_custom_fov;
        // Invalidate any stale Theater-mode 55-deg or single-eye cached fpProjParams CB so
        // rebuildViewState immediately rebuilds with pair.second == nullptr (per-eye ViewConstants).
        out.invalidate_cache = has_non_null_fp_proj;
    } else {
        // Upon returning to Theater mode, invalidate once if the model still holds a VR-mode
        // null fpProjParams cache entry so flat-screen 1P weapon FOV is cleanly restored.
        out.suppress_weapon_fov = false;
        out.invalidate_cache = has_custom_fov && has_entries && has_null_fp_proj && !has_non_null_fp_proj;
    }
    return out;
}

bool should_skip_first_person_fov_rebuild(const char* debug_name, uint32_t mask) {
    if (mask != 1u || debug_name == nullptr) {
        return false;
    }
    return std::strstr(debug_name, "isFirstPerson") != nullptr;
}

bool is_valid_projection_matrix4x4(const float proj[16]) {
    if (!proj) {
        return false;
    }
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(proj[i])) {
            return false;
        }
    }
    // Perspective projection has non-zero X/Y scale at [0]/[5] and non-zero perspective divide at [11] (-1 or +1).
    return std::fabs(proj[0]) > 1e-4f && std::fabs(proj[5]) > 1e-4f && std::fabs(proj[11]) > 0.5f;
}

std::string format_rv_trace() {
    std::lock_guard<std::mutex> lock(g_trace_mutex);
    const uint64_t hits = g_main_hits.load(std::memory_order_relaxed);
    std::ostringstream o;
    o << "rv_calls=" << g_total_calls.load(std::memory_order_relaxed)
      << " main_hits=" << hits
      << " eye0=" << g_eye0_hits.load(std::memory_order_relaxed)
      << " eye1=" << g_eye1_hits.load(std::memory_order_relaxed)
      << " asym_frust=" << g_asym_frustum_fixes.load(std::memory_order_relaxed)
      << " fp_proj=" << g_fp_proj_fixes.load(std::memory_order_relaxed)
      << " fp_inv=" << g_fp_cache_invalidations.load(std::memory_order_relaxed)
      << " fp_non_wpn_skip=" << g_fp_non_weapon_skipped.load(std::memory_order_relaxed)
      << " override=" << (g_override_active.load(std::memory_order_relaxed) ? 1 : 0)
      << " main_rv=0x" << std::hex << engine::get_render_view_fast()
      << " seen(" << std::dec << g_recent_count << ")=[";
    for (size_t i = 0; i < g_recent_count; ++i) {
        if (i > 0) o << ",";
        o << "0x" << std::hex << g_recent_rvs[i];
    }
    o << "]" << std::dec;
    if (hits > 0) {
        char buf[160]{};
        std::snprintf(buf, sizeof(buf),
                      " last=(eye=%d pos=%.2f,%.2f,%.2f sx=%.3f sy=%.3f ox=%.3f oy=%.3f)",
                      g_last_eye, g_last_pos[0], g_last_pos[1], g_last_pos[2],
                      g_last_sx, g_last_sy, g_last_ox, g_last_oy);
        o << buf;
    }
    return o.str();
}

}  // namespace swbf2vr::hooks
