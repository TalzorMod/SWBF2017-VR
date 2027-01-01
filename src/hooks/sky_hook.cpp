#include "hooks/sky_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/math.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"

#include <MinHook.h>
#include <atomic>
#include <cstdio>
#include <cstring>

namespace swbf2vr::hooks {

namespace {

// SWBF2 2017 signatures (verified statically):
//   BuildSkyQuad: 4 args (frustum, a2, rv, out_verts)
//   PhysicalSky::AerialPersp: 8 args (self, ctx, a3, a4, a5, a6, float a7, frustum)
//   ScreenQuadEyeVec: 2 args (screen_renderer, frustum) — draws 3-vertex fullscreen triangle!
//   RenderContext::setComputeShader: 3 args (ctx, shader_hash, variant) [vtable 0x143115C08 + 0x348]
//   RenderContext::drawImmediateQuad: 2 args (ctx, draw_desc) [vtable 0x143115C08 + 0x1D0]
using BuildSkyQuadFn = void (*)(uintptr_t frustum, uintptr_t a2, uintptr_t rv, float* out_verts);
using AerialPerspFn = void (*)(uintptr_t self,
                               uintptr_t ctx,
                               uintptr_t a3,
                               uintptr_t a4,
                               uintptr_t a5,
                               uintptr_t a6,
                               float a7,
                               uintptr_t frustum);
using ScreenQuadEyeVecFn = void (*)(uintptr_t screen_renderer, uintptr_t frustum);
using SetComputeShaderFn = void (*)(uintptr_t ctx, uint32_t shader_hash, uint32_t variant);
using DrawImmediateQuadFn = void (*)(uintptr_t ctx, uintptr_t draw_desc);

BuildSkyQuadFn g_orig_build_sky_quad = nullptr;
AerialPerspFn g_orig_aerial_persp = nullptr;
ScreenQuadEyeVecFn g_orig_screen_quad_eye_vec = nullptr;
SetComputeShaderFn g_orig_set_compute_shader = nullptr;
DrawImmediateQuadFn g_orig_draw_immediate_quad = nullptr;

void* g_sky_quad_target = nullptr;
void* g_aerial_target = nullptr;
void* g_eyevec_target = nullptr;
void* g_cs_target = nullptr;
void* g_draw_quad_target = nullptr;

bool g_sky_quad_installed = false;
bool g_aerial_installed = false;
bool g_eyevec_installed = false;
bool g_cs_hook_installed = false;
bool g_draw_quad_hook_installed = false;

std::atomic<bool> g_active{false};

std::atomic<uint64_t> g_sky_quad_calls{0};
std::atomic<uint64_t> g_sky_quad_fixes{0};
std::atomic<uint64_t> g_aerial_calls{0};
std::atomic<uint64_t> g_aerial_fixes{0};
std::atomic<uint64_t> g_eyevec_calls{0};
std::atomic<uint64_t> g_eyevec_fixes{0};

std::atomic<bool> g_logged_sky_quad{false};
std::atomic<bool> g_logged_aerial{false};
std::atomic<bool> g_logged_eyevec{false};

struct AerialFixScope {
    uintptr_t self = 0;
    uintptr_t ctx = 0;
    uintptr_t frustum = 0;
    bool active = false;
};

struct EyeVecScope {
    uintptr_t ctx = 0;
    uintptr_t frustum = 0;
    bool active = false;
};

thread_local AerialFixScope tl_aerial_ctx{};
thread_local EyeVecScope tl_eyevec_ctx{};

template <typename T>
struct ScopeActiveReset {
    T& scope;
    ~ScopeActiveReset() { scope.active = false; }
};

void write_vec3(void* dst, const math::Vec3& v) {
    const float xyz[3] = {v.x, v.y, v.z};
    std::memcpy(dst, xyz, sizeof(xyz));
}

bool read_asymmetric_projective_rays(uintptr_t frustum,
                                     math::Vec3& out_bl,
                                     math::Vec3& out_br,
                                     math::Vec3& out_tr,
                                     math::Vec3& out_tl,
                                     float& out_ratio) {
    if (frustum == 0) {
        return false;
    }
    float corners[32]{};
    if (!mem::safe_read(frustum + engine::offsets::kFrustumCornersOffset, corners, sizeof(corners))) {
        return false;
    }
    if (!math::compute_projective_frustum_corner_rays(
            corners, out_bl, out_br, out_tr, out_tl, &out_ratio)) {
        return false;
    }
    return out_ratio > 1.001f;
}

bool install_startup_hook(uintptr_t addr,
                          void* detour_fn,
                          void*& out_target,
                          void** out_orig,
                          bool& out_installed,
                          const char* label) {
    if (addr == 0) {
        log::write("sky_hook: skipped %s (AOB not resolved)", label);
        return false;
    }
    void* target = reinterpret_cast<void*>(addr);
    const MH_STATUS st_c = MH_CreateHook(target, detour_fn, out_orig);
    const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(target) : st_c;
    if (st_c != MH_OK || st_e != MH_OK) {
        log::write("sky_hook: MinHook failed for %s at %p (create=%s enable=%s)",
                   label, target, MH_StatusToString(st_c), MH_StatusToString(st_e));
        return false;
    }

    out_target = target;
    out_installed = true;
    log::write("sky_hook: installed %s hook at %p (static startup)", label, target);
    return true;
}

void remove_one_hook(void*& target, bool& installed) {
    if (!installed || !target) {
        return;
    }
    MH_DisableHook(target);
    MH_RemoveHook(target);
    target = nullptr;
    installed = false;
}

void detour_build_sky_quad(uintptr_t frustum, uintptr_t a2, uintptr_t rv, float* out_verts) {
    crash::Scope crash_scope(crash::Step::SkyQuad);
    g_orig_build_sky_quad(frustum, a2, rv, out_verts);
    g_sky_quad_calls.fetch_add(1, std::memory_order_relaxed);

    if (!g_active.load(std::memory_order_relaxed) || frustum == 0 || out_verts == nullptr) {
        return;
    }

    math::Vec3 bl{}, br{}, tr{}, tl{};
    float ratio = 1.0f;
    if (!read_asymmetric_projective_rays(frustum, bl, br, tr, tl, ratio)) {
        return;
    }

    // 6-float vertex stride [x, y, z, rx, ry, rz] for vertices BL, BR, TR, TL, BL, TR.
    write_vec3(out_verts + 0 * 6 + 3, bl);
    write_vec3(out_verts + 1 * 6 + 3, br);
    write_vec3(out_verts + 2 * 6 + 3, tr);
    write_vec3(out_verts + 3 * 6 + 3, tl);
    write_vec3(out_verts + 4 * 6 + 3, bl);
    write_vec3(out_verts + 5 * 6 + 3, tr);

    g_sky_quad_fixes.fetch_add(1, std::memory_order_relaxed);
    if (!g_logged_sky_quad.exchange(true, std::memory_order_relaxed)) {
        log::write("sky_hook: projective SkyQuad active (ratio=%.3f)", ratio);
    }
}

void detour_set_compute_shader(uintptr_t ctx, uint32_t shader_hash, uint32_t variant) {
    if (tl_aerial_ctx.active &&
        tl_aerial_ctx.ctx == ctx &&
        shader_hash == engine::offsets::kAerialPerspShaderHash) {
        crash::Scope crash_scope(crash::Step::SetComputeShader);
        tl_aerial_ctx.active = false;
        const uintptr_t self = tl_aerial_ctx.self;
        math::Vec3 bl{}, br{}, tr{}, tl{};
        float ratio = 1.0f;
        if (self != 0 && read_asymmetric_projective_rays(tl_aerial_ctx.frustum, bl, br, tr, tl, ratio)) {
            // Write 12 bytes per vec4 to preserve packed .w scalars at +0x0C.
            write_vec3(reinterpret_cast<void*>(self + engine::offsets::kPhysSkyCbRayTL), tl);
            write_vec3(reinterpret_cast<void*>(self + engine::offsets::kPhysSkyCbRayTR), tr);
            write_vec3(reinterpret_cast<void*>(self + engine::offsets::kPhysSkyCbRayBL), bl);
            write_vec3(reinterpret_cast<void*>(self + engine::offsets::kPhysSkyCbRayBR), br);

            g_aerial_fixes.fetch_add(1, std::memory_order_relaxed);
            if (!g_logged_aerial.exchange(true, std::memory_order_relaxed)) {
                log::write("sky_hook: projective AerialPerspectiveCS active (ratio=%.3f)", ratio);
            }
        }
    }
    g_orig_set_compute_shader(ctx, shader_hash, variant);
}

void detour_aerial_persp(uintptr_t self,
                         uintptr_t ctx,
                         uintptr_t a3,
                         uintptr_t a4,
                         uintptr_t a5,
                         uintptr_t a6,
                         float a7,
                         uintptr_t frustum) {
    crash::Scope crash_scope(crash::Step::AerialPersp);
    g_aerial_calls.fetch_add(1, std::memory_order_relaxed);

    ScopeActiveReset<AerialFixScope> guard{tl_aerial_ctx};
    if (g_cs_hook_installed && g_active.load(std::memory_order_relaxed) &&
        self != 0 && ctx != 0 && frustum != 0) {
        tl_aerial_ctx = {self, ctx, frustum, true};
    }
    g_orig_aerial_persp(self, ctx, a3, a4, a5, a6, a7, frustum);
}

void detour_draw_immediate_quad(uintptr_t ctx, uintptr_t draw_desc) {
    const uintptr_t expected_name = engine::symbols().screen_quad_name_addr;
    if (tl_eyevec_ctx.active && tl_eyevec_ctx.ctx == ctx && draw_desc != 0 && expected_name != 0) {
        uintptr_t name_ptr = 0;
        uint32_t prim_type = 0;
        uint32_t vcount = 0;
        uintptr_t vdata = 0;
        if (mem::safe_read(draw_desc + 0x00, &name_ptr, sizeof(name_ptr)) &&
            mem::safe_read(draw_desc + 0x10, &prim_type, sizeof(prim_type)) &&
            mem::safe_read(draw_desc + 0x18, &vcount, sizeof(vcount)) &&
            mem::safe_read(draw_desc + 0x20, &vdata, sizeof(vdata)) &&
            name_ptr == expected_name &&
            prim_type == 3u &&
            vdata != 0) {
            crash::Scope crash_scope(crash::Step::DrawQuad);
            tl_eyevec_ctx.active = false;
            math::Vec3 bl{}, br{}, tr{}, tl{};
            float ratio = 1.0f;
            if (read_asymmetric_projective_rays(tl_eyevec_ctx.frustum, bl, br, tr, tl, ratio)) {
                if (vcount == 3u) {
                    // SWBF2 2017 fullscreen triangle (32-byte stride, ray at +0x10):
                    //   v0 = TL, v1 = 2*TR - TL, v2 = 2*BL - TL
                    const math::Vec3 v1_ray{2.0f * tr.x - tl.x, 2.0f * tr.y - tl.y, 2.0f * tr.z - tl.z};
                    const math::Vec3 v2_ray{2.0f * bl.x - tl.x, 2.0f * bl.y - tl.y, 2.0f * bl.z - tl.z};
                    write_vec3(reinterpret_cast<void*>(vdata + 0 * 0x20 + 0x10), tl);
                    write_vec3(reinterpret_cast<void*>(vdata + 1 * 0x20 + 0x10), v1_ray);
                    write_vec3(reinterpret_cast<void*>(vdata + 2 * 0x20 + 0x10), v2_ray);
                } else if (vcount == 6u) {
                    write_vec3(reinterpret_cast<void*>(vdata + 0 * 0x20 + 0x10), tl);
                    write_vec3(reinterpret_cast<void*>(vdata + 1 * 0x20 + 0x10), tr);
                    write_vec3(reinterpret_cast<void*>(vdata + 2 * 0x20 + 0x10), br);
                    write_vec3(reinterpret_cast<void*>(vdata + 3 * 0x20 + 0x10), bl);
                    write_vec3(reinterpret_cast<void*>(vdata + 4 * 0x20 + 0x10), tl);
                    write_vec3(reinterpret_cast<void*>(vdata + 5 * 0x20 + 0x10), br);
                }

                g_eyevec_fixes.fetch_add(1, std::memory_order_relaxed);
                if (!g_logged_eyevec.exchange(true, std::memory_order_relaxed)) {
                    log::write("sky_hook: projective ScreenQuadEyeVec active (vcount=%u ratio=%.3f)", vcount, ratio);
                }
            }
        }
    }
    g_orig_draw_immediate_quad(ctx, draw_desc);
}

void detour_screen_quad_eye_vec(uintptr_t screen_renderer, uintptr_t frustum) {
    crash::Scope crash_scope(crash::Step::EyeVec);
    g_eyevec_calls.fetch_add(1, std::memory_order_relaxed);

    ScopeActiveReset<EyeVecScope> guard{tl_eyevec_ctx};
    if (g_draw_quad_hook_installed && g_active.load(std::memory_order_relaxed) &&
        screen_renderer != 0 && frustum != 0) {
        uintptr_t ctx = 0;
        if (mem::safe_read(screen_renderer + 0x30, &ctx, sizeof(ctx)) && ctx != 0) {
            tl_eyevec_ctx = {ctx, frustum, true};
        }
    }
    g_orig_screen_quad_eye_vec(screen_renderer, frustum);
}

}  // namespace

bool install_sky_hook() {
    const auto& sym = engine::symbols();
    if (!sym.resolved || sym.module_base == 0) {
        log::write("sky_hook: skipped (Frostbite symbols not resolved)");
        return false;
    }

    // Install ALL sky + concrete RenderContext hooks strictly at startup (ZERO runtime
    // MH_EnableHook/Freeze calls, preventing WASAPI audio-thread suspension on PhysicalSky maps).
    if (!g_sky_quad_installed) {
        install_startup_hook(
            sym.build_sky_quad_fn,
            reinterpret_cast<void*>(&detour_build_sky_quad),
            g_sky_quad_target,
            reinterpret_cast<void**>(&g_orig_build_sky_quad),
            g_sky_quad_installed,
            "BuildSkyQuad");
    }

    if (!g_cs_hook_installed) {
        install_startup_hook(
            sym.render_ctx_set_compute_shader_fn,
            reinterpret_cast<void*>(&detour_set_compute_shader),
            g_cs_target,
            reinterpret_cast<void**>(&g_orig_set_compute_shader),
            g_cs_hook_installed,
            "RenderContext::setComputeShader");
    }

    if (!g_aerial_installed && g_cs_hook_installed) {
        install_startup_hook(
            sym.aerial_persp_fn,
            reinterpret_cast<void*>(&detour_aerial_persp),
            g_aerial_target,
            reinterpret_cast<void**>(&g_orig_aerial_persp),
            g_aerial_installed,
            "PhysicalSky::AerialPersp");
    }

    if (!g_draw_quad_hook_installed) {
        install_startup_hook(
            sym.render_ctx_draw_immediate_quad_fn,
            reinterpret_cast<void*>(&detour_draw_immediate_quad),
            g_draw_quad_target,
            reinterpret_cast<void**>(&g_orig_draw_immediate_quad),
            g_draw_quad_hook_installed,
            "RenderContext::drawImmediateQuad");
    }

    if (!g_eyevec_installed && g_draw_quad_hook_installed) {
        install_startup_hook(
            sym.screen_quad_eyevec_fn,
            reinterpret_cast<void*>(&detour_screen_quad_eye_vec),
            g_eyevec_target,
            reinterpret_cast<void**>(&g_orig_screen_quad_eye_vec),
            g_eyevec_installed,
            "ScreenQuadEyeVec");
    }

    return g_sky_quad_installed || g_aerial_installed || g_eyevec_installed;
}

void remove_sky_hook() {
    g_active.store(false, std::memory_order_relaxed);
    remove_one_hook(g_sky_quad_target, g_sky_quad_installed);
    remove_one_hook(g_aerial_target, g_aerial_installed);
    remove_one_hook(g_eyevec_target, g_eyevec_installed);
    remove_one_hook(g_cs_target, g_cs_hook_installed);
    remove_one_hook(g_draw_quad_target, g_draw_quad_hook_installed);
}

void set_sky_projective_fix_active(bool active) {
    g_active.store(active, std::memory_order_relaxed);
}

std::string format_sky_status() {
    char buf[192]{};
    std::snprintf(buf, sizeof(buf),
                  "sky_quad=%llu/%llu aerial_cs=%llu/%llu eyevec=%llu/%llu static_cs=%d static_dq=%d",
                  static_cast<unsigned long long>(g_sky_quad_fixes.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_sky_quad_calls.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_aerial_fixes.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_aerial_calls.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_eyevec_fixes.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_eyevec_calls.load(std::memory_order_relaxed)),
                  g_cs_hook_installed ? 1 : 0,
                  g_draw_quad_hook_installed ? 1 : 0);
    return buf;
}

}  // namespace swbf2vr::hooks
