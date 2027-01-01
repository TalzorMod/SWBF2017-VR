#include "hooks/present_hook.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/mem.hpp"
#include "engine/frostbite.hpp"
#include "hooks/xinput_hook.hpp"

#include <MinHook.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace swbf2vr::hooks {

namespace {

using PresentFn = HRESULT(WINAPI*)(IDXGISwapChain*, UINT, UINT);
using ResizeBuffersFn = HRESULT(WINAPI*)(IDXGISwapChain*, UINT, UINT, UINT, DXGI_FORMAT, UINT);

PresentFn g_orig_present = nullptr;
ResizeBuffersFn g_orig_resize = nullptr;
void* g_present_target = nullptr;
void* g_resize_target = nullptr;

PresentCallback g_on_present;
PresentCallback g_on_post_present;
ResizeCallback g_on_resize;
std::mutex g_cb_mutex;
std::atomic<uint64_t> g_present_count{0};
std::atomic<bool> g_dx12_runtime_detected{false};
std::atomic<bool> g_force_no_vsync{false};
std::atomic<float> g_dxgi_present_ms{0.0f};
std::atomic<bool> g_block_console_keys{false};
std::atomic<bool> g_block_menu_keys{false};
std::atomic<uint64_t> g_blocked_input_msgs{0};
std::mutex g_wndproc_install_mutex;  // Serializes install/restore ONLY; NEVER locked by game_wnd_proc!
std::atomic<HWND> g_game_hwnd{nullptr};
std::atomic<HWND> g_subclassed_hwnd{nullptr};
std::atomic<WNDPROC> g_orig_wndproc{nullptr};
std::atomic<bool> g_orig_wnd_unicode{true};
std::atomic<WindowClosingCallback> g_on_window_closing{nullptr};
std::atomic<bool> g_window_closing_fired{false};
bool g_installed = false;

// --- Frostbite DX11 Stale-Shader-Wrapper Pinning & Guard ---------------------
// Frostbite's cached Dx11StateTransitionBlock builder (0x14165E240) emits double-deref
// shader-bind commands (cmd_PSSetShader 0x14165D140, cmd_VSSetShader 0x14165D100,
// cmd_HSSetShader 0x14165CD30, cmd_DSSetShader 0x14165C9F0) storing &wrapper->m_d3dShader
// while AddRef'ing only the underlying ID3D11*Shader* COM object in block->m_heldRefs[].
// When Frostbite unloads loading-screen/level shaders or exits, freed wrapper slots hold
// pool freelist pointers or garbage (e.g. 0x27FE79AED1BB9542 / 0xB26C093BF7A73D2B) even
// though the COM shader in block->m_heldRefs[] is still alive.
//
// Primary root-cause fix: hook emit_state_block (0x141659FC0) on Pass 2 while the newly
// allocated Dx11StateTransitionBlock is 100% thread-private (before cache publication),
// verify that *slot is in Pass 1's COM ref list (which build_transition_block AddRefs into
// block->m_heldRefs[]), and pin the direct ID3D11*Shader* COM pointer onto the command node
// with a direct single-deref handler.
//
// Fallback guard: for any pre-hook or async-null shader command, detour_cmd_*_set_shader
// validates the pointer and NEVER binds nullptr on corruption (binding nullptr twice crashes
// NVIDIA nvwgf2umx.dll+0x5B5616 at [NULL+0x188], and binding VS=nullptr before DrawIndexed
// triggers nvlddmkm Event ID 153 / DXGI_ERROR_DEVICE_HUNG).
using Dx11CmdShaderFn = void (*)(uintptr_t cmd, ID3D11DeviceContext* ctx);
using Dx11EmitStateBlockFn = uintptr_t (*)(uintptr_t ctx_desc, uintptr_t out_hash, uintptr_t out_refs_vec);
using Dx11CompileAndPinFn = void (*)(const Dx11CompilePinEntryRaw* entries, uintptr_t table_ptrs, uintptr_t out_pin_vec);
using ClientEnterStateFn = void (*)(uintptr_t client, uint32_t new_state, uint32_t old_state);

void* g_cmd_ps_target = nullptr;
void* g_cmd_vs_target = nullptr;
void* g_cmd_hs_target = nullptr;
void* g_cmd_ds_target = nullptr;
void* g_emit_state_block_target = nullptr;
void* g_compile_and_pin_target = nullptr;
void* g_client_enter_state_target = nullptr;
Dx11CmdShaderFn g_orig_cmd_ps = nullptr;
Dx11CmdShaderFn g_orig_cmd_vs = nullptr;
Dx11CmdShaderFn g_orig_cmd_hs = nullptr;
Dx11CmdShaderFn g_orig_cmd_ds = nullptr;
Dx11EmitStateBlockFn g_orig_emit_state_block = nullptr;
Dx11CompileAndPinFn g_orig_compile_and_pin = nullptr;
ClientEnterStateFn g_orig_client_enter_state = nullptr;
bool g_shader_guards_installed = false;
bool g_client_state_hook_installed = false;

std::atomic<uintptr_t> g_d3d11_base{0};
std::atomic<uintptr_t> g_d3d11_end{0};
std::atomic<uintptr_t> g_game_base{0};
std::atomic<uintptr_t> g_game_end{0};
std::atomic<uintptr_t> g_cmd_ps_va{0};
std::atomic<uintptr_t> g_cmd_vs_va{0};
std::atomic<uintptr_t> g_cmd_hs_va{0};
std::atomic<uintptr_t> g_cmd_ds_va{0};
std::atomic<uintptr_t> g_pass1_alloc_va{0};
std::atomic<uintptr_t> g_pass2_alloc_va{0};
std::atomic<uintptr_t> g_cached_ps_vtbl{0};
std::atomic<uintptr_t> g_cached_vs_vtbl{0};
std::atomic<uintptr_t> g_cached_hs_vtbl{0};
std::atomic<uintptr_t> g_cached_ds_vtbl{0};
std::atomic<uintptr_t> g_cached_il_vtbl{0};
std::atomic<uintptr_t> g_cached_bs_vtbl{0};
std::atomic<uintptr_t> g_cached_dss_vtbl{0};
std::atomic<uint64_t> g_pinned_direct_shaders{0};
std::atomic<uint64_t> g_guarded_invalid_shaders{0};
std::atomic<uint32_t> g_guarded_shader_logs{0};

bool is_canonical_user_code_ptr(uintptr_t ptr) {
    return ptr >= 0x10000ull && ptr < 0x00007FFFFFFF0000ull;
}

bool validate_com_object_safe(uintptr_t com_ptr,
                              uintptr_t cached_vtbl,
                              const Dx11EmitStateBlockSanitizeConfig& cfg,
                              uintptr_t& out_vtbl) {
    out_vtbl = 0;
    if (com_ptr == 0u) {
        return true;  // NULL COM pointer is explicitly null-checked in EmitStateSlot (test rcx, rcx; je)
    }
    if (!is_canonical_aligned_user_ptr(com_ptr)) {
        return false;
    }
    uintptr_t vtbl = 0;
    if (!mem::safe_read(com_ptr, &vtbl, sizeof(vtbl))) {
        return false;
    }
    out_vtbl = vtbl;
    if (cached_vtbl != 0u && vtbl == cached_vtbl) {
        return true;
    }
    if (!is_canonical_aligned_user_ptr(vtbl)) {
        return false;
    }
    if (cfg.d3d11_base != 0u && vtbl >= cfg.d3d11_base && vtbl < cfg.d3d11_end) {
        uintptr_t methods[2]{};
        return mem::safe_read(vtbl + 0x08u, methods, sizeof(methods)) &&
               is_canonical_user_code_ptr(methods[0]) &&
               is_canonical_user_code_ptr(methods[1]);
    }
    if (cfg.game_base != 0u && vtbl >= cfg.game_base && vtbl < cfg.game_end) {
        return false;
    }
    bool in_any_mod = false;
    if (!cfg.skip_module_query) {
        HMODULE owner = nullptr;
        in_any_mod = (GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCWSTR>(vtbl), &owner) != FALSE) && (owner != nullptr);
    }
    if (!is_valid_d3d11_shader_vtable_candidate(
            vtbl, cached_vtbl, cfg.d3d11_base, cfg.d3d11_end, cfg.game_base, cfg.game_end, in_any_mod)) {
        return false;
    }
    uintptr_t methods[2]{};
    if (!mem::safe_read(vtbl + 0x08u, methods, sizeof(methods)) ||
        !is_canonical_user_code_ptr(methods[0]) ||
        !is_canonical_user_code_ptr(methods[1])) {
        return false;
    }
    if (!cfg.skip_module_query) {
        HMODULE m0 = nullptr;
        HMODULE m1 = nullptr;
        if (GetModuleHandleExW(
                GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                reinterpret_cast<LPCWSTR>(methods[0]), &m0) == FALSE || m0 == nullptr ||
            GetModuleHandleExW(
                GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                reinterpret_cast<LPCWSTR>(methods[1]), &m1) == FALSE || m1 == nullptr) {
            return false;
        }
    }
    return true;
}

constexpr size_t kMaxTrackedPass1Refs = 256u;
struct Pass1RefSnapshot {
    uintptr_t ctx_desc = 0;
    size_t count = 0;
    uintptr_t refs[kMaxTrackedPass1Refs]{};
};
thread_local Pass1RefSnapshot tl_pass1_refs{};

void direct_cmd_ps_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx) {
        return;
    }
    auto* ps = reinterpret_cast<ID3D11PixelShader*>(*reinterpret_cast<const uintptr_t*>(cmd + 0x10));
    ctx->PSSetShader(ps, nullptr, 0);
}

void direct_cmd_vs_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx) {
        return;
    }
    auto* vs = reinterpret_cast<ID3D11VertexShader*>(*reinterpret_cast<const uintptr_t*>(cmd + 0x20));
    ctx->VSSetShader(vs, nullptr, 0);
}

void direct_cmd_hs_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx) {
        return;
    }
    auto* hs = reinterpret_cast<ID3D11HullShader*>(*reinterpret_cast<const uintptr_t*>(cmd + 0x10));
    ctx->HSSetShader(hs, nullptr, 0);
}

void direct_cmd_ds_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx) {
        return;
    }
    auto* ds = reinterpret_cast<ID3D11DomainShader*>(*reinterpret_cast<const uintptr_t*>(cmd + 0x10));
    ctx->DSSetShader(ds, nullptr, 0);
}

uintptr_t detour_emit_state_block(uintptr_t ctx_desc, uintptr_t out_hash, uintptr_t out_refs_vec) {
    const uintptr_t p1_fn = g_pass1_alloc_va.load(std::memory_order_relaxed);
    const uintptr_t p2_fn = g_pass2_alloc_va.load(std::memory_order_relaxed);

    bool is_pass1 = false;
    bool is_pass2 = false;
    uintptr_t block_cmd_begin = 0;
    uintptr_t block_cmd_end = 0;

    if ((p1_fn != 0 || p2_fn != 0) && is_canonical_aligned_user_ptr(ctx_desc)) {
        uintptr_t cmd_stream = 0;
        if (mem::safe_read(ctx_desc + 0x20, &cmd_stream, sizeof(cmd_stream)) &&
            is_canonical_aligned_user_ptr(cmd_stream)) {
            uintptr_t alloc = 0;
            if (mem::safe_read(cmd_stream + 0x00, &alloc, sizeof(alloc)) &&
                is_canonical_aligned_user_ptr(alloc)) {
                uintptr_t alloc_fn = 0;
                if (mem::safe_read(alloc + 0x00, &alloc_fn, sizeof(alloc_fn))) {
                    if (p1_fn != 0 && alloc_fn == p1_fn) {
                        is_pass1 = true;
                    } else if (p2_fn != 0 && alloc_fn == p2_fn) {
                        uintptr_t alloc_state = 0;
                        if (mem::safe_read(alloc + 0x08, &alloc_state, sizeof(alloc_state)) &&
                            is_canonical_aligned_user_ptr(alloc_state)) {
                            uintptr_t bounds[2]{};
                            if (mem::safe_read(alloc_state + 0x00, bounds, sizeof(bounds)) &&
                                is_canonical_aligned_user_ptr(bounds[0]) &&
                                bounds[1] > bounds[0] &&
                                (bounds[1] - bounds[0]) <= 0x100000ull) {
                                block_cmd_begin = bounds[0];
                                block_cmd_end = bounds[1];
                                is_pass2 = true;
                            }
                        }
                    }
                }
            }
        }
    }

    // Pre-call sanitization: during level unload (e.g. post-victory return to main menu),
    // Frostbite's streaming thread can free Dx11*Shader* wrappers back into its 0x60-byte
    // slab pool while the DX11 render thread misses the transition cache and enters
    // EmitStateBlock Pass 1/Pass 2. Nulling any corrupted stack-local new_slots[0..5] entry
    // makes EmitStateBlock skip that dead slot cleanly instead of calling AddRef() on a
    // freelist pointer (fault at game+0x1663FC1).
    {
        Dx11EmitStateBlockSanitizeConfig scfg{};
        scfg.d3d11_base = g_d3d11_base.load(std::memory_order_relaxed);
        scfg.d3d11_end = g_d3d11_end.load(std::memory_order_relaxed);
        scfg.game_base = g_game_base.load(std::memory_order_relaxed);
        scfg.game_end = g_game_end.load(std::memory_order_relaxed);
        scfg.cached_vtbls[0] = g_cached_ds_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[1] = g_cached_hs_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[2] = g_cached_ps_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[3] = g_cached_vs_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[4] = g_cached_il_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[5] = g_cached_bs_vtbl.load(std::memory_order_relaxed);
        scfg.cached_vtbls[6] = g_cached_dss_vtbl.load(std::memory_order_relaxed);

        uintptr_t discovered_vtbls[7]{};
        Dx11SanitizedSlotReport report{};
        const size_t sanitized = sanitize_emit_state_block_desc(ctx_desc, scfg, &report, discovered_vtbls);

        auto store_if_empty = [](std::atomic<uintptr_t>& dst, uintptr_t val) {
            if (val != 0u && dst.load(std::memory_order_relaxed) == 0u) {
                dst.store(val, std::memory_order_relaxed);
            }
        };
        store_if_empty(g_cached_ds_vtbl, discovered_vtbls[0]);
        store_if_empty(g_cached_hs_vtbl, discovered_vtbls[1]);
        store_if_empty(g_cached_ps_vtbl, discovered_vtbls[2]);
        store_if_empty(g_cached_vs_vtbl, discovered_vtbls[3]);
        store_if_empty(g_cached_il_vtbl, discovered_vtbls[4]);
        store_if_empty(g_cached_bs_vtbl, discovered_vtbls[5]);
        store_if_empty(g_cached_dss_vtbl, discovered_vtbls[6]);

        if (sanitized > 0u) {
            const uint64_t total = g_guarded_invalid_shaders.fetch_add(sanitized, std::memory_order_relaxed) + sanitized;
            if (g_guarded_shader_logs.fetch_add(1, std::memory_order_relaxed) < 8u) {
                static constexpr const char* kSlotNames[] = {"DS", "HS", "PS", "VS/IL", "Blend", "DepthStencil"};
                const char* sname = (report.slot_index < 6u) ? kSlotNames[report.slot_index] : "?";
                log::write("dx11_guard: sanitized %zu corrupt EmitStateBlock slot(s) [pass=%d slot=%u(%s) wrap=0x%llX com=0x%llX vtbl=0x%llX total=%llu]",
                           sanitized,
                           is_pass1 ? 1 : (is_pass2 ? 2 : 0),
                           report.slot_index,
                           sname,
                           static_cast<unsigned long long>(report.wrapper_ptr),
                           static_cast<unsigned long long>(report.com_ptr),
                           static_cast<unsigned long long>(report.vtbl_ptr),
                           static_cast<unsigned long long>(total));
            }
        }
    }

    const uintptr_t head = g_orig_emit_state_block(ctx_desc, out_hash, out_refs_vec);

    if (is_pass1) {
        tl_pass1_refs.ctx_desc = ctx_desc;
        tl_pass1_refs.count = 0;
        if (is_canonical_aligned_user_ptr(out_refs_vec)) {
            const uintptr_t vec_begin = *reinterpret_cast<const uintptr_t*>(out_refs_vec + 0x00);
            const uintptr_t vec_end = *reinterpret_cast<const uintptr_t*>(out_refs_vec + 0x08);
            if (is_canonical_aligned_user_ptr(vec_begin) && vec_end >= vec_begin &&
                ((vec_end - vec_begin) & 7ull) == 0ull) {
                const size_t n = static_cast<size_t>((vec_end - vec_begin) / sizeof(uintptr_t));
                const size_t copy_n = (n <= kMaxTrackedPass1Refs) ? n : kMaxTrackedPass1Refs;
                if (copy_n > 0u) {
                    std::memcpy(tl_pass1_refs.refs,
                                reinterpret_cast<const void*>(vec_begin),
                                copy_n * sizeof(uintptr_t));
                    tl_pass1_refs.count = copy_n;
                }
            }
        }
    } else if (is_pass2) {
        if (head != 0 && tl_pass1_refs.ctx_desc == ctx_desc && tl_pass1_refs.count > 0u) {
            Dx11StateBlockRewriteConfig cfg{};
            cfg.cmd_ps_fn = g_cmd_ps_va.load(std::memory_order_relaxed);
            cfg.cmd_vs_fn = g_cmd_vs_va.load(std::memory_order_relaxed);
            cfg.cmd_hs_fn = g_cmd_hs_va.load(std::memory_order_relaxed);
            cfg.cmd_ds_fn = g_cmd_ds_va.load(std::memory_order_relaxed);
            cfg.direct_ps_fn = reinterpret_cast<uintptr_t>(&direct_cmd_ps_set_shader);
            cfg.direct_vs_fn = reinterpret_cast<uintptr_t>(&direct_cmd_vs_set_shader);
            cfg.direct_hs_fn = reinterpret_cast<uintptr_t>(&direct_cmd_hs_set_shader);
            cfg.direct_ds_fn = reinterpret_cast<uintptr_t>(&direct_cmd_ds_set_shader);
            cfg.d3d11_base = g_d3d11_base.load(std::memory_order_relaxed);
            cfg.d3d11_end = g_d3d11_end.load(std::memory_order_relaxed);
            cfg.game_base = g_game_base.load(std::memory_order_relaxed);
            cfg.game_end = g_game_end.load(std::memory_order_relaxed);
            cfg.cached_vtbls[0] = g_cached_ds_vtbl.load(std::memory_order_relaxed);
            cfg.cached_vtbls[1] = g_cached_hs_vtbl.load(std::memory_order_relaxed);
            cfg.cached_vtbls[2] = g_cached_ps_vtbl.load(std::memory_order_relaxed);
            cfg.cached_vtbls[3] = g_cached_vs_vtbl.load(std::memory_order_relaxed);
            const size_t pinned = rewrite_state_block_shader_commands(
                head, block_cmd_begin, block_cmd_end,
                tl_pass1_refs.refs, tl_pass1_refs.count, cfg);
            if (pinned > 0u) {
                g_pinned_direct_shaders.fetch_add(pinned, std::memory_order_relaxed);
            }
        }
        tl_pass1_refs.ctx_desc = 0;
        tl_pass1_refs.count = 0;
    }

    return head;
}

void detour_compile_and_pin_state_block(const Dx11CompilePinEntryRaw* entries,
                                        uintptr_t table_ptrs,
                                        uintptr_t out_pin_vec) {
    if (!entries || !is_canonical_aligned_user_ptr(table_ptrs)) {
        g_orig_compile_and_pin(entries, table_ptrs, out_pin_vec);
        return;
    }

    Dx11EmitStateBlockSanitizeConfig scfg{};
    scfg.d3d11_base = g_d3d11_base.load(std::memory_order_relaxed);
    scfg.d3d11_end = g_d3d11_end.load(std::memory_order_relaxed);
    scfg.game_base = g_game_base.load(std::memory_order_relaxed);
    scfg.game_end = g_game_end.load(std::memory_order_relaxed);
    scfg.cached_vtbls[0] = g_cached_ds_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[1] = g_cached_hs_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[2] = g_cached_ps_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[3] = g_cached_vs_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[4] = g_cached_il_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[5] = g_cached_bs_vtbl.load(std::memory_order_relaxed);
    scfg.cached_vtbls[6] = g_cached_dss_vtbl.load(std::memory_order_relaxed);

    constexpr size_t kMaxFilteredEntries = 65u;  // 64 entries + 0xFFFF sentinel
    Dx11CompilePinEntryRaw filtered[kMaxFilteredEntries]{};
    bool had_corrupt = false;
    Dx11SanitizedSlotReport report{};
    filter_compile_and_pin_entries(
        entries, table_ptrs, scfg, filtered, kMaxFilteredEntries, had_corrupt, &report);

    if (!had_corrupt) {
        g_orig_compile_and_pin(entries, table_ptrs, out_pin_vec);
        return;
    }

    crash::Scope crash_scope(crash::Step::CompileAndPinStateBlock);
    const uint64_t total = g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed) + 1;
    if (g_guarded_shader_logs.fetch_add(1, std::memory_order_relaxed) < 8u) {
        static constexpr const char* kKindNames[] = {"DS", "HS", "PS", "VS/IL", "Blend", "DepthStencil"};
        const char* kname = (report.slot_index < 6u) ? kKindNames[report.slot_index] : "?";
        log::write("dx11_guard: filtered corrupt CompileAndPinStateBlock entry [kind=%u(%s) wrap=0x%llX com=0x%llX vtbl=0x%llX total=%llu]",
                   report.slot_index,
                   kname,
                   static_cast<unsigned long long>(report.wrapper_ptr),
                   static_cast<unsigned long long>(report.com_ptr),
                   static_cast<unsigned long long>(report.vtbl_ptr),
                   static_cast<unsigned long long>(total));
    }
    g_orig_compile_and_pin(filtered, table_ptrs, out_pin_vec);
}

void detour_client_enter_state(uintptr_t client, uint32_t new_state, uint32_t old_state) {
    crash::Scope crash_scope(crash::Step::ClientEnterState);
    engine::notify_client_state_transition(client, new_state, old_state);
    g_orig_client_enter_state(client, new_state, old_state);
}

void query_module_bounds(HMODULE mod, uintptr_t& out_base, uintptr_t& out_end) {
    out_base = 0;
    out_end = 0;
    if (!mod) {
        return;
    }
    const auto base = reinterpret_cast<uintptr_t>(mod);
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) {
        return;
    }
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + static_cast<uintptr_t>(dos->e_lfanew));
    if (nt->Signature != IMAGE_NT_SIGNATURE || nt->OptionalHeader.SizeOfImage == 0) {
        return;
    }
    out_base = base;
    out_end = base + static_cast<uintptr_t>(nt->OptionalHeader.SizeOfImage);
}

bool validate_d3d11_shader_ptr(uintptr_t shader_ptr,
                               std::atomic<uintptr_t>& cached_vtbl,
                               const char* stage_label,
                               uintptr_t slot_addr) {
    if (shader_ptr == 0) {
        return true;  // NULL is valid in D3D11 (unbinds shader stage)
    }
    if (!is_canonical_aligned_user_ptr(shader_ptr)) {
        const uint64_t cnt = g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed) + 1;
        if (g_guarded_shader_logs.fetch_add(1, std::memory_order_relaxed) < 8u) {
            log::write("dx11_guard: skipped corrupted %s ptr=0x%llX (slot=0x%llX, total=%llu)",
                       stage_label,
                       static_cast<unsigned long long>(shader_ptr),
                       static_cast<unsigned long long>(slot_addr),
                       static_cast<unsigned long long>(cnt));
        }
        return false;
    }

    uintptr_t vtbl = 0;
    if (!mem::safe_read(shader_ptr, &vtbl, sizeof(vtbl))) {
        const uint64_t cnt = g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed) + 1;
        if (g_guarded_shader_logs.fetch_add(1, std::memory_order_relaxed) < 8u) {
            log::write("dx11_guard: skipped unreadable %s ptr=0x%llX (slot=0x%llX, total=%llu)",
                       stage_label,
                       static_cast<unsigned long long>(shader_ptr),
                       static_cast<unsigned long long>(slot_addr),
                       static_cast<unsigned long long>(cnt));
        }
        return false;
    }
    const uintptr_t expected = cached_vtbl.load(std::memory_order_relaxed);
    if (expected != 0 && vtbl == expected) {
        return true;  // Hot path: 1 comparison (~1 ns)
    }

    const uintptr_t d3d_b = g_d3d11_base.load(std::memory_order_relaxed);
    const uintptr_t d3d_e = g_d3d11_end.load(std::memory_order_relaxed);
    if (d3d_b != 0 && vtbl >= d3d_b && vtbl < d3d_e) {
        if (expected == 0) {
            cached_vtbl.store(vtbl, std::memory_order_relaxed);
        }
        return true;
    }

    const uintptr_t game_b = g_game_base.load(std::memory_order_relaxed);
    const uintptr_t game_e = g_game_end.load(std::memory_order_relaxed);
    bool in_any_mod = false;
    if (is_canonical_aligned_user_ptr(vtbl)) {
        HMODULE owner = nullptr;
        in_any_mod = (GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCWSTR>(vtbl), &owner) != FALSE) && (owner != nullptr);
    }

    if (is_valid_d3d11_shader_vtable_candidate(vtbl, expected, d3d_b, d3d_e, game_b, game_e, in_any_mod)) {
        if (expected == 0) {
            cached_vtbl.store(vtbl, std::memory_order_relaxed);
        }
        return true;
    }

    const uint64_t cnt = g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed) + 1;
    if (g_guarded_shader_logs.fetch_add(1, std::memory_order_relaxed) < 8u) {
        log::write("dx11_guard: skipped reused/non-shader %s ptr=0x%llX vtbl=0x%llX (slot=0x%llX, total=%llu)",
                   stage_label,
                   static_cast<unsigned long long>(shader_ptr),
                   static_cast<unsigned long long>(vtbl),
                   static_cast<unsigned long long>(slot_addr),
                   static_cast<unsigned long long>(cnt));
    }
    return false;
}

void detour_cmd_ps_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx || !is_canonical_aligned_user_ptr(cmd)) {
        return;
    }
    uintptr_t slot = 0;
    if (!mem::safe_read(cmd + 0x10, &slot, sizeof(slot)) || !is_canonical_aligned_user_ptr(slot)) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;  // Never bind nullptr on corruption (prevents nvwgf2umx.dll+0x5B5616 NULL deref).
    }
    uintptr_t ps = 0;
    if (!mem::safe_read(slot, &ps, sizeof(ps))) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (!validate_d3d11_shader_ptr(ps, g_cached_ps_vtbl, "PSSetShader", slot)) {
        return;
    }
    ctx->PSSetShader(reinterpret_cast<ID3D11PixelShader*>(ps), nullptr, 0);
}

void detour_cmd_vs_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx || !is_canonical_aligned_user_ptr(cmd)) {
        return;
    }
    uintptr_t slot = 0;
    if (!mem::safe_read(cmd + 0x20, &slot, sizeof(slot)) || !is_canonical_aligned_user_ptr(slot)) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;  // Never bind VS=nullptr on corruption (prevents GPU fault / DXGI_ERROR_DEVICE_HUNG).
    }
    uintptr_t vs = 0;
    if (!mem::safe_read(slot, &vs, sizeof(vs))) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (!validate_d3d11_shader_ptr(vs, g_cached_vs_vtbl, "VSSetShader", slot)) {
        return;
    }
    ctx->VSSetShader(reinterpret_cast<ID3D11VertexShader*>(vs), nullptr, 0);
}

void detour_cmd_hs_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx || !is_canonical_aligned_user_ptr(cmd)) {
        return;
    }
    uintptr_t slot = 0;
    if (!mem::safe_read(cmd + 0x10, &slot, sizeof(slot)) || !is_canonical_aligned_user_ptr(slot)) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    uintptr_t hs = 0;
    if (!mem::safe_read(slot, &hs, sizeof(hs))) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (!validate_d3d11_shader_ptr(hs, g_cached_hs_vtbl, "HSSetShader", slot)) {
        return;
    }
    ctx->HSSetShader(reinterpret_cast<ID3D11HullShader*>(hs), nullptr, 0);
}

void detour_cmd_ds_set_shader(uintptr_t cmd, ID3D11DeviceContext* ctx) {
    if (!ctx || !is_canonical_aligned_user_ptr(cmd)) {
        return;
    }
    uintptr_t slot = 0;
    if (!mem::safe_read(cmd + 0x10, &slot, sizeof(slot)) || !is_canonical_aligned_user_ptr(slot)) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    uintptr_t ds = 0;
    if (!mem::safe_read(slot, &ds, sizeof(ds))) {
        g_guarded_invalid_shaders.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (!validate_d3d11_shader_ptr(ds, g_cached_ds_vtbl, "DSSetShader", slot)) {
        return;
    }
    ctx->DSSetShader(reinterpret_cast<ID3D11DomainShader*>(ds), nullptr, 0);
}

LRESULT call_orig_wndproc(WNDPROC orig, bool is_unicode, HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (orig != nullptr) {
        return is_unicode ? CallWindowProcW(orig, hwnd, msg, wp, lp)
                          : CallWindowProcA(orig, hwnd, msg, wp, lp);
    }
    return is_unicode ? DefWindowProcW(hwnd, msg, wp, lp)
                      : DefWindowProcA(hwnd, msg, wp, lp);
}

LONG_PTR get_wndproc_ptr(HWND hwnd, bool is_unicode) {
    return is_unicode ? GetWindowLongPtrW(hwnd, GWLP_WNDPROC)
                      : GetWindowLongPtrA(hwnd, GWLP_WNDPROC);
}

LONG_PTR set_wndproc_ptr(HWND hwnd, bool is_unicode, LONG_PTR proc) {
    return is_unicode ? SetWindowLongPtrW(hwnd, GWLP_WNDPROC, proc)
                      : SetWindowLongPtrA(hwnd, GWLP_WNDPROC, proc);
}

bool is_console_toggle_vk_or_scancode(uintptr_t vkey, uint32_t scan_code) {
    return vkey == VK_OEM_5 || vkey == VK_OEM_3 || scan_code == 0x29u;
}

bool is_vr_hotkey_vk(uintptr_t vkey) {
    return vkey >= VK_F5 && vkey <= VK_F11;
}

bool is_menu_nav_vk(uintptr_t vkey) {
    switch (vkey) {
        case VK_F8:
        case VK_UP:
        case VK_DOWN:
        case VK_LEFT:
        case VK_RIGHT:
        case VK_RETURN:
        case VK_ESCAPE:
        case VK_BACK:
            return true;
        default:
            return false;
    }
}

LRESULT CALLBACK game_wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    const WNDPROC orig = g_orig_wndproc.load(std::memory_order_acquire);
    const bool is_unicode = g_orig_wnd_unicode.load(std::memory_order_acquire);

    if (msg == WM_CLOSE || msg == WM_DESTROY || msg == WM_NCDESTROY) {
        if (!g_window_closing_fired.exchange(true, std::memory_order_acq_rel)) {
            const WindowClosingCallback cb = g_on_window_closing.load(std::memory_order_acquire);
            if (cb != nullptr) {
                cb(msg);
            }
        }
        if (msg == WM_DESTROY || msg == WM_NCDESTROY) {
            HWND expected = hwnd;
            if (g_subclassed_hwnd.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel) &&
                orig != nullptr && IsWindow(hwnd)) {
                const LONG_PTR cur = get_wndproc_ptr(hwnd, is_unicode);
                if (cur == reinterpret_cast<LONG_PTR>(&game_wnd_proc)) {
                    set_wndproc_ptr(hwnd, is_unicode, reinterpret_cast<LONG_PTR>(orig));
                }
            }
        }
        return call_orig_wndproc(orig, is_unicode, hwnd, msg, wp, lp);
    }

    const bool block_console = g_block_console_keys.load(std::memory_order_relaxed);
    const bool block_menu = g_block_menu_keys.load(std::memory_order_relaxed);

    if (block_console || block_menu) {
        if (msg == WM_INPUT) {
            RAWINPUT raw{};
            UINT sz = sizeof(raw);
            if (GetRawInputData(reinterpret_cast<HRAWINPUT>(lp), RID_INPUT,
                                &raw, &sz, sizeof(RAWINPUTHEADER)) != static_cast<UINT>(-1) &&
                raw.header.dwType == RIM_TYPEKEYBOARD &&
                should_block_raw_keyboard_input(raw.data.keyboard.MakeCode,
                                                raw.data.keyboard.VKey,
                                                raw.data.keyboard.Flags,
                                                block_console,
                                                block_menu)) {
                g_blocked_input_msgs.fetch_add(1, std::memory_order_relaxed);
                // Per MSDN, DefWindowProc cleans up foreground WM_INPUT handles cleanly.
                return is_unicode ? DefWindowProcW(hwnd, msg, wp, lp)
                                  : DefWindowProcA(hwnd, msg, wp, lp);
            }
        } else if (should_block_game_window_message(msg,
                                                    static_cast<uintptr_t>(wp),
                                                    static_cast<intptr_t>(lp),
                                                    block_console,
                                                    block_menu)) {
            g_blocked_input_msgs.fetch_add(1, std::memory_order_relaxed);
            return 0;
        }
    }

    return call_orig_wndproc(orig, is_unicode, hwnd, msg, wp, lp);
}

bool restore_wndproc_locked(HWND& out_restored_hwnd) {
    out_restored_hwnd = nullptr;
    const HWND hwnd = g_subclassed_hwnd.load(std::memory_order_acquire);
    const WNDPROC orig = g_orig_wndproc.load(std::memory_order_acquire);
    const bool is_unicode = g_orig_wnd_unicode.load(std::memory_order_acquire);
    bool restored = false;
    if (hwnd != nullptr && orig != nullptr && IsWindow(hwnd)) {
        const LONG_PTR cur = get_wndproc_ptr(hwnd, is_unicode);
        if (cur == reinterpret_cast<LONG_PTR>(&game_wnd_proc)) {
            set_wndproc_ptr(hwnd, is_unicode, reinterpret_cast<LONG_PTR>(orig));
            out_restored_hwnd = hwnd;
            restored = true;
        }
    }
    // Keep g_orig_wndproc intact so any concurrent window-thread message mid-dispatch finishes safely.
    g_subclassed_hwnd.store(nullptr, std::memory_order_release);
    return restored;
}

void sync_game_window_guard(IDXGISwapChain* swap_chain) {
    const bool want_guard = should_subclass_game_window(
        g_block_console_keys.load(std::memory_order_relaxed),
        g_block_menu_keys.load(std::memory_order_relaxed));

    // Lock-free fast path:
    // - During startup, loading, and initial Theater mode: GWLP_WNDPROC is never touched.
    // - Once lazily latched on first VR/menu activation: keep it latched as a lock-free
    //   pass-through when inactive (no cross-thread SetWindowLongPtrW churn on mode switches;
    //   restored only on WM_NCDESTROY, HWND change, or remove_present_hook()).
    if (!want_guard || swap_chain == nullptr) {
        return;
    }

    DXGI_SWAP_CHAIN_DESC scd{};
    if (FAILED(swap_chain->GetDesc(&scd)) || scd.OutputWindow == nullptr || !IsWindow(scd.OutputWindow)) {
        return;
    }
    const HWND cur_sub = g_subclassed_hwnd.load(std::memory_order_relaxed);
    if (compute_wndproc_guard_action(want_guard, cur_sub != nullptr, cur_sub == scd.OutputWindow) ==
        WndProcGuardAction::None) {
        return;
    }

    HWND installed_hwnd = nullptr;
    bool installed_unicode = true;
    {
        std::lock_guard<std::mutex> lock(g_wndproc_install_mutex);
        const HWND locked_sub = g_subclassed_hwnd.load(std::memory_order_relaxed);
        if (compute_wndproc_guard_action(want_guard, locked_sub != nullptr, locked_sub == scd.OutputWindow) ==
            WndProcGuardAction::None) {
            return;
        }
        HWND unused_restored = nullptr;
        restore_wndproc_locked(unused_restored);

        const bool is_unicode = (IsWindowUnicode(scd.OutputWindow) != FALSE);
        const LONG_PTR cur_proc = get_wndproc_ptr(scd.OutputWindow, is_unicode);
        if (cur_proc == 0 || cur_proc == reinterpret_cast<LONG_PTR>(&game_wnd_proc)) {
            return;
        }
        // Publish original WNDPROC & Unicode flag BEFORE SetWindowLongPtr so the very first
        // concurrent message on the window thread sees a valid target without any lock.
        g_orig_wnd_unicode.store(is_unicode, std::memory_order_release);
        g_orig_wndproc.store(reinterpret_cast<WNDPROC>(cur_proc), std::memory_order_release);

        const LONG_PTR prev = set_wndproc_ptr(scd.OutputWindow, is_unicode,
                                              reinterpret_cast<LONG_PTR>(&game_wnd_proc));
        if (prev != 0 && prev != reinterpret_cast<LONG_PTR>(&game_wnd_proc)) {
            if (prev != cur_proc) {
                g_orig_wndproc.store(reinterpret_cast<WNDPROC>(prev), std::memory_order_release);
            }
            g_subclassed_hwnd.store(scd.OutputWindow, std::memory_order_release);
            installed_hwnd = scd.OutputWindow;
            installed_unicode = is_unicode;
        }
    }
    if (installed_hwnd != nullptr) {
        log::write("present_hook: latched WndProc input guard on hwnd=%p (unicode=%d)",
                   static_cast<void*>(installed_hwnd), installed_unicode ? 1 : 0);
    }
}

HRESULT WINAPI detour_present(IDXGISwapChain* swap_chain, UINT sync_interval, UINT flags) {
    if ((flags & DXGI_PRESENT_TEST) != 0u) {
        return g_orig_present ? g_orig_present(swap_chain, sync_interval, flags) : S_OK;
    }
    g_present_count.fetch_add(1, std::memory_order_relaxed);

    ID3D11Device* dev = nullptr;
    ID3D11DeviceContext* ctx = nullptr;
    if (swap_chain != nullptr) {
        if (g_game_hwnd.load(std::memory_order_relaxed) == nullptr ||
            !IsWindow(g_game_hwnd.load(std::memory_order_relaxed))) {
            DXGI_SWAP_CHAIN_DESC scd{};
            if (SUCCEEDED(swap_chain->GetDesc(&scd)) && scd.OutputWindow != nullptr && IsWindow(scd.OutputWindow)) {
                g_game_hwnd.store(scd.OutputWindow, std::memory_order_release);
            }
        }
        if (SUCCEEDED(swap_chain->GetDevice(__uuidof(ID3D11Device), reinterpret_cast<void**>(&dev))) &&
            dev != nullptr) {
            dev->GetImmediateContext(&ctx);
            if (ctx != nullptr) {
                PresentCallback cb;
                {
                    std::lock_guard<std::mutex> lock(g_cb_mutex);
                    cb = g_on_present;
                }
                if (cb) {
                    cb(swap_chain, dev, ctx);
                }
            }
        } else {
            if (GetModuleHandleW(L"d3d12.dll") != nullptr &&
                !g_dx12_runtime_detected.exchange(true, std::memory_order_acq_rel)) {
                set_virtual_gamepad_enabled(false);
                log::write("present_hook: ERROR DirectX 12 swapchain detected (ID3D11Device unavailable) — disabled virtual gamepad; disable DirectX 12 in SWBF2 Video Settings for VR!");
                CreateThread(nullptr, 0, [](LPVOID) -> DWORD {
                    MessageBoxW(
                        nullptr,
                        L"SWBF2017-VR detected DirectX 12 active in Star Wars Battlefront II.\n\n"
                        L"Please disable 'Enable DirectX 12' in the game's Video Settings and restart the game to play in VR.",
                        L"SWBF2017-VR (TalzorMod) — DirectX 11 Required",
                        MB_OK | MB_ICONWARNING | MB_TOPMOST);
                    return 0;
                }, nullptr, 0, nullptr);
            }
        }
        // Sync on-demand WndProc guard AFTER on_present updates guard flags (no-op in Theater mode).
        sync_game_window_guard(swap_chain);
    }

    const bool no_vsync = g_force_no_vsync.load(std::memory_order_relaxed);
    const UINT eff_sync = no_vsync ? 0u : sync_interval;
    const UINT eff_flags = (no_vsync && sync_interval != 0u) ? 0u : flags;
    if (!g_orig_present) {
        if (ctx) ctx->Release();
        if (dev) dev->Release();
        return S_OK;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const HRESULT hr = g_orig_present(swap_chain, eff_sync, eff_flags);
    const float dt_ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const float prev = g_dxgi_present_ms.load(std::memory_order_relaxed);
    const float next = (prev <= 0.0f) ? dt_ms : (0.92f * prev + 0.08f * dt_ms);
    g_dxgi_present_ms.store(next, std::memory_order_relaxed);

    if (SUCCEEDED(hr) && swap_chain != nullptr && dev != nullptr && ctx != nullptr) {
        PresentCallback post_cb;
        {
            std::lock_guard<std::mutex> lock(g_cb_mutex);
            post_cb = g_on_post_present;
        }
        if (post_cb) {
            post_cb(swap_chain, dev, ctx);
        }
    }
    if (ctx) ctx->Release();
    if (dev) dev->Release();
    return hr;
}

HRESULT WINAPI detour_resize_buffers(IDXGISwapChain* swap_chain,
                                     UINT buffer_count,
                                     UINT width,
                                     UINT height,
                                     DXGI_FORMAT new_format,
                                     UINT swap_chain_flags) {
    {
        ResizeCallback cb;
        {
            std::lock_guard<std::mutex> lock(g_cb_mutex);
            cb = g_on_resize;
        }
        if (cb) {
            cb(swap_chain, width, height);
        }
    }
    return g_orig_resize
        ? g_orig_resize(swap_chain, buffer_count, width, height, new_format, swap_chain_flags)
        : S_OK;
}

LRESULT CALLBACK dummy_wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    return DefWindowProcW(hwnd, msg, wp, lp);
}

}  // namespace

bool install_present_hook(PresentCallback on_present,
                          ResizeCallback on_resize,
                          PresentCallback on_post_present,
                          WindowClosingCallback on_window_closing) {
    if (g_installed) {
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(g_cb_mutex);
        g_on_present = std::move(on_present);
        g_on_post_present = std::move(on_post_present);
        g_on_resize = std::move(on_resize);
    }
    g_window_closing_fired.store(false, std::memory_order_release);
    g_on_window_closing.store(on_window_closing, std::memory_order_release);

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = dummy_wnd_proc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = L"SWBF2VR_DummyDX11";
    RegisterClassExW(&wc);

    HWND hwnd = CreateWindowExW(0, wc.lpszClassName, L"", WS_OVERLAPPEDWINDOW,
                                0, 0, 100, 100, nullptr, nullptr, wc.hInstance, nullptr);
    if (hwnd == nullptr) {
        UnregisterClassW(wc.lpszClassName, wc.hInstance);
        log::write("present_hook: CreateWindowExW failed (%lu)", GetLastError());
        return false;
    }

    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 1;
    sd.BufferDesc.Width = 64;
    sd.BufferDesc.Height = 64;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    IDXGISwapChain* dummy_sc = nullptr;
    ID3D11Device* dummy_dev = nullptr;
    ID3D11DeviceContext* dummy_ctx = nullptr;

    HRESULT hr = D3D11CreateDeviceAndSwapChain(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
        &fl, 1, D3D11_SDK_VERSION, &sd,
        &dummy_sc, &dummy_dev, nullptr, &dummy_ctx);
    if (FAILED(hr)) {
        hr = D3D11CreateDeviceAndSwapChain(
            nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0,
            &fl, 1, D3D11_SDK_VERSION, &sd,
            &dummy_sc, &dummy_dev, nullptr, &dummy_ctx);
    }

    if (FAILED(hr) || dummy_sc == nullptr) {
        if (dummy_ctx) dummy_ctx->Release();
        if (dummy_dev) dummy_dev->Release();
        if (dummy_sc) dummy_sc->Release();
        DestroyWindow(hwnd);
        UnregisterClassW(wc.lpszClassName, wc.hInstance);
        log::write("present_hook: dummy D3D11CreateDeviceAndSwapChain failed: 0x%08X", hr);
        return false;
    }

    void** vtable = *reinterpret_cast<void***>(dummy_sc);
    g_present_target = vtable[8];
    g_resize_target = vtable[13];

    dummy_ctx->Release();
    dummy_dev->Release();
    dummy_sc->Release();
    DestroyWindow(hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);

    if (MH_CreateHook(g_present_target, reinterpret_cast<void*>(&detour_present),
                      reinterpret_cast<void**>(&g_orig_present)) != MH_OK ||
        MH_CreateHook(g_resize_target, reinterpret_cast<void*>(&detour_resize_buffers),
                      reinterpret_cast<void**>(&g_orig_resize)) != MH_OK) {
        log::write("present_hook: MH_CreateHook failed");
        return false;
    }

    if (MH_EnableHook(g_present_target) != MH_OK ||
        MH_EnableHook(g_resize_target) != MH_OK) {
        log::write("present_hook: MH_EnableHook failed");
        return false;
    }

    g_installed = true;
    log::write("present_hook: installed (Present=%p, ResizeBuffers=%p)",
               g_present_target, g_resize_target);
    return true;
}

void remove_present_hook() {
    if (!g_installed) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(g_wndproc_install_mutex);
        HWND unused_restored = nullptr;
        restore_wndproc_locked(unused_restored);
    }
    if (g_present_target) {
        MH_DisableHook(g_present_target);
        MH_RemoveHook(g_present_target);
        g_present_target = nullptr;
    }
    if (g_resize_target) {
        MH_DisableHook(g_resize_target);
        MH_RemoveHook(g_resize_target);
        g_resize_target = nullptr;
    }
    {
        std::lock_guard<std::mutex> lock(g_cb_mutex);
        g_on_present = nullptr;
        g_on_post_present = nullptr;
        g_on_resize = nullptr;
    }
    g_on_window_closing.store(nullptr, std::memory_order_release);
    g_installed = false;
}

bool is_canonical_aligned_user_ptr(uintptr_t ptr) {
    return ptr >= 0x10000ull && ptr < 0x00007FFFFFFF0000ull && (ptr & 7ull) == 0ull;
}

bool is_valid_d3d11_shader_vtable_candidate(uintptr_t vtbl,
                                            uintptr_t cached_vtbl,
                                            uintptr_t d3d11_base,
                                            uintptr_t d3d11_end,
                                            uintptr_t game_base,
                                            uintptr_t game_end,
                                            bool in_any_loaded_module) {
    if (!is_canonical_aligned_user_ptr(vtbl)) {
        return false;
    }
    if (cached_vtbl != 0 && vtbl == cached_vtbl) {
        return true;
    }
    if (d3d11_base != 0 && vtbl >= d3d11_base && vtbl < d3d11_end) {
        return true;
    }
    if (game_base != 0 && vtbl >= game_base && vtbl < game_end) {
        return false;  // Reused Frostbite game-heap C++ object, not a D3D11 shader COM object.
    }
    // Allow valid third-party D3D11 wrapper DLL vtables (e.g. overlays), reject non-module heap/garbage.
    return in_any_loaded_module;
}

size_t sanitize_emit_state_block_desc(uintptr_t ctx_desc,
                                      const Dx11EmitStateBlockSanitizeConfig& cfg,
                                      Dx11SanitizedSlotReport* first_report,
                                      uintptr_t* out_discovered_vtbls) {
    if (!is_canonical_aligned_user_ptr(ctx_desc)) {
        return 0u;
    }

    struct EmitStateBlockDescRaw {
        uintptr_t old_hashes;  // +0x00
        uintptr_t old_slots;   // +0x08
        uintptr_t new_hashes;  // +0x10
        uintptr_t new_slots;   // +0x18
        uintptr_t cmd_stream;  // +0x20
        uint32_t num_slots;    // +0x28
    };
    EmitStateBlockDescRaw desc{};
    if (!mem::safe_read(ctx_desc, &desc, sizeof(desc))) {
        return 0u;
    }
    if (desc.num_slots == 0u || desc.num_slots > 32u ||
        !is_canonical_aligned_user_ptr(desc.old_hashes) ||
        !is_canonical_aligned_user_ptr(desc.new_hashes) ||
        !is_canonical_aligned_user_ptr(desc.new_slots)) {
        return 0u;
    }

    const uint32_t check_slots = (desc.num_slots < 6u) ? desc.num_slots : 6u;
    uint64_t old_hashes[6]{};
    uint64_t new_hashes[6]{};
    uintptr_t new_slots[6]{};
    if (!mem::safe_read(desc.old_hashes, old_hashes, check_slots * sizeof(uint64_t)) ||
        !mem::safe_read(desc.new_hashes, new_hashes, check_slots * sizeof(uint64_t)) ||
        !mem::safe_read(desc.new_slots, new_slots, check_slots * sizeof(uintptr_t))) {
        return 0u;
    }

    const bool has_old_slots = is_canonical_aligned_user_ptr(desc.old_slots);
    uintptr_t old_slots[6]{};
    if (has_old_slots && !mem::safe_read(desc.old_slots, old_slots, check_slots * sizeof(uintptr_t))) {
        std::memset(old_slots, 0, sizeof(old_slots));
    }

    auto* new_slots_mut = reinterpret_cast<uintptr_t*>(desc.new_slots);
    auto* old_slots_mut = has_old_slots ? reinterpret_cast<uintptr_t*>(desc.old_slots) : nullptr;

    size_t sanitized = 0u;
    auto record_bad = [&](uint32_t slot_idx, uintptr_t wrapper, uintptr_t com, uintptr_t vtbl) {
        new_slots_mut[slot_idx] = 0u;
        if (sanitized == 0u && first_report != nullptr) {
            first_report->slot_index = slot_idx;
            first_report->wrapper_ptr = wrapper;
            first_report->com_ptr = com;
            first_report->vtbl_ptr = vtbl;
        }
        ++sanitized;
    };
    auto record_vtbl = [&](size_t idx, uintptr_t vtbl) {
        if (out_discovered_vtbls != nullptr && vtbl != 0u && cfg.cached_vtbls[idx] == 0u) {
            out_discovered_vtbls[idx] = vtbl;
        }
    };

    for (uint32_t i = 0u; i < check_slots; ++i) {
        const uintptr_t nslot = new_slots[i];
        if (nslot == 0u || old_hashes[i] == new_hashes[i]) {
            continue;
        }

        if (i <= 2u) {
            // Slots 0 (DS), 1 (HS), 2 (PS): double-deref wrapper = *nslot, com = *wrapper.
            uintptr_t wrapper = 0;
            if (!is_canonical_aligned_user_ptr(nslot) || !mem::safe_read(nslot, &wrapper, sizeof(wrapper))) {
                record_bad(i, nslot, 0u, 0u);
                continue;
            }
            uintptr_t com = 0;
            if (!is_canonical_aligned_user_ptr(wrapper) || !mem::safe_read(wrapper, &com, sizeof(com))) {
                record_bad(i, wrapper, 0u, 0u);
                continue;
            }
            uintptr_t vtbl = 0;
            if (!validate_com_object_safe(com, cfg.cached_vtbls[i], cfg, vtbl)) {
                record_bad(i, wrapper, com, vtbl);
                continue;
            }
            record_vtbl(i, vtbl);
        } else if (i == 3u) {
            // Slot 3 (VS + InputLayout): 32-byte struct at nslot (16-byte aligned for movaps):
            //   +0x00: ID3D11InputLayout* (direct COM)
            //   +0x10: Dx11VertexShader* wrapper -> +0x00 ID3D11VertexShader*, +0x08 hash
            uintptr_t slot3[4]{};
            if (!is_canonical_aligned_user_ptr(nslot) || (nslot & 0xFull) != 0ull ||
                !mem::safe_read(nslot, slot3, sizeof(slot3))) {
                record_bad(i, nslot, 0u, 0u);
                continue;
            }
            const uintptr_t il_com = slot3[0];
            const uintptr_t vs_wrapper = slot3[2];
            uintptr_t vs_hdr[2]{};
            if (!is_canonical_aligned_user_ptr(vs_wrapper) ||
                !mem::safe_read(vs_wrapper, vs_hdr, sizeof(vs_hdr))) {
                record_bad(i, vs_wrapper, 0u, 0u);
                continue;
            }
            uintptr_t vs_vtbl = 0;
            if (!validate_com_object_safe(vs_hdr[0], cfg.cached_vtbls[3], cfg, vs_vtbl)) {
                record_bad(i, vs_wrapper, vs_hdr[0], vs_vtbl);
                continue;
            }
            uintptr_t il_vtbl = 0;
            if (!validate_com_object_safe(il_com, cfg.cached_vtbls[4], cfg, il_vtbl)) {
                record_bad(i, nslot, il_com, il_vtbl);
                continue;
            }
            record_vtbl(3u, vs_vtbl);
            record_vtbl(4u, il_vtbl);
            if (old_slots_mut != nullptr && old_slots[3] != 0u) {
                uintptr_t old_il = 0;
                if (!is_canonical_aligned_user_ptr(old_slots[3]) ||
                    !mem::safe_read(old_slots[3], &old_il, sizeof(old_il))) {
                    old_slots_mut[3] = 0u;
                }
            }
        } else {
            // Slot 4 (BlendState, 48 bytes, +0x00 direct COM) / Slot 5 (DepthStencilState, 32 bytes, +0x00 direct COM).
            const size_t req_bytes = (i == 4u) ? 48u : 32u;
            uint8_t state_buf[48]{};
            if (!is_canonical_aligned_user_ptr(nslot) || (nslot & 0xFull) != 0ull ||
                !mem::safe_read(nslot, state_buf, req_bytes)) {
                record_bad(i, nslot, 0u, 0u);
                continue;
            }
            uintptr_t com = 0;
            std::memcpy(&com, state_buf, sizeof(com));
            const size_t cache_idx = (i == 4u) ? 5u : 6u;
            uintptr_t vtbl = 0;
            if (!validate_com_object_safe(com, cfg.cached_vtbls[cache_idx], cfg, vtbl)) {
                record_bad(i, nslot, com, vtbl);
                continue;
            }
            record_vtbl(cache_idx, vtbl);
            if (old_slots_mut != nullptr && old_slots[i] != 0u) {
                uint8_t old_buf[48]{};
                if (!is_canonical_aligned_user_ptr(old_slots[i]) ||
                    !mem::safe_read(old_slots[i], old_buf, req_bytes)) {
                    old_slots_mut[i] = 0u;
                }
            }
        }
    }

    return sanitized;
}

size_t filter_compile_and_pin_entries(const Dx11CompilePinEntryRaw* entries,
                                      uintptr_t table_ptrs,
                                      const Dx11EmitStateBlockSanitizeConfig& cfg,
                                      Dx11CompilePinEntryRaw* out_filtered,
                                      size_t max_filtered,
                                      bool& out_had_corrupt,
                                      Dx11SanitizedSlotReport* first_report) {
    out_had_corrupt = false;
    if (!entries || !is_canonical_aligned_user_ptr(table_ptrs)) {
        return 0u;
    }

    const size_t max_valid = (max_filtered > 0u) ? (max_filtered - 1u) : 0u;
    size_t out_count = 0u;
    bool recorded_first = false;

    auto note_bad = [&](uint32_t kind, uintptr_t wrapper, uintptr_t com, uintptr_t vtbl) {
        out_had_corrupt = true;
        if (!recorded_first && first_report != nullptr) {
            first_report->slot_index = kind;
            first_report->wrapper_ptr = wrapper;
            first_report->com_ptr = com;
            first_report->vtbl_ptr = vtbl;
            recorded_first = true;
        }
    };

    auto check_shader_wrapper = [&](uint32_t kind, size_t vtbl_idx, uintptr_t wrapper) -> bool {
        // CompileAndPinStateBlock (0x141658474 / 0x1416584C6) unconditionally dereferences
        // wrapper+0x18 (async compile event) and *wrapper (ID3D11*Shader*).
        // A valid in-flight async shader has *wrapper == 0 while wrapper+0x18 is readable;
        // a freed 0x60-byte slab entry has *wrapper == heap freelist pointer (non-zero, invalid vtable).
        if (!is_canonical_aligned_user_ptr(wrapper)) {
            note_bad(kind, wrapper, 0u, 0u);
            return false;
        }
        uintptr_t hdr[4]{};  // +0x00 com, +0x08..+0x18 async event header
        if (!mem::safe_read(wrapper, hdr, sizeof(hdr))) {
            note_bad(kind, wrapper, 0u, 0u);
            return false;
        }
        const uintptr_t com = hdr[0];
        if (com != 0u) {
            uintptr_t vtbl = 0u;
            if (!validate_com_object_safe(com, cfg.cached_vtbls[vtbl_idx], cfg, vtbl)) {
                note_bad(kind, wrapper, com, vtbl);
                return false;
            }
        }
        return true;
    };

    // Batch-read up to 64 entries in a single safe_read (avoids up to 64 kernel syscalls per call),
    // falling back to per-entry reads only if the array sits near an unmapped page boundary.
    Dx11CompilePinEntryRaw batch[64]{};
    const bool have_batch = mem::safe_read(reinterpret_cast<uintptr_t>(entries), batch, sizeof(batch));

    for (size_t i = 0u; i < 64u; ++i) {
        Dx11CompilePinEntryRaw e{};
        if (have_batch) {
            e = batch[i];
        } else if (!mem::safe_read(reinterpret_cast<uintptr_t>(entries + i), &e, sizeof(e))) {
            out_had_corrupt = true;
            break;
        }
        if (e.table_idx == 0xFFFFu) {
            break;
        }

        bool entry_ok = true;
        if (e.kind <= 5u) {
            uintptr_t tbl = 0u;
            uintptr_t base = 0u;
            if (!mem::safe_read(table_ptrs + static_cast<uintptr_t>(e.table_idx) * sizeof(uintptr_t),
                                &tbl, sizeof(tbl)) ||
                !is_canonical_aligned_user_ptr(tbl) ||
                !mem::safe_read(tbl + static_cast<uintptr_t>(e.slot_off), &base, sizeof(base))) {
                note_bad(e.kind, tbl, 0u, 0u);
                entry_ok = false;
            } else {
                const uintptr_t rbx = base + static_cast<uintptr_t>(e.offset);
                if (rbx != 0u) {
                    if (!is_canonical_aligned_user_ptr(rbx)) {
                        note_bad(e.kind, rbx, 0u, 0u);
                        entry_ok = false;
                    } else if (e.kind <= 2u) {
                        uintptr_t wrapper = 0u;
                        if (!mem::safe_read(rbx, &wrapper, sizeof(wrapper)) ||
                            !check_shader_wrapper(e.kind, e.kind, wrapper)) {
                            if (wrapper == 0u && !recorded_first) {
                                note_bad(e.kind, rbx, 0u, 0u);
                            }
                            entry_ok = false;
                        }
                    } else if (e.kind == 3u) {
                        uintptr_t slot3[3]{};  // +0x00 IL com, +0x10 VS wrapper*
                        if (!mem::safe_read(rbx, slot3, sizeof(slot3))) {
                            note_bad(3u, rbx, 0u, 0u);
                            entry_ok = false;
                        } else {
                            uintptr_t il_vtbl = 0u;
                            if (!check_shader_wrapper(3u, 3u, slot3[2])) {
                                entry_ok = false;
                            } else if (slot3[0] != 0u &&
                                       !validate_com_object_safe(slot3[0], cfg.cached_vtbls[4], cfg, il_vtbl)) {
                                note_bad(3u, rbx, slot3[0], il_vtbl);
                                entry_ok = false;
                            }
                        }
                    } else {
                        uintptr_t com = 0u;
                        const size_t cache_idx = (e.kind == 4u) ? 5u : 6u;
                        uintptr_t vtbl = 0u;
                        if (!mem::safe_read(rbx, &com, sizeof(com)) ||
                            (com != 0u && !validate_com_object_safe(com, cfg.cached_vtbls[cache_idx], cfg, vtbl))) {
                            note_bad(e.kind, rbx, com, vtbl);
                            entry_ok = false;
                        }
                    }
                }
            }
        }

        if (entry_ok && out_filtered != nullptr && out_count < max_valid) {
            out_filtered[out_count++] = e;
        }
    }

    if (out_filtered != nullptr && max_filtered > 0u) {
        out_filtered[out_count] = Dx11CompilePinEntryRaw{};  // table_idx = 0xFFFF sentinel
    }
    return out_count;
}

size_t rewrite_state_block_shader_commands(uintptr_t head,
                                           uintptr_t block_begin,
                                           uintptr_t block_end,
                                           const uintptr_t* held_refs,
                                           size_t held_ref_count,
                                           const Dx11StateBlockRewriteConfig& cfg) {
    if (head == 0 || !held_refs || held_ref_count == 0u ||
        !is_canonical_aligned_user_ptr(block_begin) || block_end <= block_begin) {
        return 0u;
    }

    auto is_held_com_ref = [held_refs, held_ref_count](uintptr_t com_ptr) -> bool {
        for (size_t i = 0; i < held_ref_count; ++i) {
            if (held_refs[i] == com_ptr) {
                return true;
            }
        }
        return false;
    };

    size_t rewritten = 0u;
    uintptr_t cmd = head;
    for (size_t step = 0u; step < 128u && cmd != 0u; ++step) {
        if (cmd < block_begin || cmd + 0x10u > block_end || (cmd & 7ull) != 0ull) {
            break;
        }
        const uintptr_t fn = *reinterpret_cast<const uintptr_t*>(cmd + 0x00);
        const uintptr_t next = *reinterpret_cast<const uintptr_t*>(cmd + 0x08);

        size_t slot_off = 0u;
        uintptr_t direct_fn = 0u;
        size_t vtbl_idx = 0u;
        if (cfg.cmd_ps_fn != 0 && fn == cfg.cmd_ps_fn) {
            slot_off = 0x10u;
            direct_fn = cfg.direct_ps_fn;
            vtbl_idx = 2u;
        } else if (cfg.cmd_vs_fn != 0 && fn == cfg.cmd_vs_fn) {
            slot_off = 0x20u;
            direct_fn = cfg.direct_vs_fn;
            vtbl_idx = 3u;
        } else if (cfg.cmd_hs_fn != 0 && fn == cfg.cmd_hs_fn) {
            slot_off = 0x10u;
            direct_fn = cfg.direct_hs_fn;
            vtbl_idx = 1u;
        } else if (cfg.cmd_ds_fn != 0 && fn == cfg.cmd_ds_fn) {
            slot_off = 0x10u;
            direct_fn = cfg.direct_ds_fn;
            vtbl_idx = 0u;
        }

        if (direct_fn != 0u && cmd + slot_off + sizeof(uintptr_t) <= block_end) {
            const uintptr_t slot = *reinterpret_cast<const uintptr_t*>(cmd + slot_off);
            uintptr_t com_ptr = 0;
            if (is_canonical_aligned_user_ptr(slot) &&
                mem::safe_read(slot, &com_ptr, sizeof(com_ptr)) &&
                com_ptr != 0u &&
                is_canonical_aligned_user_ptr(com_ptr) &&
                is_held_com_ref(com_ptr)) {
                uintptr_t vtbl = 0;
                if (mem::safe_read(com_ptr, &vtbl, sizeof(vtbl))) {
                    const uintptr_t cached_v = cfg.cached_vtbls[vtbl_idx];
                    bool vtbl_ok = (cached_v != 0u && vtbl == cached_v) ||
                                   (cfg.d3d11_base != 0u && vtbl >= cfg.d3d11_base && vtbl < cfg.d3d11_end);
                    if (!vtbl_ok) {
                        bool in_any_mod = false;
                        if (!cfg.skip_module_query && is_canonical_aligned_user_ptr(vtbl)) {
                            HMODULE owner = nullptr;
                            in_any_mod = (GetModuleHandleExW(
                                GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                                reinterpret_cast<LPCWSTR>(vtbl), &owner) != FALSE) && (owner != nullptr);
                        }
                        vtbl_ok = is_valid_d3d11_shader_vtable_candidate(
                            vtbl, cached_v, cfg.d3d11_base, cfg.d3d11_end, cfg.game_base, cfg.game_end, in_any_mod);
                    }
                    if (vtbl_ok) {
                        *reinterpret_cast<uintptr_t*>(cmd + slot_off) = com_ptr;
                        *reinterpret_cast<uintptr_t*>(cmd + 0x00) = direct_fn;
                        ++rewritten;
                    }
                }
            }
        }

        cmd = next;
    }
    return rewritten;
}

bool install_dx11_shader_guards() {
    if (g_shader_guards_installed) {
        return true;
    }
    const auto& sym = engine::symbols();
    uintptr_t d3d_b = 0, d3d_e = 0;
    query_module_bounds(GetModuleHandleW(L"d3d11.dll"), d3d_b, d3d_e);
    g_d3d11_base.store(d3d_b, std::memory_order_relaxed);
    g_d3d11_end.store(d3d_e, std::memory_order_relaxed);
    g_game_base.store(sym.module_base, std::memory_order_relaxed);
    g_game_end.store(sym.module_end, std::memory_order_relaxed);
    g_cmd_ps_va.store(sym.dx11_cmd_ps_set_shader_fn, std::memory_order_relaxed);
    g_cmd_vs_va.store(sym.dx11_cmd_vs_set_shader_fn, std::memory_order_relaxed);
    g_cmd_hs_va.store(sym.dx11_cmd_hs_set_shader_fn, std::memory_order_relaxed);
    g_cmd_ds_va.store(sym.dx11_cmd_ds_set_shader_fn, std::memory_order_relaxed);
    g_pass1_alloc_va.store(sym.dx11_pass1_alloc_fn, std::memory_order_relaxed);
    g_pass2_alloc_va.store(sym.dx11_pass2_alloc_fn, std::memory_order_relaxed);

    int hooked = 0;
    auto hook_one = [&](uintptr_t va, void* detour, void*& tgt_out, Dx11CmdShaderFn& orig_out, const char* label) {
        if (va == 0) {
            return;
        }
        void* tgt = reinterpret_cast<void*>(va);
        const MH_STATUS st_c = MH_CreateHook(tgt, detour, reinterpret_cast<void**>(&orig_out));
        const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(tgt) : st_c;
        if (st_c == MH_OK && st_e == MH_OK) {
            tgt_out = tgt;
            ++hooked;
        } else {
            log::write("dx11_guard: MinHook failed for %s at %p (create=%s enable=%s)",
                       label, tgt, MH_StatusToString(st_c), MH_StatusToString(st_e));
        }
    };

    hook_one(sym.dx11_cmd_ps_set_shader_fn, reinterpret_cast<void*>(&detour_cmd_ps_set_shader),
             g_cmd_ps_target, g_orig_cmd_ps, "PSSetShader");
    hook_one(sym.dx11_cmd_vs_set_shader_fn, reinterpret_cast<void*>(&detour_cmd_vs_set_shader),
             g_cmd_vs_target, g_orig_cmd_vs, "VSSetShader");
    hook_one(sym.dx11_cmd_hs_set_shader_fn, reinterpret_cast<void*>(&detour_cmd_hs_set_shader),
             g_cmd_hs_target, g_orig_cmd_hs, "HSSetShader");
    hook_one(sym.dx11_cmd_ds_set_shader_fn, reinterpret_cast<void*>(&detour_cmd_ds_set_shader),
             g_cmd_ds_target, g_orig_cmd_ds, "DSSetShader");

    bool emit_pinned = false;
    if (sym.dx11_emit_state_block_fn != 0 &&
        sym.dx11_pass1_alloc_fn != 0 &&
        sym.dx11_pass2_alloc_fn != 0) {
        void* tgt = reinterpret_cast<void*>(sym.dx11_emit_state_block_fn);
        if (MH_CreateHook(tgt, reinterpret_cast<void*>(&detour_emit_state_block),
                          reinterpret_cast<void**>(&g_orig_emit_state_block)) == MH_OK &&
            MH_EnableHook(tgt) == MH_OK) {
            g_emit_state_block_target = tgt;
            emit_pinned = true;
        } else {
            log::write("dx11_guard: MinHook failed for EmitStateBlock at %p", tgt);
        }
    }

    bool compile_pin_guarded = false;
    if (sym.dx11_compile_and_pin_fn != 0) {
        void* tgt = reinterpret_cast<void*>(sym.dx11_compile_and_pin_fn);
        if (MH_CreateHook(tgt, reinterpret_cast<void*>(&detour_compile_and_pin_state_block),
                          reinterpret_cast<void**>(&g_orig_compile_and_pin)) == MH_OK &&
            MH_EnableHook(tgt) == MH_OK) {
            g_compile_and_pin_target = tgt;
            compile_pin_guarded = true;
        } else {
            log::write("dx11_guard: MinHook failed for CompileAndPinStateBlock at %p", tgt);
        }
    }

    if (hooked > 0 || emit_pinned || compile_pin_guarded) {
        if (emit_pinned) {
            // Pin our own proxy DLL in-process so Frostbite's cached Dx11StateTransitionBlock
            // direct shader command pointers can never dangle even if FreeLibrary is called.
            HMODULE pinned_self = nullptr;
            GetModuleHandleExW(
                GET_MODULE_HANDLE_EX_FLAG_PIN | GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
                reinterpret_cast<LPCWSTR>(&install_dx11_shader_guards),
                &pinned_self);
        }
        g_shader_guards_installed = true;
        log::write("dx11_guard: installed %d command guard(s) + direct COM shader pinning=%d + compile_pin_guard=%d (d3d11=0x%llX..0x%llX)",
                   hooked,
                   emit_pinned ? 1 : 0,
                   compile_pin_guarded ? 1 : 0,
                   static_cast<unsigned long long>(d3d_b),
                   static_cast<unsigned long long>(d3d_e));
        return true;
    }
    return false;
}

void remove_dx11_shader_guards() {
    if (!g_shader_guards_installed) {
        return;
    }
    auto unhook_one = [](void*& tgt) {
        if (tgt) {
            MH_DisableHook(tgt);
            MH_RemoveHook(tgt);
            tgt = nullptr;
        }
    };
    unhook_one(g_compile_and_pin_target);
    unhook_one(g_emit_state_block_target);
    unhook_one(g_cmd_ps_target);
    unhook_one(g_cmd_vs_target);
    unhook_one(g_cmd_hs_target);
    unhook_one(g_cmd_ds_target);
    g_shader_guards_installed = false;
}

bool install_client_state_hook() {
    if (g_client_state_hook_installed) {
        return true;
    }
    const auto& sym = engine::symbols();
    if (sym.client_enter_state_fn == 0) {
        log::write("client_state_hook: skipped (Client::enterState AOB not resolved)");
        return false;
    }
    void* tgt = reinterpret_cast<void*>(sym.client_enter_state_fn);
    const MH_STATUS st_c = MH_CreateHook(tgt, reinterpret_cast<void*>(&detour_client_enter_state),
                                         reinterpret_cast<void**>(&g_orig_client_enter_state));
    const MH_STATUS st_e = (st_c == MH_OK) ? MH_EnableHook(tgt) : st_c;
    if (st_c != MH_OK || st_e != MH_OK) {
        log::write("client_state_hook: MinHook failed at %p (create=%s enable=%s)",
                   tgt, MH_StatusToString(st_c), MH_StatusToString(st_e));
        return false;
    }
    g_client_enter_state_target = tgt;
    g_client_state_hook_installed = true;
    log::write("client_state_hook: installed Client::enterState hook at %p (static startup)", tgt);
    return true;
}

void remove_client_state_hook() {
    if (!g_client_state_hook_installed) {
        return;
    }
    if (g_client_enter_state_target) {
        MH_DisableHook(g_client_enter_state_target);
        MH_RemoveHook(g_client_enter_state_target);
        g_client_enter_state_target = nullptr;
    }
    g_client_state_hook_installed = false;
}

uint64_t get_guarded_invalid_shader_count() {
    return g_guarded_invalid_shaders.load(std::memory_order_relaxed);
}

uint64_t get_pinned_direct_shader_count() {
    return g_pinned_direct_shaders.load(std::memory_order_relaxed);
}

void set_present_force_no_vsync(bool enable) {
    g_force_no_vsync.store(enable, std::memory_order_relaxed);
}

void set_present_input_guard(bool block_console_keys, bool block_menu_keys) {
    g_block_console_keys.store(block_console_keys, std::memory_order_relaxed);
    g_block_menu_keys.store(block_menu_keys, std::memory_order_relaxed);
}

bool should_subclass_game_window(bool block_console_keys, bool block_menu_keys) {
    return block_console_keys || block_menu_keys;
}

WndProcGuardAction compute_wndproc_guard_action(bool want_guard, bool already_installed, bool same_hwnd) {
    if (!want_guard) {
        return WndProcGuardAction::None;
    }
    if (already_installed && same_hwnd) {
        return WndProcGuardAction::None;
    }
    return WndProcGuardAction::Install;
}

bool should_block_game_window_message(unsigned int msg,
                                      uintptr_t wparam,
                                      intptr_t lparam,
                                      bool block_console_keys,
                                      bool block_menu_keys) {
    if (!block_console_keys && !block_menu_keys) {
        return false;
    }
    if (msg == WM_CHAR || msg == WM_DEADCHAR) {
        if (block_console_keys &&
            (wparam == '^' || wparam == 0xB0u || wparam == '`' || wparam == '~')) {
            return true;
        }
        if (block_menu_keys &&
            (wparam == '\r' || wparam == '\b' || wparam == 0x1Bu)) {
            return true;
        }
        return false;
    }
    // NEVER block WM_KEYUP / WM_SYSKEYUP! If F6/F8 KEYDOWN reached Frostbite's KeyboardDevice
    // before game_wnd_proc latched (10ms later on Present), swallowing its KEYUP leaves that key
    // permanently "held down" in Frostbite. Frostbite's PlayerUiInputMode (0x141CD4CA0) scans all
    // 255 keys every UI frame and slams the UI back from Gamepad Mode to Mouse/KB Mode 11ms after
    // every pad press, permanently breaking Respawn/Victory/Main Menu stick navigation. Orphan
    // KEYUPs are safely ignored by DiceUIInputManager (0x14042E390) and idempotently clear key state.
    if (msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN) {
        const uint32_t scan_code = static_cast<uint32_t>((static_cast<uintptr_t>(lparam) >> 16) & 0xFFu);
        if (block_console_keys && (is_console_toggle_vk_or_scancode(wparam, scan_code) || is_vr_hotkey_vk(wparam))) {
            return true;
        }
        if (block_menu_keys && is_menu_nav_vk(wparam)) {
            return true;
        }
    }
    return false;
}

bool should_block_raw_keyboard_input(uint16_t make_code,
                                     uint16_t vkey,
                                     uint16_t flags,
                                     bool block_console_keys,
                                     bool block_menu_keys) {
    // NEVER block RawInput key releases (RI_KEY_BREAK) so Frostbite's Win32Keyboard (0x1411E3DD2)
    // can never get stuck with a permanently held F6/F8/menu key (see 0x141CD4D70).
    if ((flags & RI_KEY_BREAK) != 0u) {
        return false;
    }
    if (block_console_keys && (is_console_toggle_vk_or_scancode(vkey, make_code) || is_vr_hotkey_vk(vkey))) {
        return true;
    }
    if (block_menu_keys && is_menu_nav_vk(vkey)) {
        return true;
    }
    return false;
}

uint64_t get_present_count() {
    return g_present_count.load(std::memory_order_relaxed);
}

bool is_dx12_runtime_detected() {
    return g_dx12_runtime_detected.load(std::memory_order_acquire);
}

double get_avg_dxgi_present_ms() {
    return static_cast<double>(g_dxgi_present_ms.load(std::memory_order_relaxed));
}

bool is_game_window_focused() {
    const HWND hwnd = g_game_hwnd.load(std::memory_order_acquire);
    if (hwnd == nullptr || !IsWindow(hwnd)) {
        return true;
    }
    return GetForegroundWindow() == hwnd;
}

bool request_game_window_focus() {
    const HWND hwnd = g_game_hwnd.load(std::memory_order_acquire);
    if (hwnd == nullptr || !IsWindow(hwnd)) {
        return false;
    }
    if (GetForegroundWindow() == hwnd) {
        return true;
    }
    if (IsIconic(hwnd)) {
        ShowWindowAsync(hwnd, SW_RESTORE);
    }
    BringWindowToTop(hwnd);
    SetForegroundWindow(hwnd);
    return GetForegroundWindow() == hwnd;
}

bool request_game_window_close() {
    const HWND hwnd = g_game_hwnd.load(std::memory_order_acquire);
    if (hwnd == nullptr || !IsWindow(hwnd)) {
        return false;
    }
    return PostMessageW(hwnd, WM_CLOSE, 0, 0) != FALSE;
}

bool send_escape_key_pulse() {
    const HWND hwnd = g_game_hwnd.load(std::memory_order_acquire);
    if (hwnd == nullptr || !IsWindow(hwnd) || GetForegroundWindow() != hwnd) {
        return false;
    }
    INPUT in[2]{};
    in[0].type = INPUT_KEYBOARD;
    in[0].ki.wVk = VK_ESCAPE;
    in[0].ki.wScan = 0x01;
    in[0].ki.dwFlags = 0;
    in[1].type = INPUT_KEYBOARD;
    in[1].ki.wVk = VK_ESCAPE;
    in[1].ki.wScan = 0x01;
    in[1].ki.dwFlags = KEYEVENTF_KEYUP;
    return SendInput(2, in, sizeof(INPUT)) == 2u;
}

namespace {
std::mutex g_cursor_track_mutex;
POINT g_last_cursor_pt{0, 0};
bool g_have_last_cursor_pt = false;
uint64_t g_last_cursor_move_ms = 0;
}  // namespace

bool is_game_cursor_visible() {
    CURSORINFO ci{};
    ci.cbSize = sizeof(ci);
    if (GetCursorInfo(&ci) == FALSE) {
        return false;
    }
    const bool visible = ((ci.flags & CURSOR_SHOWING) != 0) && (ci.hCursor != nullptr);
    if (visible) {
        const uint64_t now = GetTickCount64();
        std::lock_guard<std::mutex> lock(g_cursor_track_mutex);
        if (!g_have_last_cursor_pt) {
            g_last_cursor_pt = ci.ptScreenPos;
            g_have_last_cursor_pt = true;
            g_last_cursor_move_ms = 0;
        } else if (std::abs(ci.ptScreenPos.x - g_last_cursor_pt.x) > 2 ||
                   std::abs(ci.ptScreenPos.y - g_last_cursor_pt.y) > 2) {
            g_last_cursor_pt = ci.ptScreenPos;
            g_last_cursor_move_ms = now;
        }
    }
    return visible;
}

bool should_park_cursor_for_gamepad(bool window_focused,
                                    bool cursor_visible,
                                    bool cursor_in_active_area,
                                    uint64_t cursor_idle_ms) {
    return window_focused && cursor_visible && cursor_in_active_area && cursor_idle_ms >= 800ull;
}

bool park_cursor_for_gamepad_menu(uint64_t now_ms) {
    const HWND hwnd = g_game_hwnd.load(std::memory_order_acquire);
    if (hwnd == nullptr || !IsWindow(hwnd) || GetForegroundWindow() != hwnd) {
        return false;
    }
    CURSORINFO ci{};
    ci.cbSize = sizeof(ci);
    if (GetCursorInfo(&ci) == FALSE) {
        return false;
    }
    const bool visible = ((ci.flags & CURSOR_SHOWING) != 0) && (ci.hCursor != nullptr);
    RECT rc{};
    if (!visible || GetClientRect(hwnd, &rc) == FALSE || rc.right <= 64 || rc.bottom <= 64) {
        return false;
    }
    POINT client_pt = ci.ptScreenPos;
    if (ScreenToClient(hwnd, &client_pt) == FALSE) {
        return false;
    }
    const bool in_active_area =
        (client_pt.x > 16 || client_pt.y > 16) &&
        client_pt.x >= 0 && client_pt.y >= 0 &&
        client_pt.x < rc.right && client_pt.y < rc.bottom;

    uint64_t idle_ms = 1000ull;
    {
        std::lock_guard<std::mutex> lock(g_cursor_track_mutex);
        if (g_last_cursor_move_ms > 0) {
            idle_ms = (now_ms >= g_last_cursor_move_ms) ? (now_ms - g_last_cursor_move_ms) : 0ull;
        }
    }
    if (!should_park_cursor_for_gamepad(true, visible, in_active_area, idle_ms)) {
        return false;
    }
    POINT park_pt{2, 2};
    if (ClientToScreen(hwnd, &park_pt) == FALSE) {
        return false;
    }
    // Move the visible idle cursor to empty client corner (2, 2) so Frostbite's UI stops hovering
    // center tiles; PlayerUiInputMode (0x141CD4CA0) only leaves Gamepad Mode on mouse button clicks
    // or keyboard keys, never on WM_MOUSEMOVE.
    if (SetCursorPos(park_pt.x, park_pt.y) == FALSE) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(g_cursor_track_mutex);
        g_last_cursor_pt = park_pt;
        g_have_last_cursor_pt = true;
    }
    return true;
}

}  // namespace swbf2vr::hooks
