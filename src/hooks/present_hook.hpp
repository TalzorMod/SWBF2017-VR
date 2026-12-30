#pragma once

#include <d3d11.h>
#include <dxgi.h>
#include <cstdint>
#include <functional>

namespace swbf2vr::hooks {

using PresentCallback = std::function<void(IDXGISwapChain*, ID3D11Device*, ID3D11DeviceContext*)>;
using ResizeCallback = std::function<void(IDXGISwapChain*, UINT, UINT)>;
using WindowClosingCallback = void (*)(unsigned int msg);

bool install_present_hook(PresentCallback on_present,
                          ResizeCallback on_resize,
                          PresentCallback on_post_present = nullptr,
                          WindowClosingCallback on_window_closing = nullptr);
void remove_present_hook();
bool install_dx11_shader_guards();
void remove_dx11_shader_guards();
bool install_client_state_hook();
void remove_client_state_hook();
uint64_t get_guarded_invalid_shader_count();
uint64_t get_pinned_direct_shader_count();
bool is_canonical_aligned_user_ptr(uintptr_t ptr);
bool is_valid_d3d11_shader_vtable_candidate(uintptr_t vtbl,
                                            uintptr_t cached_vtbl,
                                            uintptr_t d3d11_base,
                                            uintptr_t d3d11_end,
                                            uintptr_t game_base,
                                            uintptr_t game_end,
                                            bool in_any_loaded_module);

struct Dx11StateBlockRewriteConfig {
    uintptr_t cmd_ps_fn = 0;
    uintptr_t cmd_vs_fn = 0;
    uintptr_t cmd_hs_fn = 0;
    uintptr_t cmd_ds_fn = 0;
    uintptr_t direct_ps_fn = 0;
    uintptr_t direct_vs_fn = 0;
    uintptr_t direct_hs_fn = 0;
    uintptr_t direct_ds_fn = 0;
    uintptr_t d3d11_base = 0;
    uintptr_t d3d11_end = 0;
    uintptr_t game_base = 0;
    uintptr_t game_end = 0;
    // Cached COM vtables indexed as: 0=DS, 1=HS, 2=PS, 3=VS (fast path for overlay-wrapped COM).
    uintptr_t cached_vtbls[4]{};
    bool skip_module_query = false;
};

struct Dx11EmitStateBlockSanitizeConfig {
    uintptr_t d3d11_base = 0;
    uintptr_t d3d11_end = 0;
    uintptr_t game_base = 0;
    uintptr_t game_end = 0;
    // Cached COM vtables indexed as: 0=DS, 1=HS, 2=PS, 3=VS, 4=InputLayout, 5=Blend, 6=DepthStencil.
    uintptr_t cached_vtbls[7]{};
    bool skip_module_query = false;
};

struct Dx11SanitizedSlotReport {
    uint32_t slot_index = 0;
    uintptr_t wrapper_ptr = 0;
    uintptr_t com_ptr = 0;
    uintptr_t vtbl_ptr = 0;
};

struct Dx11CompilePinEntryRaw {
    uint16_t table_idx = 0xFFFFu;  // +0x00 (0xFFFF = sentinel end)
    uint16_t slot_off = 0u;        // +0x02 (byte offset inside table_ptrs[table_idx])
    uint16_t aux = 0u;             // +0x04
    uint16_t kind = 0u;            // +0x06 (0..2=DS/HS/PS wrapper*, 3=VS wrapper*+IL, 4..5=Blend/DSS)
    uint32_t offset = 0u;          // +0x08 (byte offset added to *(table_ptrs[table_idx] + slot_off))
};
static_assert(sizeof(Dx11CompilePinEntryRaw) == 12u, "Frostbite CompileAndPinStateBlock entry must be 12 bytes");

size_t sanitize_emit_state_block_desc(uintptr_t ctx_desc,
                                      const Dx11EmitStateBlockSanitizeConfig& cfg,
                                      Dx11SanitizedSlotReport* first_report = nullptr,
                                      uintptr_t* out_discovered_vtbls = nullptr);

size_t filter_compile_and_pin_entries(const Dx11CompilePinEntryRaw* entries,
                                      uintptr_t table_ptrs,
                                      const Dx11EmitStateBlockSanitizeConfig& cfg,
                                      Dx11CompilePinEntryRaw* out_filtered,
                                      size_t max_filtered,
                                      bool& out_had_corrupt,
                                      Dx11SanitizedSlotReport* first_report = nullptr);

size_t rewrite_state_block_shader_commands(uintptr_t head,
                                           uintptr_t block_begin,
                                           uintptr_t block_end,
                                           const uintptr_t* held_refs,
                                           size_t held_ref_count,
                                           const Dx11StateBlockRewriteConfig& cfg);
void set_present_force_no_vsync(bool enable);
void set_present_input_guard(bool block_console_keys, bool block_menu_keys);
enum class WndProcGuardAction : int {
    None = 0,
    Install = 1,
};

bool should_subclass_game_window(bool block_console_keys, bool block_menu_keys);
WndProcGuardAction compute_wndproc_guard_action(bool want_guard, bool already_installed, bool same_hwnd);
bool should_block_game_window_message(unsigned int msg,
                                      uintptr_t wparam,
                                      intptr_t lparam,
                                      bool block_console_keys,
                                      bool block_menu_keys);
bool should_block_raw_keyboard_input(uint16_t make_code,
                                     uint16_t vkey,
                                     uint16_t flags,
                                     bool block_console_keys,
                                     bool block_menu_keys);
uint64_t get_present_count();
bool is_dx12_runtime_detected();
double get_avg_dxgi_present_ms();
bool is_game_window_focused();
bool request_game_window_focus();
bool request_game_window_close();
bool send_escape_key_pulse();
bool is_game_cursor_visible();
bool should_park_cursor_for_gamepad(bool window_focused,
                                    bool cursor_visible,
                                    bool cursor_in_active_area,
                                    uint64_t cursor_idle_ms);
bool park_cursor_for_gamepad_menu(uint64_t now_ms);

}  // namespace swbf2vr::hooks
