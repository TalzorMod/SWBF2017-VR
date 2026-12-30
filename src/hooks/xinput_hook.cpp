#include "hooks/xinput_hook.hpp"

#include "common/log.hpp"

#include <windows.h>
#include <xinput.h>
#include <MinHook.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace swbf2vr::hooks {

namespace {

using XInputGetStateFn = DWORD(WINAPI*)(DWORD, XINPUT_STATE*);
using XInputSetStateFn = DWORD(WINAPI*)(DWORD, XINPUT_VIBRATION*);
using XInputGetCapsFn = DWORD(WINAPI*)(DWORD, DWORD, XINPUT_CAPABILITIES*);

constexpr size_t kMaxXInputHooks = 3;

struct HookSlot {
    void* target = nullptr;
    std::atomic<XInputGetStateFn> orig{nullptr};
    bool installed = false;
};

struct SetStateHookSlot {
    void* target = nullptr;
    std::atomic<XInputSetStateFn> orig{nullptr};
    bool installed = false;
};

struct CapsHookSlot {
    void* target = nullptr;
    std::atomic<XInputGetCapsFn> orig{nullptr};
    bool installed = false;
};

std::array<HookSlot, kMaxXInputHooks> g_hooks{};
std::array<SetStateHookSlot, kMaxXInputHooks> g_set_hooks{};
std::array<CapsHookSlot, kMaxXInputHooks> g_caps_hooks{};
std::mutex g_hook_mutex;
std::mutex g_state_mutex;
xr::ControllerState g_latest_state{};
xr::XInputMappingOptions g_mapping_opts{};
bool g_was_virtual_emitting = false;
uint32_t g_neutral_flush_remaining = 0u;
std::atomic<bool> g_virtual_enabled{true};
std::atomic<bool> g_virtual_active{false};
std::atomic<DWORD> g_packet_counter{1};
uint64_t g_pulse_bit_until_ms[16]{};  // Guarded by g_state_mutex; per-bit expiry prevents short pulses cancelling 750ms 1P/3P toggle
std::atomic<bool> g_logged_get_state_once{false};
std::atomic<bool> g_logged_get_caps_once{false};
std::atomic<bool> g_logged_first_vpad_btn{false};
std::atomic<bool> g_logged_first_vpad_dpad{false};
std::atomic<bool> g_logged_first_vpad_lstick{false};
std::atomic<bool> g_logged_first_vpad_rstick{false};
std::atomic<uint64_t> g_xinput_polls{0};
std::atomic<uint64_t> g_xinput_button_polls{0};
std::atomic<uint16_t> g_last_xinput_buttons{0};

std::mutex g_rumble_mutex;
float g_game_rumble_left = 0.0f;
float g_game_rumble_right = 0.0f;
uint64_t g_game_rumble_ms = 0;
float g_pulse_haptic_amp[2]{0.0f, 0.0f};
uint64_t g_pulse_haptic_until_ms[2]{0, 0};
std::atomic<uint64_t> g_rumble_packets{0};

DWORD handle_xinput_get_state(XInputGetStateFn orig, DWORD user_index, XINPUT_STATE* state) {
    XINPUT_STATE physical{};
    const DWORD phys_res = orig ? orig(user_index, &physical) : ERROR_DEVICE_NOT_CONNECTED;

    if (user_index != 0 || !g_virtual_enabled.load(std::memory_order_relaxed) || state == nullptr) {
        if (state != nullptr && phys_res == ERROR_SUCCESS) {
            *state = physical;
        }
        return phys_res;
    }

    if (!g_logged_get_state_once.exchange(true, std::memory_order_relaxed)) {
        log::write("xinput_hook: game polled XInputGetState(0) (phys_res=%lu, virtual_active=%d)",
                   static_cast<unsigned long>(phys_res),
                   g_virtual_active.load(std::memory_order_relaxed) ? 1 : 0);
    }
    g_xinput_polls.fetch_add(1, std::memory_order_relaxed);

    xr::ControllerState xr_state{};
    xr::XInputMappingOptions map_opts{};
    WORD pulse = 0;
    bool emitting_now = false;
    bool inc_packet = false;
    {
        const uint64_t now_ms = GetTickCount64();
        std::lock_guard<std::mutex> lock(g_state_mutex);
        xr_state = g_latest_state;
        map_opts = g_mapping_opts;
        for (unsigned bit = 0; bit < 16u; ++bit) {
            if (now_ms < g_pulse_bit_until_ms[bit]) {
                pulse = static_cast<WORD>(pulse | (1u << bit));
            }
        }
        emitting_now = xr_state.active || (pulse != 0);
        inc_packet = should_increment_xinput_packet(
            emitting_now, g_was_virtual_emitting, g_neutral_flush_remaining);
    }

    // SWBF2 (2017) probes XInputGetState(0) ONCE during startup before DX11 Present / OpenXR
    // begins, and permanently ignores slot 0 if it returns ERROR_DEVICE_NOT_CONNECTED!
    // Always report slot 0 connected (neutral gamepad until OpenXR starts publishing poses/inputs),
    // and emit 2 trailing packet-number increments on active -> inactive transitions so Frostbite's
    // stick/button state machine (0x1411EA668) always finishes its 0xFFFF -> 0 idle reset.
    if (!emitting_now) {
        if (phys_res == ERROR_SUCCESS) {
            *state = physical;
            if (inc_packet) {
                state->dwPacketNumber =
                    physical.dwPacketNumber + g_packet_counter.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            std::memset(state, 0, sizeof(*state));
            state->dwPacketNumber = inc_packet
                ? g_packet_counter.fetch_add(1, std::memory_order_relaxed)
                : g_packet_counter.load(std::memory_order_relaxed);
        }
        return ERROR_SUCCESS;
    }

    XINPUT_GAMEPAD vpad = xr_state.active ? xr::map_to_xinput(xr_state, map_opts) : XINPUT_GAMEPAD{};
    vpad.wButtons |= pulse;
    if (phys_res == ERROR_SUCCESS) {
        XINPUT_GAMEPAD merged = physical.Gamepad;
        merged.wButtons |= vpad.wButtons;
        merged.bLeftTrigger = std::max(merged.bLeftTrigger, vpad.bLeftTrigger);
        merged.bRightTrigger = std::max(merged.bRightTrigger, vpad.bRightTrigger);
        if (std::abs(vpad.sThumbLX) > std::abs(merged.sThumbLX)) merged.sThumbLX = vpad.sThumbLX;
        if (std::abs(vpad.sThumbLY) > std::abs(merged.sThumbLY)) merged.sThumbLY = vpad.sThumbLY;
        if (std::abs(vpad.sThumbRX) > std::abs(merged.sThumbRX)) merged.sThumbRX = vpad.sThumbRX;
        if (std::abs(vpad.sThumbRY) > std::abs(merged.sThumbRY)) merged.sThumbRY = vpad.sThumbRY;
        if (map_opts.lock_look_pitch) merged.sThumbRY = 0;
        state->Gamepad = merged;
        state->dwPacketNumber = physical.dwPacketNumber + g_packet_counter.fetch_add(1, std::memory_order_relaxed);
    } else {
        state->Gamepad = vpad;
        state->dwPacketNumber = g_packet_counter.fetch_add(1, std::memory_order_relaxed);
    }
    const auto& out_gp = state->Gamepad;
    if (out_gp.wButtons != 0) {
        g_xinput_button_polls.fetch_add(1, std::memory_order_relaxed);
        g_last_xinput_buttons.store(out_gp.wButtons, std::memory_order_relaxed);
        if (!g_logged_first_vpad_btn.exchange(true, std::memory_order_relaxed)) {
            log::write("xinput_hook: first button delivered (phys=%lu btn=0x%04X L=(%d,%d) R=(%d,%d) pkt=%lu)",
                       static_cast<unsigned long>(phys_res), static_cast<unsigned>(out_gp.wButtons),
                       static_cast<int>(out_gp.sThumbLX), static_cast<int>(out_gp.sThumbLY),
                       static_cast<int>(out_gp.sThumbRX), static_cast<int>(out_gp.sThumbRY),
                       static_cast<unsigned long>(state->dwPacketNumber));
        }
        if ((out_gp.wButtons & 0x000Fu) != 0 &&
            !g_logged_first_vpad_dpad.exchange(true, std::memory_order_relaxed)) {
            log::write("xinput_hook: first DPAD delivered (phys=%lu btn=0x%04X L=(%d,%d) R=(%d,%d) pkt=%lu)",
                       static_cast<unsigned long>(phys_res), static_cast<unsigned>(out_gp.wButtons),
                       static_cast<int>(out_gp.sThumbLX), static_cast<int>(out_gp.sThumbLY),
                       static_cast<int>(out_gp.sThumbRX), static_cast<int>(out_gp.sThumbRY),
                       static_cast<unsigned long>(state->dwPacketNumber));
        }
    }
    if ((std::abs(out_gp.sThumbLX) > 6000 || std::abs(out_gp.sThumbLY) > 6000) &&
        !g_logged_first_vpad_lstick.exchange(true, std::memory_order_relaxed)) {
        log::write("xinput_hook: first LEFT stick delivered (phys=%lu btn=0x%04X L=(%d,%d) R=(%d,%d) pkt=%lu)",
                   static_cast<unsigned long>(phys_res), static_cast<unsigned>(out_gp.wButtons),
                   static_cast<int>(out_gp.sThumbLX), static_cast<int>(out_gp.sThumbLY),
                   static_cast<int>(out_gp.sThumbRX), static_cast<int>(out_gp.sThumbRY),
                   static_cast<unsigned long>(state->dwPacketNumber));
    }
    if ((std::abs(out_gp.sThumbRX) > 6000 || std::abs(out_gp.sThumbRY) > 6000) &&
        !g_logged_first_vpad_rstick.exchange(true, std::memory_order_relaxed)) {
        log::write("xinput_hook: first RIGHT stick delivered (phys=%lu btn=0x%04X L=(%d,%d) R=(%d,%d) pkt=%lu)",
                   static_cast<unsigned long>(phys_res), static_cast<unsigned>(out_gp.wButtons),
                   static_cast<int>(out_gp.sThumbLX), static_cast<int>(out_gp.sThumbLY),
                   static_cast<int>(out_gp.sThumbRX), static_cast<int>(out_gp.sThumbRY),
                   static_cast<unsigned long>(state->dwPacketNumber));
    }
    return ERROR_SUCCESS;
}

template <size_t SlotIdx>
DWORD WINAPI detour_xinput_slot(DWORD user_index, XINPUT_STATE* state) {
    return handle_xinput_get_state(g_hooks[SlotIdx].orig.load(std::memory_order_acquire), user_index, state);
}

DWORD handle_xinput_get_caps(XInputGetCapsFn orig, DWORD user_index, DWORD flags, XINPUT_CAPABILITIES* caps) {
    const DWORD phys_res = orig ? orig(user_index, flags, caps) : ERROR_DEVICE_NOT_CONNECTED;
    if (user_index != 0 || caps == nullptr || !g_virtual_enabled.load(std::memory_order_relaxed)) {
        return phys_res;
    }

    if (!g_logged_get_caps_once.exchange(true, std::memory_order_relaxed)) {
        log::write("xinput_hook: game queried XInputGetCapabilities(0, flags=0x%lX) (phys_res=%lu)",
                   static_cast<unsigned long>(flags), static_cast<unsigned long>(phys_res));
    }

    if (phys_res == ERROR_SUCCESS) {
        return ERROR_SUCCESS;
    }

    std::memset(caps, 0, sizeof(*caps));
    caps->Type = XINPUT_DEVTYPE_GAMEPAD;
    caps->SubType = XINPUT_DEVSUBTYPE_GAMEPAD;
    caps->Flags = 0;
    caps->Gamepad.wButtons = 0xF3FFu;
    caps->Gamepad.bLeftTrigger = 0xFFu;
    caps->Gamepad.bRightTrigger = 0xFFu;
    caps->Gamepad.sThumbLX = static_cast<SHORT>(0xFFC0);
    caps->Gamepad.sThumbLY = static_cast<SHORT>(0xFFC0);
    caps->Gamepad.sThumbRX = static_cast<SHORT>(0xFFC0);
    caps->Gamepad.sThumbRY = static_cast<SHORT>(0xFFC0);
    caps->Vibration.wLeftMotorSpeed = 0xFFFFu;
    caps->Vibration.wRightMotorSpeed = 0xFFFFu;
    return ERROR_SUCCESS;
}

template <size_t SlotIdx>
DWORD WINAPI detour_xinput_caps_slot(DWORD user_index, DWORD flags, XINPUT_CAPABILITIES* caps) {
    return handle_xinput_get_caps(g_caps_hooks[SlotIdx].orig.load(std::memory_order_acquire), user_index, flags, caps);
}

DWORD handle_xinput_set_state(XInputSetStateFn orig, DWORD user_index, XINPUT_VIBRATION* vibration) {
    const DWORD phys_res = orig ? orig(user_index, vibration) : ERROR_DEVICE_NOT_CONNECTED;
    if (user_index != 0 || vibration == nullptr || !g_virtual_enabled.load(std::memory_order_relaxed)) {
        return phys_res;
    }

    const float left = std::clamp(static_cast<float>(vibration->wLeftMotorSpeed) / 65535.0f, 0.0f, 1.0f);
    const float right = std::clamp(static_cast<float>(vibration->wRightMotorSpeed) / 65535.0f, 0.0f, 1.0f);
    {
        std::lock_guard<std::mutex> lock(g_rumble_mutex);
        g_game_rumble_left = left;
        g_game_rumble_right = right;
        g_game_rumble_ms = GetTickCount64();
    }
    if (left > 0.005f || right > 0.005f) {
        g_rumble_packets.fetch_add(1, std::memory_order_relaxed);
    }

    if (phys_res != ERROR_SUCCESS) {
        return ERROR_SUCCESS;
    }
    return phys_res;
}

template <size_t SlotIdx>
DWORD WINAPI detour_xinput_set_slot(DWORD user_index, XINPUT_VIBRATION* vibration) {
    return handle_xinput_set_state(g_set_hooks[SlotIdx].orig.load(std::memory_order_acquire), user_index, vibration);
}

void try_hook_dll(size_t slot_idx,
                  const wchar_t* dll_name,
                  void* get_detour_fn,
                  void* set_detour_fn,
                  void* caps_detour_fn) {
    HMODULE mod = GetModuleHandleW(dll_name);
    if (mod == nullptr) {
        mod = LoadLibraryW(dll_name);
    }
    if (mod == nullptr) {
        return;
    }
    void* fn = reinterpret_cast<void*>(GetProcAddress(mod, "XInputGetState"));
    if (fn != nullptr) {
        bool dup = false;
        for (const auto& existing : g_hooks) {
            if (existing.installed && existing.target == fn) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            XInputGetStateFn orig_fn = nullptr;
            if (MH_CreateHook(fn, get_detour_fn, reinterpret_cast<void**>(&orig_fn)) == MH_OK) {
                g_hooks[slot_idx].target = fn;
                g_hooks[slot_idx].orig.store(orig_fn, std::memory_order_release);
                if (MH_EnableHook(fn) == MH_OK) {
                    g_hooks[slot_idx].installed = true;
                    log::write("xinput_hook: hooked %ls!XInputGetState at %p (slot %zu)", dll_name, fn, slot_idx);
                } else {
                    MH_RemoveHook(fn);
                    g_hooks[slot_idx].target = nullptr;
                    g_hooks[slot_idx].orig.store(nullptr, std::memory_order_release);
                }
            }
        }
    }

    void* set_fn = reinterpret_cast<void*>(GetProcAddress(mod, "XInputSetState"));
    if (set_fn != nullptr) {
        bool dup = false;
        for (const auto& existing : g_set_hooks) {
            if (existing.installed && existing.target == set_fn) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            XInputSetStateFn orig_set = nullptr;
            if (MH_CreateHook(set_fn, set_detour_fn, reinterpret_cast<void**>(&orig_set)) == MH_OK) {
                g_set_hooks[slot_idx].target = set_fn;
                g_set_hooks[slot_idx].orig.store(orig_set, std::memory_order_release);
                if (MH_EnableHook(set_fn) == MH_OK) {
                    g_set_hooks[slot_idx].installed = true;
                    log::write("xinput_hook: hooked %ls!XInputSetState at %p (slot %zu)", dll_name, set_fn, slot_idx);
                } else {
                    MH_RemoveHook(set_fn);
                    g_set_hooks[slot_idx].target = nullptr;
                    g_set_hooks[slot_idx].orig.store(nullptr, std::memory_order_release);
                }
            }
        }
    }

    void* caps_fn = reinterpret_cast<void*>(GetProcAddress(mod, "XInputGetCapabilities"));
    if (caps_fn != nullptr) {
        bool dup = false;
        for (const auto& existing : g_caps_hooks) {
            if (existing.installed && existing.target == caps_fn) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            XInputGetCapsFn orig_caps = nullptr;
            if (MH_CreateHook(caps_fn, caps_detour_fn, reinterpret_cast<void**>(&orig_caps)) == MH_OK) {
                g_caps_hooks[slot_idx].target = caps_fn;
                g_caps_hooks[slot_idx].orig.store(orig_caps, std::memory_order_release);
                if (MH_EnableHook(caps_fn) == MH_OK) {
                    g_caps_hooks[slot_idx].installed = true;
                    log::write("xinput_hook: hooked %ls!XInputGetCapabilities at %p (slot %zu)", dll_name, caps_fn, slot_idx);
                } else {
                    MH_RemoveHook(caps_fn);
                    g_caps_hooks[slot_idx].target = nullptr;
                    g_caps_hooks[slot_idx].orig.store(nullptr, std::memory_order_release);
                }
            }
        }
    }
}

}  // namespace

void install_xinput_hook() {
    std::lock_guard<std::mutex> lock(g_hook_mutex);
    for (const auto& h : g_hooks) {
        if (h.installed) {
            return;
        }
    }
    try_hook_dll(0, L"xinput1_4.dll",
                 reinterpret_cast<void*>(&detour_xinput_slot<0>),
                 reinterpret_cast<void*>(&detour_xinput_set_slot<0>),
                 reinterpret_cast<void*>(&detour_xinput_caps_slot<0>));
    try_hook_dll(1, L"xinput1_3.dll",
                 reinterpret_cast<void*>(&detour_xinput_slot<1>),
                 reinterpret_cast<void*>(&detour_xinput_set_slot<1>),
                 reinterpret_cast<void*>(&detour_xinput_caps_slot<1>));
    try_hook_dll(2, L"xinput9_1_0.dll",
                 reinterpret_cast<void*>(&detour_xinput_slot<2>),
                 reinterpret_cast<void*>(&detour_xinput_set_slot<2>),
                 reinterpret_cast<void*>(&detour_xinput_caps_slot<2>));
    bool any = false;
    for (const auto& h : g_hooks) {
        any = any || h.installed;
    }
    if (!any) {
        log::write("xinput_hook: no XInput DLL hooked");
    }
}

void remove_xinput_hook() {
    std::lock_guard<std::mutex> lock(g_hook_mutex);
    for (auto& h : g_hooks) {
        if (!h.installed || !h.target) continue;
        MH_DisableHook(h.target);
        MH_RemoveHook(h.target);
        h.target = nullptr;
        h.installed = false;
    }
    for (auto& h : g_set_hooks) {
        if (!h.installed || !h.target) continue;
        MH_DisableHook(h.target);
        MH_RemoveHook(h.target);
        h.target = nullptr;
        h.installed = false;
    }
    for (auto& h : g_caps_hooks) {
        if (!h.installed || !h.target) continue;
        MH_DisableHook(h.target);
        MH_RemoveHook(h.target);
        h.target = nullptr;
        h.installed = false;
    }
}

void set_virtual_gamepad_enabled(bool enabled) {
    g_virtual_enabled.store(enabled, std::memory_order_relaxed);
}

void set_virtual_gamepad_options(const xr::XInputMappingOptions& opts) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_mapping_opts = opts;
}

void publish_virtual_gamepad_state(const xr::ControllerState& state) {
    g_virtual_active.store(state.active, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_latest_state = state;
}

void pulse_virtual_buttons(uint16_t buttons, uint32_t duration_ms) {
    if (buttons == 0u || duration_ms == 0u) {
        return;
    }
    const uint64_t until = GetTickCount64() + duration_ms;
    std::lock_guard<std::mutex> lock(g_state_mutex);
    for (unsigned bit = 0; bit < 16u; ++bit) {
        if ((buttons & (1u << bit)) != 0u) {
            g_pulse_bit_until_ms[bit] = std::max(g_pulse_bit_until_ms[bit], until);
        }
    }
}

void reset_virtual_gamepad_pulses() {
    {
        std::lock_guard<std::mutex> lock(g_state_mutex);
        std::memset(g_pulse_bit_until_ms, 0, sizeof(g_pulse_bit_until_ms));
    }
    g_last_xinput_buttons.store(0, std::memory_order_relaxed);
}

RumbleState get_virtual_rumble(bool swap_game_motors) {
    const uint64_t now = GetTickCount64();
    std::lock_guard<std::mutex> lock(g_rumble_mutex);
    RumbleState out{};
    if (g_game_rumble_ms > 0 && now >= g_game_rumble_ms && (now - g_game_rumble_ms) <= 350ull) {
        out.left = swap_game_motors ? g_game_rumble_right : g_game_rumble_left;
        out.right = swap_game_motors ? g_game_rumble_left : g_game_rumble_right;
    }
    if (now < g_pulse_haptic_until_ms[0]) {
        out.left = std::max(out.left, g_pulse_haptic_amp[0]);
    }
    if (now < g_pulse_haptic_until_ms[1]) {
        out.right = std::max(out.right, g_pulse_haptic_amp[1]);
    }
    return out;
}

void trigger_haptic_pulse(int hand_mask, float amplitude, uint32_t duration_ms) {
    const float clamped = std::clamp(amplitude, 0.0f, 1.0f);
    const uint64_t until = GetTickCount64() + std::clamp<uint32_t>(duration_ms, 10u, 1000u);
    std::lock_guard<std::mutex> lock(g_rumble_mutex);
    if (hand_mask & 1) {
        g_pulse_haptic_amp[0] = clamped;
        g_pulse_haptic_until_ms[0] = until;
    }
    if (hand_mask & 2) {
        g_pulse_haptic_amp[1] = clamped;
        g_pulse_haptic_until_ms[1] = until;
    }
}

uint64_t get_rumble_packets() {
    return g_rumble_packets.load(std::memory_order_relaxed);
}

uint64_t get_xinput_poll_count() {
    return g_xinput_polls.load(std::memory_order_relaxed);
}

uint64_t get_xinput_button_poll_count() {
    return g_xinput_button_polls.load(std::memory_order_relaxed);
}

uint16_t get_last_xinput_buttons() {
    return g_last_xinput_buttons.load(std::memory_order_relaxed);
}

bool should_increment_xinput_packet(bool emitting_now,
                                    bool& was_emitting,
                                    uint32_t& neutral_flush_remaining) {
    if (emitting_now) {
        was_emitting = true;
        neutral_flush_remaining = 0u;
        return true;
    }
    if (was_emitting) {
        was_emitting = false;
        neutral_flush_remaining = 2u;
    }
    if (neutral_flush_remaining > 0u) {
        --neutral_flush_remaining;
        return true;
    }
    return false;
}

}  // namespace swbf2vr::hooks
