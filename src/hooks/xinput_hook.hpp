#pragma once

#include "xr/controller_actions.hpp"

#include <cstdint>

namespace swbf2vr::hooks {

struct RumbleState {
    float left = 0.0f;
    float right = 0.0f;
};

void install_xinput_hook();
void remove_xinput_hook();
void set_virtual_gamepad_enabled(bool enabled);
void set_virtual_gamepad_options(const xr::XInputMappingOptions& opts);
void publish_virtual_gamepad_state(const xr::ControllerState& state);
void pulse_virtual_buttons(uint16_t buttons, uint32_t duration_ms);
void reset_virtual_gamepad_pulses();
// Returns combined haptic rumble [0..1] per physical hand (left=0, right=1).
// When swap_game_motors=true (left-handed mode), ONLY Frostbite's game rumble motors are swapped;
// physically-addressed mod pulses (Melee, Two-Handed, SnapTurn, AimToggle) stay on the real hand.
RumbleState get_virtual_rumble(bool swap_game_motors = false);
void trigger_haptic_pulse(int hand_mask, float amplitude, uint32_t duration_ms);
uint64_t get_rumble_packets();
uint64_t get_xinput_poll_count();
uint64_t get_xinput_button_poll_count();
uint16_t get_last_xinput_buttons();
// Ensures Frostbite's XInput repeat state machine (0x1411EA610 -> 0x1411EA668) always receives
// at least 2 packet-number increments after virtual input goes inactive so 0xFFFF -> 0 completes.
bool should_increment_xinput_packet(bool emitting_now,
                                    bool& was_emitting,
                                    uint32_t& neutral_flush_remaining);

}  // namespace swbf2vr::hooks
