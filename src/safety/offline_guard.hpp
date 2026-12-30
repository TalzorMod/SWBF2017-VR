#pragma once

#include <cstdint>
#include <string>

namespace swbf2vr::safety {

struct GuardStatus {
    bool safe = false;
    bool is_target_exe = false;
    bool online_flag_blocked = false;
    bool dx12_detected = false;
    std::string exe_name;
    uint32_t timestamp = 0;
    std::string reason;
};

GuardStatus evaluate(bool allow_non_game = false);

// Pure helper for unit tests and command-line inspection.
bool has_blocked_online_flag(const std::string& cmdline);

}  // namespace swbf2vr::safety
