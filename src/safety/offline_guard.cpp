#include "safety/offline_guard.hpp"

#include "common/mem.hpp"

#include <windows.h>
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace swbf2vr::safety {

namespace {

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool read_dx12_flag_from_boot_options(const std::filesystem::path& boot_opts, bool& out_enabled) {
    std::ifstream ifs(boot_opts);
    if (!ifs) {
        return false;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        const std::string low = to_lower(line);
        const auto pos = low.find("gstrender.enabledx12");
        if (pos != std::string::npos) {
            const std::string rest = low.substr(pos + 20);
            if (rest.find('1') != std::string::npos) {
                out_enabled = true;
                return true;
            }
            if (rest.find('0') != std::string::npos) {
                out_enabled = false;
                return true;
            }
        }
    }
    return false;
}

bool detect_dx12_boot_option_readonly() {
    std::vector<std::filesystem::path> doc_roots;

    // Resolve actual Windows Documents folder via SHGetKnownFolderPath (handles OneDrive / custom paths).
    using SHGetKnownFolderPathFn = HRESULT(WINAPI*)(const GUID*, DWORD, HANDLE, PWSTR*);
    using CoTaskMemFreeFn = void(WINAPI*)(LPVOID);
    if (HMODULE shell32 = LoadLibraryW(L"shell32.dll")) {
        auto* get_known = reinterpret_cast<SHGetKnownFolderPathFn>(
            GetProcAddress(shell32, "SHGetKnownFolderPath"));
        HMODULE ole32 = GetModuleHandleW(L"ole32.dll");
        auto* free_mem = ole32 ? reinterpret_cast<CoTaskMemFreeFn>(GetProcAddress(ole32, "CoTaskMemFree")) : nullptr;
        if (get_known && free_mem) {
            // FOLDERID_Documents {FDD39AD0-238F-46AF-ADB4-6C85480369C7}
            static constexpr GUID kFolderIdDocuments = {
                0xFDD39AD0u, 0x238Fu, 0x46AFu, {0xAD, 0xB4, 0x6C, 0x85, 0x48, 0x03, 0x69, 0xC7}};
            PWSTR known_docs = nullptr;
            if (SUCCEEDED(get_known(&kFolderIdDocuments, 0, nullptr, &known_docs)) && known_docs != nullptr) {
                doc_roots.emplace_back(known_docs);
                free_mem(known_docs);
            }
        }
    }

    wchar_t profile[MAX_PATH]{};
    const DWORD n = GetEnvironmentVariableW(L"USERPROFILE", profile, MAX_PATH);
    if (n > 0 && n < MAX_PATH) {
        const std::filesystem::path fallback = std::filesystem::path(profile) / L"Documents";
        if (std::find(doc_roots.begin(), doc_roots.end(), fallback) == doc_roots.end()) {
            doc_roots.push_back(fallback);
        }
    }

    for (const auto& docs : doc_roots) {
        const std::filesystem::path boot_opts =
            docs / L"STAR WARS Battlefront II" / L"settings" / L"BootOptions";
        bool dx12_on = false;
        if (read_dx12_flag_from_boot_options(boot_opts, dx12_on)) {
            return dx12_on;
        }
    }
    return false;
}

std::string strip_leading_exe_token(const std::string& cmdline) {
    size_t i = 0;
    while (i < cmdline.size() && std::isspace(static_cast<unsigned char>(cmdline[i]))) {
        ++i;
    }
    if (i >= cmdline.size()) {
        return {};
    }
    // If the string already starts with a flag token (e.g. unit test passing "-online"), scan all of it.
    if (cmdline[i] == '-' || cmdline[i] == '+') {
        return cmdline.substr(i);
    }
    if (cmdline[i] == '"') {
        const size_t close_q = cmdline.find('"', i + 1);
        return (close_q == std::string::npos) ? std::string{} : cmdline.substr(close_q + 1);
    }
    const size_t sp = cmdline.find_first_of(" \t", i);
    return (sp == std::string::npos) ? std::string{} : cmdline.substr(sp + 1);
}

}  // namespace

bool has_blocked_online_flag(const std::string& cmdline) {
    const std::string args = to_lower(strip_leading_exe_token(cmdline));
    return args.find("-online") != std::string::npos ||
           args.find("-mp") != std::string::npos ||
           args.find("+connect") != std::string::npos ||
           args.find("-server") != std::string::npos ||
           args.find("-multiplayer") != std::string::npos;
}

GuardStatus evaluate(bool allow_non_game) {
    GuardStatus st{};

    wchar_t exe_path[MAX_PATH]{};
    GetModuleFileNameW(nullptr, exe_path, MAX_PATH);
    std::filesystem::path p(exe_path);
    st.exe_name = p.filename().string();

    const std::string low_exe = to_lower(st.exe_name);
    st.is_target_exe = (low_exe == "starwarsbattlefrontii.exe");

    const mem::ModuleInfo mod = mem::get_main_module_info();
    st.timestamp = mod.timestamp;

    const std::string cmd = GetCommandLineA() ? std::string(GetCommandLineA()) : std::string();
    st.online_flag_blocked = has_blocked_online_flag(cmd);
    st.dx12_detected = detect_dx12_boot_option_readonly();

    if (st.online_flag_blocked) {
        st.safe = false;
        st.reason = "Blocked: online/multiplayer command-line flag detected";
        return st;
    }

    if (!st.is_target_exe && !allow_non_game) {
        st.safe = false;
        st.reason = "Skipped: host process is not starwarsbattlefrontii.exe (" + st.exe_name + ")";
        return st;
    }

    st.safe = true;
    if (st.dx12_detected) {
        st.reason = "WARNING: GstRender.EnableDx12=1 detected in BootOptions — SWBF2017-VR requires DirectX 11 (disable DX12 in video settings)";
    } else {
        st.reason = "OK: offline guard passed (SWBF2 2017, DX11, AOB+TypeInfo dynamic resolution)";
    }
    return st;
}

}  // namespace swbf2vr::safety
