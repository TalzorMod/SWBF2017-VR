#include "common/log.hpp"

#include <windows.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace swbf2vr::log {

namespace {
std::mutex g_log_mutex;
HANDLE g_log_handle = INVALID_HANDLE_VALUE;
}  // namespace

void init(const std::filesystem::path& path) {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (g_log_handle != INVALID_HANDLE_VALUE) {
        FlushFileBuffers(g_log_handle);
        CloseHandle(g_log_handle);
        g_log_handle = INVALID_HANDLE_VALUE;
    }
    std::error_code ec;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), ec);
    }
    if (std::filesystem::exists(path, ec) && std::filesystem::file_size(path, ec) > 0) {
        std::filesystem::path prev_path = path;
        prev_path.replace_extension(L".prev.log");
        MoveFileExW(path.c_str(), prev_path.c_str(), MOVEFILE_REPLACE_EXISTING);
    }
    g_log_handle = CreateFileW(
        path.c_str(),
        GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        nullptr,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);
}

void write(const char* fmt, ...) {
    char msg[2048];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, args);
    va_end(args);
    msg[sizeof(msg) - 1] = '\0';

    SYSTEMTIME st{};
    GetLocalTime(&st);

    char line[2176];
    const int n = std::snprintf(line, sizeof(line), "[%02u:%02u:%02u.%03u] %s\r\n",
                                st.wHour, st.wMinute, st.wSecond, st.wMilliseconds, msg);
    const DWORD len = (n > 0)
        ? static_cast<DWORD>((n < static_cast<int>(sizeof(line))) ? n : (sizeof(line) - 1))
        : 0;

    {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        if (g_log_handle != INVALID_HANDLE_VALUE && len > 0) {
            DWORD written = 0;
            WriteFile(g_log_handle, line, len, &written, nullptr);
        }
    }
    OutputDebugStringA(line);
}

void shutdown() {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (g_log_handle != INVALID_HANDLE_VALUE) {
        FlushFileBuffers(g_log_handle);
        CloseHandle(g_log_handle);
        g_log_handle = INVALID_HANDLE_VALUE;
    }
}

}  // namespace swbf2vr::log
