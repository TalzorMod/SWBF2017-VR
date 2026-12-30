#include "common/crash.hpp"

#include <windows.h>
#include <atomic>
#include <cstdio>
#include <cstring>

namespace swbf2vr::crash {

namespace {

constexpr uint32_t kRing = 64;
constexpr long kMaxReports = 6;
const char* const kNames[] = {"?", "BuildViews", "BuildViewsPatched", "SetupFirstPerson", "RvUpdateMain", "SkyQuad",
                              "AerialPersp", "SetComputeShader", "EyeVec", "DrawQuad", "AimUpdate", "Present",
                              "VtableHook", "CreateEyeTargets", "CalcExp", "MrcDraw",
                              "CompileAndPinStateBlock", "ClientEnterState"};

std::atomic<uint32_t> g_next{0};
std::atomic<uint64_t> g_ring[kRing]{};  // tick(32) | thread(24) | step(7) | enter(1)

wchar_t g_path[MAX_PATH]{};
std::atomic<long> g_reports{0};
std::atomic<bool> g_busy{false};
void* g_veh_handle = nullptr;
uintptr_t g_self = 0;
uintptr_t g_self_end = 0;
uintptr_t g_exe = 0;
uintptr_t g_exe_end = 0;

// Static so that a thread with very little stack left can still report.
char g_text[16384];
int g_len = 0;
uint64_t g_stack[512];
wchar_t g_mod_path[MAX_PATH];

#define CRASH_ADD(...)                                                                             \
    do {                                                                                           \
        if (g_len < static_cast<int>(sizeof(g_text)) - 1) {                                        \
            const int n_ = std::snprintf(g_text + g_len, sizeof(g_text) - g_len, __VA_ARGS__);     \
            if (n_ > 0) g_len = (g_len + n_ < static_cast<int>(sizeof(g_text))) ? g_len + n_       \
                                                                              : sizeof(g_text) - 1; \
        }                                                                                          \
    } while (0)

uintptr_t image_end(uintptr_t base) {
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
    return base + nt->OptionalHeader.SizeOfImage;
}

void add_address(uintptr_t a) {
    if (a >= g_exe && a < g_exe_end) {
        CRASH_ADD("game+0x%llX", static_cast<unsigned long long>(a - g_exe));
        return;
    }
    if (a >= g_self && a < g_self_end) {
        CRASH_ADD("mod+0x%llX", static_cast<unsigned long long>(a - g_self));
        return;
    }
    HMODULE m = nullptr;
    if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(a), &m) && m) {
        const DWORD n = GetModuleFileNameW(m, g_mod_path, MAX_PATH);
        const wchar_t* name = g_mod_path;
        for (DWORD i = 0; i < n; ++i) if (g_mod_path[i] == L'\\') name = g_mod_path + i + 1;
        CRASH_ADD("%ls+0x%llX", name, static_cast<unsigned long long>(a - reinterpret_cast<uintptr_t>(m)));
        return;
    }
    CRASH_ADD("0x%llX", static_cast<unsigned long long>(a));
}

bool is_serious(DWORD c) {
    return c == EXCEPTION_ACCESS_VIOLATION || c == EXCEPTION_ILLEGAL_INSTRUCTION || c == EXCEPTION_PRIV_INSTRUCTION ||
           c == EXCEPTION_INT_DIVIDE_BY_ZERO || c == EXCEPTION_STACK_OVERFLOW || c == EXCEPTION_IN_PAGE_ERROR ||
           c == EXCEPTION_DATATYPE_MISALIGNMENT || c == 0xC0000374u;
}

LONG CALLBACK on_exception(EXCEPTION_POINTERS* ep) {
    const EXCEPTION_RECORD* er = ep->ExceptionRecord;
    if (!is_serious(er->ExceptionCode) || g_reports.load() >= kMaxReports || g_busy.exchange(true)) {
        return EXCEPTION_CONTINUE_SEARCH;
    }
    const long idx = g_reports.fetch_add(1) + 1;
    const CONTEXT* c = ep->ContextRecord;
    g_len = 0;
    CRASH_ADD("\r\n=== fault %ld code=0x%08lX thread=%lu tick=%lu at ", idx, er->ExceptionCode, GetCurrentThreadId(),
              static_cast<unsigned long>(GetTickCount64()));
    add_address(reinterpret_cast<uintptr_t>(er->ExceptionAddress));
    if (er->NumberParameters >= 2) {
        CRASH_ADD(" %s 0x%llX", er->ExceptionInformation[0] == 1 ? "writing" : er->ExceptionInformation[0] == 8 ? "executing" : "reading",
                  static_cast<unsigned long long>(er->ExceptionInformation[1]));
    }
    CRASH_ADD("\r\nrax=%llX rbx=%llX rcx=%llX rdx=%llX rsi=%llX rdi=%llX rbp=%llX rsp=%llX\r\n", c->Rax, c->Rbx, c->Rcx, c->Rdx, c->Rsi, c->Rdi, c->Rbp, c->Rsp);
    CRASH_ADD("r8=%llX r9=%llX r10=%llX r11=%llX r12=%llX r13=%llX r14=%llX r15=%llX\r\ncode:", c->R8, c->R9, c->R10, c->R11, c->R12, c->R13, c->R14, c->R15);
    static uint8_t code[48];
    SIZE_T got = 0;
    if (c->Rip >= 16 && ReadProcessMemory(GetCurrentProcess(), reinterpret_cast<LPCVOID>(c->Rip - 16), code, sizeof(code), &got)) {
        for (size_t i = 0; i < got; ++i) CRASH_ADD("%s%02X", i == 16 ? " | " : " ", code[i]);
    }
    CRASH_ADD("\r\npossible callers (stack scan):");
    size_t bytes = sizeof(g_stack);
    while (bytes >= 256 && !ReadProcessMemory(GetCurrentProcess(), reinterpret_cast<LPCVOID>(c->Rsp), g_stack, bytes, &got)) bytes /= 2;
    if (bytes >= 256) {
        int shown = 0;
        for (size_t i = 0; i < bytes / 8 && shown < 60; ++i) {
            const uintptr_t v = g_stack[i];
            if ((v >= g_exe + 0x1000 && v < g_exe_end) || (v >= g_self && v < g_self_end)) {
                CRASH_ADD("%s[+%zX] ", shown % 6 == 0 ? "\r\n  " : "  ", i * 8);
                add_address(v);
                ++shown;
            }
        }
    }
    CRASH_ADD("\r\nlast mod steps (newest first, ms before fault):");
    const uint32_t now = static_cast<uint32_t>(GetTickCount64());
    const uint32_t next = g_next.load();
    for (uint32_t k = 1; k <= 40 && k <= next; ++k) {
        const uint64_t e = g_ring[(next - k) % kRing].load();
        const uint32_t s = static_cast<uint32_t>((e >> 1) & 0x7F);
        CRASH_ADD("%s%s%s t%u -%ums", k % 5 == 1 ? "\r\n  " : " | ", (e & 1) ? ">" : "<",
                  s < sizeof(kNames) / sizeof(kNames[0]) ? kNames[s] : "?",
                  static_cast<uint32_t>((e >> 8) & 0xFFFFFF), now - static_cast<uint32_t>(e >> 32));
    }
    CRASH_ADD("\r\n");
    const HANDLE h = CreateFileW(g_path, FILE_APPEND_DATA, FILE_SHARE_READ, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h != INVALID_HANDLE_VALUE) {
        DWORD w = 0;
        WriteFile(h, g_text, static_cast<DWORD>(g_len), &w, nullptr);
        FlushFileBuffers(h);
        CloseHandle(h);
    }
    g_busy.store(false);
    return EXCEPTION_CONTINUE_SEARCH;
}

}  // namespace

void install(const std::filesystem::path& path) {
    const std::wstring p = path.wstring();
    if (p.size() >= MAX_PATH) return;
    std::wmemcpy(g_path, p.c_str(), p.size() + 1);
    DeleteFileW(g_path);
    g_exe = reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
    g_exe_end = g_exe ? image_end(g_exe) : 0;
    HMODULE self = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       reinterpret_cast<LPCWSTR>(&install), &self);
    if (self) {
        g_self = reinterpret_cast<uintptr_t>(self);
        g_self_end = image_end(g_self);
    }
    if (g_veh_handle == nullptr) {
        g_veh_handle = AddVectoredExceptionHandler(1, on_exception);
    }
}

void uninstall() {
    if (g_veh_handle != nullptr) {
        RemoveVectoredExceptionHandler(g_veh_handle);
        g_veh_handle = nullptr;
    }
}

void mark(Step step, bool enter) {
    const uint64_t e = (static_cast<uint64_t>(static_cast<uint32_t>(GetTickCount64())) << 32) |
                       (static_cast<uint64_t>(GetCurrentThreadId() & 0xFFFFFFu) << 8) |
                       (static_cast<uint64_t>(step) << 1) | (enter ? 1u : 0u);
    g_ring[g_next.fetch_add(1, std::memory_order_relaxed) % kRing].store(e, std::memory_order_relaxed);
}

}  // namespace swbf2vr::crash
