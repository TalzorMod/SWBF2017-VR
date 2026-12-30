#include "core/core.hpp"

#include <windows.h>
#include <unknwn.h>
#include <mutex>
#include <string>

namespace {

using DirectInput8CreateFn = HRESULT(WINAPI*)(HINSTANCE, DWORD, REFIID, LPVOID*, LPUNKNOWN);

std::mutex g_load_mutex;
HMODULE g_real_dinput8 = nullptr;
DirectInput8CreateFn g_real_create = nullptr;

DirectInput8CreateFn resolve_real_dinput8_create() {
    std::lock_guard<std::mutex> lock(g_load_mutex);
    if (g_real_create != nullptr) {
        return g_real_create;
    }

    wchar_t sys_dir[MAX_PATH]{};
    const UINT n = GetSystemDirectoryW(sys_dir, MAX_PATH);
    if (n == 0 || n >= MAX_PATH - 16) {
        return nullptr;
    }

    std::wstring path(sys_dir, n);
    if (!path.empty() && path.back() != L'\\') {
        path.push_back(L'\\');
    }
    path += L"dinput8.dll";

    g_real_dinput8 = LoadLibraryW(path.c_str());
    if (g_real_dinput8 != nullptr) {
        g_real_create = reinterpret_cast<DirectInput8CreateFn>(
            GetProcAddress(g_real_dinput8, "DirectInput8Create"));
    }
    return g_real_create;
}

DWORD WINAPI start_worker(LPVOID) {
    swbf2vr::core::start();
    return 0;
}

}  // namespace

extern "C" HRESULT WINAPI DirectInput8Create(HINSTANCE hinst,
                                             DWORD dwVersion,
                                             REFIID riidltf,
                                             LPVOID* ppvOut,
                                             LPUNKNOWN punkOuter) {
    const DirectInput8CreateFn fn = resolve_real_dinput8_create();
    if (fn == nullptr) {
        return E_FAIL;
    }
    return fn(hinst, dwVersion, riidltf, ppvOut, punkOuter);
}

BOOL APIENTRY DllMain(HMODULE hmodule, DWORD reason, LPVOID reserved) {
    if (reason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(hmodule);
        HANDLE th = CreateThread(nullptr, 0, start_worker, nullptr, 0, nullptr);
        if (th != nullptr) {
            CloseHandle(th);
        }
    } else if (reason == DLL_PROCESS_DETACH) {
        swbf2vr::core::notify_process_detach(reserved != nullptr);
    }
    return TRUE;
}
