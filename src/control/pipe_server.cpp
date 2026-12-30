#include "control/pipe_server.hpp"

#include "common/log.hpp"

#include <windows.h>
#include <sddl.h>
#include <atomic>
#include <mutex>
#include <thread>

namespace swbf2vr::control {

namespace {

constexpr const wchar_t* kPipeName = LR"(\\.\pipe\swbf2vr_control)";

std::mutex g_lifecycle_mutex;
std::atomic<bool> g_running{false};
HANDLE g_stop_event = nullptr;
std::thread g_thread;
PipeCommandHandler g_handler;

HANDLE create_local_pipe() {
    PSECURITY_DESCRIPTOR sd = nullptr;
    SECURITY_ATTRIBUTES sa{};
    SECURITY_ATTRIBUTES* sa_ptr = nullptr;
    // Allow local authenticated users (even from non-elevated PowerShell) at medium integrity
    // while PIPE_REJECT_REMOTE_CLIENTS blocks all network clients.
    if (ConvertStringSecurityDescriptorToSecurityDescriptorW(
            L"D:(A;;GRGW;;;AU)S:(ML;;NW;;;ME)", SDDL_REVISION_1, &sd, nullptr)) {
        sa.nLength = sizeof(sa);
        sa.lpSecurityDescriptor = sd;
        sa.bInheritHandle = FALSE;
        sa_ptr = &sa;
    }

    HANDLE pipe = CreateNamedPipeW(
        kPipeName,
        PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS,
        1,
        32768,
        4096,
        1000,
        sa_ptr);

    if (sd != nullptr) {
        LocalFree(sd);
    }
    return pipe;
}

bool wait_overlapped_or_stop(HANDLE pipe, OVERLAPPED& ov, HANDLE stop_ev, DWORD& out_bytes, DWORD timeout_ms) {
    out_bytes = 0;
    HANDLE waits[2] = {ov.hEvent, stop_ev};
    const DWORD wr = WaitForMultipleObjects(2, waits, FALSE, timeout_ms);
    if (wr == WAIT_OBJECT_0) {
        return GetOverlappedResult(pipe, &ov, &out_bytes, FALSE) != FALSE;
    }
    CancelIoEx(pipe, &ov);
    DWORD dummy = 0;
    GetOverlappedResult(pipe, &ov, &dummy, TRUE);
    return false;
}

void server_loop() {
    HANDLE io_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (io_event == nullptr) {
        return;
    }

    while (g_running.load(std::memory_order_acquire)) {
        HANDLE pipe = create_local_pipe();
        if (pipe == INVALID_HANDLE_VALUE) {
            if (WaitForSingleObject(g_stop_event, 250) == WAIT_OBJECT_0) {
                break;
            }
            continue;
        }

        OVERLAPPED ov{};
        ov.hEvent = io_event;
        ResetEvent(io_event);

        bool connected = false;
        if (ConnectNamedPipe(pipe, &ov) != FALSE) {
            connected = true;
        } else {
            const DWORD err = GetLastError();
            if (err == ERROR_PIPE_CONNECTED) {
                connected = true;
            } else if (err == ERROR_IO_PENDING) {
                DWORD dummy = 0;
                connected = wait_overlapped_or_stop(pipe, ov, g_stop_event, dummy, INFINITE);
            }
        }

        if (connected && g_running.load(std::memory_order_acquire)) {
            char buf[2048]{};
            DWORD read_bytes = 0;
            OVERLAPPED rov{};
            rov.hEvent = io_event;
            ResetEvent(io_event);
            bool read_ok = false;
            if (ReadFile(pipe, buf, sizeof(buf) - 1, &read_bytes, &rov) != FALSE) {
                read_ok = true;
            } else if (GetLastError() == ERROR_IO_PENDING) {
                read_ok = wait_overlapped_or_stop(pipe, rov, g_stop_event, read_bytes, 3000);
            }

            if (read_ok && read_bytes > 0 && g_running.load(std::memory_order_acquire)) {
                std::string cmd(buf, read_bytes);
                while (!cmd.empty() && (cmd.back() == '\n' || cmd.back() == '\r' || cmd.back() == '\0')) {
                    cmd.pop_back();
                }
                std::string reply = g_handler ? g_handler(cmd) : "ERROR: no handler";
                reply.push_back('\n');

                OVERLAPPED wov{};
                wov.hEvent = io_event;
                ResetEvent(io_event);
                DWORD written = 0;
                if (WriteFile(pipe, reply.data(), static_cast<DWORD>(reply.size()), &written, &wov) == FALSE &&
                    GetLastError() == ERROR_IO_PENDING) {
                    wait_overlapped_or_stop(pipe, wov, g_stop_event, written, 3000);
                }
                FlushFileBuffers(pipe);
            }
        }

        DisconnectNamedPipe(pipe);
        CloseHandle(pipe);
    }

    CloseHandle(io_event);
}

}  // namespace

bool start_pipe_server(PipeCommandHandler handler) {
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    if (g_running.load(std::memory_order_acquire)) {
        return true;
    }
    g_stop_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (g_stop_event == nullptr) {
        return false;
    }
    g_handler = std::move(handler);
    g_running.store(true, std::memory_order_release);
    g_thread = std::thread(server_loop);
    log::write("pipe: listening on \\\\.\\pipe\\swbf2vr_control (local ACL)");
    return true;
}

void stop_pipe_server() {
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    g_running.store(false, std::memory_order_release);
    if (g_stop_event != nullptr) {
        SetEvent(g_stop_event);
    }
    if (g_thread.joinable()) {
        g_thread.join();
    }
    if (g_stop_event != nullptr) {
        CloseHandle(g_stop_event);
        g_stop_event = nullptr;
    }
    g_handler = nullptr;
}

}  // namespace swbf2vr::control
