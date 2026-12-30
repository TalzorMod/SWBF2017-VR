#pragma once

#include <filesystem>

namespace swbf2vr::log {

void init(const std::filesystem::path& path);
void write(const char* fmt, ...);
void shutdown();

}  // namespace swbf2vr::log
