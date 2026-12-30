#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace swbf2vr::mem {

struct SectionInfo {
    std::string name;
    uint32_t virtual_address = 0;
    uint32_t virtual_size = 0;
    uint32_t raw_ptr = 0;
    uint32_t raw_size = 0;
    uint32_t characteristics = 0;
};

struct ModuleInfo {
    uintptr_t base = 0;
    uint32_t size_of_image = 0;
    uint32_t timestamp = 0;
    bool has_aslr = false;
    std::vector<SectionInfo> sections;
};

bool safe_read(uintptr_t addr, void* out_buf, size_t len);
bool safe_write(uintptr_t addr, const void* buf, size_t len);
ModuleInfo get_main_module_info();
std::optional<SectionInfo> find_section(const ModuleInfo& mod, std::string_view name);

// Find first match in a raw memory buffer. Pattern format: "48 89 5C 24 ?? 57"
std::optional<size_t> aob_scan(const uint8_t* data, size_t size, std::string_view pattern);
// Find all matches (up to max_hits) in a raw memory buffer.
std::vector<size_t> aob_scan_all(const uint8_t* data,
                                 size_t size,
                                 std::string_view pattern,
                                 size_t max_hits = 8);

// Cached section-based AOB scanners for the main executable module.
std::optional<uintptr_t> aob_scan_section(std::string_view section_name, std::string_view pattern);
// Returns match address only if pattern matches uniquely in section (count == 1).
// Sets match_count_out if provided (0 = not found, >1 = ambiguous).
std::optional<uintptr_t> aob_scan_unique_section(std::string_view section_name,
                                                 std::string_view pattern,
                                                 size_t* match_count_out = nullptr);

// Resolve a RIP-relative 32-bit displacement inside an instruction at `instr_addr`:
//   target = instr_addr + instr_len + *(int32_t*)(instr_addr + disp_offset)
std::optional<uintptr_t> resolve_rip_rel32(uintptr_t instr_addr,
                                           size_t disp_offset,
                                           size_t instr_len);

// Resolve the enclosing function start VA from the PE .pdata table for any address in .text.
std::optional<uintptr_t> find_function_start_pdata(uintptr_t code_va);

bool dump_main_module(const std::filesystem::path& out_bin, std::string& summary_out);
std::string hex_peek(uintptr_t addr, size_t len);

}  // namespace swbf2vr::mem
