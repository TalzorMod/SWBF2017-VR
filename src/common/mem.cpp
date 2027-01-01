#include "common/mem.hpp"

#include <windows.h>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <unordered_map>

namespace swbf2vr::mem {

namespace {

struct CachedSectionImage {
    uintptr_t base_va = 0;
    std::vector<uint8_t> bytes;
};

std::mutex g_scan_cache_mutex;
int g_scan_cache_depth = 0;
ModuleInfo g_cached_mod{};
std::unordered_map<std::string, CachedSectionImage> g_cached_sections;

bool is_common_x64_byte(uint8_t b) {
    switch (b) {
        case 0x00:
        case 0xFF:
        case 0x48:
        case 0x4C:
        case 0x8B:
        case 0x89:
        case 0x24:
        case 0xCC:
        case 0x90:
        case 0x41:
        case 0x83:
        case 0xEC:
        case 0x53:
        case 0x55:
        case 0x56:
        case 0x57:
            return true;
        default:
            return false;
    }
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

struct PatternByte {
    uint8_t value = 0;
    bool wildcard = false;
};

bool parse_aob(std::string_view pattern, std::vector<PatternByte>& out) {
    out.clear();
    size_t i = 0;
    while (i < pattern.size()) {
        while (i < pattern.size() && std::isspace(static_cast<unsigned char>(pattern[i]))) {
            ++i;
        }
        if (i >= pattern.size()) {
            break;
        }
        if (pattern[i] == '?') {
            out.push_back({0, true});
            ++i;
            if (i < pattern.size() && pattern[i] == '?') {
                ++i;
            }
            continue;
        }
        if (i + 1 >= pattern.size()) {
            return false;
        }
        const int hi = hex_nibble(pattern[i]);
        const int lo = hex_nibble(pattern[i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out.push_back({static_cast<uint8_t>((hi << 4) | lo), false});
        i += 2;
    }
    return !out.empty();
}

bool is_readable_protect(DWORD protect) {
    if (protect == 0 || (protect & PAGE_NOACCESS) != 0 || (protect & PAGE_GUARD) != 0) {
        return false;
    }
    const DWORD base = protect & 0xFF;
    return base == PAGE_READONLY || base == PAGE_READWRITE || base == PAGE_WRITECOPY ||
           base == PAGE_EXECUTE_READ || base == PAGE_EXECUTE_READWRITE ||
           base == PAGE_EXECUTE_WRITECOPY;
}

double compute_entropy(const std::array<uint64_t, 256>& counts, uint64_t total) {
    if (total == 0) {
        return 0.0;
    }
    double entropy = 0.0;
    const double inv = 1.0 / static_cast<double>(total);
    for (uint64_t c : counts) {
        if (c == 0) {
            continue;
        }
        const double p = static_cast<double>(c) * inv;
        entropy -= p * std::log2(p);
    }
    return entropy;
}

std::vector<size_t> scan_buffer_parsed(const uint8_t* data,
                                       size_t size,
                                       const std::vector<PatternByte>& pat,
                                       size_t max_hits) {
    std::vector<size_t> hits;
    if (data == nullptr || pat.empty() || pat.size() > size || max_hits == 0) {
        return hits;
    }

    // Anchor on the first uncommon non-wildcard byte for fast memchr skipping
    // (avoids anchoring on ubiquitous 0x48 REX.W / 0x00 / 0x8B prefixes in x64 .text).
    size_t anchor_idx = pat.size();
    size_t first_non_wild = pat.size();
    for (size_t k = 0; k < pat.size(); ++k) {
        if (pat[k].wildcard) {
            continue;
        }
        if (first_non_wild == pat.size()) {
            first_non_wild = k;
        }
        if (!is_common_x64_byte(pat[k].value)) {
            anchor_idx = k;
            break;
        }
    }
    if (anchor_idx == pat.size()) {
        anchor_idx = first_non_wild;
    }

    const size_t limit = size - pat.size();
    if (anchor_idx == pat.size()) {
        for (size_t i = 0; i <= limit && hits.size() < max_hits; ++i) {
            hits.push_back(i);
        }
        return hits;
    }

    const uint8_t anchor_val = pat[anchor_idx].value;
    size_t i = 0;
    while (i <= limit) {
        const uint8_t* found = static_cast<const uint8_t*>(
            std::memchr(data + i + anchor_idx, anchor_val, (limit - i) + 1));
        if (found == nullptr) {
            break;
        }
        const size_t cand = static_cast<size_t>(found - data) - anchor_idx;
        bool match = true;
        for (size_t j = 0; j < pat.size(); ++j) {
            if (!pat[j].wildcard && data[cand + j] != pat[j].value) {
                match = false;
                break;
            }
        }
        if (match) {
            hits.push_back(cand);
            if (hits.size() >= max_hits) {
                break;
            }
        }
        i = cand + 1;
    }
    return hits;
}

}  // namespace

bool safe_read(uintptr_t addr, void* out_buf, size_t len) {
    if (addr == 0 || out_buf == nullptr || len == 0) {
        return false;
    }
    SIZE_T read_bytes = 0;
    return ReadProcessMemory(GetCurrentProcess(),
                             reinterpret_cast<LPCVOID>(addr),
                             out_buf,
                             len,
                             &read_bytes) != FALSE &&
           read_bytes == len;
}

bool safe_write(uintptr_t addr, const void* buf, size_t len) {
    if (addr == 0 || buf == nullptr || len == 0) {
        return false;
    }
    using Fn = LONG(WINAPI*)(HANDLE, PVOID, const void*, SIZE_T, SIZE_T*);
    static const Fn fn = reinterpret_cast<Fn>(
        reinterpret_cast<void*>(GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "NtWriteVirtualMemory")));
    SIZE_T written = 0;
    return fn != nullptr &&
           fn(GetCurrentProcess(), reinterpret_cast<PVOID>(addr), buf, len, &written) >= 0 &&
           written == len;
}

ModuleInfo get_main_module_info() {
    ModuleInfo info{};
    HMODULE mod = GetModuleHandleW(nullptr);
    if (mod == nullptr) {
        return info;
    }
    info.base = reinterpret_cast<uintptr_t>(mod);

    IMAGE_DOS_HEADER dos{};
    if (!safe_read(info.base, &dos, sizeof(dos)) || dos.e_magic != IMAGE_DOS_SIGNATURE) {
        return info;
    }

    IMAGE_NT_HEADERS64 nt{};
    if (!safe_read(info.base + static_cast<uintptr_t>(dos.e_lfanew), &nt, sizeof(nt)) ||
        nt.Signature != IMAGE_NT_SIGNATURE) {
        return info;
    }

    info.size_of_image = nt.OptionalHeader.SizeOfImage;
    info.timestamp = nt.FileHeader.TimeDateStamp;
    info.has_aslr = (nt.OptionalHeader.DllCharacteristics & IMAGE_DLLCHARACTERISTICS_DYNAMIC_BASE) != 0;

    const uintptr_t sec_base = info.base + static_cast<uintptr_t>(dos.e_lfanew) +
                               offsetof(IMAGE_NT_HEADERS64, OptionalHeader) +
                               nt.FileHeader.SizeOfOptionalHeader;
    for (WORD i = 0; i < nt.FileHeader.NumberOfSections; ++i) {
        IMAGE_SECTION_HEADER sh{};
        if (!safe_read(sec_base + i * sizeof(IMAGE_SECTION_HEADER), &sh, sizeof(sh))) {
            break;
        }
        SectionInfo s{};
        char name_buf[9]{};
        std::memcpy(name_buf, sh.Name, 8);
        s.name = name_buf;
        s.virtual_address = sh.VirtualAddress;
        s.virtual_size = sh.Misc.VirtualSize;
        s.raw_ptr = sh.PointerToRawData;
        s.raw_size = sh.SizeOfRawData;
        s.characteristics = sh.Characteristics;
        info.sections.push_back(std::move(s));
    }
    return info;
}

std::optional<SectionInfo> find_section(const ModuleInfo& mod, std::string_view name) {
    for (const auto& s : mod.sections) {
        if (s.name == name) {
            return s;
        }
    }
    return std::nullopt;
}

std::optional<size_t> aob_scan(const uint8_t* data, size_t size, std::string_view pattern) {
    std::vector<PatternByte> pat;
    if (!parse_aob(pattern, pat)) {
        return std::nullopt;
    }
    auto hits = scan_buffer_parsed(data, size, pat, 1);
    if (hits.empty()) {
        return std::nullopt;
    }
    return hits[0];
}

std::vector<size_t> aob_scan_all(const uint8_t* data,
                                 size_t size,
                                 std::string_view pattern,
                                 size_t max_hits) {
    std::vector<PatternByte> pat;
    if (!parse_aob(pattern, pat)) {
        return {};
    }
    return scan_buffer_parsed(data, size, pat, max_hits);
}

namespace {

std::vector<uint8_t> read_section_bytes_full(const ModuleInfo& mod, const SectionInfo& sec) {
    std::vector<uint8_t> buf(sec.virtual_size, 0);
    size_t off = 0;
    while (off < sec.virtual_size) {
        const uintptr_t addr = mod.base + sec.virtual_address + off;
        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<LPCVOID>(addr), &mbi, sizeof(mbi)) == 0) {
            off += 4096;
            continue;
        }
        const uintptr_t region_end = reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize;
        const size_t step = std::min<size_t>(
            sec.virtual_size - off,
            (region_end > addr) ? static_cast<size_t>(region_end - addr) : 4096u);
        if (mbi.State == MEM_COMMIT && is_readable_protect(mbi.Protect)) {
            safe_read(addr, buf.data() + off, step);
        }
        off += std::max<size_t>(step, 1u);
    }
    return buf;
}

std::vector<uintptr_t> scan_section_range_internal(const ModuleInfo& mod,
                                                   const SectionInfo& sec,
                                                   const std::vector<PatternByte>& pat,
                                                   size_t max_hits) {
    std::vector<uintptr_t> out;
    if (sec.virtual_size == 0 || pat.size() > sec.virtual_size) {
        return out;
    }

    // Fast path when SectionScanCacheScope is active: scan the cached in-memory section image once.
    {
        std::lock_guard<std::mutex> lock(g_scan_cache_mutex);
        if (g_scan_cache_depth > 0) {
            const std::string key = sec.name + "@" + std::to_string(sec.virtual_address);
            auto it = g_cached_sections.find(key);
            if (it == g_cached_sections.end()) {
                CachedSectionImage img{};
                img.base_va = mod.base + sec.virtual_address;
                img.bytes = read_section_bytes_full(mod, sec);
                it = g_cached_sections.emplace(key, std::move(img)).first;
            }
            const auto& img = it->second;
            const auto local_hits = scan_buffer_parsed(img.bytes.data(), img.bytes.size(), pat, max_hits);
            out.reserve(local_hits.size());
            for (size_t pos : local_hits) {
                out.push_back(img.base_va + pos);
            }
            return out;
        }
    }

    constexpr size_t kChunk = 256 * 1024;
    const size_t overlap = pat.size() > 1 ? pat.size() - 1 : 0;
    std::vector<uint8_t> buf(kChunk + overlap);
    size_t valid_tail = 0;

    for (size_t off = 0; off < sec.virtual_size && out.size() < max_hits; off += kChunk) {
        const size_t to_read = std::min<size_t>(kChunk, sec.virtual_size - off);
        std::fill(buf.begin() + valid_tail, buf.begin() + valid_tail + to_read, 0);

        // Fast-path: query memory region protection per contiguous VQ block rather than per page.
        size_t sub = 0;
        while (sub < to_read) {
            const uintptr_t addr = mod.base + sec.virtual_address + off + sub;
            MEMORY_BASIC_INFORMATION mbi{};
            if (VirtualQuery(reinterpret_cast<LPCVOID>(addr), &mbi, sizeof(mbi)) == 0) {
                sub += 4096;
                continue;
            }
            const uintptr_t region_end = reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize;
            const size_t step = std::min<size_t>(
                to_read - sub,
                (region_end > addr) ? static_cast<size_t>(region_end - addr) : 4096u);
            if (mbi.State == MEM_COMMIT && is_readable_protect(mbi.Protect)) {
                safe_read(addr, buf.data() + valid_tail + sub, step);
            }
            sub += std::max<size_t>(step, 1u);
        }

        const size_t total = valid_tail + to_read;
        const size_t remain = max_hits - out.size();
        const auto local_hits = scan_buffer_parsed(buf.data(), total, pat, remain);
        for (size_t pos : local_hits) {
            const uintptr_t va = mod.base + sec.virtual_address + off - valid_tail + pos;
            if (out.empty() || out.back() != va) {
                out.push_back(va);
                if (out.size() >= max_hits) {
                    break;
                }
            }
        }

        if (overlap > 0 && total >= overlap) {
            std::memmove(buf.data(), buf.data() + total - overlap, overlap);
            valid_tail = overlap;
        } else {
            valid_tail = 0;
        }
    }
    return out;
}

std::vector<uintptr_t> scan_section_internal(std::string_view section_name,
                                             std::string_view pattern,
                                             size_t max_hits) {
    std::vector<uintptr_t> out;
    ModuleInfo mod{};
    {
        std::lock_guard<std::mutex> lock(g_scan_cache_mutex);
        if (g_scan_cache_depth > 0 && g_cached_mod.base != 0) {
            mod = g_cached_mod;
        }
    }
    if (mod.base == 0) {
        mod = get_main_module_info();
    }
    std::vector<PatternByte> pat;
    if (!parse_aob(pattern, pat)) {
        return out;
    }

    auto sec = find_section(mod, section_name);
    if (sec.has_value() && sec->virtual_size > 0) {
        return scan_section_range_internal(mod, *sec, pat, max_hits);
    }

    // Fallback for packed/renamed PE sections (e.g., DRM builds where .text/.rdata is renamed):
    // scan all executable sections when ".text" is missing, or non-executable read-only sections for ".rdata".
    const bool want_exec = (section_name == ".text");
    const bool want_rodata = (section_name == ".rdata");
    if (!want_exec && !want_rodata) {
        return out;
    }
    for (const auto& s : mod.sections) {
        if (s.virtual_size == 0) continue;
        const bool is_exec = (s.characteristics & IMAGE_SCN_MEM_EXECUTE) != 0u;
        const bool is_write = (s.characteristics & IMAGE_SCN_MEM_WRITE) != 0u;
        if (want_exec && !is_exec) continue;
        if (want_rodata && (is_exec || is_write || s.name == ".rsrc" || s.name == ".pdata" || s.name == ".reloc")) {
            continue;
        }
        auto sub_hits = scan_section_range_internal(mod, s, pat, max_hits - out.size());
        for (uintptr_t va : sub_hits) {
            out.push_back(va);
            if (out.size() >= max_hits) {
                return out;
            }
        }
    }
    return out;
}

}  // namespace

SectionScanCacheScope::SectionScanCacheScope() {
    std::lock_guard<std::mutex> lock(g_scan_cache_mutex);
    if (g_scan_cache_depth == 0) {
        g_cached_mod = get_main_module_info();
        g_cached_sections.clear();
    }
    ++g_scan_cache_depth;
}

SectionScanCacheScope::~SectionScanCacheScope() {
    std::lock_guard<std::mutex> lock(g_scan_cache_mutex);
    if (g_scan_cache_depth > 0) {
        --g_scan_cache_depth;
        if (g_scan_cache_depth == 0) {
            g_cached_sections.clear();
            g_cached_mod = {};
        }
    }
}

TrampolineHoleGuard::~TrampolineHoleGuard() {
    release_all();
}

size_t TrampolineHoleGuard::reserve_near(uintptr_t origin, size_t max_holes, uintptr_t max_range) {
    release_all();
    if (origin == 0 || max_holes == 0) {
        return 0u;
    }
    const size_t limit_holes = std::min<size_t>(max_holes, holes_.size());

    SYSTEM_INFO si{};
    GetSystemInfo(&si);
    const uintptr_t gran = std::max<uintptr_t>(si.dwAllocationGranularity, 0x10000ull);
    const uintptr_t app_min = reinterpret_cast<uintptr_t>(si.lpMinimumApplicationAddress);
    const uintptr_t app_max = reinterpret_cast<uintptr_t>(si.lpMaximumApplicationAddress);

    uintptr_t min_addr = (origin > max_range) ? (origin - max_range) : app_min;
    if (min_addr < app_min) min_addr = app_min;
    uintptr_t max_addr = (app_max > origin && (app_max - origin) > max_range) ? (origin + max_range) : app_max;
    if (max_addr > gran) max_addr -= gran;

    auto try_reserve = [&](uintptr_t addr) -> bool {
        void* p = VirtualAlloc(reinterpret_cast<LPVOID>(addr), gran, MEM_RESERVE, PAGE_NOACCESS);
        if (p != nullptr) {
            holes_[count_++] = p;
            return true;
        }
        return false;
    };

    // Pass 1: search downward from origin (preferring closest free 64 KB regions below image).
    uintptr_t try_down = origin - (origin % gran);
    while (count_ < limit_holes && try_down >= gran && try_down - gran >= min_addr) {
        try_down -= gran;
        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<LPCVOID>(try_down), &mbi, sizeof(mbi)) == 0) {
            break;
        }
        if (mbi.State == MEM_FREE) {
            try_reserve(try_down);
            continue;
        }
        const uintptr_t alloc_base = reinterpret_cast<uintptr_t>(mbi.AllocationBase);
        if (alloc_base <= min_addr || alloc_base < gran) {
            break;
        }
        try_down = alloc_base - (alloc_base % gran);
    }

    // Pass 2: search upward from origin if more holes are needed.
    uintptr_t try_up = (origin - (origin % gran)) + gran;
    while (count_ < limit_holes && try_up <= max_addr) {
        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<LPCVOID>(try_up), &mbi, sizeof(mbi)) == 0) {
            break;
        }
        if (mbi.State == MEM_FREE) {
            if (try_reserve(try_up)) {
                try_up += gran;
                continue;
            }
        }
        const uintptr_t next = reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize;
        if (next <= try_up) {
            break;
        }
        try_up = ((next + gran - 1u) / gran) * gran;
    }

    return count_;
}

void TrampolineHoleGuard::release_all() {
    for (size_t i = 0; i < count_; ++i) {
        if (holes_[i] != nullptr) {
            VirtualFree(holes_[i], 0, MEM_RELEASE);
            holes_[i] = nullptr;
        }
    }
    count_ = 0u;
}

std::optional<uintptr_t> aob_scan_section(std::string_view section_name, std::string_view pattern) {
    auto hits = scan_section_internal(section_name, pattern, 1);
    if (hits.empty()) {
        return std::nullopt;
    }
    return hits[0];
}

std::optional<uintptr_t> aob_scan_unique_section(std::string_view section_name,
                                                 std::string_view pattern,
                                                 size_t* match_count_out) {
    auto hits = scan_section_internal(section_name, pattern, 2);
    if (match_count_out) {
        *match_count_out = hits.size();
    }
    if (hits.size() != 1) {
        return std::nullopt;
    }
    return hits[0];
}

std::optional<uintptr_t> resolve_rip_rel32(uintptr_t instr_addr,
                                           size_t disp_offset,
                                           size_t instr_len) {
    if (instr_addr == 0 || disp_offset + sizeof(int32_t) > instr_len) {
        return std::nullopt;
    }
    int32_t disp = 0;
    if (!safe_read(instr_addr + disp_offset, &disp, sizeof(disp))) {
        return std::nullopt;
    }
    const intptr_t target =
        static_cast<intptr_t>(instr_addr + instr_len) + static_cast<intptr_t>(disp);
    if (target <= 0) {
        return std::nullopt;
    }
    return static_cast<uintptr_t>(target);
}

std::optional<uintptr_t> find_function_start_pdata(uintptr_t code_va) {
    const ModuleInfo mod = get_main_module_info();
    if (mod.base == 0 || code_va < mod.base || code_va >= mod.base + mod.size_of_image) {
        return std::nullopt;
    }
    auto pdata = find_section(mod, ".pdata");
    if (!pdata.has_value() || pdata->virtual_size < 12) {
        return std::nullopt;
    }
    const uint32_t rva = static_cast<uint32_t>(code_va - mod.base);
    const size_t count = pdata->virtual_size / 12u;
    const uintptr_t table_base = mod.base + pdata->virtual_address;

    // Binary search sorted RUNTIME_FUNCTION entries {BeginAddress, EndAddress, UnwindData}.
    size_t lo = 0;
    size_t hi = count;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        uint32_t entry[3]{};
        if (!safe_read(table_base + mid * 12u, entry, sizeof(entry))) {
            return std::nullopt;
        }
        if (entry[0] == 0 && entry[1] == 0) {
            hi = mid;
            continue;
        }
        if (rva < entry[0]) {
            hi = mid;
        } else if (rva >= entry[1]) {
            lo = mid + 1;
        } else {
            return mod.base + static_cast<uintptr_t>(entry[0]);
        }
    }
    return std::nullopt;
}

bool dump_main_module(const std::filesystem::path& out_bin, std::string& summary_out) {
    const ModuleInfo mod = get_main_module_info();
    if (mod.base == 0 || mod.size_of_image == 0) {
        summary_out = "ERROR: invalid main module header";
        return false;
    }

    std::error_code ec;
    if (out_bin.has_parent_path()) {
        std::filesystem::create_directories(out_bin.parent_path(), ec);
    }

    std::vector<uint8_t> image(mod.size_of_image, 0);
    constexpr size_t kPage = 4096;
    uint64_t readable_pages = 0;
    uint64_t total_pages = 0;

    for (size_t off = 0; off < mod.size_of_image; off += kPage) {
        const size_t len = std::min<size_t>(kPage, mod.size_of_image - off);
        const uintptr_t addr = mod.base + off;
        ++total_pages;

        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<LPCVOID>(addr), &mbi, sizeof(mbi)) == 0) {
            continue;
        }
        if (mbi.State != MEM_COMMIT || !is_readable_protect(mbi.Protect)) {
            continue;
        }
        if (safe_read(addr, image.data() + off, len)) {
            ++readable_pages;
        }
    }

    {
        std::ofstream ofs(out_bin, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            summary_out = "ERROR: could not open output bin for writing";
            return false;
        }
        ofs.write(reinterpret_cast<const char*>(image.data()),
                  static_cast<std::streamsize>(image.size()));
        if (!ofs) {
            summary_out = "ERROR: write failed";
            return false;
        }
    }

    std::filesystem::path meta_path = out_bin;
    meta_path.replace_extension(".meta.json");

    std::ostringstream json;
    json << "{\n"
         << "  \"image_base\": \"0x" << std::hex << mod.base << "\",\n"
         << "  \"size_of_image\": " << std::dec << mod.size_of_image << ",\n"
         << "  \"timestamp\": \"0x" << std::hex << mod.timestamp << "\",\n"
         << "  \"readable_pages\": " << std::dec << readable_pages << ",\n"
         << "  \"total_pages\": " << std::dec << total_pages << ",\n"
         << "  \"sections\": [\n";

    for (size_t i = 0; i < mod.sections.size(); ++i) {
        const auto& s = mod.sections[i];
        std::array<uint64_t, 256> hist{};
        uint64_t non_zero = 0;
        uint64_t counted = 0;
        const size_t start = std::min<size_t>(s.virtual_address, image.size());
        const size_t end = std::min<size_t>(start + s.virtual_size, image.size());
        for (size_t p = start; p < end; ++p) {
            const uint8_t b = image[p];
            ++hist[b];
            if (b != 0) ++non_zero;
            ++counted;
        }
        const double ent = compute_entropy(hist, counted);

        json << "    {"
             << "\"name\": \"" << s.name << "\", "
             << "\"va\": \"0x" << std::hex << s.virtual_address << "\", "
             << "\"vsize\": " << std::dec << s.virtual_size << ", "
             << "\"flags\": \"0x" << std::hex << s.characteristics << "\", "
             << "\"non_zero\": " << std::dec << non_zero << ", "
             << "\"entropy\": " << ent
             << "}";
        if (i + 1 < mod.sections.size()) {
            json << ",";
        }
        json << "\n";
    }
    json << "  ]\n}\n";

    {
        std::ofstream mfs(meta_path, std::ios::binary | std::ios::trunc);
        const std::string ms = json.str();
        mfs.write(ms.data(), static_cast<std::streamsize>(ms.size()));
    }

    std::ostringstream sum;
    sum << "OK dumped " << mod.size_of_image << " bytes ("
        << readable_pages << "/" << total_pages << " pages) to " << out_bin.string();
    summary_out = sum.str();
    return true;
}

std::string hex_peek(uintptr_t addr, size_t len) {
    if (len == 0 || len > 512) {
        return "ERROR: len must be 1..512";
    }
    std::vector<uint8_t> buf(len, 0);
    if (!safe_read(addr, buf.data(), len)) {
        return "ERROR: ReadProcessMemory failed";
    }
    std::ostringstream oss;
    char tmp[8]{};
    for (size_t i = 0; i < len; ++i) {
        std::snprintf(tmp, sizeof(tmp), "%02X", buf[i]);
        oss << tmp;
        if (i + 1 < len) {
            oss << ((i % 16 == 15) ? '\n' : ' ');
        }
    }
    return oss.str();
}

}  // namespace swbf2vr::mem
