#include "engine/firing_data.hpp"

#include "common/mem.hpp"
#include "engine/frostbite.hpp"

#include <windows.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <unordered_set>

namespace swbf2vr::engine::firing {

namespace {

constexpr size_t kChunk = 1u << 20;

// Dynamic image range check (never hardcode image size; supports all Steam/EA/Epic builds).
bool is_main_image_addr(uint64_t q) {
    static const std::pair<uintptr_t, uintptr_t> kRange = []() {
        const mem::ModuleInfo mod = mem::get_main_module_info();
        if (mod.base != 0 && mod.size_of_image != 0) {
            return std::make_pair(mod.base, mod.base + static_cast<uintptr_t>(mod.size_of_image));
        }
        return std::make_pair(uintptr_t{0x140000000ull}, uintptr_t{0x148000000ull});
    }();
    return q >= kRange.first && q < kRange.second;
}

bool inside(const std::vector<Span>& spans, uintptr_t a) {
    return std::any_of(spans.begin(), spans.end(), [a](const Span& s) { return a >= s.base && a < s.base + s.size; });
}

// Calls fn(address, bytes, size) over readable parts of the spans. `overlap` bytes repeat between chunks.
template <typename Fn>
void for_chunks(const std::vector<Span>& spans, size_t overlap, Fn&& fn, uint32_t throttle_ms = 0,
                const std::atomic<bool>* stop_flag = nullptr) {
    // Mapped rather than heap memory: heap_spans() skips it, so copies in here are never mistaken for the original.
    struct Buffer {
        HANDLE h = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, kChunk, nullptr);
        uint8_t* p = h ? static_cast<uint8_t*>(MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, kChunk)) : nullptr;
        ~Buffer() {
            if (p) UnmapViewOfFile(p);
            if (h) CloseHandle(h);
        }
        uint8_t* data() const { return p; }
    } buf;
    if (!buf.p) return;
    size_t since_yield = 0;
    constexpr size_t kYieldStride = 16u * kChunk;  // Yield every 16 MB on throttled background heap scans
    for (const Span& s : spans) {
        if (stop_flag && stop_flag->load(std::memory_order_acquire)) break;
        for (size_t off = 0; off < s.size;) {
            if (stop_flag && stop_flag->load(std::memory_order_acquire)) return;
            const size_t n = std::min(kChunk, s.size - off);
            if (mem::safe_read(s.base + off, buf.data(), n)) {
                fn(s.base + off, buf.data(), n);
            } else {
                for (size_t p = 0; p < n; p += 4096) {  // Skip only the pages that can't be read
                    if (stop_flag && stop_flag->load(std::memory_order_acquire)) return;
                    const size_t m = std::min<size_t>(4096, n - p);
                    if (mem::safe_read(s.base + off + p, buf.data(), m)) fn(s.base + off + p, buf.data(), m);
                }
            }
            if (throttle_ms > 0) {
                since_yield += n;
                if (since_yield >= kYieldStride) {
                    since_yield = 0;
                    if (stop_flag && stop_flag->load(std::memory_order_acquire)) return;
                    Sleep(throttle_ms);
                }
            }
            if (off + n >= s.size) break;
            off += n - overlap;
        }
    }
}

void add(std::string& r, const char* fmt, ...) {
    char b[512]{};
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    r += b;
}

void dump(std::string& r, const char* label, uintptr_t at, size_t len) {
    add(r, "[%s] 0x%llX\n", label, static_cast<unsigned long long>(at));
    for (size_t i = 0; i < len; i += 16) {
        uint8_t b[16]{};
        if (!mem::safe_read(at + i, b, sizeof(b))) break;
        add(r, "  +%03zX", i);
        for (uint8_t v : b) add(r, " %02X", v);
        r += "\n";
    }
}

// Printable text of at least `min_len` characters at `at`, or empty.
std::string read_text(uintptr_t at, size_t min_len) {
    char b[128]{};
    const size_t n = std::min<size_t>(sizeof(b) - 1, 4096 - (at & 4095));
    if (at < 0x10000 || !mem::safe_read(at, b, n)) return {};
    const size_t len = strnlen(b, sizeof(b));
    if (len < min_len || len >= n) return {};
    for (size_t i = 0; i < len; ++i) {
        const char c = b[i];
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '/' || c == '-' || c == '.' || c == ' ')) return {};
    }
    return std::string(b, len);
}

std::vector<uintptr_t> find_name(const Image& image, const char* name) {
    std::vector<uintptr_t> out;
    const size_t len = std::strlen(name) + 1;
    for_chunks(image.strings, 64, [&](uintptr_t at, const uint8_t* p, size_t n) {
        for (size_t i = 0; i + len <= n; ++i) {
            if (p[i] == static_cast<uint8_t>(name[0]) && std::memcmp(p + i, name, len) == 0) out.push_back(at + i);
        }
    });
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<uintptr_t> places_of(const Image& image, const std::vector<uintptr_t>& values) {
    std::vector<uintptr_t> out;
    if (values.empty()) return out;
    for (const Hit& h : find_values(image.tables, values, 4096)) out.push_back(h.at);
    return out;
}

// The member of `v` closest to `to`, if within `range`.
uintptr_t closest(const std::vector<uintptr_t>& v, uintptr_t to, uintptr_t range) {
    uintptr_t best = 0;
    uintptr_t best_d = range + 1;
    for (uintptr_t a : v) {
        const uintptr_t d = a > to ? a - to : to - a;
        if (d < best_d) {
            best = a;
            best_d = d;
        }
    }
    return best;
}

uint32_t u16_at(uintptr_t a) {
    uint16_t v = 0xFFFF;
    mem::safe_read(a, &v, sizeof(v));
    return v;
}

// Extract the .rdata vtable written by a Frostbite 3 DataContainer constructor (at TypeInfoData + 0x38).
// Verified in SWBF2 (2017): ctors execute `lea rax, [rip + vtable]; mov [reg], rax` within the first 128 bytes.
uintptr_t extract_vtable_from_ctor(const Image& image, uintptr_t ctor_va) {
    if (!inside(image.code, ctor_va)) {
        return 0;
    }
    uint8_t bytes[128]{};
    if (!mem::safe_read(ctor_va, bytes, sizeof(bytes))) {
        return 0;
    }
    uintptr_t best = 0;
    for (size_t i = 0; i + 7 <= sizeof(bytes); ++i) {
        if ((bytes[i] == 0x48 || bytes[i] == 0x4C) && bytes[i + 1] == 0x8D && (bytes[i + 2] & 0xC7) == 0x05) {
            int32_t rel = 0;
            std::memcpy(&rel, bytes + i + 3, sizeof(rel));
            const uintptr_t cand = ctor_va + i + 7 + static_cast<intptr_t>(rel);
            if ((cand & 7u) != 0 || !inside(image.vtables, cand)) {
                continue;
            }
            uintptr_t fn0 = 0;
            if (mem::safe_read(cand, &fn0, sizeof(fn0)) && inside(image.code, fn0)) {
                // Keep scanning so if a base DataContainer ctor is inlined first, we pick
                // the final derived class vtable written in the constructor prolog.
                best = cand;
            }
        }
    }
    return best;
}

// Read Frostbite 3 TypeInfoData field map (supports both ClassInfo fields at +0x30 and ValueType/struct fields at +0x50).
void collect_typeinfo_fields(uintptr_t info_data,
                             std::unordered_map<std::string, uint32_t>& out,
                             int depth = 0) {
    if (info_data < 0x10000 || depth > 8) {
        return;
    }
    // Recurse into parent class when TypeInfoData+0x28 points to a superclass ClassInfo/ClassInfoData.
    uintptr_t super_ptr = 0;
    if (mem::safe_read(info_data + 0x28, &super_ptr, sizeof(super_ptr)) && super_ptr >= 0x10000 && super_ptr != info_data) {
        uintptr_t first_word = 0;
        if (mem::safe_read(super_ptr, &first_word, sizeof(first_word)) && first_word >= 0x10000) {
            uintptr_t grand_name = 0;
            if (mem::safe_read(first_word, &grand_name, sizeof(grand_name)) && !read_text(grand_name, 3).empty()) {
                collect_typeinfo_fields(first_word, out, depth + 1);
            } else if (!read_text(first_word, 3).empty()) {
                collect_typeinfo_fields(super_ptr, out, depth + 1);
            }
        }
    }

    uint16_t field_count = 0;
    if (!mem::safe_read(info_data + 0x22, &field_count, sizeof(field_count)) || field_count == 0 || field_count > 1024) {
        return;
    }
    constexpr size_t kStride = 0x18;
    // ClassInfoData places fields at +0x30; ValueTypeInfoData (like ShotConfigData) places fields at +0x50.
    for (const size_t ptr_off : {size_t{0x30}, size_t{0x50}}) {
        uintptr_t fields_ptr = 0;
        if (!mem::safe_read(info_data + ptr_off, &fields_ptr, sizeof(fields_ptr)) || fields_ptr < 0x10000 || (fields_ptr & 7u) != 0) {
            continue;
        }
        size_t found = 0;
        for (uint16_t i = 0; i < field_count; ++i) {
            const uintptr_t entry = fields_ptr + static_cast<uintptr_t>(i) * kStride;
            uintptr_t name_ptr = 0;
            uint16_t off = 0;
            if (!mem::safe_read(entry, &name_ptr, sizeof(name_ptr)) || !mem::safe_read(entry + 0x0A, &off, sizeof(off))) {
                continue;
            }
            const std::string fname = read_text(name_ptr, 2);
            if (!fname.empty() && off < 0x2000) {
                out[fname] = off;
                ++found;
            }
        }
        if (found > 0) {
            return;
        }
    }
}

bool resolve_via_runtime_typeinfo(const Image& image, Layout& out, std::string& r) {
    const uintptr_t first_ptr = engine::symbols().typeinfo_first_ptr;
    if (first_ptr < 0x10000) {
        return false;
    }
    uintptr_t cur = 0;
    if (!mem::safe_read(first_ptr, &cur, sizeof(cur)) || cur < 0x10000) {
        return false;
    }

    uintptr_t ffd_data = 0;
    uintptr_t scd_data = 0;
    size_t visited = 0;
    constexpr size_t kMaxTypes = 200000;
    while (cur >= 0x10000 && visited < kMaxTypes && (ffd_data == 0 || scd_data == 0)) {
        uintptr_t info_data = 0;
        uintptr_t next_ti = 0;
        if (!mem::safe_read(cur, &info_data, sizeof(info_data)) || !mem::safe_read(cur + 8, &next_ti, sizeof(next_ti))) {
            break;
        }
        uintptr_t name_ptr = 0;
        if (info_data >= 0x10000 && mem::safe_read(info_data, &name_ptr, sizeof(name_ptr))) {
            const std::string nm = read_text(name_ptr, 4);
            if (nm == "FiringFunctionData") {
                ffd_data = info_data;
            } else if (nm == "ShotConfigData") {
                scd_data = info_data;
            }
        }
        ++visited;
        if (next_ti == cur) break;
        cur = next_ti;
    }

    add(r, "typeinfo walk: visited=%zu FiringFunctionData=0x%llX ShotConfigData=0x%llX\n",
        visited, static_cast<unsigned long long>(ffd_data), static_cast<unsigned long long>(scd_data));
    if (ffd_data == 0 || scd_data == 0) {
        return false;
    }

    std::unordered_map<std::string, uint32_t> ffd_fields;
    std::unordered_map<std::string, uint32_t> scd_fields;
    collect_typeinfo_fields(ffd_data, ffd_fields);
    collect_typeinfo_fields(scd_data, scd_fields);

    auto get_f = [](const std::unordered_map<std::string, uint32_t>& m, const char* k, uint32_t& dst) -> bool {
        const auto it = m.find(k);
        if (it == m.end()) return false;
        dst = it->second;
        return true;
    };

    uint32_t shot = 0, overheat = 0;
    uint32_t pos = 0, dir = 0, spd = 0, vis = 0, force = 0;
    const bool have_fields =
        get_f(ffd_fields, "Shot", shot) &&
        get_f(ffd_fields, "OverHeat", overheat) &&
        get_f(scd_fields, "InitialPosition", pos) &&
        get_f(scd_fields, "InitialDirection", dir) &&
        get_f(scd_fields, "InitialSpeed", spd) &&
        get_f(scd_fields, "SpawnVisualAtWeaponBone", vis) &&
        get_f(scd_fields, "ForceSpawnToCamera", force);

    const bool vecs = dir != pos && pos != spd && dir != spd && ((dir | pos | spd) & 0xFu) == 0 &&
                      std::max({dir, pos, spd}) < 0x200;
    const bool bools = vis != force && vis < 0x200 && force < 0x200;
    const bool shot_ok = shot != overheat && shot >= 0x10 && shot < 0x400 && (shot & 7u) == 0;

    uintptr_t ctor_va = 0;
    mem::safe_read(ffd_data + 0x38, &ctor_va, sizeof(ctor_va));
    const uintptr_t vt = extract_vtable_from_ctor(image, ctor_va);
    add(r, "typeinfo fields ok=%d (vecs=%d bools=%d shot=%d) shot=0x%X pos=0x%X dir=0x%X speed=0x%X visual=0x%X force=0x%X ctor=0x%llX vt=0x%llX\n",
        have_fields ? 1 : 0, vecs ? 1 : 0, bools ? 1 : 0, shot_ok ? 1 : 0,
        shot, pos, dir, spd, vis, force,
        static_cast<unsigned long long>(ctor_va), static_cast<unsigned long long>(vt));

    if (!have_fields || !vecs || !bools || !shot_ok || vt == 0) {
        return false;
    }

    out.shot = shot;
    out.position = pos;
    out.direction = dir;
    out.speed = spd;
    out.visual_at_bone = vis;
    out.force_to_camera = force;
    // Keep the 4-group hidden layout (exact vtable in group 0) expected by muzzle worker.
    for (uintptr_t back = 0; back <= 0x18; back += 8) {
        out.vtables.push_back(hide(vt - back));
    }
    out.valid = true;
    return true;
}

}  // namespace

Image game_image() {
    Image im;
    const mem::ModuleInfo mod = mem::get_main_module_info();
    for (const auto& s : mod.sections) {
        const Span sp{mod.base + s.virtual_address, s.virtual_size};
        if (s.characteristics & IMAGE_SCN_MEM_EXECUTE) {
            im.code.push_back(sp);
        } else if (s.name == ".rsrc" || s.name == ".pdata" || s.name == ".idata" || s.name == ".tls") {
            continue;
        } else if (s.name == ".rdata" || (s.characteristics & IMAGE_SCN_MEM_WRITE) == 0) {
            im.strings.push_back(sp);
            im.tables.push_back(sp);
            im.vtables.push_back(sp);
        } else if (s.name == ".data" || s.name == "typeinfo" || s.name == "fieldinf" ||
                   (s.characteristics & IMAGE_SCN_MEM_WRITE) != 0) {
            // DRM/packer builds may rename writable Frostbite typeinfo/fieldinfo sections
            // (e.g. .code / .sdata / .reloc).
            im.tables.push_back(sp);
        }
    }
    return im;
}

std::vector<uintptr_t> aimer_holder_targets(uintptr_t aimer) {
    std::vector<uintptr_t> out;
    if (aimer == 0) {
        return out;
    }
    if (aimer > kAimAssistOffsetInAimSim) {
        out.push_back(hide(aimer - kAimAssistOffsetInAimSim));
    }
    out.push_back(hide(aimer));
    return out;
}

std::vector<Hit> find_values(const std::vector<Span>& spans, const std::vector<uintptr_t>& values, size_t max_hits,
                             bool hidden, uint32_t throttle_ms, const std::atomic<bool>* stop_flag) {
    std::vector<Hit> out;
    if (values.empty()) return out;
    std::vector<uintptr_t> v = values;
    std::sort(v.begin(), v.end());
    const uintptr_t lo = v.front();
    const uintptr_t range = v.back() - lo;
    const uintptr_t bias = hidden ? kHide : 0;
    for_chunks(spans, 0, [&](uintptr_t at, const uint8_t* p, size_t n) {
        const size_t skip = (8 - (at & 7)) & 7;
        for (size_t i = skip; i + 8 <= n; i += 8) {
            uintptr_t q;
            std::memcpy(&q, p + i, 8);
            q += bias;
            if (q - lo > range || out.size() >= max_hits) continue;
            if (std::binary_search(v.begin(), v.end(), q)) out.push_back({at + i + bias, q});
        }
    }, throttle_ms, stop_flag);
    return out;
}

Layout resolve(const Image& image, std::string& r) {
    Layout out;
    // Fast Frostbite 3 (SWBF2 2017) path: direct TypeInfo::m_first + DataContainer ctor vtable resolution.
    if (resolve_via_runtime_typeinfo(image, out, r)) {
        return out;
    }

    // Fallback: section-based field/getType scanner (handles synthetic test images or non-TypeInfo layouts).
    const char* const names[] = {"InitialDirection", "InitialPosition", "InitialSpeed", "SpawnVisualAtWeaponBone",
                                 "ForceSpawnToCamera", "OverHeat", "Shot"};
    std::vector<uintptr_t> at[7];
    for (int i = 0; i < 7; ++i) {
        const auto strs = find_name(image, names[i]);
        at[i] = places_of(image, strs);
        add(r, "name %s: strings=%zu entries=%zu\n", names[i], strs.size(), at[i].size());
    }
    constexpr uintptr_t kNear = 0x400;
    uintptr_t e[7]{};
    for (uintptr_t dir : at[0]) {
        e[0] = dir;
        for (int i = 1; i < 5; ++i) e[i] = closest(at[i], dir, kNear);
        if (e[1] && e[2] && e[3] && e[4]) break;
        e[0] = 0;
    }
    for (uintptr_t heat : at[5]) {
        e[5] = heat;
        e[6] = closest(at[6], heat, kNear);
        if (e[6]) break;
    }
    for (int i = 0; i < 7; ++i) add(r, "entry %s: 0x%llX\n", names[i], static_cast<unsigned long long>(e[i]));
    if (e[0]) dump(r, "ShotConfigData fields", e[0] - 0x80, 0x300);
    if (e[5]) dump(r, "FiringFunctionData fields", e[5] - 0x140, 0x280);

    uint32_t key = 0;
    if (e[0] && e[6]) {
        for (uint32_t k = 8; k <= 0x16 && key == 0; k += 2) {
            const uint32_t d = u16_at(e[0] + k), p = u16_at(e[1] + k), s = u16_at(e[2] + k);
            const uint32_t v = u16_at(e[3] + k), f = u16_at(e[4] + k), sh = u16_at(e[6] + k), oh = u16_at(e[5] + k);
            const bool vecs = d != p && p != s && d != s && ((d | p | s) & 0xF) == 0 && std::max({d, p, s}) < 0x200;
            const bool bools = v != f && v < 0x200 && f < 0x200;
            const bool shot = sh != oh && sh >= 0x10 && sh < 0x400 && (sh & 7) == 0;
            if (vecs && bools && shot) key = k;
        }
    }
    add(r, "offset key=0x%X\n", key);
    if (key) {
        out.direction = u16_at(e[0] + key);
        out.position = u16_at(e[1] + key);
        out.speed = u16_at(e[2] + key);
        out.visual_at_bone = u16_at(e[3] + key);
        out.force_to_camera = u16_at(e[4] + key);
        out.shot = u16_at(e[6] + key);
        add(r, "offsets shot=0x%X pos=0x%X dir=0x%X speed=0x%X visual=0x%X force=0x%X\n", out.shot, out.position,
            out.direction, out.speed, out.visual_at_bone, out.force_to_camera);
    }

    const auto info = places_of(image, find_name(image, "FiringFunctionData"));
    const auto types = places_of(image, info);
    add(r, "type descriptions=%zu objects=%zu\n", info.size(), types.size());
    std::vector<uintptr_t> getters;
    if (!types.empty()) {
        for_chunks(image.code, 16, [&](uintptr_t base, const uint8_t* p, size_t n) {
            for (size_t i = 0; i + 8 <= n; ++i) {
                if (p[i] != 0x48 || p[i + 1] != 0x8D || p[i + 2] != 0x05 || p[i + 7] != 0xC3) continue;
                int32_t rel;
                std::memcpy(&rel, p + i + 3, 4);
                const uintptr_t t = base + i + 7 + static_cast<intptr_t>(rel);
                if (std::find(types.begin(), types.end(), t) != types.end()) getters.push_back(base + i);
            }
        });
    }
    std::sort(getters.begin(), getters.end());
    getters.erase(std::unique(getters.begin(), getters.end()), getters.end());
    auto slots = find_values(image.vtables, getters, 64);
    add(r, "getType functions=%zu vtable slots=%zu\n", getters.size(), slots.size());
    for (uintptr_t back = 0; back <= 0x18; back += 8) {
        for (const Hit& h : slots) out.vtables.push_back(hide(h.at - back));
    }
    if (!slots.empty()) SecureZeroMemory(slots.data(), slots.size() * sizeof(slots[0]));
    out.valid = key != 0 && !out.vtables.empty();
    return out;
}

std::vector<Span> heap_spans() {
    std::vector<Span> out;
    MEMORY_BASIC_INFORMATION mbi{};
    uintptr_t a = 0x10000;
    const auto* tib = reinterpret_cast<const NT_TIB*>(NtCurrentTeb());
    const auto own_lo = reinterpret_cast<uintptr_t>(tib->StackLimit);
    const auto own_hi = reinterpret_cast<uintptr_t>(tib->StackBase);
    PVOID stack = nullptr;  // Allocation with a guard page: a thread's stack
    while (VirtualQuery(reinterpret_cast<LPCVOID>(a), &mbi, sizeof(mbi)) == sizeof(mbi)) {
        const uintptr_t base = reinterpret_cast<uintptr_t>(mbi.BaseAddress);
        if (mbi.State == MEM_COMMIT && (mbi.Protect & PAGE_GUARD)) stack = mbi.AllocationBase;
        if (mbi.State == MEM_COMMIT && mbi.Type == MEM_PRIVATE && mbi.Protect == PAGE_READWRITE &&
            mbi.AllocationBase != stack && (base >= own_hi || base + mbi.RegionSize <= own_lo)) {
            out.push_back({base, mbi.RegionSize});
        }
        const uintptr_t next = base + mbi.RegionSize;
        if (next <= a) break;
        a = next;
    }
    return out;
}

bool read_shot(uintptr_t object, const Layout& l, Shot& s) {
    const uintptr_t b = object + l.shot;
    return mem::safe_read(b + l.position, s.position, 12) && mem::safe_read(b + l.direction, s.direction, 12) &&
           mem::safe_read(b + l.speed, s.speed, 12) && mem::safe_read(b + l.visual_at_bone, &s.visual_at_bone, 1) &&
           mem::safe_read(b + l.force_to_camera, &s.force_to_camera, 1);
}

bool is_plausible(const Shot& s) {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(s.position[i]) || !std::isfinite(s.direction[i]) || !std::isfinite(s.speed[i])) return false;
        if (std::fabs(s.position[i]) > 20.0f || std::fabs(s.direction[i]) > 360.0f || std::fabs(s.speed[i]) > 20000.0f) return false;
    }
    return s.visual_at_bone <= 1 && s.force_to_camera <= 1;
}

std::vector<Reached> reach_targets(const std::vector<Span>& seeds, const std::vector<uintptr_t>& targets,
                                   int max_depth, size_t max_nodes, const std::atomic<bool>* stop_flag) {
    constexpr size_t kObject = 0x400;
    std::vector<Reached> found;
    std::unordered_set<uintptr_t> seen;
    std::vector<Span> level = seeds;
    alignas(16) uint64_t buf[512];
    size_t nodes = 0;
    int stop_after = max_depth;
    for (int depth = 1; depth <= stop_after && !level.empty() && nodes < max_nodes; ++depth) {
        if (stop_flag && stop_flag->load(std::memory_order_acquire)) break;
        std::vector<Span> next;
        for (const Span& s : level) {
            if (++nodes > max_nodes) break;
            if (stop_flag && stop_flag->load(std::memory_order_acquire)) break;
            const uintptr_t end = show(s.base) + s.size;
            for (uintptr_t at = show(s.base) & ~uintptr_t{7}; at < end;) {
                // One page at a time, so an unreadable neighbour doesn't hide the rest.
                const size_t n = std::min<size_t>(4096 - (at & 4095), (end - at + 7) & ~size_t{7});
                if (mem::safe_read(at, buf, n)) {
                    for (size_t i = 0; i < n / 8; ++i) {
                        const uint64_t q = buf[i];
                        if (q < 0x10000 || q > 0x7FFFFFFFFFFFull || (q & 7)) continue;
                        if (is_main_image_addr(q)) continue;
                        if (!seen.insert(hide(q)).second) continue;
                        if (std::binary_search(targets.begin(), targets.end(), hide(q))) {
                            found.push_back({hide(q), depth});
                            stop_after = std::min(stop_after, depth + 1);
                        }
                        next.push_back({hide(q), kObject});
                    }
                }
                at += n;
            }
        }
        level.swap(next);
    }
    SecureZeroMemory(buf, sizeof(buf));
    return found;
}

TypeNames::TypeNames(const Image& image) : image_(image) {
    index_runtime_typeinfo();
}

void TypeNames::index_runtime_typeinfo() {
    const uintptr_t first_ptr = engine::symbols().typeinfo_first_ptr;
    if (first_ptr < 0x10000) {
        return;
    }
    uintptr_t cur = 0;
    if (!mem::safe_read(first_ptr, &cur, sizeof(cur)) || cur < 0x10000) {
        return;
    }
    size_t visited = 0;
    constexpr size_t kMaxTypes = 200000;
    while (cur >= 0x10000 && visited < kMaxTypes) {
        uintptr_t info_data = 0;
        uintptr_t next_ti = 0;
        if (!mem::safe_read(cur, &info_data, sizeof(info_data)) || !mem::safe_read(cur + 8, &next_ti, sizeof(next_ti))) {
            break;
        }
        uintptr_t name_ptr = 0;
        if (info_data >= 0x10000 && mem::safe_read(info_data, &name_ptr, sizeof(name_ptr))) {
            std::string nm = read_text(name_ptr, 3);
            if (!nm.empty()) {
                type_by_addr_.try_emplace(cur, nm);
                type_by_addr_.try_emplace(info_data, nm);
                // SWBF2 (2017) DataContainer subclasses share vtable[0] (mov rax,[rcx+8]; ret),
                // so map their exact .rdata vtable directly from their ClassInfoData+0x38 constructor.
                uintptr_t ctor_va = 0;
                if (mem::safe_read(info_data + 0x38, &ctor_va, sizeof(ctor_va)) && inside(image_.code, ctor_va)) {
                    const uintptr_t vt = extract_vtable_from_ctor(image_, ctor_va);
                    if (vt != 0) {
                        cache_.try_emplace(vt, std::move(nm));
                    }
                }
            }
        }
        ++visited;
        if (next_ti == cur) break;
        cur = next_ti;
    }
}

bool TypeNames::is_known_vtable_region(uintptr_t vtable) const {
    return (vtable & 7u) == 0 && inside(image_.vtables, vtable);
}

const std::string& TypeNames::of_vtable(uintptr_t vtable) {
    static const std::string kNone;
    if ((vtable & 7) || !inside(image_.vtables, vtable)) return kNone;
    auto [it, fresh] = cache_.try_emplace(vtable);
    if (!fresh) return it->second;
    // Runtime entities/components may expose getType() at vtable[0]: `lea rax, [rip+disp]; ret`.
    uintptr_t fn = 0;
    uint8_t c[8]{};
    if (!mem::safe_read(vtable, &fn, 8) || !inside(image_.code, fn) || !mem::safe_read(fn, c, 8) || c[0] != 0x48 ||
        c[1] != 0x8D || c[2] != 0x05 || c[7] != 0xC3) {
        return it->second;
    }
    int32_t rel;
    std::memcpy(&rel, c + 3, 4);
    const uintptr_t target = fn + 7 + static_cast<intptr_t>(rel);
    if (const auto tit = type_by_addr_.find(target); tit != type_by_addr_.end()) {
        it->second = tit->second;
        return it->second;
    }
    uintptr_t info = 0, name = 0;
    if (inside(image_.tables, target) && mem::safe_read(target, &info, 8)) {
        if (inside(image_.tables, info) && mem::safe_read(info, &name, 8) && inside(image_.strings, name)) {
            it->second = read_text(name, 3);
        } else if (inside(image_.strings, info)) {
            it->second = read_text(info, 3);
        }
    }
    return it->second;
}

std::vector<Named> named_weapons(TypeNames& types, const std::vector<uintptr_t>& links, int max_depth, size_t max_nodes) {
    struct Node {
        uintptr_t at = 0;  // hidden
        uintptr_t distance = 0;
    };
    std::vector<Named> out;
    std::unordered_set<uintptr_t> seen;
    std::vector<Node> level;
    uint64_t buf[512];
    auto consider = [&](uint64_t q, uintptr_t distance, std::vector<Node>& to) {
        if (q < 0x10000 || q > 0x7FFFFFFFFFFFull || (q & 7)) return;
        if (is_main_image_addr(q)) return;
        if (seen.insert(hide(q)).second) to.push_back({hide(q), distance});
    };
    std::vector<Node> roots;
    for (uintptr_t link : links) {
        const uintptr_t at = show(link);
        for (uintptr_t p = (at - 0x5000) & ~uintptr_t{7}; p < at + 0x400;) {
            const size_t n = std::min<size_t>(4096 - (p & 4095), at + 0x400 - p) & ~size_t{7};
            if (n == 0) break;
            if (mem::safe_read(p, buf, n)) {
                for (size_t i = 0; i < n / 8; ++i) {
                    const uintptr_t from = p + i * 8;
                    if (buf[i] >= 0x10000 && buf[i] <= 0x7FFFFFFFFFFFull) roots.push_back({hide(buf[i]), from > at ? from - at : at - from});
                }
            }
            p += n;
        }
    }
    auto nearest = [](const Node& a, const Node& b) { return a.distance < b.distance; };
    std::stable_sort(roots.begin(), roots.end(), nearest);
    for (const Node& r : roots) consider(show(r.at), r.distance, level);
    size_t nodes = 0;
    for (int depth = 1; depth <= max_depth && !level.empty() && nodes < max_nodes; ++depth) {
        std::vector<Node> next;
        for (const Node& node : level) {
            if (++nodes > max_nodes) break;
            const uintptr_t at = show(node.at);
            const size_t n = std::min<size_t>(0x400, 4096 - (at & 4095));
            if (!mem::safe_read(at, buf, n)) continue;
            const std::string& type = types.of_vtable(buf[0]);
            if (type.find("Weapon") != std::string::npos && out.size() < 400) {
                Named w{type, {}, depth, node.distance};
                for (size_t i = 2; i < 8 && i < n / 8 && w.name.empty(); ++i) w.name = read_text(buf[i], 4);
                out.push_back(std::move(w));
            }
            for (size_t i = 0; i < n / 8; ++i) consider(buf[i], node.distance, next);
        }
        level.swap(next);  // Built in order, so still nearest first
    }
    SecureZeroMemory(buf, sizeof(buf));
    return out;
}

uintptr_t weapon_beside(TypeNames& types, uintptr_t link) {
    constexpr intptr_t kSteps[] = {8, -8, 16, -16, 24, -24, 32, -32, 40, -40, 48, -48, 64, -64};
    // Pass 1: exact ClientSoldierWeapon vtable match.
    for (const intptr_t step : kSteps) {
        uintptr_t w = 0, vt = 0;
        if (mem::safe_read(show(link) + step, &w, 8) && w >= 0x10000 && !(w & 7) && mem::safe_read(w, &vt, 8) &&
            types.of_vtable(vt) == "ClientSoldierWeapon") {
            return hide(w);
        }
    }
    // Pass 2 (SWBF2 2017): verify a neighboring runtime object holding a direct SoldierWeaponData*
    // (or SoldierWeaponBlueprint*/SoldierWeaponUnlockAsset*) member pointer.
    uint64_t fields[64]{};
    for (const intptr_t step : kSteps) {
        uintptr_t w = 0, vt = 0;
        if (!mem::safe_read(show(link) + step, &w, 8) || w < 0x10000 || w > 0x7FFFFFFFFFFFull || (w & 7) ||
            is_main_image_addr(w) || !mem::safe_read(w, &vt, 8) || !types.is_known_vtable_region(vt)) {
            continue;
        }
        const size_t n = std::min<size_t>(sizeof(fields), 4096 - (w & 4095));
        if (!mem::safe_read(w, fields, n)) continue;
        for (size_t i = 1; i < n / 8; ++i) {
            const uint64_t q = fields[i];
            if (q < 0x10000 || q > 0x7FFFFFFFFFFFull || (q & 7) || is_main_image_addr(q)) continue;
            uintptr_t cvt = 0;
            if (!mem::safe_read(q, &cvt, 8)) continue;
            const std::string& ct = types.of_vtable(cvt);
            if (ct == "SoldierWeaponData" || ct == "SoldierWeaponBlueprint" || ct == "SoldierWeaponUnlockAsset") {
                SecureZeroMemory(fields, sizeof(fields));
                return hide(w);
            }
        }
    }
    SecureZeroMemory(fields, sizeof(fields));
    return 0;
}

std::string weapon_name(TypeNames& types, uintptr_t weapon) {
    // The weapon points at its data, which points at its blueprint/unlock asset.
    // Nothing else is searched, so another weapon's name can't be picked up.
    std::vector<uintptr_t> level{weapon};
    std::unordered_set<uintptr_t> seen{weapon};
    uint64_t buf[0x80];
    std::string unlock;
    std::string data_name;
    size_t nodes = 0;
    for (int depth = 0; depth <= 3; ++depth) {
        std::vector<uintptr_t> next;
        for (const uintptr_t hidden : level) {
            if (++nodes > 4000) break;
            const uintptr_t at = show(hidden);
            const size_t n = std::min<size_t>(sizeof(buf), 4096 - (at & 4095));
            if (!mem::safe_read(at, buf, n)) continue;
            const std::string& type = types.of_vtable(buf[0]);
            if (depth > 0 && (type == "SoldierWeaponBlueprint" || type == "SoldierWeaponUnlockAsset" ||
                              type == "SoldierWeaponData")) {
                std::string name;
                for (size_t i = 2; i < 8 && i < n / 8 && name.empty(); ++i) name = read_text(buf[i], 4);
                if (!name.empty() && type == "SoldierWeaponBlueprint") {
                    SecureZeroMemory(buf, sizeof(buf));
                    return name;
                }
                if (!name.empty() && type == "SoldierWeaponUnlockAsset" && unlock.empty()) unlock = name;
                if (!name.empty() && type == "SoldierWeaponData" && data_name.empty()) data_name = name;
            }
            for (size_t i = 0; i < n / 8; ++i) {
                const uint64_t q = buf[i];
                if (q < 0x10000 || q > 0x7FFFFFFFFFFFull || (q & 7) || is_main_image_addr(q)) continue;
                if (seen.insert(hide(q)).second) next.push_back(hide(q));
            }
        }
        level.swap(next);
    }
    SecureZeroMemory(buf, sizeof(buf));
    std::string chosen = !unlock.empty() ? std::move(unlock) : std::move(data_name);
    // "…/U_E11" and "…/E11" are the same gun.
    const size_t slash = chosen.find_last_of('/');
    if (slash != std::string::npos && chosen.compare(slash + 1, 2, "U_") == 0) chosen.erase(slash + 1, 2);
    return chosen;
}

std::vector<Span> spans_near(const std::vector<Span>& spans, const std::vector<uintptr_t>& around, uintptr_t reach) {
    std::vector<Span> want;
    for (uintptr_t a : around) {
        const uintptr_t at = show(a);
        const uintptr_t lo = at > reach ? (at - reach) & ~uintptr_t{4095} : 0;
        want.push_back({lo, at + reach - lo});
    }
    std::sort(want.begin(), want.end(), [](const Span& a, const Span& b) { return a.base < b.base; });
    std::vector<Span> out;
    uintptr_t done = 0;
    for (const Span& w : want) {
        const uintptr_t from = std::max(w.base, done);
        const uintptr_t to = w.base + w.size;
        for (const Span& s : spans) {
            const uintptr_t lo = std::max(from, s.base);
            const uintptr_t hi = std::min(to, s.base + s.size);
            if (lo < hi) out.push_back({lo, hi - lo});
        }
        done = std::max(done, to);
    }
    return out;
}

std::string short_weapon_name(const std::string& asset_name) {
    const size_t slash = asset_name.find_last_of('/');
    std::string s = slash == std::string::npos ? asset_name : asset_name.substr(slash + 1);
    for (const char* p : {"U_", "SWBP_", "WPN_", "Weapon_", "W_"}) {
        const size_t n = std::strlen(p);
        if (s.size() > n + 1 && s.compare(0, n, p) == 0) {
            s.erase(0, n);
            break;
        }
    }
    return s;
}

}  // namespace swbf2vr::engine::firing
