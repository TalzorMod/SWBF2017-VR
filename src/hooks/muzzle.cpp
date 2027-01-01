#include "hooks/muzzle.hpp"

#include "common/log.hpp"
#include "common/mem.hpp"
#include "engine/firing_data.hpp"

#include <windows.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

namespace swbf2vr::hooks::muzzle {

namespace {

namespace fd = engine::firing;

struct Saved {
    fd::Shot original{};
    float written[3]{};
    uintptr_t vtable = 0;  // fd::hide() form
    bool patched = false;
};

std::mutex g_mutex;
PoseProvider g_provider;
Settings g_settings{};
fd::Layout g_layout{};
std::vector<uintptr_t> g_all;   // Every weapon's firing data, all in fd::hide() form
std::vector<uintptr_t> g_mine;  // The ones the player is carrying
std::map<uintptr_t, Saved> g_saved;
bool g_any_patched = false;
uintptr_t g_aimer = 0;
std::filesystem::path g_report_path;
std::atomic<bool> g_started{false};
std::atomic<bool> g_stop{false};
std::atomic<bool> g_aim_live{false};
std::atomic<uint64_t> g_level_gen{0};
std::mutex g_wake_mutex;
std::condition_variable g_wake_cv;
std::thread g_worker;

bool wait_interruptible_ms(uint32_t ms) {
    std::unique_lock<std::mutex> lock(g_wake_mutex);
    return !g_wake_cv.wait_for(lock, std::chrono::milliseconds(ms), []() {
        return g_stop.load(std::memory_order_acquire);
    });
}
uint64_t g_applied = 0;
std::string g_weapon;
bool g_weapon_known = false;
uint64_t g_weapon_lost_ms = 0;
constexpr uint64_t kWeaponWaitMs = 8000;

void set_weapon_known_locked(bool known) {
    if (g_weapon_known && !known) g_weapon_lost_ms = GetTickCount64();
    g_weapon_known = known;
}

bool g_have_point = false;
math::Vec3 g_point{};  // Current shot origin in tracking space, relative to the soldier's eye
bool g_have_drawn_point = false;
math::Vec3 g_drawn_point{};  // Latest drawn 1P gun muzzle in tracking space, relative to the soldier's eye
double g_gap_sum = 0.0;
float g_gap_max = 0.0f;
uint32_t g_gap_count = 0;

math::Vec3 to_tracking(const math::FirstPersonWeaponDelta& d, const math::Vec3& m) {
    return math::rotate_vec3(math::mul(math::quat_from_yaw_rad(d.aim_yaw_rad), math::quat_from_pitch_rad(d.aim_pitch_rad)), m);
}

bool put(uintptr_t at, const void* v, size_t n) {
    return mem::safe_write(at, v, n);
}

bool still_there(uintptr_t object, uintptr_t vtable) {
    uintptr_t v = 0;
    return mem::safe_read(object, &v, sizeof(v)) && fd::hide(v) == vtable;
}

void restore_locked() {
    g_have_point = false;
    g_have_drawn_point = false;
    if (!g_any_patched) return;
    for (auto& [hidden, s] : g_saved) {
        if (!s.patched) continue;
        const uintptr_t object = fd::show(hidden);
        s.patched = false;
        fd::Shot now{};
        if (!still_there(object, s.vtable) || !fd::read_shot(object, g_layout, now) ||
            std::memcmp(now.position, s.written, 12) != 0) {
            continue;
        }
        put(object + g_layout.shot + g_layout.position, s.original.position, 12);
        put(object + g_layout.shot + g_layout.visual_at_bone, &s.original.visual_at_bone, 1);
    }
    g_any_patched = false;
}

void write_report(const std::string& text) {
    if (g_report_path.empty()) return;
    if (FILE* f = _wfopen(g_report_path.c_str(), L"wb")) {
        std::fwrite(text.data(), 1, text.size(), f);
        std::fclose(f);
    }
}

std::string describe(uintptr_t object, const fd::Layout& l) {
    fd::Shot s{};
    fd::read_shot(object, l, s);
    char b[256]{};
    std::snprintf(b, sizeof(b), "0x%llX pos=(%.3f,%.3f,%.3f) dir=(%.3f,%.3f,%.3f) speed=(%.1f,%.1f,%.1f) visual=%u force=%u",
                  static_cast<unsigned long long>(object), s.position[0], s.position[1], s.position[2], s.direction[0],
                  s.direction[1], s.direction[2], s.speed[0], s.speed[1], s.speed[2], s.visual_at_bone, s.force_to_camera);
    return b;
}

// All searching happens here, at idle priority with memory-bus throttling, away from VR frame pacing.
// FiringFunctionData objects are static per-level assets: scan the full heap at most ONCE per level
// and reuse the cached table on every respawn/loadout switch via fast local pointer walks.
void worker() {
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_IDLE);
    std::string report;
    fd::Layout layout{};
    uint64_t scanned_level_gen = ~uint64_t{0};
    bool level_weapons_scanned = false;
    int empty_scan_retries = 0;
    uintptr_t scanned_aimer = 0;
    uint64_t scanned_ms = 0;
    std::vector<fd::Hit> carried;  // Where the player's weapons point at the soldier's aiming object (values hidden)
    std::vector<uintptr_t> holders;  // Where the aimer / AimSim itself is referenced
    std::vector<uintptr_t> last_mine;
    int scans = 0;
    std::unique_ptr<fd::TypeNames> types;
    std::vector<uintptr_t> last_seen;  // Where the last weapon's objects were; the next ones are usually close by
    std::string weapon_now;
    bool explained = false;
    int pass = 0;

    auto keep_exact = [&](std::vector<fd::Hit>& links) {
        std::vector<fd::Hit> found_exact;
        for (const fd::Hit& h : links) {
            if (fd::weapon_beside(*types, h.at)) found_exact.push_back(h);
        }
        if (found_exact.empty()) return false;
        links = found_exact;
        return true;
    };
    auto links_to = [&](const std::vector<fd::Span>& where, const std::vector<uintptr_t>& to, uint32_t throttle_ms) {
        std::vector<uintptr_t> aiming;
        for (size_t i = 0; i < std::min<size_t>(to.size(), 4); ++i) {
            for (uintptr_t back = 0; back <= 0x400; back += 8) aiming.push_back(to[i] - back);
        }
        auto links = fd::find_values(where, aiming, 400, true, throttle_ms, &g_stop);
        std::erase_if(links, [&](const fd::Hit& h) {  // Links inside the aiming object itself
            return !fd::weapon_beside(*types, h.at) &&
                   std::any_of(to.begin(), to.end(), [&](uintptr_t a) { return h.at + 0x400 > a && h.at < a + 0x400; });
        });
        return links;
    };

    uint64_t last_rebind_ms = 0;
    for (; !g_stop.load(std::memory_order_acquire);) {
        if (!wait_interruptible_ms(250u)) break;
        if (g_stop.load(std::memory_order_acquire)) break;
        const uint64_t cur_level_gen = g_level_gen.load(std::memory_order_acquire);
        if (cur_level_gen != scanned_level_gen) {
            scanned_level_gen = cur_level_gen;
            level_weapons_scanned = false;
            empty_scan_retries = 0;
            scanned_aimer = 0;
            scanned_ms = 0;
            last_rebind_ms = 0;
            carried.clear();
            holders.clear();
            last_mine.clear();
            last_seen.clear();
            weapon_now.clear();
            explained = false;
            pass = 0;
        }

        if (!g_aim_live.load(std::memory_order_relaxed)) {
            continue;
        }
        uintptr_t aimer = 0;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            aimer = g_aimer;
        }
        if (aimer == 0) continue;
        if (!layout.valid) {
            if (scans++ > 0) return;
            const uint64_t t0 = GetTickCount64();
            const fd::Image img = fd::game_image();
            layout = fd::resolve(img, report);
            log::write("muzzle: weapon data layout %s in %llums (shot=0x%X pos=0x%X speed=0x%X visual=0x%X)",
                       layout.valid ? "found" : "NOT found", static_cast<unsigned long long>(GetTickCount64() - t0),
                       layout.shot, layout.position, layout.speed, layout.visual_at_bone);
            write_report(report);
            if (!layout.valid) return;
            types = std::make_unique<fd::TypeNames>(img);
        }
        const uint64_t now = GetTickCount64();
        const std::vector<uintptr_t> aimer_targets = fd::aimer_holder_targets(aimer);
        auto is_aimer_target = [&](uintptr_t hidden_val) {
            return std::find(aimer_targets.begin(), aimer_targets.end(), hidden_val) != aimer_targets.end();
        };

        // Weapons are replaced when the player respawns or changes loadout, and the old links go dead.
        std::erase_if(carried, [](const fd::Hit& h) {
            uintptr_t v = 0;
            return !mem::safe_read(fd::show(h.at), &v, sizeof(v)) || fd::hide(v) != h.value;
        });

        bool fresh_links = false;
        const bool need_initial_level_scan =
            !level_weapons_scanned && empty_scan_retries < 2 && (scanned_ms == 0 || now - scanned_ms > 5000);

        if (need_initial_level_scan) {
            holders.clear();
            const bool same_life = aimer == scanned_aimer;
            scanned_aimer = aimer;
            std::vector<uintptr_t> want = layout.vtables;
            want.insert(want.end(), aimer_targets.begin(), aimer_targets.end());
            size_t total = 0;
            const auto heap = fd::heap_spans();
            for (const auto& s : heap) total += s.size;
            const auto hits = fd::find_values(heap, want, 20000, true, 1u, &g_stop);
            if (g_stop.load(std::memory_order_acquire)) break;
            std::vector<uintptr_t> found;
            size_t rejected = 0;
            const size_t group = std::max<size_t>(1, layout.vtables.size() / 4);
            size_t per_group[4]{};
            auto group_of = [&](uintptr_t v) {
                return static_cast<size_t>(std::find(layout.vtables.begin(), layout.vtables.end(), v) - layout.vtables.begin()) / group;
            };
            for (const auto& h : hits) {
                if (!is_aimer_target(h.value)) ++per_group[std::min<size_t>(3, group_of(h.value))];
            }
            size_t use = 0;
            while (use < 3 && per_group[use] == 0) ++use;
            for (const auto& h : hits) {
                if (is_aimer_target(h.value)) {
                    holders.push_back(h.at);
                    continue;
                }
                if (group_of(h.value) != use) continue;
                fd::Shot s{};
                if ((h.at & 15) == 0 && fd::read_shot(fd::show(h.at), layout, s) && fd::is_plausible(s)) {
                    found.push_back(h.at);
                } else {
                    ++rejected;
                }
            }
            // Real objects stay put; leftovers on stacks or in freed memory soon change.
            const size_t first_look = found.size();
            if (!wait_interruptible_ms(250u)) break;
            std::erase_if(found, [&](uintptr_t hidden) {
                const uintptr_t o = fd::show(hidden);
                uintptr_t v = 0;
                fd::Shot s{};
                return !mem::safe_read(o, &v, sizeof(v)) || group_of(fd::hide(v)) != use ||
                       !fd::read_shot(o, layout, s) || !fd::is_plausible(s);
            });
            std::erase_if(holders, [&](uintptr_t at) {
                uintptr_t v = 0;
                return !mem::safe_read(fd::show(at), &v, sizeof(v)) || !is_aimer_target(fd::hide(v));
            });
            // Aimer/AimSim <- aiming object <- each weapon the player carries.
            if (!holders.empty()) {
                carried = links_to(heap, holders, 1u);
                keep_exact(carried);
            } else {
                carried.clear();
            }
            fresh_links = true;
            explained = false;
            for (size_t i = 0; i < std::min<size_t>(carried.size(), 24); ++i) {
                char line2[128]{};
                std::snprintf(line2, sizeof(line2), "link 0x%llX -> aiming object, 0x%llX before the aimer pointer\n",
                              static_cast<unsigned long long>(fd::show(carried[i].at)),
                              static_cast<unsigned long long>(holders.empty() ? 0 : holders[0] - carried[i].value));
                report += line2;
            }
            rejected += first_look - found.size();
            std::sort(found.begin(), found.end());
            scanned_ms = GetTickCount64();
            log::write("muzzle: scan %zuMB in %llums (once/level): weapons=%zu rejected=%zu aimer_refs=%zu links=%zu group=%zu",
                       total >> 20, static_cast<unsigned long long>(scanned_ms - now),
                       found.size(), rejected, holders.size(), carried.size(), use);
            char line[96]{};
            std::snprintf(line, sizeof(line), "\n== scan aimer=0x%llX weapons=%zu refs=%zu\n",
                          static_cast<unsigned long long>(aimer), found.size(), holders.size());
            report += line;
            for (size_t i = 0; i < std::min<size_t>(found.size(), 120); ++i) report += describe(fd::show(found[i]), layout) + "\n";
            if (report.size() < 400000) write_report(report);
            // Many rejects would mean the offsets are wrong, so leave everything alone.
            if (rejected > found.size()) {
                found.clear();
                last_mine.clear();
            }
            if (!found.empty()) {
                level_weapons_scanned = true;
            } else {
                ++empty_scan_retries;
            }
            std::lock_guard<std::mutex> lock(g_mutex);
            if (g_level_gen.load(std::memory_order_acquire) == cur_level_gen) {
                g_layout = layout;
                g_all = found;
                if (!same_life) {  // A repeat search keeps what already works
                    restore_locked();
                    g_saved.clear();
                    g_mine.clear();
                    last_mine.clear();
                }
            }
        } else if (level_weapons_scanned &&
                   (aimer != scanned_aimer ||
                    (carried.empty() && last_rebind_ms != 0 && now >= last_rebind_ms && (now - last_rebind_ms) >= 4000ull))) {
            // Respawn / loadout change within the same level: reuse cached g_all (ZERO 13 GB rescans!)
            // and do a lightweight local neighbourhood lookup (widen span on retry if links were missed).
            const bool is_retry = (aimer == scanned_aimer);
            const uint64_t t0 = GetTickCount64();
            std::vector<uintptr_t> spots = last_seen;
            spots.insert(spots.end(), aimer_targets.begin(), aimer_targets.end());
            const size_t radius = is_retry ? (64u << 20) : (32u << 20);
            const auto near_by = fd::spans_near(fd::heap_spans(), spots, radius);
            std::vector<uintptr_t> to;
            for (const auto& h : fd::find_values(near_by, aimer_targets, 64, true, 1u)) to.push_back(h.at);
            holders = to;
            carried = to.empty() ? std::vector<fd::Hit>{} : links_to(near_by, to, 1u);
            keep_exact(carried);
            scanned_aimer = aimer;
            last_rebind_ms = GetTickCount64();
            fresh_links = true;
            explained = false;
            if (!is_retry || !carried.empty()) {
                log::write("muzzle: respawn local rebind%s in %llums (cached weapons, aimer_refs=%zu links=%zu)",
                           is_retry ? " (retry)" : "",
                           static_cast<unsigned long long>(last_rebind_ms - t0), holders.size(), carried.size());
            }
            if (!is_retry) {
                std::lock_guard<std::mutex> lock(g_mutex);
                if (g_level_gen.load(std::memory_order_acquire) == cur_level_gen) {
                    restore_locked();
                    g_saved.clear();
                    g_mine.clear();
                    last_mine.clear();
                }
            }
        }
        std::vector<uintptr_t> all;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            all = g_all;
        }
        std::string name;
        for (const fd::Hit& h : carried) {
            const uintptr_t weapon = fd::weapon_beside(*types, h.at);
            if (!weapon) continue;
            last_seen = {h.at, h.value, weapon};
            name = fd::weapon_name(*types, weapon);
            if (!name.empty()) break;
        }
        if (!name.empty() && name != weapon_now) {
            weapon_now = name;
            log::write("muzzle: weapon in hand -> %s", name.c_str());
        }
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            if (g_aimer == aimer) {
                if (!name.empty()) g_weapon = name;
                set_weapon_known_locked(!name.empty());
            }
        }
        if (name.empty() && !explained && !carried.empty()) {
            explained = true;
            std::vector<uintptr_t> links;
            for (const fd::Hit& h : carried) links.push_back(h.at);
            const auto named = fd::named_weapons(*types, links, 4, 30000);
            log::write("muzzle: weapon not recognised (links=%zu, %zu weapon objects around)", carried.size(), named.size());
            report += "\n== weapon not recognised\n";
            for (size_t i = 0; i < std::min<size_t>(named.size(), 120); ++i) {
                const auto& w = named[i];
                char b[64]{};
                std::snprintf(b, sizeof(b), "depth %d +0x%llX ", w.depth, static_cast<unsigned long long>(w.distance));
                report += b + w.type + " \"" + w.name + "\"\n";
            }
            if (report.size() < 400000) write_report(report);
        }
        if (!fresh_links && ++pass % 4 != 0) continue;  // The rest is slower and changes less often
        if (all.empty()) continue;
        std::vector<fd::Span> seeds;
        // The link sits near the end of a large weapon object, so look mostly before it.
        for (const fd::Hit& h : carried) seeds.push_back({h.at - 0x5000, 0x5400});
        auto reached = fd::reach_targets(seeds, all, 4, 60000, &g_stop);
        const bool fallback = reached.empty();
        if (fallback && !g_stop.load(std::memory_order_acquire)) {  // No weapon links in this state: search outwards from AimSim (aimer-0x3B0) & aimer instead
            seeds.clear();
            if (aimer > fd::kAimAssistOffsetInAimSim) {
                seeds.push_back({fd::hide(aimer - fd::kAimAssistOffsetInAimSim), 0x600});
            }
            seeds.push_back({fd::hide(aimer), 0x400});
            for (size_t i = 0; i < std::min<size_t>(holders.size(), 8); ++i) seeds.push_back({holders[i] - 0x200, 0x600});
            reached = fd::reach_targets(seeds, all, 4, 60000, &g_stop);
        }
        if (g_stop.load(std::memory_order_acquire)) break;
        const int first = reached.empty() ? -1 : reached.front().depth;
        std::vector<uintptr_t> mine = last_mine;  // Keep earlier finds, so the pick never flickers
        const bool many = fallback || reached.size() > 40;
        for (const auto& t : reached) {
            if (!many || t.depth == first) mine.push_back(t.target);
        }
        std::sort(mine.begin(), mine.end());
        mine.erase(std::unique(mine.begin(), mine.end()), mine.end());
        if (mine != last_mine) {
            last_mine = mine;
            log::write("muzzle: player's weapon data=%zu (links=%zu first depth=%d%s)", mine.size(), carried.size(), first,
                       fallback ? ", fallback" : "");
            report += "\n== player's weapons\n";
            for (const auto& t : reached) report += "depth " + std::to_string(t.depth) + " " + describe(fd::show(t.target), layout) + "\n";
            if (report.size() < 400000) write_report(report);
        }
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!g_stop.load(std::memory_order_acquire) &&
            g_level_gen.load(std::memory_order_acquire) == cur_level_gen &&
            g_aimer == aimer && mine != g_mine) {
            g_mine = mine;
        }
    }
}

}  // namespace

void start(const std::filesystem::path& report_path, PoseProvider provider) {
    if (g_started.exchange(true)) return;
    g_stop.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_report_path = report_path;
        g_provider = std::move(provider);
    }
    g_worker = std::thread(worker);
}

void stop() {
    g_stop.store(true, std::memory_order_release);
    g_aim_live.store(false, std::memory_order_release);
}

void shutdown() {
    stop();
    g_wake_cv.notify_all();
    if (g_worker.joinable()) {
        g_worker.join();
    }
    std::lock_guard<std::mutex> lock(g_mutex);
    restore_locked();
    g_started.store(false, std::memory_order_release);
}

void set_settings(const Settings& s) {
    std::lock_guard<std::mutex> lock(g_mutex);
    const bool was_active = g_settings.enabled && !g_settings.suppress_non_blaster_hero;
    const bool now_active = s.enabled && !s.suppress_non_blaster_hero;
    if (was_active != now_active) restore_locked();
    g_settings = s;
}

void on_aim_update(uintptr_t aimer, float aim_yaw, float aim_pitch, bool hand_aim) {
    PoseProvider provider;
    Settings cfg{};
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!hand_aim) {
            restore_locked();
            return;
        }
        if (g_aimer == 0) g_weapon_lost_ms = GetTickCount64();
        if (g_aimer != aimer) {
            restore_locked();
            g_mine.clear();
            set_weapon_known_locked(false);
        }
        g_aimer = aimer;
        if (!g_settings.enabled || g_settings.suppress_non_blaster_hero || g_mine.empty()) return;
        provider = g_provider;
        cfg = g_settings;
    }
    math::FirstPersonWeaponDelta delta{};
    if (!provider || !provider(aim_yaw, aim_pitch, delta) || !delta.apply_hand_6dof) return;
    const math::Vec3 m = math::compute_muzzle_in_aim_space(
        delta, cfg.right_m, cfg.up_m, cfg.forward_m, cfg.world_scale, cfg.hero_1p_blaster);
    if (!std::isfinite(m.x) || !std::isfinite(m.y) || !std::isfinite(m.z) || std::hypot(m.x, m.y, m.z) > 3.0f) return;

    std::lock_guard<std::mutex> lock(g_mutex);
    g_point = to_tracking(delta, m);
    g_have_point = true;
    for (uintptr_t hidden : g_mine) {
        const uintptr_t object = fd::show(hidden);
        auto [it, fresh] = g_saved.try_emplace(hidden);
        Saved& s = it->second;
        fd::Shot now{};
        if (fresh) {
            uintptr_t v = 0;
            if (!mem::safe_read(object, &v, sizeof(v)) ||
                std::find(g_layout.vtables.begin(), g_layout.vtables.end(), fd::hide(v)) == g_layout.vtables.end() ||
                !fd::read_shot(object, g_layout, s.original) || !fd::is_plausible(s.original)) {
                continue;
            }
            s.vtable = fd::hide(v);
        } else if (s.vtable == 0 || !still_there(object, s.vtable) || !fd::read_shot(object, g_layout, now)) {
            continue;
        } else if (std::memcmp(now.position, s.patched ? s.written : s.original.position, 12) != 0) {
            if (!fd::is_plausible(now)) continue;
            s.original = now;  // Reloaded by the game
            s.patched = false;
        }
        // Shots travel along the axis their speed is on, which tells which way "forward" is here.
        const float fwd = s.original.speed[2] < 0.0f ? -1.0f : 1.0f;
        const float next[3] = {s.original.position[0] - fwd * m.x, s.original.position[1] + m.y,
                               s.original.position[2] - fwd * m.z};
        if (s.patched && std::fabs(next[0] - s.written[0]) < 0.003f && std::fabs(next[1] - s.written[1]) < 0.003f &&
            std::fabs(next[2] - s.written[2]) < 0.003f) {
            continue;
        }
        std::memcpy(s.written, next, sizeof(next));
        const uint8_t zero = 0;
        if (put(object + g_layout.shot + g_layout.position, s.written, 12)) {
            if (!s.patched) put(object + g_layout.shot + g_layout.visual_at_bone, &zero, 1);
            s.patched = true;
            g_any_patched = true;
        }
    }
    if (++g_applied % 720 == 1) {
        log::write("muzzle: firing from right=%.2f up=%.2f forward=%.2f m of the eye along the aim, weapons=%zu, off the drawn gun by avg %.1f max %.1f mm",
                   m.x, m.y, -m.z, g_mine.size(), g_gap_count ? g_gap_sum / g_gap_count * 1000.0 : 0.0, g_gap_max * 1000.0f);
        g_gap_sum = 0.0;
        g_gap_max = 0.0f;
        g_gap_count = 0;
    }
}

void on_drawn(const math::FirstPersonWeaponDelta& delta, float world_scale) {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (!g_settings.enabled || g_settings.suppress_non_blaster_hero || !g_have_point || !g_any_patched || !delta.apply_hand_6dof) return;
    const math::Vec3 p = to_tracking(
        delta, math::compute_muzzle_in_aim_space(delta, g_settings.right_m, g_settings.up_m, g_settings.forward_m,
                                                 world_scale, g_settings.hero_1p_blaster));
    g_drawn_point = p;
    g_have_drawn_point = true;
    const float gap = std::hypot(p.x - g_point.x, p.y - g_point.y, p.z - g_point.z);
    g_gap_sum += gap;
    g_gap_max = std::max(g_gap_max, gap);
    ++g_gap_count;
}

bool get_active_muzzle_offset(math::Vec3& out_offset_m) {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (!g_settings.enabled || !g_any_patched) return false;
    if (g_have_drawn_point) {
        out_offset_m = g_drawn_point;
        return true;
    }
    if (g_have_point) {
        out_offset_m = g_point;
        return true;
    }
    return false;
}

std::string current_weapon() {
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_weapon_known || GetTickCount64() - g_weapon_lost_ms < kWeaponWaitMs ? g_weapon : std::string();
}

bool weapon_pending() {
    std::lock_guard<std::mutex> lock(g_mutex);
    return !g_weapon_known && GetTickCount64() - g_weapon_lost_ms < kWeaponWaitMs;
}

void on_tick(bool aim_live) {
    g_aim_live.store(aim_live, std::memory_order_relaxed);
    if (aim_live) return;
    std::lock_guard<std::mutex> lock(g_mutex);
    restore_locked();
}

void notify_level_unload() {
    g_aim_live.store(false, std::memory_order_relaxed);
    g_level_gen.fetch_add(1, std::memory_order_release);
    std::lock_guard<std::mutex> lock(g_mutex);
    restore_locked();
    g_aimer = 0;
    g_all.clear();
    g_mine.clear();
    g_saved.clear();
    g_have_point = false;
    g_have_drawn_point = false;
    g_weapon.clear();
    g_weapon_known = false;
}

}  // namespace swbf2vr::hooks::muzzle
