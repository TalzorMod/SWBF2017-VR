#include "engine/frostbite.hpp"

#include "common/crash.hpp"
#include "common/log.hpp"
#include "common/mem.hpp"

#include <windows.h>
#include <d3d11.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sstream>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace swbf2vr::engine {

namespace {

bool is_valid_user_ptr(uintptr_t p) {
    return p >= 0x10000ull && p < 0x000F000000000000ull;
}

bool read_ptr(uintptr_t addr, uintptr_t& out) {
    uintptr_t val = 0;
    if (!mem::safe_read(addr, &val, sizeof(val))) {
        return false;
    }
    out = val;
    return true;
}

template <typename T>
bool read_val(uintptr_t base, size_t offset, T& out) {
    if (!is_valid_user_ptr(base) || offset == ResolvedFieldOffsets::kInvalid) {
        return false;
    }
    return mem::safe_read(base + offset, &out, sizeof(T));
}

template <typename T>
bool write_val(uintptr_t base, size_t offset, const T& val) {
    if (!is_valid_user_ptr(base) || offset == ResolvedFieldOffsets::kInvalid) {
        return false;
    }
    return mem::safe_write(base + offset, &val, sizeof(T));
}

template <typename T>
bool ensure_val(uintptr_t base, size_t offset, T desired) {
    T cur{};
    if (read_val(base, offset, cur) && cur != desired) {
        return write_val(base, offset, desired);
    }
    return false;
}

bool ensure_float(uintptr_t base, size_t offset, float desired) {
    float cur = 0.0f;
    if (read_val(base, offset, cur) && std::fabs(cur - desired) > 1e-4f) {
        return write_val(base, offset, desired);
    }
    return false;
}

std::string to_lower_copy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool read_cstr(uintptr_t addr, std::string& out, size_t max_len = 128) {
    if (!is_valid_user_ptr(addr)) {
        return false;
    }
    char buf[129]{};
    const size_t n = std::min<size_t>(max_len, sizeof(buf) - 1);
    if (!mem::safe_read(addr, buf, n)) {
        return false;
    }
    buf[n] = '\0';
    size_t len = 0;
    while (len < n && buf[len] != '\0') {
        const unsigned char c = static_cast<unsigned char>(buf[len]);
        if (c < 32 || c >= 127) {
            return false;
        }
        ++len;
    }
    if (len == 0) {
        return false;
    }
    out.assign(buf, len);
    return true;
}

// --- Global Resolved State ---------------------------------------------------
std::mutex g_resolve_mutex;
ResolvedSymbols g_sym{};
ResolvedFieldOffsets g_fld{};
std::unordered_map<std::string, uintptr_t> g_typeinfo_by_name;

// Saved pre-VR setting values for clean restoration on exit to Theater
std::mutex g_vr_clean_mutex;
std::string g_last_drift_key;
uint32_t g_drift_log_count = 0;
bool g_have_saved_resample = false;
uint32_t g_saved_resample_mode = 1;
uint8_t g_saved_taa_hist_sharp = 0;
float g_saved_taa_sharpness = 0.0f;
float g_saved_taa_disocclusion = 0.0f;
float g_saved_taa_motion_sharp = 0.0f;
float g_saved_taa_responsiveness = 0.0f;
float g_saved_taa_antiflicker = 0.0f;
std::atomic<int> g_taa_rebuild_phase{static_cast<int>(TaaRebuildPhase::Idle)};
std::atomic<bool> g_taa_rebuild_requested{false};
std::atomic<bool> g_logged_taa_tuning{false};

bool g_have_saved_wrs = false;
bool g_have_saved_pps = false;
bool g_have_saved_dynres = false;
bool g_have_saved_temp_ao = false;
bool g_have_saved_resample_en = false;
uint32_t g_saved_aa_mode = 8;
uint8_t g_saved_smaa_pred = 0;
uint8_t g_saved_vol_taa = 1;
uint8_t g_saved_vol_media_temporal = 1;
uint32_t g_saved_frame_synth_mode = 0;
uint8_t g_saved_dyn_res_enable = 0;
float g_saved_res_scale_min = 1.0f;
uint8_t g_saved_temporal_filter = 1;
uint8_t g_saved_dyn_ao = 1;
uint32_t g_saved_dyn_ao_method = 1;
uint8_t g_saved_dyn_ao_taa = 1;
uint8_t g_saved_resample_en = 1;
uint8_t g_saved_ssr_enable = 1;
uint8_t g_saved_lens_distortion = 1;
uint8_t g_saved_chromatic_aberration = 1;
uint8_t g_saved_lens_dist_allowed = 1;
uint8_t g_saved_local_reflection = 1;
uint8_t g_saved_shadow_cull_vol = 1;
uint8_t g_saved_shadow_occ_cull = 1;

bool g_have_saved_mesh = false;
float g_saved_lod_scale = 1.0f;

bool g_have_saved_tex = false;
float g_saved_mip_bias = 0.0f;
int32_t g_saved_force_aniso = -1;

// --- Runtime Frostbite TypeInfo / FieldInfo Reflection -----------------------
// Layout verified in starwarsbattlefrontii.exe:
//   TypeInfo:
//     +0x00: TypeInfoData* m_infoData
//     +0x08: TypeInfo*     m_next
//   TypeInfoData (ClassInfoData / EnumTypeInfoData):
//     +0x00: const char*   name
//     +0x08: uint16_t      flags
//     +0x0A: uint16_t      totalSize
//     +0x22: uint16_t      fieldCount
//     +0x28: TypeInfoData* super (for classes)
//     +0x30: FieldInfoData* fields (stride 0x18: +0x00 name, +0x08 flags, +0x0A offset/value)
struct FieldMeta {
    size_t offset = ResolvedFieldOffsets::kInvalid;
    uint16_t size = 0;
};

void collect_class_fields(uintptr_t type_info_data,
                          std::unordered_map<std::string, FieldMeta>& out_fields,
                          int depth = 0) {
    if (!is_valid_user_ptr(type_info_data) || depth > 8) {
        return;
    }
    uintptr_t super_ptr = 0;
    if (read_ptr(type_info_data + 0x28, super_ptr) && is_valid_user_ptr(super_ptr) &&
        super_ptr != type_info_data) {
        // In SWBF2 (2017) Frostbite 3, ClassInfoData + 0x28 points to the parent ClassInfo
        // (TypeInfo*) whose +0x00 holds the parent ClassInfoData*. Support both ClassInfo*
        // and direct ClassInfoData* layouts defensively.
        uintptr_t super_data = 0;
        uintptr_t first_word = 0;
        if (read_ptr(super_ptr + 0x00, first_word) && is_valid_user_ptr(first_word)) {
            uintptr_t grand_name = 0;
            std::string tmp;
            if (read_ptr(first_word + 0x00, grand_name) && read_cstr(grand_name, tmp) && !tmp.empty()) {
                super_data = first_word;
            } else if (read_cstr(first_word, tmp) && !tmp.empty()) {
                super_data = super_ptr;
            }
        }
        if (super_data != 0 && super_data != type_info_data) {
            collect_class_fields(super_data, out_fields, depth + 1);
        }
    }

    uint16_t field_count = 0;
    uintptr_t fields_ptr = 0;
    if (!mem::safe_read(type_info_data + 0x22, &field_count, sizeof(field_count)) ||
        field_count == 0 || field_count > 1024 ||
        !read_ptr(type_info_data + 0x30, fields_ptr) || !is_valid_user_ptr(fields_ptr)) {
        return;
    }

    constexpr size_t kFieldStride = 0x18;
    for (uint16_t i = 0; i < field_count; ++i) {
        const uintptr_t entry = fields_ptr + static_cast<uintptr_t>(i) * kFieldStride;
        uintptr_t name_ptr = 0;
        uint16_t field_off = 0;
        if (!read_ptr(entry + 0x00, name_ptr) ||
            !mem::safe_read(entry + 0x0A, &field_off, sizeof(field_off))) {
            continue;
        }
        uint16_t field_size = 0;
        uintptr_t field_ti = 0;
        uintptr_t field_ti_data = 0;
        if (read_ptr(entry + 0x10, field_ti) && is_valid_user_ptr(field_ti) &&
            read_ptr(field_ti + 0x00, field_ti_data) && is_valid_user_ptr(field_ti_data)) {
            mem::safe_read(field_ti_data + 0x0A, &field_size, sizeof(field_size));
        }
        std::string fname;
        if (read_cstr(name_ptr, fname) && field_off > 0 && field_off < 0x2000) {
            out_fields[fname] = FieldMeta{static_cast<size_t>(field_off), field_size};
        }
    }
}

void collect_enum_values(uintptr_t type_info_data,
                         std::unordered_map<std::string, uint32_t>& out_values) {
    if (!is_valid_user_ptr(type_info_data)) {
        return;
    }
    // EnumTypeInfoData uses fieldCount at +0x22 or +0x20 and fields at +0x28 or +0x30 depending on version.
    // Check both layouts defensively.
    for (const auto [cnt_off, ptr_off] : {std::pair<size_t, size_t>{0x22, 0x30},
                                          std::pair<size_t, size_t>{0x20, 0x28}}) {
        uint16_t count = 0;
        uintptr_t fields_ptr = 0;
        if (!mem::safe_read(type_info_data + cnt_off, &count, sizeof(count)) ||
            count == 0 || count > 256 ||
            !read_ptr(type_info_data + ptr_off, fields_ptr) || !is_valid_user_ptr(fields_ptr)) {
            continue;
        }
        size_t found = 0;
        constexpr size_t kFieldStride = 0x18;
        for (uint16_t i = 0; i < count; ++i) {
            const uintptr_t entry = fields_ptr + static_cast<uintptr_t>(i) * kFieldStride;
            uintptr_t name_ptr = 0;
            uint32_t val = 0;
            if (!read_ptr(entry + 0x00, name_ptr)) {
                continue;
            }
            // Enum value is stored as u16 at +0x0A or u32 at +0x08/+0x0C; Frostbite 3 stores u16 at +0x0A.
            uint16_t val16 = 0;
            if (!mem::safe_read(entry + 0x0A, &val16, sizeof(val16))) {
                continue;
            }
            val = static_cast<uint32_t>(val16);
            std::string ename;
            if (read_cstr(name_ptr, ename)) {
                out_values[ename] = val;
                ++found;
            }
        }
        if (found > 0) {
            return;
        }
    }
}

void resolve_typeinfo_locked() {
    g_typeinfo_by_name.clear();
    g_fld = ResolvedFieldOffsets{};

    if (!is_valid_user_ptr(g_sym.typeinfo_first_ptr)) {
        return;
    }
    uintptr_t cur = 0;
    if (!read_ptr(g_sym.typeinfo_first_ptr, cur) || !is_valid_user_ptr(cur)) {
        log::write("frostbite: TypeInfo::m_first is null or unreadable at 0x%llX",
                   static_cast<unsigned long long>(g_sym.typeinfo_first_ptr));
        return;
    }

    size_t visited = 0;
    constexpr size_t kMaxTypes = 200000;
    while (is_valid_user_ptr(cur) && visited < kMaxTypes) {
        uintptr_t info_data = 0;
        uintptr_t next_ti = 0;
        if (!read_ptr(cur + 0x00, info_data) || !read_ptr(cur + 0x08, next_ti)) {
            break;
        }
        uintptr_t name_ptr = 0;
        std::string name;
        if (is_valid_user_ptr(info_data) && read_ptr(info_data + 0x00, name_ptr) &&
            read_cstr(name_ptr, name)) {
            if (g_typeinfo_by_name.find(name) == g_typeinfo_by_name.end()) {
                g_typeinfo_by_name.emplace(std::move(name), cur);
            }
        }
        ++visited;
        if (next_ti == cur) {
            break;
        }
        cur = next_ti;
    }

    auto find_ti = [](const char* name) -> uintptr_t {
        auto it = g_typeinfo_by_name.find(name);
        return (it != g_typeinfo_by_name.end()) ? it->second : 0;
    };

    g_sym.ci_world_render_settings = find_ti("WorldRenderSettings");
    g_sym.ci_game_render_settings = find_ti("GameRenderSettings");
    g_sym.ci_global_post_process_settings = find_ti("GlobalPostProcessSettings");
    g_sym.ci_mesh_settings = find_ti("MeshSettings");
    g_sym.ci_ui_settings = find_ti("UISettings");
    g_sym.ci_texture_settings = 0;
    g_sym.ci_aniso_settings = 0;

    auto load_fields = [](uintptr_t ti, std::unordered_map<std::string, FieldMeta>& out) {
        out.clear();
        if (!is_valid_user_ptr(ti)) return;
        uintptr_t info_data = 0;
        if (read_ptr(ti + 0x00, info_data) && is_valid_user_ptr(info_data)) {
            collect_class_fields(info_data, out);
        }
    };

    auto pick = [&](const std::unordered_map<std::string, FieldMeta>& m,
                    const char* name,
                    size_t& dst,
                    uint16_t expected_size) {
        auto it = m.find(name);
        if (it != m.end()) {
            if (it->second.size != 0 && it->second.size != expected_size) {
                log::write("frostbite: TypeInfo field '%s' skipped (size=%u != expected=%u, off=+0x%zX)",
                           name,
                           static_cast<unsigned>(it->second.size),
                           static_cast<unsigned>(expected_size),
                           it->second.offset);
                return;
            }
            dst = it->second.offset;
            ++g_fld.resolved_field_count;
        }
    };

    std::unordered_map<std::string, FieldMeta> f;

    load_fields(g_sym.ci_game_render_settings, f);
    pick(f, "ResolutionScale", g_fld.grs_resolution_scale, 4);
    pick(f, "ResolutionScaleMax", g_fld.grs_resolution_scale_max, 4);
    pick(f, "ResolutionScaleMin", g_fld.grs_resolution_scale_min, 4);
    pick(f, "DynamicResolutionScaleEnable", g_fld.grs_dyn_res_enable, 1);
    pick(f, "NearPlane", g_fld.grs_near_plane, 4);
    pick(f, "ForceFov", g_fld.grs_force_fov, 4);
    pick(f, "FovMultiplier", g_fld.grs_fov_multiplier, 4);
    pick(f, "BlurEnable", g_fld.grs_blur_enable, 1);
    pick(f, "RenderScaleResampleMode", g_fld.wrs_render_scale_resample_mode, 4);
    pick(f, "RenderScaleResampleEnable", g_fld.wrs_render_scale_resample_enable, 1);
    if (g_fld.wrs_render_scale_resample_mode != ResolvedFieldOffsets::kInvalid ||
        g_fld.wrs_render_scale_resample_enable != ResolvedFieldOffsets::kInvalid) {
        g_sym.ci_resample_settings = g_sym.ci_game_render_settings;
    }
    if (g_fld.grs_dyn_res_enable != ResolvedFieldOffsets::kInvalid ||
        g_fld.grs_resolution_scale_min != ResolvedFieldOffsets::kInvalid) {
        g_sym.ci_dynres_settings = g_sym.ci_game_render_settings;
    } else {
        for (const char* cname : {"RenderSettings", "DxDisplaySettings", "BaseDisplaySettings"}) {
            const uintptr_t ci = find_ti(cname);
            if (!ci) continue;
            load_fields(ci, f);
            const size_t before = g_fld.resolved_field_count;
            if (g_fld.grs_dyn_res_enable == ResolvedFieldOffsets::kInvalid) {
                pick(f, "DynamicResolutionScaleEnable", g_fld.grs_dyn_res_enable, 1);
            }
            if (g_fld.grs_resolution_scale_min == ResolvedFieldOffsets::kInvalid) {
                pick(f, "ResolutionScaleMin", g_fld.grs_resolution_scale_min, 4);
            }
            if (g_fld.resolved_field_count > before) {
                g_sym.ci_dynres_settings = ci;
                break;
            }
        }
    }

    load_fields(g_sym.ci_world_render_settings, f);
    pick(f, "ShadowmapMinFov", g_fld.wrs_shadowmap_min_fov, 4);
    pick(f, "ShadowmapSliceCount", g_fld.wrs_shadowmap_slice_count, 4);
    pick(f, "ShadowmapViewDistance", g_fld.wrs_shadowmap_view_distance, 4);
    pick(f, "MultisampleCount", g_fld.wrs_multisample_count, 4);
    pick(f, "ShadowmapsEnable", g_fld.wrs_shadowmaps_enable, 1);
    pick(f, "ShadowmapCullVolumeEnable", g_fld.wrs_shadowmap_cull_volume_enable, 1);
    pick(f, "ShadowmapAccumEnable", g_fld.wrs_shadowmap_accum_enable, 1);
    pick(f, "ShadowmapAccumReuseEnable", g_fld.wrs_shadowmap_accum_reuse_enable, 1);
    pick(f, "ShadowmapForegroundEnable", g_fld.wrs_shadowmap_foreground_enable, 1);
    pick(f, "ApplyShadowmapsEnable", g_fld.wrs_apply_shadowmaps_enable, 1);
    pick(f, "GenerateShadowmapsEnable", g_fld.wrs_generate_shadowmaps_enable, 1);
    pick(f, "SimpleShadowmapsEnable", g_fld.wrs_simple_shadowmaps_enable, 1);
    pick(f, "MotionBlurEnable", g_fld.wrs_motion_blur_enable, 1);
    pick(f, "PostProcessAntialiasingMode", g_fld.wrs_post_process_aa_mode, 4);
    pick(f, "TemporalAAPostSharpeningAmount", g_fld.wrs_taa_sharpness, 4);
    if (g_fld.wrs_taa_sharpness == ResolvedFieldOffsets::kInvalid) {
        pick(f, "TemporalAASharpness", g_fld.wrs_taa_sharpness, 4);
    }
    pick(f, "TemporalAADisocclusionRejectionFactor", g_fld.wrs_taa_disocclusion_factor, 4);
    pick(f, "TemporalAAMotionSharpeningFactor", g_fld.wrs_taa_motion_sharpening, 4);
    pick(f, "TemporalAAResponsiveness", g_fld.wrs_taa_responsiveness, 4);
    pick(f, "TemporalAAAntiflickerStrength", g_fld.wrs_taa_antiflicker_strength, 4);
    if (g_fld.wrs_render_scale_resample_mode == ResolvedFieldOffsets::kInvalid) {
        pick(f, "RenderScaleResampleMode", g_fld.wrs_render_scale_resample_mode, 4);
        if (g_fld.wrs_render_scale_resample_mode != ResolvedFieldOffsets::kInvalid) {
            g_sym.ci_resample_settings = g_sym.ci_world_render_settings;
        }
    }
    if (g_fld.wrs_render_scale_resample_enable == ResolvedFieldOffsets::kInvalid) {
        pick(f, "RenderScaleResampleEnable", g_fld.wrs_render_scale_resample_enable, 1);
        if (g_fld.wrs_render_scale_resample_enable != ResolvedFieldOffsets::kInvalid &&
            g_sym.ci_resample_settings == 0) {
            g_sym.ci_resample_settings = g_sym.ci_world_render_settings;
        }
    }
    pick(f, "CloudShadowEnable", g_fld.wrs_cloud_shadow_enable, 1);
    pick(f, "ShadowOcclusionCullingEnable", g_fld.wrs_shadow_occlusion_culling_enable, 1);
    pick(f, "SmaaPredicatedThresholdingEnable", g_fld.wrs_smaa_predicated_thresholding, 1);
    pick(f, "TemporalAAHistorySharpeningEnable", g_fld.wrs_taa_history_sharpening, 1);
    pick(f, "VrHmdLensDistortionEnable", g_fld.wrs_vr_hmd_lens_distortion, 1);
    pick(f, "LocalReflectionEnable", g_fld.wrs_local_reflection_enable, 1);
    pick(f, "VolumetricLightingTemporalAAEnable", g_fld.wrs_volumetric_lighting_taa_enable, 1);
    pick(f, "VolumetricParticipatingMediaTemporalIntegration", g_fld.wrs_volumetric_media_temporal, 1);
    pick(f, "FrameSynthesisMode", g_fld.wrs_frame_synthesis_mode, 4);

    load_fields(g_sym.ci_global_post_process_settings, f);
    pick(f, "ForceDofEnable", g_fld.pps_force_dof_enable, 4);
    pick(f, "ForceDofBlurFactor", g_fld.pps_force_dof_blur_factor, 4);
    pick(f, "ForceDofBlurAdd", g_fld.pps_force_dof_blur_add, 4);
    pick(f, "ForceSimpleDofBlurMax", g_fld.pps_force_simple_dof_blur_max, 4);
    pick(f, "ForceSpriteDofBlurMax", g_fld.pps_force_sprite_dof_blur_max, 4);
    pick(f, "DynamicAOMethod", g_fld.pps_dynamic_ao_method, 4);
    pick(f, "BlurEnable", g_fld.pps_blur_enable, 1);
    pick(f, "VignetteEnable", g_fld.pps_vignette_enable, 1);
    pick(f, "FilmGrainEnable", g_fld.pps_film_grain_enable, 1);
    pick(f, "SpriteDofEnable", g_fld.pps_sprite_dof_enable, 1);
    pick(f, "TransparentDofEnable", g_fld.pps_transparent_dof_enable, 1);
    pick(f, "DynamicAOEnable", g_fld.pps_dynamic_ao_enable, 1);
    pick(f, "IronsightsDofEnable", g_fld.pps_ironsights_dof_enable, 1);
    pick(f, "DynamicAOTemporalFilterEnable", g_fld.pps_dynamic_ao_temporal_filter, 1);
    pick(f, "TemporalFilterEnable", g_fld.pps_temporal_filter_enable, 1);
    pick(f, "ScreenSpaceRaytraceEnable", g_fld.pps_screen_space_raytrace_enable, 1);
    pick(f, "EnableLensDistortion", g_fld.pps_enable_lens_distortion, 1);
    pick(f, "ChromaticAberrationAllowed", g_fld.pps_chromatic_aberration_allowed, 1);
    pick(f, "LensDistortionAllowed", g_fld.pps_lens_distortion_allowed, 1);
    if (g_fld.pps_temporal_filter_enable != ResolvedFieldOffsets::kInvalid) {
        g_sym.ci_temporal_ao_settings = g_sym.ci_global_post_process_settings;
    } else if (g_sym.ci_world_render_settings) {
        load_fields(g_sym.ci_world_render_settings, f);
        pick(f, "TemporalFilterEnable", g_fld.pps_temporal_filter_enable, 1);
        if (g_fld.pps_temporal_filter_enable != ResolvedFieldOffsets::kInvalid) {
            g_sym.ci_temporal_ao_settings = g_sym.ci_world_render_settings;
        }
    }

    load_fields(g_sym.ci_mesh_settings, f);
    pick(f, "GlobalLodScale", g_fld.ms_global_lod_scale, 4);
    pick(f, "ShadowDistanceScale", g_fld.ms_shadow_distance_scale, 4);

    load_fields(g_sym.ci_ui_settings, f);
    pick(f, "DrawEnable", g_fld.uis_draw_enable, 1);

    // Resolve MipmapBias and ForceMaxAnisotropy independently (in SWBF2 2017, MipmapBias may live
    // on ShaderSystemSettings while ForceMaxAnisotropy lives on TextureSettings or RenderSettings).
    for (const char* cname : {"ShaderSystemSettings", "TextureSettings", "TextureStreamingSettings", "RenderSettings"}) {
        const uintptr_t ci = find_ti(cname);
        if (!ci) continue;
        load_fields(ci, f);
        if (g_fld.tex_mip_bias == ResolvedFieldOffsets::kInvalid) {
            pick(f, "MipmapBias", g_fld.tex_mip_bias, 4);
            if (g_fld.tex_mip_bias == ResolvedFieldOffsets::kInvalid) pick(f, "TextureMipmapBias", g_fld.tex_mip_bias, 4);
            if (g_fld.tex_mip_bias == ResolvedFieldOffsets::kInvalid) pick(f, "TextureStreamingMipmapBias", g_fld.tex_mip_bias, 4);
            if (g_fld.tex_mip_bias == ResolvedFieldOffsets::kInvalid) pick(f, "ShaderMipmapBias", g_fld.tex_mip_bias, 4);
            if (g_fld.tex_mip_bias != ResolvedFieldOffsets::kInvalid) {
                g_sym.ci_texture_settings = ci;
            }
        }
        if (g_fld.tex_max_anisotropy == ResolvedFieldOffsets::kInvalid) {
            pick(f, "ForceMaxAnisotropy", g_fld.tex_max_anisotropy, 4);
            if (g_fld.tex_max_anisotropy == ResolvedFieldOffsets::kInvalid) pick(f, "MaxAnisotropy", g_fld.tex_max_anisotropy, 4);
            if (g_fld.tex_max_anisotropy != ResolvedFieldOffsets::kInvalid) {
                g_sym.ci_aniso_settings = ci;
            }
        }
        if (g_fld.tex_mip_bias != ResolvedFieldOffsets::kInvalid &&
            g_fld.tex_max_anisotropy != ResolvedFieldOffsets::kInvalid) {
            break;
        }
    }

    // Resolve Frostbite enum values dynamically if available
    auto resolve_enum = [&](const char* enum_name, std::unordered_map<std::string, uint32_t>& out) {
        out.clear();
        const uintptr_t ti = find_ti(enum_name);
        if (!is_valid_user_ptr(ti)) return;
        uintptr_t info_data = 0;
        if (read_ptr(ti + 0x00, info_data) && is_valid_user_ptr(info_data)) {
            collect_enum_values(info_data, out);
        }
    };

    std::unordered_map<std::string, uint32_t> ev;
    resolve_enum("PostProcessAAMode", ev);
    for (const auto& [k, v] : ev) {
        const std::string low = to_lower_copy(k);
        if (low.find("none") != std::string::npos) g_fld.aa_none = v;
        else if (low.find("fxaahigh") != std::string::npos) g_fld.aa_fxaa_high = v;
        else if (low.find("smaa1x") != std::string::npos) g_fld.aa_smaa1x = v;
        else if (low.find("temporalaa") != std::string::npos && low.find("off") == std::string::npos) g_fld.aa_taa = v;
    }

    resolve_enum("ScaleResampleMode", ev);
    for (const auto& [k, v] : ev) {
        const std::string low = to_lower_copy(k);
        if (low.find("linear") != std::string::npos) g_fld.resample_linear = v;
        else if (low.find("lanczosseparable") != std::string::npos) g_fld.resample_lanczos_sep = v;
        else if (low.find("lanczos") != std::string::npos) g_fld.resample_lanczos = v;
        else if (low.find("bicubicsharpseparable") != std::string::npos) g_fld.resample_bicubic_sharp_sep = v;
        else if (low.find("bicubicsharp") != std::string::npos) g_fld.resample_bicubic_sharp = v;
        else if (low.find("bicubic") != std::string::npos) g_fld.resample_bicubic = v;
    }

    resolve_enum("DynamicAOMethod", ev);
    for (const auto& [k, v] : ev) {
        const std::string low = to_lower_copy(k);
        if (low.find("ssao") != std::string::npos) g_fld.dyn_ao_ssao = v;
        else if (low.find("hbao") != std::string::npos) g_fld.dyn_ao_hbao = v;
    }

    g_fld.typeinfo_resolved = (visited > 0 && g_fld.resolved_field_count > 0);
    log::write("frostbite: TypeInfo reflection walked %zu types, resolved %u settings fields (AA: none=%u fxaa=%u smaa=%u taa=%u | AO: hbao=%u)",
               visited, g_fld.resolved_field_count,
               g_fld.aa_none, g_fld.aa_fxaa_high, g_fld.aa_smaa1x, g_fld.aa_taa,
               g_fld.dyn_ao_hbao);
}

uint32_t map_aa_to_engine_enum(uint32_t logical_mode) {
    switch (logical_mode) {
        case offsets::kAaModeNone: return g_fld.aa_none;
        case offsets::kAaModeFxaaHigh: return g_fld.aa_fxaa_high;
        case offsets::kAaModeTemporalAA: return g_fld.aa_taa;
        case offsets::kAaModeSmaa1x:
        default: return g_fld.aa_smaa1x;
    }
}

uint32_t map_resample_to_engine_enum(uint32_t logical_mode) {
    switch (logical_mode) {
        case offsets::kResampleLinear: return g_fld.resample_linear;
        case offsets::kResampleBicubic: return g_fld.resample_bicubic;
        case offsets::kResampleLanczos: return g_fld.resample_lanczos;
        case offsets::kResampleBicubicSharp: return g_fld.resample_bicubic_sharp;
        case offsets::kResampleBicubicSharpSeparable: return g_fld.resample_bicubic_sharp_sep;
        case offsets::kResampleLanczosSeparable:
        default: return g_fld.resample_lanczos_sep;
    }
}

bool is_projection_like4x4(const float m[16]) {
    const float sx = std::fabs(m[0]);
    const float sy = std::fabs(m[5]);
    if (sx < 0.05f || sx > 20.0f || sy < 0.05f || sy > 20.0f) {
        return false;
    }
    if (std::fabs(m[1]) > 0.02f || std::fabs(m[2]) > 0.02f || std::fabs(m[3]) > 0.02f ||
        std::fabs(m[4]) > 0.02f || std::fabs(m[6]) > 0.02f || std::fabs(m[7]) > 0.02f) {
        return false;
    }
    const bool persp_col = std::fabs(std::fabs(m[11]) - 1.0f) < 0.01f && std::fabs(m[15]) < 0.01f;
    const bool persp_row = std::fabs(std::fabs(m[14]) - 1.0f) < 0.01f && std::fabs(m[15]) < 0.01f;
    return persp_col || persp_row;
}

}  // namespace

bool resolve_symbols() {
    std::lock_guard<std::mutex> lock(g_resolve_mutex);
    if (g_sym.resolved) {
        return true;
    }

    const mem::ModuleInfo mod = mem::get_main_module_info();
    if (mod.base == 0 || mod.size_of_image == 0) {
        return false;
    }
    g_sym.module_base = mod.base;
    g_sym.module_end = mod.base + static_cast<uintptr_t>(mod.size_of_image);

    // For packed/encrypted Steam/EA executables whose .text decrypts shortly after DllMain,
    // wait up to 30s (polling every 200ms) until RenderView::update's prologue is visible.
    // On unencrypted binaries this succeeds immediately on iteration 0 with zero delay.
    constexpr const char* kRvUpdateAob =
        "4C 8B DC 53 56 48 81 EC B8 00 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 84 24 80 00 00 00 41 8B C0 49 89 6B 18 23 81 F0 00 00 00";
    uintptr_t prefetched_rv_update = 0;
    for (int wait_i = 0; wait_i < 150; ++wait_i) {
        size_t rv_cnt = 0;
        if (auto hit = mem::aob_scan_unique_section(".text", kRvUpdateAob, &rv_cnt); hit.has_value()) {
            prefetched_rv_update = *hit;
            if (wait_i > 0) {
                log::write("frostbite: .text became readable after %d ms", wait_i * 200);
            }
            break;
        }
        Sleep(200);
    }

    // Cache .text/.rdata once after decryption settles so all 45+ AOB scans complete in <100ms
    // instead of ~2s (and before Frostbite's boot heap arenas fill MinHook's +-1 GB window).
    mem::SectionScanCacheScope scan_cache;

    auto scan_fn = [](const char* label, std::string_view pat) -> uintptr_t {
        size_t cnt = 0;
        auto hit = mem::aob_scan_unique_section(".text", pat, &cnt);
        if (!hit.has_value()) {
            log::write("frostbite: AOB '%s' failed (matches=%zu)", label, cnt);
            return 0;
        }
        log::write("frostbite: AOB '%s' -> 0x%llX", label, static_cast<unsigned long long>(*hit));
        return *hit;
    };

    auto scan_rip = [](const char* label, std::string_view pat, size_t instr_off, size_t disp_off, size_t instr_len) -> uintptr_t {
        size_t cnt = 0;
        auto hit = mem::aob_scan_unique_section(".text", pat, &cnt);
        if (!hit.has_value()) {
            log::write("frostbite: AOB '%s' failed (matches=%zu)", label, cnt);
            return 0;
        }
        auto target = mem::resolve_rip_rel32(*hit + instr_off, disp_off, instr_len);
        if (!target.has_value()) {
            log::write("frostbite: AOB '%s' RIP resolve failed at 0x%llX",
                       label, static_cast<unsigned long long>(*hit));
            return 0;
        }
        log::write("frostbite: AOB '%s' -> 0x%llX (site 0x%llX)",
                   label,
                   static_cast<unsigned long long>(*target),
                   static_cast<unsigned long long>(*hit));
        return *target;
    };

    g_sym.typeinfo_first_ptr = scan_rip(
        "TypeInfo::m_first",
        "48 89 11 B8 FF FF 00 00 48 C7 41 08 00 00 00 00 0F 10 05 ?? ?? ?? ?? 0F 11 41 10 0F 10 0D ?? ?? ?? ?? 66 44 89 49 30",
        0x36, 3, 7);

    g_sym.settings_get_object_fn = scan_fn(
        "SettingsManager::getObject",
        "40 57 48 83 EC 30 48 C7 44 24 20 FE FF FF FF 48 89 5C 24 40 48 89 74 24 48 48 8B FA 48 8B F1 48 8D 59 40");

    g_sym.settings_manager_ptr = scan_rip(
        "SettingsManager*",
        "48 8B 05 ?? ?? ?? ?? 48 85 C0 75 0C E8 ?? ?? ?? ?? 48 89 05 ?? ?? ?? ?? 4C 8D 0D ?? ?? ?? ?? 48 89 6C 24 20",
        0, 3, 7);

    g_sym.build_world_views_fn = scan_fn(
        "WorldRenderModule::setupViews",
        "40 55 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 20 10 FF FF B8 E0 F0 00 00 E8 ?? ?? ?? ?? 48 2B E0");

    g_sym.wvd_push_back_fn = scan_fn(
        "WorldViewDescVector::push_back",
        "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 48 89 7C 24 20 41 56 48 83 EC 20 48 8B 71 08 4C 8B F2 48 8D 86 10 2E 00 00");

    if (prefetched_rv_update != 0) {
        g_sym.render_view_update_fn = prefetched_rv_update;
        log::write("frostbite: AOB 'RenderView::update' -> 0x%llX",
                   static_cast<unsigned long long>(prefetched_rv_update));
    } else {
        g_sym.render_view_update_fn = scan_fn("RenderView::update", kRvUpdateAob);
    }

    g_sym.game_renderer_ptr = scan_rip(
        "GameRenderer*",
        "48 8B 1D ?? ?? ?? ?? 49 8D 53 B8 33 C0 C6 44 24 40 00 C7 44 24 70 80 00 00 00 45 33 C9 C7 44 24 74 FF 00 00 00",
        0, 3, 7);

    g_sym.dx11_create_texture_fn = scan_fn(
        "Dx11Texture::create",
        "40 55 56 57 41 54 41 55 41 56 41 57 48 8B EC 48 83 EC 70 48 C7 45 C0 FE FF FF FF 48 89 9C 24 C0 00 00 00 48 8B 05");

    g_sym.dx11_create_rtv_fn = scan_fn(
        "Dx11RTV::create",
        "48 89 5C 24 08 48 89 74 24 10 57 48 83 EC 20 B9 A8 00 00 00 49 8B F0 48 8B FA E8 ?? ?? ?? ?? 48 89 44 24 48");

    g_sym.rtv_desc_ctor_fn = scan_fn(
        "RenderTargetViewDesc::ctor",
        "33 C0 48 89 01 89 41 08 48 89 41 10 48 89 41 58 48 89 41 18 48 89 41 20 48 89 41 60 48 89 41 28 48 89 41 30");

    g_sym.dx11_renderer_ptr = scan_rip(
        "Dx11Renderer*",
        "41 FF 52 48 85 C0 79 3C 48 8B 0D ?? ?? ?? ?? 48 85 C9 74 13 45 33 C9 4C 8D 05 ?? ?? ?? ?? 8B D0 E8",
        8, 3, 7);

    g_sym.build_sky_quad_fn = scan_fn(
        "BuildSkyQuad",
        "48 89 5C 24 08 48 89 74 24 10 48 89 7C 24 20 55 48 8B EC 48 83 EC 70 41 80 B8 EC 00 00 00 00 49 8B D9");

    g_sym.aerial_persp_fn = scan_fn(
        "PhysicalSky::AerialPersp",
        "48 8B C4 55 41 54 41 55 41 56 41 57 48 8D 68 B8 48 81 EC 20 01 00 00 48 C7 44 24 30 FE FF FF FF 48 89 58 08 48 89 70 10");

    g_sym.screen_quad_eyevec_fn = scan_fn(
        "ScreenQuadEyeVec",
        "48 8B C4 55 48 8D 68 E8 48 81 EC 10 01 00 00 0F 29 70 E8 0F 29 78 D8 44 0F 29 40 C8 44 0F 29 48 B8 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 C0 F3 0F 10 59 20");

    // Locate "screenRenderQuadPlusEyeVecTex2d" string address in .rdata
    {
        auto hit = mem::aob_scan_section(
            ".rdata",
            "73 63 72 65 65 6E 52 65 6E 64 65 72 51 75 61 64 50 6C 75 73 45 79 65 56 65 63 54 65 78 32 64 00");
        if (hit.has_value()) {
            g_sym.screen_quad_name_addr = *hit;
            log::write("frostbite: .rdata 'screenRenderQuadPlusEyeVecTex2d' -> 0x%llX",
                       static_cast<unsigned long long>(*hit));
        }
    }

    g_sym.render_ctx_draw_immediate_quad_fn = scan_fn(
        "RenderContext::drawImmediateQuad",
        "48 89 5C 24 18 55 56 57 48 83 EC 50 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 44 24 40 48 8B F9 48 8B F2 48 8B CA E8 ?? ?? ?? ?? 48 8B 5E 08 48 8B CF");

    g_sym.render_ctx_set_compute_shader_fn = scan_fn(
        "RenderContext::setComputeShader",
        "40 53 48 83 EC 20 89 91 F8 83 0A 00 48 8B D9 44 89 81 0C 84 0A 00 48 8B 0D ?? ?? ?? ?? 48 8B 01 FF 50 28 48 89 83 D0 83 0A 00");

    g_sym.aim_assist_update_fn = scan_fn(
        "AimAssist::update",
        "48 8B C4 55 53 57 48 8D 68 A1 48 81 EC B0 00 00 00 0F 29 70 D8 49 8B D8 0F 29 78 C8 48 8B FA 44 0F 29 40 B8 44 0F 28 C0");

    // Resolve Frostbite's static "Root1" string pointer directly from WorldRenderModule::setupViews
    // (0x140BB40FB: lea rax, [rip+disp32] -> "Root1"), with .rdata fallback.
    if (g_sym.build_world_views_fn != 0) {
        constexpr size_t kScanStart = 0x460u;
        constexpr size_t kScanLen = 0x140u;
        uint8_t buf[kScanLen]{};
        if (mem::safe_read(g_sym.build_world_views_fn + kScanStart, buf, sizeof(buf))) {
            for (size_t off = 0; off + 7u <= kScanLen; ++off) {
                if (buf[off] == 0x48u && buf[off + 1u] == 0x8Du && buf[off + 2u] == 0x05u) {
                    auto tgt = mem::resolve_rip_rel32(
                        g_sym.build_world_views_fn + kScanStart + off, 3, 7);
                    if (tgt.has_value()) {
                        char tag[6]{};
                        if (mem::safe_read(*tgt, tag, sizeof(tag)) &&
                            std::memcmp(tag, "Root1", 6) == 0) {
                            g_sym.wvd_root1_name_addr = *tgt;
                            log::write("frostbite: resolved 'Root1' name -> 0x%llX (setupViews+0x%zX)",
                                       static_cast<unsigned long long>(*tgt), kScanStart + off);
                            break;
                        }
                    }
                }
            }
        }
    }
    if (g_sym.wvd_root1_name_addr == 0) {
        auto hit = mem::aob_scan_section(".rdata", "52 6F 6F 74 31 00");
        if (hit.has_value()) {
            g_sym.wvd_root1_name_addr = *hit;
            log::write("frostbite: .rdata 'Root1' -> 0x%llX",
                       static_cast<unsigned long long>(*hit));
        }
    }

    g_sym.calculate_exposure_fn = scan_fn(
        "CalculateExposure",
        "48 8B C4 4C 89 40 18 55 53 41 55 41 56 48 8D 68 A8 48 81 EC 38 01 00 00 4C 8B 72 30 0F 29 70 B8");

    g_sym.model_render_cache_draw_fn = scan_fn(
        "ModelRenderCache::draw",
        "48 8B C4 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 88 FB FF FF 48 81 EC 40 05 00 00 48 C7 85 B8 01 00 00 FE FF FF FF 48 89 58 18");

    g_sym.model_render_cache_apply_view_filter_fn = scan_fn(
        "ModelRenderCache::applyViewFilterToMeshModel",
        "48 89 5C 24 18 55 56 41 56 48 83 EC 20 4C 8B 09 48 8B EA 48 8B 9A 10 01 00 00 4C 8B F1 45 0F B6 01 41 F6 C0 04");

    g_sym.model_render_cache_upload_bones_fn = scan_fn(
        "ModelRenderCache::uploadSkinningBones",
        "48 8B C4 55 41 54 41 56 41 57 48 81 EC 38 01 00 00 4C 8B 7A 08 48 89 58 D8 48 89 70 D0 49 8B F1 48 89 78 C8 49 8B F8 45 8B A7 B8 01 00 00");

    g_sym.cloth_get_render_stream_fn = scan_fn(
        "Cloth::getRenderStream",
        "48 8B C4 57 48 83 EC 70 48 C7 40 A8 FE FF FF FF 48 89 58 10 48 89 68 18 48 89 70 20 49 8B E8 48 8B F2 48 8B F9 48 8D 1D ?? ?? ?? ?? 48 89 58 08 48 8B CB E8 ?? ?? ?? ?? 90 80 BF 90 02 00 00 00");

    g_sym.cloth_gpu_submit_cs_fn = scan_fn(
        "ClothWrappingGPU::submitCS",
        "48 89 5C 24 10 48 89 74 24 18 55 57 41 54 41 55 41 57 48 8D 6C 24 B0 48 81 EC 50 01 00 00 48 8B 81 70 03 00 00 45 33 ED");

    // Derive EAClothGPUWrappingRenderer** directly from ClothWrappingGPU::submitCS+0x1E7 (add rsi, [rip+rel32]).
    if (g_sym.cloth_gpu_submit_cs_fn != 0) {
        uint8_t add_bytes[3]{};
        if (mem::safe_read(g_sym.cloth_gpu_submit_cs_fn + 0x1E7u, add_bytes, sizeof(add_bytes)) &&
            add_bytes[0] == 0x48u && add_bytes[1] == 0x03u && add_bytes[2] == 0x35u) {
            if (auto mgr_ptr = mem::resolve_rip_rel32(g_sym.cloth_gpu_submit_cs_fn + 0x1E7u, 3u, 7u);
                mgr_ptr.has_value()) {
                g_sym.cloth_gpu_mgr_ptr = *mgr_ptr;
                log::write("frostbite: resolved EAClothGPUWrappingRenderer* -> 0x%llX",
                           static_cast<unsigned long long>(*mgr_ptr));
            }
        }
    }

    g_sym.game_renderer_merge_fn = scan_fn(
        "GameRenderer::merge",
        "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D A8 88 FD FF FF 48 81 EC 38 03 00 00 48 C7 85 30 01 00 00 FE FF FF FF");

    // Derive SkinningBufferManager** directly from uploadSkinningBones+0x35 (call getSkinningMgr -> mov rax, [rip+rel32]).
    if (g_sym.model_render_cache_upload_bones_fn != 0) {
        uint8_t call_op = 0u;
        if (mem::safe_read(g_sym.model_render_cache_upload_bones_fn + 0x35u, &call_op, 1u) && call_op == 0xE8u) {
            if (auto getter = mem::resolve_rip_rel32(g_sym.model_render_cache_upload_bones_fn + 0x35u, 1u, 5u);
                getter.has_value()) {
                uint8_t mov_bytes[3]{};
                if (mem::safe_read(*getter, mov_bytes, sizeof(mov_bytes)) &&
                    mov_bytes[0] == 0x48u && mov_bytes[1] == 0x8Bu && mov_bytes[2] == 0x05u) {
                    if (auto mgr_ptr = mem::resolve_rip_rel32(*getter, 3u, 7u); mgr_ptr.has_value()) {
                        g_sym.skinning_buffer_mgr_ptr = *mgr_ptr;
                        log::write("frostbite: resolved SkinningBufferManager* -> 0x%llX (getter=0x%llX)",
                                   static_cast<unsigned long long>(*mgr_ptr),
                                   static_cast<unsigned long long>(*getter));
                    }
                }
            }
        }
    }

    g_sym.dx11_cmd_ps_set_shader_fn = scan_fn(
        "Dx11Cmd::PSSetShader",
        "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF 60 48");

    g_sym.dx11_cmd_vs_set_shader_fn = scan_fn(
        "Dx11Cmd::VSSetShader",
        "48 8B 02 4C 8B D2 48 8B 51 20 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF 60 58");

    g_sym.dx11_cmd_hs_set_shader_fn = scan_fn(
        "Dx11Cmd::HSSetShader",
        "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF A0 E0 01 00 00");

    g_sym.dx11_cmd_ds_set_shader_fn = scan_fn(
        "Dx11Cmd::DSSetShader",
        "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF A0 00 02 00 00");

    g_sym.dx11_emit_state_block_fn = scan_fn(
        "Dx11::EmitStateBlock",
        "40 55 53 56 57 41 56 48 8D 6C 24 C9 48 81 EC A0 00 00 00 48 C7 45 F7 FE FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 2F 49 8B F0");

    g_sym.dx11_compile_and_pin_fn = scan_fn(
        "Dx11::CompileAndPinStateBlock",
        "41 54 41 56 41 57 48 83 EC 30 41 BC FF FF 00 00 4D 8B F0 4C 8B FA 66 44 39 21 0F 84 40 01 00 00 48 89 5C 24 58 48 89 6C 24 60");

    g_sym.dx11_pass1_alloc_fn = scan_fn(
        "Dx11::Pass1AllocFn",
        "4C 8B D9 4D 85 C9 74 03 49 89 11 4D 8D 50 FF 4C 03 51 10 49 8D 40 FF 48 F7 D0 4C 23 D0 48 8B 41 18");

    g_sym.dx11_pass2_alloc_fn = scan_fn(
        "Dx11::Pass2AllocFn",
        "4D 85 C9 74 03 49 89 11 48 8B 01 48 FF C8 49 03 C0 49 FF C8 49 F7 D0 49 23 C0 48 03 D0 48 89 11 C3");

    g_sym.client_enter_state_fn = scan_fn(
        "Client::enterState",
        "40 55 53 56 57 41 56 48 8D 6C 24 F0 48 81 EC 10 01 00 00 48 C7 44 24 28 FE FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 00 41 8B D8 4C 63 F2 48 8B F1");

    g_sym.soldier_3p_cam_compute_fn = scan_fn(
        "SoldierThirdPersonCamera::computeTransform",
        "48 8B C4 F3 0F 11 48 10 55 53 56 57 41 54 41 56 41 57 48 8D 6C 24 90 48 81 EC 70 01 00 00 F3 41 0F 10 90 68 01 00 00");

    g_sym.soldier_3p_fill_sim_state_fn = scan_fn(
        "SoldierCameraComponent::fillThirdPersonSimState",
        "48 8B C4 57 48 81 EC B0 00 00 00 48 C7 44 24 20 FE FF FF FF 48 89 58 18 48 89 70 20 0F 29 70 E8 0F 29 78 D8 44 0F 29 40 C8 48 8B FA 48 8B F1 48 8B 89 20 02 00 00");

    g_sym.mesh_model_manager_ptr = scan_rip(
        "MeshModelManager*",
        "66 83 4C 24 64 40 89 5C 24 5C 48 8B 0D ?? ?? ?? ?? 48 8B 01 4C 8D 44 24 30 8B 17 FF 90 F0 00 00 00",
        10, 3, 7);

    g_sym.skeleton_manager_ptr = scan_rip(
        "SkeletonManager*",
        "8B 43 24 85 C0 74 34 48 8B 0D ?? ?? ?? ?? 83 C0 FE 8B D0 48 83 E9 80 E8 ?? ?? ?? ?? 4C 8B C7 48 8B CB 8B 50 64",
        7, 3, 7);

    {
        size_t cull_cnt = 0;
        constexpr const char* kSpatialCullAob =
            "0F B7 93 90 02 00 00 0F 58 C6 48 8B 0D ?? ?? ?? ?? 4C 8D 44 24 30 0F 29 44 24 30 E8 ?? ?? ?? ?? 48 8D 8B E0 02 00 00";
        if (auto hit = mem::aob_scan_unique_section(".text", kSpatialCullAob, &cull_cnt); hit.has_value()) {
            if (auto tree_ptr = mem::resolve_rip_rel32(*hit + 10, 3, 7); tree_ptr.has_value()) {
                g_sym.spatial_cull_tree_ptr = *tree_ptr;
            }
            if (auto upd_fn = mem::resolve_rip_rel32(*hit + 27, 1, 5); upd_fn.has_value()) {
                g_sym.spatial_cull_update_sphere_fn = *upd_fn;
            }
            log::write("frostbite: AOB 'SpatialCullTree::updateSphere' -> tree=0x%llX fn=0x%llX (site 0x%llX)",
                       static_cast<unsigned long long>(g_sym.spatial_cull_tree_ptr),
                       static_cast<unsigned long long>(g_sym.spatial_cull_update_sphere_fn),
                       static_cast<unsigned long long>(*hit));
        } else {
            log::write("frostbite: AOB 'SpatialCullTree::updateSphere' failed (matches=%zu)", cull_cnt);
        }
    }

    g_sym.soldier_weapon_update_sockets_fn = scan_fn(
        "ClientSoldierWeapon::updateSocketTransforms",
        "48 89 5C 24 10 48 89 6C 24 18 57 48 83 EC 70 48 8B B9 40 01 00 00 48 8B DA 48 8B A9 48 01 00 00 48 3B FD 0F 84 ?? ?? ?? ??");

    g_sym.socket_attach_update_children_fn = scan_fn(
        "SocketAttachment::updateChildren",
        "48 8B C4 55 57 41 56 48 8D A8 58 FF FF FF 48 81 EC 90 01 00 00 48 8B 3A 4C 8B 72 08 49 3B FE 0F 84 ?? ?? ?? ??");

    g_sym.multi_transform_get_bone_fn = scan_fn(
        "MultiTransform::getBoneTransform",
        "40 53 56 57 48 81 EC 00 01 00 00 8B F2 49 8B D8 48 8B 91 E0 00 00 00 48 8B F9 48 85 D2 75 0D 32 C0 48 81 C4 00 01 00 00 5F 5E 5B C3");

    g_sym.subset_transform_update_fn = scan_fn(
        "SubsetTransform::update",
        "40 55 53 48 8D AC 24 98 FC FF FF 48 81 EC 68 04 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 B0 02 00 00 48 8B D9 48 8B 49 18 48 85 C9 75 27");

    g_sym.ant_get_bone_transform_fn = scan_fn(
        "AntAnimatableInstance::getBoneTransform",
        "40 53 48 83 EC 70 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 44 24 60 80 79 48 00 49 8B D8 75 3B F3 0F 10 0D ?? ?? ?? ?? 66 0F");

    g_sym.game_anim_update_bone_outputs_fn = scan_fn(
        "GameAnimatable::updateBoneOutputs",
        "4C 8B DC 57 48 81 EC A0 00 00 00 80 B9 C8 00 00 00 00 48 8B F9 0F 84 ?? ?? ?? ?? 8B 81 BC 00 00 00 39 81 C0 00 00 00");

    g_sym.game_anim_update_bound_entity_fn = scan_fn(
        "GameAnimatable::updateBoundEntity",
        "48 89 5C 24 10 48 89 74 24 18 55 57 41 54 41 56 41 57 48 8D 6C 24 C9 48 81 EC C0 00 00 00 4C 8B 49 08 33 DB 4D 8B E0 48 8B F2 4C 8B F1");

    g_sym.transform_query_update_fn = scan_fn(
        "TransformQueryEntity::update",
        "40 53 48 83 EC 70 48 8B DA 48 8B 92 88 00 00 00 4C 8B 4A 38 4D 85 C9 0F 84");

    // EmitterMesh::build (0x14092EAE9): mov rax, [rip+rel32] (EmitterManager**) followed by +0x9E8/+0x9E0 count.
    if (auto em_hit = mem::aob_scan_unique_section(
            ".text",
            "48 8B 05 ?? ?? ?? ?? 48 8B B8 E8 09 00 00 48 2B B8 E0 09 00 00 48 C1 FF 03");
        em_hit.has_value()) {
        if (auto em_ptr = mem::resolve_rip_rel32(*em_hit, 3u, 7u); em_ptr.has_value()) {
            g_sym.emitter_manager_ptr = *em_ptr;
            log::write("frostbite: resolved EmitterManager** -> 0x%llX (at=0x%llX)",
                       static_cast<unsigned long long>(*em_ptr),
                       static_cast<unsigned long long>(*em_hit));
        }
    }

    g_sym.emitter_mesh_build_fn = scan_fn(
        "EmitterMesh::build",
        "48 8B C4 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 D8 F6 FF FF 48 81 EC 00 0A 00 00 48 C7 85 68 03 00 00 FE FF FF FF 48 89 58 18 0F");

    g_sym.emitter_graph_pack_gpu_fn = scan_fn(
        "EmitterGraph::packGpuData",
        "48 89 5C 24 18 55 56 57 48 8D 6C 24 F0 48 81 EC 10 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 00 41 B9 40 00 00 00 C7 44 24 20");

    // Wait briefly (up to 10s) for Frostbite static TypeInfo registration to complete
    // if dinput8.dll loaded early via the PE import table before CRT init finished.
    // Skip immediately when TypeInfo::m_first AOB was not resolved on an unrecognized build.
    if (g_sym.typeinfo_first_ptr != 0) {
        for (int attempt = 0; attempt < 100; ++attempt) {
            resolve_typeinfo_locked();
            if (g_sym.ci_world_render_settings != 0 &&
                g_sym.ci_game_render_settings != 0 &&
                g_sym.ci_global_post_process_settings != 0 &&
                g_sym.ci_ui_settings != 0) {
                break;
            }
            Sleep(100);
        }
    }
    const bool core_ok = (g_sym.render_view_update_fn != 0 &&
                          g_sym.build_world_views_fn != 0 &&
                          g_sym.wvd_push_back_fn != 0 &&
                          g_sym.game_renderer_ptr != 0);
    g_sym.resolved = core_ok || g_fld.typeinfo_resolved;
    return core_ok;
}

const ResolvedSymbols& symbols() {
    return g_sym;
}

const ResolvedFieldOffsets& fields() {
    return g_fld;
}

uint32_t parse_aa_mode(const std::string& name) {
    const std::string low = to_lower_copy(name);
    if (low == "none" || low == "off" || low == "0") {
        return offsets::kAaModeNone;
    }
    if (low == "fxaa" || low == "fxaa_high" || low == "3") {
        return offsets::kAaModeFxaaHigh;
    }
    if (low == "taa" || low == "temporal" || low == "8") {
        return offsets::kAaModeTemporalAA;
    }
    return offsets::kAaModeSmaa1x;
}

const char* aa_mode_name(uint32_t mode) {
    if (mode == offsets::kAaModeNone || mode == g_fld.aa_none) return "none";
    if (mode == offsets::kAaModeFxaaHigh || mode == g_fld.aa_fxaa_high) return "fxaa";
    if (mode == offsets::kAaModeSmaa1x || mode == g_fld.aa_smaa1x) return "smaa";
    if (mode == offsets::kAaModeTemporalAA || mode == g_fld.aa_taa) return "taa";
    return "other";
}

uint32_t parse_resample_mode(const std::string& name) {
    const std::string low = to_lower_copy(name);
    if (low == "linear" || low == "1") {
        return offsets::kResampleLinear;
    }
    if (low == "bicubic" || low == "2") {
        return offsets::kResampleBicubic;
    }
    if (low == "lanczos_full" || low == "3") {
        return offsets::kResampleLanczos;
    }
    if (low == "bicubic_sharp" || low == "sharp" || low == "6") {
        return offsets::kResampleBicubicSharpSeparable;
    }
    return offsets::kResampleLanczosSeparable;
}

const char* resample_mode_name(uint32_t mode) {
    if (mode == offsets::kResampleLinear || mode == g_fld.resample_linear) return "linear";
    if (mode == offsets::kResampleBicubic || mode == g_fld.resample_bicubic) return "bicubic";
    if (mode == offsets::kResampleLanczos || mode == g_fld.resample_lanczos) return "lanczos_full";
    if (mode == offsets::kResampleLanczosSeparable || mode == g_fld.resample_lanczos_sep) return "lanczos";
    if (mode == offsets::kResampleBicubicSharp || mode == g_fld.resample_bicubic_sharp) return "bicubic_sharp_full";
    if (mode == offsets::kResampleBicubicSharpSeparable || mode == g_fld.resample_bicubic_sharp_sep) return "bicubic_sharp";
    return "other";
}

void compute_sbs_internal_size(uint32_t eye_vp_w,
                               uint32_t eye_vp_h,
                               float requested_scale,
                               bool use_native_rt,
                               uint32_t& out_w,
                               uint32_t& out_h) {
    const float w_f = static_cast<float>(std::max(1u, eye_vp_w));
    const float h_f = static_cast<float>(std::max(1u, eye_vp_h));
    float eff_scale = std::clamp(requested_scale, 0.5f, use_native_rt ? 1.5f : 2.0f);

    if (eff_scale > 1.0f) {
        constexpr float kMaxInternalW = 4608.0f;
        constexpr float kMaxInternalH = 3840.0f;
        constexpr float kMaxInternalPixels = 16500000.0f;
        const float max_w_s = kMaxInternalW / w_f;
        const float max_h_s = kMaxInternalH / h_f;
        const float max_px_s = std::sqrt(kMaxInternalPixels / (w_f * h_f));
        const float max_s = std::min(std::min(max_w_s, max_h_s), max_px_s);
        if (max_s >= 1.0f && eff_scale > max_s) {
            eff_scale = max_s;
        } else if (max_s < 1.0f) {
            eff_scale = 1.0f;
        }
    }

    if (use_native_rt && std::fabs(eff_scale - 1.0f) < 1e-3f) {
        out_w = eye_vp_w;
        out_h = eye_vp_h;
        return;
    }
    out_w = std::max(256u, (static_cast<uint32_t>(std::lround(w_f * eff_scale)) + 3u) & ~3u);
    out_h = std::max(256u, (static_cast<uint32_t>(std::lround(h_f * eff_scale)) + 3u) & ~3u);
}

bool is_orthonormal_transform4x4(const float m[16]) {
    // Frostbite LinearTransform stores 4x SIMD Vec3 (__m128): right, up, forward, trans.
    // The .w padding lanes (m[3], m[7], m[11], m[15]) are uninitialized/scratch in 3P orbit
    // camera math and MUST NOT be inspected or rejected.
    static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
    for (int idx : kActiveIdx) {
        if (!std::isfinite(m[idx])) {
            return false;
        }
    }
    auto dot3 = [](const float* a, const float* b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    const float* r0 = &m[0];
    const float* r1 = &m[4];
    const float* r2 = &m[8];
    const float l0 = dot3(r0, r0);
    const float l1 = dot3(r1, r1);
    const float l2 = dot3(r2, r2);
    if (l0 < 0.90f || l0 > 1.10f || l1 < 0.90f || l1 > 1.10f || l2 < 0.90f || l2 > 1.10f) {
        return false;
    }
    if (std::fabs(dot3(r0, r1)) > 0.05f ||
        std::fabs(dot3(r0, r2)) > 0.05f ||
        std::fabs(dot3(r1, r2)) > 0.05f) {
        return false;
    }
    return true;
}

bool transforms_nearly_equal(const float a[16], const float b[16], float eps) {
    static constexpr int kActiveIdx[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
    for (int idx : kActiveIdx) {
        if (!std::isfinite(a[idx]) || !std::isfinite(b[idx]) ||
            std::fabs(a[idx] - b[idx]) > eps) {
            return false;
        }
    }
    return true;
}

uintptr_t get_game_renderer() {
    uintptr_t p = 0;
    return (g_sym.game_renderer_ptr != 0 && read_ptr(g_sym.game_renderer_ptr, p) && is_valid_user_ptr(p)) ? p : 0;
}

uintptr_t get_dx11_renderer() {
    uintptr_t p = 0;
    return (g_sym.dx11_renderer_ptr != 0 && read_ptr(g_sym.dx11_renderer_ptr, p) && is_valid_user_ptr(p)) ? p : 0;
}

uintptr_t get_settings_manager() {
    uintptr_t p = 0;
    return (g_sym.settings_manager_ptr != 0 && read_ptr(g_sym.settings_manager_ptr, p) && is_valid_user_ptr(p)) ? p : 0;
}

uintptr_t get_settings_by_class_info(uintptr_t class_info_va) {
    if (!is_valid_user_ptr(class_info_va) || g_sym.settings_get_object_fn == 0) {
        return 0;
    }
    const uintptr_t mgr = get_settings_manager();
    if (!mgr) {
        return 0;
    }
    using GetSettingsFn = uintptr_t (*)(uintptr_t, uintptr_t);
    auto fn = reinterpret_cast<GetSettingsFn>(g_sym.settings_get_object_fn);
    const uintptr_t obj = fn(mgr, class_info_va);
    return is_valid_user_ptr(obj) ? obj : 0;
}

uintptr_t get_game_render_settings() {
    const uintptr_t gr = get_game_renderer();
    if (gr) {
        uintptr_t p = 0;
        if (read_ptr(gr + offsets::kGrSettingsPtr, p) && is_valid_user_ptr(p)) {
            return p;
        }
    }
    return get_settings_by_class_info(g_sym.ci_game_render_settings);
}

uintptr_t get_world_render_settings() {
    return get_settings_by_class_info(g_sym.ci_world_render_settings);
}

uintptr_t get_ui_settings() {
    return get_settings_by_class_info(g_sym.ci_ui_settings);
}

uintptr_t get_render_view_fast() {
    const uintptr_t gr = get_game_renderer();
    if (!gr) {
        return 0;
    }
    uint32_t count = 0;
    if (!read_val(gr, offsets::kGrViewParamsCount, count) || count == 0) {
        return 0;
    }
    uintptr_t rv = 0;
    if (!read_ptr(gr + offsets::kGrViewParams, rv) || !is_valid_user_ptr(rv)) {
        return 0;
    }
    return rv;
}

uintptr_t get_render_view() {
    const uintptr_t gr = get_game_renderer();
    if (!gr) {
        return 0;
    }
    uintptr_t prev_rv = 0;
    if (read_ptr(gr + offsets::kGrPrevRenderViews, prev_rv) && is_valid_user_ptr(prev_rv)) {
        return prev_rv;
    }
    return get_render_view_fast();
}

std::string format_symbols_summary() {
    std::ostringstream o;
    o << std::hex
      << "TypeInfoFirst=0x" << g_sym.typeinfo_first_ptr
      << " SetMgr=0x" << g_sym.settings_manager_ptr
      << " GetSet=0x" << g_sym.settings_get_object_fn
      << " GR=0x" << g_sym.game_renderer_ptr
      << " Dx11=0x" << g_sym.dx11_renderer_ptr
      << " SetupViews=0x" << g_sym.build_world_views_fn
      << " WvdPush=0x" << g_sym.wvd_push_back_fn
      << " RvUpd=0x" << g_sym.render_view_update_fn
      << " AimUpd=0x" << g_sym.aim_assist_update_fn
      << " SkyQuad=0x" << g_sym.build_sky_quad_fn
      << " Aerial=0x" << g_sym.aerial_persp_fn
      << " EyeVec=0x" << g_sym.screen_quad_eyevec_fn
      << " DrawQuad=0x" << g_sym.render_ctx_draw_immediate_quad_fn
      << " SetCS=0x" << g_sym.render_ctx_set_compute_shader_fn
      << " CreateTex=0x" << g_sym.dx11_create_texture_fn
      << " CreateRtv=0x" << g_sym.dx11_create_rtv_fn
      << " Root1=0x" << g_sym.wvd_root1_name_addr
      << " CalcExp=0x" << g_sym.calculate_exposure_fn
      << " MrcDraw=0x" << g_sym.model_render_cache_draw_fn
      << " MrcFilter=0x" << g_sym.model_render_cache_apply_view_filter_fn
      << " MrcBones=0x" << g_sym.model_render_cache_upload_bones_fn
      << " ClothStream=0x" << g_sym.cloth_get_render_stream_fn
      << " CmdPS=0x" << g_sym.dx11_cmd_ps_set_shader_fn
      << " CmdVS=0x" << g_sym.dx11_cmd_vs_set_shader_fn
      << " CompPin=0x" << g_sym.dx11_compile_and_pin_fn
      << " CliState=0x" << g_sym.client_enter_state_fn
      << std::dec << " fields=" << g_fld.resolved_field_count;
    return o.str();
}

std::string dump_typeinfo_summary() {
    std::ostringstream o;
    auto fmt_off = [](size_t off) -> std::string {
        if (off == ResolvedFieldOffsets::kInvalid) return "N/A";
        char buf[16]{};
        std::snprintf(buf, sizeof(buf), "+0x%zX", off);
        return buf;
    };
    o << "TypeInfo(ok=" << (g_fld.typeinfo_resolved ? 1 : 0)
      << ", count=" << g_fld.resolved_field_count << ")"
      << " GRS(res=" << fmt_off(g_fld.grs_resolution_scale)
      << ",resMin=" << fmt_off(g_fld.grs_resolution_scale_min)
      << ",dynRes=" << fmt_off(g_fld.grs_dyn_res_enable)
      << ",resamp=" << fmt_off(g_fld.wrs_render_scale_resample_mode)
      << ",fov=" << fmt_off(g_fld.grs_force_fov) << ")"
      << " WRS(aa=" << fmt_off(g_fld.wrs_post_process_aa_mode)
      << ",volTemp=" << fmt_off(g_fld.wrs_volumetric_media_temporal)
      << ",fsynth=" << fmt_off(g_fld.wrs_frame_synthesis_mode)
      << ",mblur=" << fmt_off(g_fld.wrs_motion_blur_enable)
      << ",lrefl=" << fmt_off(g_fld.wrs_local_reflection_enable) << ")"
      << " PPS(ao=" << fmt_off(g_fld.pps_dynamic_ao_enable)
      << ",aoM=" << fmt_off(g_fld.pps_dynamic_ao_method)
      << ",aoTaa=" << fmt_off(g_fld.pps_dynamic_ao_temporal_filter)
      << ",ca=" << fmt_off(g_fld.pps_chromatic_aberration_allowed)
      << ",dof=" << fmt_off(g_fld.pps_force_dof_enable) << ")"
      << " MS(lod=" << fmt_off(g_fld.ms_global_lod_scale) << ")"
      << " UIS(draw=" << fmt_off(g_fld.uis_draw_enable) << ")"
      << " TEX(mip=" << fmt_off(g_fld.tex_mip_bias)
      << ",aniso=" << fmt_off(g_fld.tex_max_anisotropy) << ")";
    return o.str();
}

std::string format_status() {
    if (!g_sym.resolved) {
        return "ERROR: Frostbite symbols not resolved";
    }
    const uintptr_t gr = get_game_renderer();
    const uintptr_t dx11 = get_dx11_renderer();
    const uintptr_t grs = get_game_render_settings();
    const uintptr_t wrs = get_world_render_settings();
    const uintptr_t uis = get_ui_settings();
    const uintptr_t pps = get_settings_by_class_info(g_sym.ci_global_post_process_settings);
    const uintptr_t ms = get_settings_by_class_info(g_sym.ci_mesh_settings);
    const uintptr_t tex = get_settings_by_class_info(g_sym.ci_texture_settings);
    const uintptr_t aniso_obj = (g_sym.ci_aniso_settings == g_sym.ci_texture_settings)
        ? tex : get_settings_by_class_info(g_sym.ci_aniso_settings);
    const uintptr_t dynres_obj = (g_sym.ci_dynres_settings == g_sym.ci_game_render_settings)
        ? grs
        : get_settings_by_class_info(g_sym.ci_dynres_settings);
    const uintptr_t resample_obj = (g_sym.ci_resample_settings == g_sym.ci_game_render_settings)
        ? grs
        : ((g_sym.ci_resample_settings == g_sym.ci_world_render_settings)
               ? wrs
               : get_settings_by_class_info(g_sym.ci_resample_settings));
    const uintptr_t temp_ao_obj = get_settings_by_class_info(g_sym.ci_temporal_ao_settings);

    float res_scale = 0.0f, res_min = 1.0f, force_fov = 0.0f, fov_mul = 0.0f;
    uint8_t dyn_res_en = 0;
    read_val(grs, g_fld.grs_resolution_scale, res_scale);
    read_val(dynres_obj, g_fld.grs_resolution_scale_min, res_min);
    read_val(dynres_obj, g_fld.grs_dyn_res_enable, dyn_res_en);
    read_val(grs, g_fld.grs_force_fov, force_fov);
    read_val(grs, g_fld.grs_fov_multiplier, fov_mul);

    uint8_t mblur = 0, lrefl = 0, hmd_dist = 0, ssr = 0, lens = 0, ca_allow = 0, vol_temp = 0, tf_en = 0;
    uint8_t sh_cull = 0, sh_occ = 0;
    uint32_t aa_mode = 0, msaa = 0, resample_mode = 0, frame_synth = 0;
    uint8_t dyn_ao = 0, dyn_ao_taa = 0;
    uint32_t dyn_ao_method = 0;
    float lod_scale = 1.0f, mip_bias = 0.0f;
    int32_t force_aniso = -1;
    read_val(wrs, g_fld.wrs_post_process_aa_mode, aa_mode);
    read_val(wrs, g_fld.wrs_multisample_count, msaa);
    read_val(resample_obj, g_fld.wrs_render_scale_resample_mode, resample_mode);
    read_val(wrs, g_fld.wrs_motion_blur_enable, mblur);
    read_val(wrs, g_fld.wrs_local_reflection_enable, lrefl);
    read_val(wrs, g_fld.wrs_vr_hmd_lens_distortion, hmd_dist);
    read_val(wrs, g_fld.wrs_volumetric_media_temporal, vol_temp);
    read_val(wrs, g_fld.wrs_frame_synthesis_mode, frame_synth);
    read_val(wrs, g_fld.wrs_shadowmap_cull_volume_enable, sh_cull);
    read_val(wrs, g_fld.wrs_shadow_occlusion_culling_enable, sh_occ);
    read_val(pps, g_fld.pps_dynamic_ao_enable, dyn_ao);
    read_val(pps, g_fld.pps_dynamic_ao_method, dyn_ao_method);
    read_val(pps, g_fld.pps_dynamic_ao_temporal_filter, dyn_ao_taa);
    read_val(temp_ao_obj, g_fld.pps_temporal_filter_enable, tf_en);
    read_val(pps, g_fld.pps_screen_space_raytrace_enable, ssr);
    read_val(pps, g_fld.pps_enable_lens_distortion, lens);
    read_val(pps, g_fld.pps_chromatic_aberration_allowed, ca_allow);
    if (ms) read_val(ms, g_fld.ms_global_lod_scale, lod_scale);
    if (tex) read_val(tex, g_fld.tex_mip_bias, mip_bias);
    if (aniso_obj) read_val(aniso_obj, g_fld.tex_max_anisotropy, force_aniso);

    uint8_t ui_draw = 1;
    read_val(uis, g_fld.uis_draw_enable, ui_draw);

    std::ostringstream o;
    o << std::hex
      << "GR=0x" << gr
      << " Dx11=0x" << dx11
      << " GRS=0x" << grs
      << " WRS=0x" << wrs
      << " PPS=0x" << pps
      << " UIS=0x" << uis
      << std::dec
      << " | resScale=" << res_scale
      << " dynRes=" << static_cast<int>(dyn_res_en)
      << "(min=" << res_min << ")"
      << " forceFov=" << force_fov
      << " fovMul=" << fov_mul
      << " | aaMode=" << aa_mode << "(" << aa_mode_name(aa_mode) << ")"
      << " resample=" << resample_mode << "(" << resample_mode_name(resample_mode) << ")"
      << " fsynth=" << frame_synth
      << " volT=" << static_cast<int>(vol_temp)
      << " msaa=" << msaa
      << " dynAO=" << static_cast<int>(dyn_ao)
      << "(m=" << dyn_ao_method << ",taa=" << static_cast<int>(dyn_ao_taa) << ",tf=" << static_cast<int>(tf_en) << ")"
      << " lod=" << lod_scale
      << " mipBias=";
    if (tex && g_fld.tex_mip_bias != ResolvedFieldOffsets::kInvalid) {
        o << mip_bias;
    } else {
        o << "N/A";
    }
    o << " aniso=";
    if (aniso_obj && g_fld.tex_max_anisotropy != ResolvedFieldOffsets::kInvalid) {
        o << force_aniso;
    } else {
        o << "N/A";
    }
    o << " mblur=" << static_cast<int>(mblur)
      << " localRefl=" << static_cast<int>(lrefl)
      << " shCull=" << static_cast<int>(sh_cull) << "/" << static_cast<int>(sh_occ)
      << " ssr=" << static_cast<int>(ssr)
      << " ca=" << static_cast<int>(ca_allow)
      << " lens=" << static_cast<int>(lens)
      << " uiDraw=" << static_cast<int>(ui_draw)
      << " hmdDist=" << static_cast<int>(hmd_dist)
      << " clientState=" << client_state_name(get_client_state())
      << " tiFields=" << g_fld.resolved_field_count;
    return o.str();
}

std::string dump_game_renderer_vtable(size_t count) {
    const uintptr_t gr = get_game_renderer();
    if (!gr) {
        return "ERROR: GameRenderer* is null";
    }
    uintptr_t vt = 0;
    if (!read_ptr(gr, vt) || !is_valid_user_ptr(vt)) {
        return "ERROR: invalid GameRenderer vtable";
    }
    std::ostringstream o;
    o << "GameRenderer=0x" << std::hex << gr << " vtable=0x" << vt << std::dec << ": ";
    for (size_t i = 0; i < count; ++i) {
        uintptr_t fn = 0;
        if (!read_ptr(vt + i * sizeof(uintptr_t), fn)) {
            break;
        }
        uint8_t pro[8]{};
        mem::safe_read(fn, pro, sizeof(pro));
        char buf[64]{};
        std::snprintf(buf, sizeof(buf), "[%zu +0x%02zX]=0x%llX(",
                      i, i * sizeof(uintptr_t), static_cast<unsigned long long>(fn));
        o << buf;
        for (int b = 0; b < 8; ++b) {
            char hb[4]{};
            std::snprintf(hb, sizeof(hb), "%02X", pro[b]);
            o << hb << (b < 7 ? " " : "");
        }
        o << ") ";
    }
    return o.str();
}

std::string scan_render_view() {
    const uintptr_t active_rv = get_render_view_fast();
    const uintptr_t prev_rv = get_render_view();
    const uintptr_t rv = active_rv ? active_rv : prev_rv;
    if (!rv) {
        return "ERROR: RenderView* is null (not in-game or symbols unresolved)";
    }

    constexpr size_t kScanBytes = offsets::kRenderViewSize;
    std::vector<uint8_t> buf(kScanBytes, 0);
    if (!mem::safe_read(rv, buf.data(), buf.size())) {
        return "ERROR: failed to read RenderView";
    }

    std::ostringstream o;
    o << "ActiveRV=0x" << std::hex << active_rv
      << " PrevRV=0x" << prev_rv
      << " Scanned=0x" << rv << std::dec << " | ";

    int ortho_hits = 0;
    o << "OrthonormalMat4:";
    for (size_t off = 0; off + 64 <= kScanBytes; off += 16) {
        const float* m = reinterpret_cast<const float*>(buf.data() + off);
        if (is_orthonormal_transform4x4(m)) {
            ++ortho_hits;
            char tmp[96]{};
            std::snprintf(tmp, sizeof(tmp), " +0x%03zX(pos=%.2f,%.2f,%.2f)",
                          off, m[12], m[13], m[14]);
            o << tmp;
        }
    }
    if (ortho_hits == 0) o << " none";

    int proj_hits = 0;
    o << " | ProjMat4:";
    for (size_t off = 0; off + 64 <= kScanBytes; off += 16) {
        const float* m = reinterpret_cast<const float*>(buf.data() + off);
        if (is_projection_like4x4(m)) {
            ++proj_hits;
            char tmp[96]{};
            std::snprintf(tmp, sizeof(tmp), " +0x%03zX(sx=%.3f,sy=%.3f)",
                          off, m[0], m[5]);
            o << tmp;
        }
    }
    if (proj_hits == 0) o << " none";

    o << " | Scalars(0x40..0xE0):";
    for (size_t off = 0x40; off < 0xE0; off += 4) {
        float v = 0.0f;
        std::memcpy(&v, buf.data() + off, sizeof(float));
        if (std::isfinite(v) && ((v >= 0.005f && v <= 4.0f) || (v >= 25.0f && v <= 140.0f))) {
            char tmp[32]{};
            std::snprintf(tmp, sizeof(tmp), " +0x%02zX=%.3f", off, v);
            o << tmp;
        }
    }
    return o.str();
}

std::string set_vr_clean(bool enable, const VrQualityConfig& quality) {
    if (!g_sym.resolved || !g_fld.typeinfo_resolved) {
        return "ERROR: Frostbite TypeInfo not resolved";
    }
    const uintptr_t wrs = get_world_render_settings();
    const uintptr_t grs = get_game_render_settings();
    const uintptr_t pps = get_settings_by_class_info(g_sym.ci_global_post_process_settings);
    const uintptr_t ms = get_settings_by_class_info(g_sym.ci_mesh_settings);
    const uintptr_t tex = get_settings_by_class_info(g_sym.ci_texture_settings);
    const uintptr_t aniso_obj = (g_sym.ci_aniso_settings == g_sym.ci_texture_settings)
        ? tex : get_settings_by_class_info(g_sym.ci_aniso_settings);
    const uintptr_t dynres_obj = (g_sym.ci_dynres_settings == g_sym.ci_game_render_settings)
        ? grs
        : get_settings_by_class_info(g_sym.ci_dynres_settings);
    const uintptr_t resample_obj = (g_sym.ci_resample_settings == g_sym.ci_game_render_settings)
        ? grs
        : ((g_sym.ci_resample_settings == g_sym.ci_world_render_settings)
               ? wrs
               : get_settings_by_class_info(g_sym.ci_resample_settings));
    const uintptr_t temp_ao_obj = get_settings_by_class_info(g_sym.ci_temporal_ao_settings);

    const uint8_t off_val = enable ? 0 : 1;
    const bool want_taa = (quality.aa_mode == offsets::kAaModeTemporalAA);
    const uint32_t eng_aa = map_aa_to_engine_enum(quality.aa_mode);
    const uint32_t eng_resample = map_resample_to_engine_enum(quality.resample_mode);
    const float eff_lod = std::clamp(quality.lod_scale, 0.5f, 4.0f);
    const float eff_mip = std::clamp(quality.mip_bias, -1.5f, 1.0f);
    const int32_t eff_aniso = (quality.force_anisotropy < 0) ? -1 : std::clamp(quality.force_anisotropy, 0, 16);

    int ok_writes = 0;
    {
        std::lock_guard<std::mutex> vlock(g_vr_clean_mutex);
        if (enable) {
            if (wrs && !g_have_saved_wrs) {
                read_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, g_saved_aa_mode);
                read_val<uint8_t>(wrs, g_fld.wrs_smaa_predicated_thresholding, g_saved_smaa_pred);
                read_val<uint8_t>(wrs, g_fld.wrs_volumetric_lighting_taa_enable, g_saved_vol_taa);
                read_val<uint8_t>(wrs, g_fld.wrs_volumetric_media_temporal, g_saved_vol_media_temporal);
                read_val<uint32_t>(wrs, g_fld.wrs_frame_synthesis_mode, g_saved_frame_synth_mode);
                read_val<uint8_t>(wrs, g_fld.wrs_local_reflection_enable, g_saved_local_reflection);
                read_val<uint8_t>(wrs, g_fld.wrs_shadowmap_cull_volume_enable, g_saved_shadow_cull_vol);
                read_val<uint8_t>(wrs, g_fld.wrs_shadow_occlusion_culling_enable, g_saved_shadow_occ_cull);
                g_have_saved_wrs = true;
            }
            if (resample_obj && !g_have_saved_resample_en) {
                read_val<uint8_t>(resample_obj, g_fld.wrs_render_scale_resample_enable, g_saved_resample_en);
                g_have_saved_resample_en = true;
            }
            if (dynres_obj && !g_have_saved_dynres) {
                read_val<uint8_t>(dynres_obj, g_fld.grs_dyn_res_enable, g_saved_dyn_res_enable);
                read_val<float>(dynres_obj, g_fld.grs_resolution_scale_min, g_saved_res_scale_min);
                g_have_saved_dynres = true;
            }
            if (temp_ao_obj && !g_have_saved_temp_ao) {
                read_val<uint8_t>(temp_ao_obj, g_fld.pps_temporal_filter_enable, g_saved_temporal_filter);
                g_have_saved_temp_ao = true;
            }
            if (pps && !g_have_saved_pps) {
                read_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, g_saved_dyn_ao);
                read_val<uint32_t>(pps, g_fld.pps_dynamic_ao_method, g_saved_dyn_ao_method);
                read_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter, g_saved_dyn_ao_taa);
                read_val<uint8_t>(pps, g_fld.pps_screen_space_raytrace_enable, g_saved_ssr_enable);
                read_val<uint8_t>(pps, g_fld.pps_enable_lens_distortion, g_saved_lens_distortion);
                read_val<uint8_t>(pps, g_fld.pps_chromatic_aberration_allowed, g_saved_chromatic_aberration);
                read_val<uint8_t>(pps, g_fld.pps_lens_distortion_allowed, g_saved_lens_dist_allowed);
                g_have_saved_pps = true;
            }
        }
        if (enable && ms && !g_have_saved_mesh) {
            read_val<float>(ms, g_fld.ms_global_lod_scale, g_saved_lod_scale);
            g_have_saved_mesh = true;
        }
        if (enable && (tex || aniso_obj) && !g_have_saved_tex) {
            if (tex) read_val<float>(tex, g_fld.tex_mip_bias, g_saved_mip_bias);
            if (aniso_obj) read_val<int32_t>(aniso_obj, g_fld.tex_max_anisotropy, g_saved_force_aniso);
            g_have_saved_tex = true;
        }

        if (wrs) {
            ok_writes += write_val(wrs, g_fld.wrs_motion_blur_enable, off_val) ? 1 : 0;
            if (enable) {
                if (!g_have_saved_resample) {
                    if (resample_obj) {
                        read_val<uint32_t>(resample_obj, g_fld.wrs_render_scale_resample_mode, g_saved_resample_mode);
                    }
                    read_val<uint8_t>(wrs, g_fld.wrs_taa_history_sharpening, g_saved_taa_hist_sharp);
                    read_val<float>(wrs, g_fld.wrs_taa_sharpness, g_saved_taa_sharpness);
                    read_val<float>(wrs, g_fld.wrs_taa_disocclusion_factor, g_saved_taa_disocclusion);
                    read_val<float>(wrs, g_fld.wrs_taa_motion_sharpening, g_saved_taa_motion_sharp);
                    read_val<float>(wrs, g_fld.wrs_taa_responsiveness, g_saved_taa_responsiveness);
                    read_val<float>(wrs, g_fld.wrs_taa_antiflicker_strength, g_saved_taa_antiflicker);
                    g_have_saved_resample = true;
                }
                // Write TAA parameters BEFORE switching PostProcessAntialiasingMode -> TAA
                // so WorldRenderer's per-view TemporalAARenderModule constructor (0x140EAF13D)
                // snapshots the tuned values immediately when creating Root0/Root1 TAA modules.
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_taa_history_sharpening, 1u) ? 1 : 0;
                if (quality.aa_mode == offsets::kAaModeSmaa1x) {
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_smaa_predicated_thresholding, 1u) ? 1 : 0;
                } else if (want_taa) {
                    const float eff_post_sharp = std::clamp(quality.taa_sharpness, 0.0f, 2.0f);
                    const float eff_mot_sharp = std::clamp(quality.taa_motion_sharpening, 0.0f, 2.0f);
                    const float eff_resp = std::clamp(quality.taa_responsiveness, 0.0f, 1.0f);
                    const float eff_anti = std::clamp(quality.taa_antiflicker, 0.0f, 1.0f);
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_sharpness, eff_post_sharp) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_disocclusion_factor, 1.0f) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_motion_sharpening, eff_mot_sharp) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_responsiveness, eff_resp) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_antiflicker_strength, eff_anti) ? 1 : 0;
                    if (!g_logged_taa_tuning.exchange(true, std::memory_order_relaxed)) {
                        log::write("frostbite: VR TAA tuning applied postSharp=%.2f(orig=%.2f) motSharp=%.2f(orig=%.2f) resp=%.2f(orig=%.2f) antiflicker=%.2f(orig=%.2f) disocc=1.00(orig=%.2f)",
                                   eff_post_sharp, g_saved_taa_sharpness,
                                   eff_mot_sharp, g_saved_taa_motion_sharp,
                                   eff_resp, g_saved_taa_responsiveness,
                                   eff_anti, g_saved_taa_antiflicker,
                                   g_saved_taa_disocclusion);
                    }
                }
                ok_writes += write_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, eng_aa) ? 1 : 0;
                // Write explicit 1u when enabled — never g_saved_* which often captured 0 during
                // frontend/menu initialization before a level loaded (fixing shCull=0/0 & aoTaa=0!).
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_local_reflection_enable,
                                                quality.enable_local_reflections ? 1u : 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_volumetric_lighting_taa_enable,
                                                quality.allow_temporal_volumetrics ? 1u : 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_volumetric_media_temporal,
                                                quality.allow_temporal_volumetrics ? 1u : 0u) ? 1 : 0;
                ok_writes += write_val<uint32_t>(wrs, g_fld.wrs_frame_synthesis_mode, 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadowmaps_enable, 1u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_generate_shadowmaps_enable, 1u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_apply_shadowmaps_enable, 1u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_cloud_shadow_enable, 1u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_accum_reuse_enable, 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_cull_volume_enable,
                                                quality.enable_shadow_culling ? 1u : 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadow_occlusion_culling_enable,
                                                quality.enable_shadow_culling ? 1u : 0u) ? 1 : 0;
            } else {
                if (g_have_saved_resample) {
                    if (resample_obj) {
                        ok_writes += write_val<uint32_t>(resample_obj, g_fld.wrs_render_scale_resample_mode, g_saved_resample_mode) ? 1 : 0;
                    }
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_taa_history_sharpening, g_saved_taa_hist_sharp) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_sharpness, g_saved_taa_sharpness) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_disocclusion_factor, g_saved_taa_disocclusion) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_motion_sharpening, g_saved_taa_motion_sharp) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_responsiveness, g_saved_taa_responsiveness) ? 1 : 0;
                    ok_writes += write_val<float>(wrs, g_fld.wrs_taa_antiflicker_strength, g_saved_taa_antiflicker) ? 1 : 0;
                    g_have_saved_resample = false;
                }
                if (g_have_saved_resample_en && resample_obj) {
                    ok_writes += write_val<uint8_t>(resample_obj, g_fld.wrs_render_scale_resample_enable, g_saved_resample_en) ? 1 : 0;
                }
                if (g_have_saved_wrs) {
                    ok_writes += write_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, g_saved_aa_mode) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_smaa_predicated_thresholding, g_saved_smaa_pred) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_local_reflection_enable, g_saved_local_reflection) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_volumetric_lighting_taa_enable, g_saved_vol_taa) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_volumetric_media_temporal, g_saved_vol_media_temporal) ? 1 : 0;
                    ok_writes += write_val<uint32_t>(wrs, g_fld.wrs_frame_synthesis_mode, g_saved_frame_synth_mode) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_cull_volume_enable, g_saved_shadow_cull_vol) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadow_occlusion_culling_enable, g_saved_shadow_occ_cull) ? 1 : 0;
                }
                ok_writes += write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_accum_reuse_enable, 1u) ? 1 : 0;
            }
        }
        if (enable && resample_obj) {
            ok_writes += write_val<uint8_t>(resample_obj, g_fld.wrs_render_scale_resample_enable, 1u) ? 1 : 0;
            ok_writes += write_val<uint32_t>(resample_obj, g_fld.wrs_render_scale_resample_mode, eng_resample) ? 1 : 0;
        }
        if (pps) {
            const int32_t force_dof = enable ? 0 : -1;
            const float dof_blur = enable ? 0.0f : -1.0f;
            ok_writes += write_val(pps, g_fld.pps_force_dof_enable, force_dof) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_force_dof_blur_factor, dof_blur) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_force_dof_blur_add, dof_blur) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_force_simple_dof_blur_max, dof_blur) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_force_sprite_dof_blur_max, dof_blur) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_blur_enable, off_val) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_vignette_enable, off_val) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_film_grain_enable, off_val) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_sprite_dof_enable, off_val) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_transparent_dof_enable, off_val) ? 1 : 0;
            ok_writes += write_val(pps, g_fld.pps_ironsights_dof_enable, off_val) ? 1 : 0;
            if (enable) {
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_screen_space_raytrace_enable, 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_enable_lens_distortion, 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_chromatic_aberration_allowed, 0u) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_lens_distortion_allowed, 0u) ? 1 : 0;
                if (quality.enable_hbao) {
                    ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, 1u) ? 1 : 0;
                    ok_writes += write_val<uint32_t>(pps, g_fld.pps_dynamic_ao_method, g_fld.dyn_ao_hbao) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter,
                                                    quality.allow_temporal_ao ? 1u : 0u) ? 1 : 0;
                } else {
                    ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, 0u) ? 1 : 0;
                    ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter, 0u) ? 1 : 0;
                }
            } else if (g_have_saved_pps) {
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_screen_space_raytrace_enable, g_saved_ssr_enable) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_enable_lens_distortion, g_saved_lens_distortion) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_chromatic_aberration_allowed, g_saved_chromatic_aberration) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_lens_distortion_allowed, g_saved_lens_dist_allowed) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, g_saved_dyn_ao) ? 1 : 0;
                ok_writes += write_val<uint32_t>(pps, g_fld.pps_dynamic_ao_method, g_saved_dyn_ao_method) ? 1 : 0;
                ok_writes += write_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter, g_saved_dyn_ao_taa) ? 1 : 0;
            }
        }
        if (dynres_obj) {
            if (enable) {
                ok_writes += write_val<uint8_t>(dynres_obj, g_fld.grs_dyn_res_enable, 0u) ? 1 : 0;
                ok_writes += write_val<float>(dynres_obj, g_fld.grs_resolution_scale_min, 1.0f) ? 1 : 0;
            } else if (g_have_saved_dynres) {
                ok_writes += write_val<uint8_t>(dynres_obj, g_fld.grs_dyn_res_enable, g_saved_dyn_res_enable) ? 1 : 0;
                ok_writes += write_val<float>(dynres_obj, g_fld.grs_resolution_scale_min, g_saved_res_scale_min) ? 1 : 0;
            }
        }
        if (temp_ao_obj) {
            if (enable) {
                ok_writes += write_val<uint8_t>(temp_ao_obj, g_fld.pps_temporal_filter_enable,
                                                (quality.enable_hbao && quality.allow_temporal_ao) ? 1u : 0u) ? 1 : 0;
            } else if (g_have_saved_temp_ao) {
                ok_writes += write_val<uint8_t>(temp_ao_obj, g_fld.pps_temporal_filter_enable, g_saved_temporal_filter) ? 1 : 0;
            }
        }
        if (ms) {
            if (enable) {
                ok_writes += write_val<float>(ms, g_fld.ms_global_lod_scale, eff_lod) ? 1 : 0;
            } else if (g_have_saved_mesh) {
                ok_writes += write_val<float>(ms, g_fld.ms_global_lod_scale, g_saved_lod_scale) ? 1 : 0;
                g_have_saved_mesh = false;
            }
        }
        if (tex || aniso_obj) {
            if (enable) {
                if (tex) ok_writes += write_val<float>(tex, g_fld.tex_mip_bias, eff_mip) ? 1 : 0;
                if (aniso_obj && eff_aniso >= 0) {
                    ok_writes += write_val<int32_t>(aniso_obj, g_fld.tex_max_anisotropy, eff_aniso) ? 1 : 0;
                }
            } else if (g_have_saved_tex) {
                if (tex) ok_writes += write_val<float>(tex, g_fld.tex_mip_bias, g_saved_mip_bias) ? 1 : 0;
                if (aniso_obj) ok_writes += write_val<int32_t>(aniso_obj, g_fld.tex_max_anisotropy, g_saved_force_aniso) ? 1 : 0;
                g_have_saved_tex = false;
            }
        }
        if (!enable) {
            g_have_saved_wrs = false;
            g_have_saved_pps = false;
            g_have_saved_dynres = false;
            g_have_saved_temp_ao = false;
            g_have_saved_resample_en = false;
            g_taa_rebuild_phase.store(static_cast<int>(TaaRebuildPhase::Idle), std::memory_order_release);
            g_taa_rebuild_requested.store(false, std::memory_order_release);
            g_last_drift_key.clear();
            g_drift_log_count = 0;
        }
    }

    std::ostringstream o;
    o << "OK fb_vr_clean=" << (enable ? 1 : 0)
      << " aa=" << aa_mode_name(quality.aa_mode)
      << " hbao=" << (quality.enable_hbao ? 1 : 0)
      << " resample=" << resample_mode_name(quality.resample_mode)
      << " lod=" << eff_lod
      << " writes=" << ok_writes
      << " | " << format_status();
    return o.str();
}

void enforce_vr_clean(const VrQualityConfig& quality) {
    if (!g_sym.resolved || !g_fld.typeinfo_resolved) {
        return;
    }
    const uintptr_t wrs = get_world_render_settings();
    const uintptr_t grs = get_game_render_settings();
    const uintptr_t pps = get_settings_by_class_info(g_sym.ci_global_post_process_settings);
    const uintptr_t ms = get_settings_by_class_info(g_sym.ci_mesh_settings);
    const uintptr_t tex = get_settings_by_class_info(g_sym.ci_texture_settings);
    const uintptr_t aniso_obj = (g_sym.ci_aniso_settings == g_sym.ci_texture_settings)
        ? tex : get_settings_by_class_info(g_sym.ci_aniso_settings);
    const uintptr_t dynres_obj = (g_sym.ci_dynres_settings == g_sym.ci_game_render_settings)
        ? grs
        : get_settings_by_class_info(g_sym.ci_dynres_settings);
    const uintptr_t resample_obj = (g_sym.ci_resample_settings == g_sym.ci_game_render_settings)
        ? grs
        : ((g_sym.ci_resample_settings == g_sym.ci_world_render_settings)
               ? wrs
               : get_settings_by_class_info(g_sym.ci_resample_settings));
    const uintptr_t temp_ao_obj = get_settings_by_class_info(g_sym.ci_temporal_ao_settings);
    const bool want_taa = (quality.aa_mode == offsets::kAaModeTemporalAA);
    const uint32_t eng_aa = map_aa_to_engine_enum(quality.aa_mode);
    const uint32_t eng_resample = map_resample_to_engine_enum(quality.resample_mode);
    const float eff_lod = std::clamp(quality.lod_scale, 0.5f, 4.0f);
    const float eff_mip = std::clamp(quality.mip_bias, -1.5f, 1.0f);
    const int32_t eff_aniso = (quality.force_anisotropy < 0) ? -1 : std::clamp(quality.force_anisotropy, 0, 16);

    std::lock_guard<std::mutex> vlock(g_vr_clean_mutex);
    int drift_writes = 0;
    std::string drifted;
    auto note = [&](const char* label, bool changed) {
        if (changed) {
            ++drift_writes;
            if (!drifted.empty()) drifted += ",";
            drifted += label;
        }
    };
    if (wrs) {
        note("taaHist", ensure_val<uint8_t>(wrs, g_fld.wrs_taa_history_sharpening, 1u));
        if (quality.aa_mode == offsets::kAaModeSmaa1x) {
            note("smaaPred", ensure_val<uint8_t>(wrs, g_fld.wrs_smaa_predicated_thresholding, 1u));
        } else if (want_taa) {
            note("taaSharp", ensure_float(wrs, g_fld.wrs_taa_sharpness, std::clamp(quality.taa_sharpness, 0.0f, 2.0f)));
            note("taaDisocc", ensure_float(wrs, g_fld.wrs_taa_disocclusion_factor, 1.0f));
            note("taaMot", ensure_float(wrs, g_fld.wrs_taa_motion_sharpening, std::clamp(quality.taa_motion_sharpening, 0.0f, 2.0f)));
            note("taaResp", ensure_float(wrs, g_fld.wrs_taa_responsiveness, std::clamp(quality.taa_responsiveness, 0.0f, 1.0f)));
            note("taaAnti", ensure_float(wrs, g_fld.wrs_taa_antiflicker_strength, std::clamp(quality.taa_antiflicker, 0.0f, 1.0f)));
        }
        if (static_cast<TaaRebuildPhase>(g_taa_rebuild_phase.load(std::memory_order_acquire)) == TaaRebuildPhase::Idle) {
            note("aa", ensure_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, eng_aa));
        }
        note("volTaa", ensure_val<uint8_t>(wrs, g_fld.wrs_volumetric_lighting_taa_enable,
                            quality.allow_temporal_volumetrics ? 1u : 0u));
        note("volTemp", ensure_val<uint8_t>(wrs, g_fld.wrs_volumetric_media_temporal,
                            quality.allow_temporal_volumetrics ? 1u : 0u));
        note("fsynth", ensure_val<uint32_t>(wrs, g_fld.wrs_frame_synthesis_mode, 0u));
        note("mblur", ensure_val<uint8_t>(wrs, g_fld.wrs_motion_blur_enable, 0u));
        note("lrefl", ensure_val<uint8_t>(wrs, g_fld.wrs_local_reflection_enable,
                            quality.enable_local_reflections ? 1u : 0u));
        note("shEn", ensure_val<uint8_t>(wrs, g_fld.wrs_shadowmaps_enable, 1u));
        note("shGen", ensure_val<uint8_t>(wrs, g_fld.wrs_generate_shadowmaps_enable, 1u));
        note("shApp", ensure_val<uint8_t>(wrs, g_fld.wrs_apply_shadowmaps_enable, 1u));
        note("cloudSh", ensure_val<uint8_t>(wrs, g_fld.wrs_cloud_shadow_enable, 1u));
        note("shReuse", ensure_val<uint8_t>(wrs, g_fld.wrs_shadowmap_accum_reuse_enable, 0u));
        note("shCull", ensure_val<uint8_t>(wrs, g_fld.wrs_shadowmap_cull_volume_enable,
                            quality.enable_shadow_culling ? 1u : 0u));
        note("shOcc", ensure_val<uint8_t>(wrs, g_fld.wrs_shadow_occlusion_culling_enable,
                            quality.enable_shadow_culling ? 1u : 0u));
    }
    if (resample_obj) {
        note("resampEn", ensure_val<uint8_t>(resample_obj, g_fld.wrs_render_scale_resample_enable, 1u));
        note("resampM", ensure_val<uint32_t>(resample_obj, g_fld.wrs_render_scale_resample_mode, eng_resample));
    }
    if (pps) {
        note("dofEn", ensure_val<int32_t>(pps, g_fld.pps_force_dof_enable, 0));
        note("dofF", ensure_float(pps, g_fld.pps_force_dof_blur_factor, 0.0f));
        note("dofAdd", ensure_float(pps, g_fld.pps_force_dof_blur_add, 0.0f));
        note("dofSimp", ensure_float(pps, g_fld.pps_force_simple_dof_blur_max, 0.0f));
        note("dofSpr", ensure_float(pps, g_fld.pps_force_sprite_dof_blur_max, 0.0f));
        note("blur", ensure_val<uint8_t>(pps, g_fld.pps_blur_enable, 0u));
        note("vig", ensure_val<uint8_t>(pps, g_fld.pps_vignette_enable, 0u));
        note("grain", ensure_val<uint8_t>(pps, g_fld.pps_film_grain_enable, 0u));
        note("sprDof", ensure_val<uint8_t>(pps, g_fld.pps_sprite_dof_enable, 0u));
        note("trDof", ensure_val<uint8_t>(pps, g_fld.pps_transparent_dof_enable, 0u));
        note("isDof", ensure_val<uint8_t>(pps, g_fld.pps_ironsights_dof_enable, 0u));
        note("ssr", ensure_val<uint8_t>(pps, g_fld.pps_screen_space_raytrace_enable, 0u));
        note("lens", ensure_val<uint8_t>(pps, g_fld.pps_enable_lens_distortion, 0u));
        note("ca", ensure_val<uint8_t>(pps, g_fld.pps_chromatic_aberration_allowed, 0u));
        note("lensA", ensure_val<uint8_t>(pps, g_fld.pps_lens_distortion_allowed, 0u));
        if (quality.enable_hbao) {
            note("aoEn", ensure_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, 1u));
            note("aoM", ensure_val<uint32_t>(pps, g_fld.pps_dynamic_ao_method, g_fld.dyn_ao_hbao));
            note("aoTaa", ensure_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter,
                                quality.allow_temporal_ao ? 1u : 0u));
        } else {
            note("aoEn", ensure_val<uint8_t>(pps, g_fld.pps_dynamic_ao_enable, 0u));
            note("aoTaa", ensure_val<uint8_t>(pps, g_fld.pps_dynamic_ao_temporal_filter, 0u));
        }
    }
    if (dynres_obj) {
        note("dynRes", ensure_val<uint8_t>(dynres_obj, g_fld.grs_dyn_res_enable, 0u));
        note("resMin", ensure_float(dynres_obj, g_fld.grs_resolution_scale_min, 1.0f));
    }
    if (temp_ao_obj) {
        note("tf", ensure_val<uint8_t>(temp_ao_obj, g_fld.pps_temporal_filter_enable,
                        (quality.enable_hbao && quality.allow_temporal_ao) ? 1u : 0u));
    }
    if (ms) {
        note("lod", ensure_float(ms, g_fld.ms_global_lod_scale, eff_lod));
    }
    if (tex) {
        note("mip", ensure_float(tex, g_fld.tex_mip_bias, eff_mip));
    }
    if (aniso_obj && eff_aniso >= 0) {
        note("aniso", ensure_val<int32_t>(aniso_obj, g_fld.tex_max_anisotropy, eff_aniso));
    }
    if (drift_writes > 0) {
        if (drifted != g_last_drift_key && g_drift_log_count < 8u) {
            g_last_drift_key = drifted;
            ++g_drift_log_count;
            log::write("fb: enforce_vr_clean re-applied %d drifted setting(s) [%s] (aa=%s hbao=%d resample=%s)",
                       drift_writes, drifted.c_str(), aa_mode_name(quality.aa_mode),
                       quality.enable_hbao ? 1 : 0, resample_mode_name(quality.resample_mode));
        }
    }
}

std::string set_force_fov(float fov_deg) {
    const uintptr_t grs = get_game_render_settings();
    if (!grs || g_fld.grs_force_fov == ResolvedFieldOffsets::kInvalid) {
        return "ERROR: GameRenderSettings* or ForceFov offset unavailable";
    }
    float before = 0.0f;
    read_val(grs, g_fld.grs_force_fov, before);
    if (!write_val(grs, g_fld.grs_force_fov, fov_deg)) {
        return "ERROR: write ForceFov failed";
    }
    float after = 0.0f;
    read_val(grs, g_fld.grs_force_fov, after);
    std::ostringstream o;
    o << "OK ForceFov " << before << " -> " << after;
    return o.str();
}

bool get_resolution_scale(float& out_scale) {
    const uintptr_t grs = get_game_render_settings();
    if (!grs) {
        return false;
    }
    return read_val(grs, g_fld.grs_resolution_scale, out_scale);
}

std::string set_resolution_scale(float scale) {
    const uintptr_t grs = get_game_render_settings();
    if (!grs || g_fld.grs_resolution_scale == ResolvedFieldOffsets::kInvalid) {
        return "ERROR: GameRenderSettings* or ResolutionScale unavailable";
    }
    const float clamped = std::clamp(scale, 0.5f, 2.0f);
    float before = 1.0f;
    read_val(grs, g_fld.grs_resolution_scale, before);
    float max_scale = 1.0f;
    if (read_val(grs, g_fld.grs_resolution_scale_max, max_scale) && max_scale < clamped) {
        write_val(grs, g_fld.grs_resolution_scale_max, clamped);
    }
    if (!write_val(grs, g_fld.grs_resolution_scale, clamped)) {
        return "ERROR: write ResolutionScale failed";
    }
    float after = clamped;
    read_val(grs, g_fld.grs_resolution_scale, after);
    std::ostringstream o;
    o << "OK ResolutionScale " << before << " -> " << after;
    return o.str();
}

float compute_safe_resolution_scale(float requested_scale, uint32_t bb_w, uint32_t bb_h) {
    const float req = std::clamp(requested_scale, 0.5f, 2.0f);
    if (bb_w == 0 || bb_h == 0 || req <= 1.0f) {
        return req;
    }
    constexpr float kMaxInternalW = 6400.0f;
    constexpr float kMaxInternalH = 2880.0f;
    const float cap_w = kMaxInternalW / static_cast<float>(bb_w);
    const float cap_h = kMaxInternalH / static_cast<float>(bb_h);
    const float raw_cap = std::min(cap_w, cap_h);
    const float safe_cap = std::max(1.0f, raw_cap);
    if (req <= safe_cap) {
        return req;
    }
    const float rounded = std::floor(safe_cap * 100.0f) * 0.01f;
    return std::max(1.0f, rounded);
}

void enforce_resolution_scale(float scale) {
    if (!g_sym.resolved || !g_fld.typeinfo_resolved) {
        return;
    }
    const uintptr_t grs = get_game_render_settings();
    if (!grs) {
        return;
    }
    const float clamped = std::clamp(scale, 0.5f, 2.0f);
    float cur = 0.0f;
    if (read_val(grs, g_fld.grs_resolution_scale, cur) && std::fabs(cur - clamped) > 0.005f) {
        float max_scale = 1.0f;
        if (read_val(grs, g_fld.grs_resolution_scale_max, max_scale) && max_scale < clamped) {
            write_val(grs, g_fld.grs_resolution_scale_max, clamped);
        }
        if (write_val(grs, g_fld.grs_resolution_scale, clamped)) {
            log::write("fb: re-enforced ResolutionScale %.2f -> %.2f", cur, clamped);
        }
    }
}

std::string format_shadow_status() {
    const uintptr_t wrs = get_world_render_settings();
    if (!wrs) {
        return "ERROR: WorldRenderSettings* is null";
    }
    float min_fov = 0.0f, view_dist = 0.0f;
    uint32_t slices = 0;
    uint8_t en = 0, gen = 0, app = 0, accum = 0, reuse = 0, occ = 0, cullv = 0, simple = 0, cloud = 0, fg = 0;
    read_val(wrs, g_fld.wrs_shadowmap_min_fov, min_fov);
    read_val(wrs, g_fld.wrs_shadowmap_slice_count, slices);
    read_val(wrs, g_fld.wrs_shadowmap_view_distance, view_dist);
    read_val(wrs, g_fld.wrs_shadowmaps_enable, en);
    read_val(wrs, g_fld.wrs_generate_shadowmaps_enable, gen);
    read_val(wrs, g_fld.wrs_apply_shadowmaps_enable, app);
    read_val(wrs, g_fld.wrs_shadowmap_accum_enable, accum);
    read_val(wrs, g_fld.wrs_shadowmap_accum_reuse_enable, reuse);
    read_val(wrs, g_fld.wrs_shadow_occlusion_culling_enable, occ);
    read_val(wrs, g_fld.wrs_shadowmap_cull_volume_enable, cullv);
    read_val(wrs, g_fld.wrs_simple_shadowmaps_enable, simple);
    read_val(wrs, g_fld.wrs_cloud_shadow_enable, cloud);
    read_val(wrs, g_fld.wrs_shadowmap_foreground_enable, fg);

    std::ostringstream o;
    o << "shadows(en=" << static_cast<int>(en)
      << ",gen=" << static_cast<int>(gen)
      << ",apply=" << static_cast<int>(app)
      << ",accum=" << static_cast<int>(accum)
      << ",reuse=" << static_cast<int>(reuse)
      << ",occ=" << static_cast<int>(occ)
      << ",cullVol=" << static_cast<int>(cullv)
      << ",simple=" << static_cast<int>(simple)
      << ",cloud=" << static_cast<int>(cloud)
      << ",fg=" << static_cast<int>(fg)
      << ",slices=" << slices
      << ",viewDist=" << view_dist
      << ",minFov=" << min_fov << ")";
    return o.str();
}

std::string set_shadow_option(const std::string& opt, const std::string& val) {
    const uintptr_t wrs = get_world_render_settings();
    if (!wrs) {
        return "ERROR: WorldRenderSettings* is null";
    }
    auto parse_u8 = [&val]() -> uint8_t {
        return (val == "1" || val == "on" || val == "true") ? 1u : 0u;
    };
    if (opt == "accum") {
        write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_accum_enable, parse_u8());
    } else if (opt == "reuse") {
        write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_accum_reuse_enable, parse_u8());
    } else if (opt == "occ") {
        write_val<uint8_t>(wrs, g_fld.wrs_shadow_occlusion_culling_enable, parse_u8());
    } else if (opt == "cullvol") {
        write_val<uint8_t>(wrs, g_fld.wrs_shadowmap_cull_volume_enable, parse_u8());
    } else if (opt == "simple") {
        write_val<uint8_t>(wrs, g_fld.wrs_simple_shadowmaps_enable, parse_u8());
    } else if (opt == "cloud") {
        write_val<uint8_t>(wrs, g_fld.wrs_cloud_shadow_enable, parse_u8());
    } else if (opt == "minfov") {
        char* end = nullptr;
        const float f = std::strtof(val.c_str(), &end);
        if (end == val.c_str() || !std::isfinite(f)) {
            return "ERROR invalid minfov value";
        }
        write_val<float>(wrs, g_fld.wrs_shadowmap_min_fov, std::clamp(f, 0.1f, 179.0f));
    } else if (opt == "dist") {
        char* end = nullptr;
        const float f = std::strtof(val.c_str(), &end);
        if (end == val.c_str() || !std::isfinite(f)) {
            return "ERROR invalid dist value";
        }
        write_val<float>(wrs, g_fld.wrs_shadowmap_view_distance, std::clamp(f, 1.0f, 10000.0f));
    } else {
        return "ERROR usage: fb_shadows [status | accum|reuse|occ|cullvol|simple|cloud 0|1 | minfov <deg> | dist <m>]";
    }
    return "OK " + format_shadow_status();
}

bool get_ui_draw(bool& out_enabled) {
    const uintptr_t uis = get_ui_settings();
    if (!uis) {
        return false;
    }
    uint8_t v = 0;
    if (!read_val(uis, g_fld.uis_draw_enable, v)) {
        return false;
    }
    out_enabled = (v != 0);
    return true;
}

std::string set_ui_draw(bool enable) {
    const uintptr_t uis = get_ui_settings();
    if (!uis || g_fld.uis_draw_enable == ResolvedFieldOffsets::kInvalid) {
        return "ERROR: UISettings* or DrawEnable unavailable";
    }
    uint8_t before = 0;
    read_val(uis, g_fld.uis_draw_enable, before);
    const uint8_t v = enable ? 1u : 0u;
    if (!write_val(uis, g_fld.uis_draw_enable, v)) {
        return "ERROR: write UISettings::DrawEnable failed";
    }
    uint8_t after = 0;
    read_val(uis, g_fld.uis_draw_enable, after);
    std::ostringstream o;
    o << "OK UISettings.DrawEnable " << static_cast<int>(before) << " -> " << static_cast<int>(after);
    return o.str();
}

// --- Native Per-Eye D3D11 Render Targets (SWBF2 2017 Dx11Renderer) -----------
namespace {

using CreateTextureFn = uintptr_t (*)(uintptr_t arena, const void* desc);
using RtvDescCtorFn = uintptr_t (*)(void* rtv_desc);
using CreateRtvFn = uintptr_t (*)(uintptr_t dx11_renderer, uintptr_t arena, const void* rtv_desc);
using RefCountFn = uint32_t (*)(uintptr_t obj);

struct RetiredNativeRt {
    NativeEyeTargets rt{};
    uint32_t frames_left = 0;
};

std::mutex g_native_rt_mutex;
NativeEyeTargets g_active_rt{};
std::vector<RetiredNativeRt> g_retired_rts;
uint32_t g_failed_rt_width = 0;
uint32_t g_failed_rt_height = 0;
bool g_failed_rt_hdr = false;
uint64_t g_failed_rt_ms = 0;

std::atomic<uintptr_t> g_client_ptr{0};
std::atomic<int32_t> g_last_client_state{static_cast<int32_t>(ClientState::Unknown)};
std::atomic<uint64_t> g_client_state_gen{0};

bool fb_call_ref_fn(uintptr_t obj, size_t vtable_slot) {
    if (!is_valid_user_ptr(obj)) {
        return false;
    }
    uintptr_t vt = 0;
    uintptr_t fn = 0;
    if (!read_ptr(obj, vt) || !is_valid_user_ptr(vt) || !read_ptr(vt + vtable_slot, fn) ||
        fn < g_sym.module_base || fn >= g_sym.module_end) {
        return false;
    }
    reinterpret_cast<RefCountFn>(fn)(obj);
    return true;
}

void fb_add_ref(uintptr_t obj) {
    fb_call_ref_fn(obj, offsets::kDx11ObjectAddRefVtbl);
}

void fb_release(uintptr_t obj) {
    fb_call_ref_fn(obj, offsets::kDx11ObjectReleaseVtbl);
}

void release_native_rt_objects(NativeEyeTargets& rt) {
    for (int i = 0; i < 2; ++i) {
        if (rt.rtv[i]) {
            fb_release(rt.rtv[i]);
            rt.rtv[i] = 0;
        }
    }
    for (int i = 0; i < 2; ++i) {
        if (rt.depth_tex[i]) {
            fb_release(rt.depth_tex[i]);
            rt.depth_tex[i] = 0;
        }
        if (rt.color_tex[i]) {
            fb_release(rt.color_tex[i]);
            rt.color_tex[i] = 0;
        }
        rt.d3d_color_tex[i] = nullptr;
        rt.d3d_depth_tex[i] = nullptr;
    }
    rt.width = 0;
    rt.height = 0;
    rt.valid = false;
}

// Verified SWBF2 2017 TextureCreateDesc layout (0xB0 bytes; see 0x140BB1C97 & 0x141617108..0x1416172A5)
//   +0x20: textureType (0 = 2D)
//   +0x24: fb_format (0x12 color, 0x7A/0x78 depth)
//   +0x28: bindFlags (D3D11_BIND_*)
//   +0x2C: width, +0x30: height, +0x34: arraySize (1)
//   +0x38: SampleDesc.Count (MUST be 1 for non-MSAA color & depth!)
//   +0x3C: SampleDesc.Quality (0)
//   +0x40: MipLevels (1)
//   +0x68: hasInitialData (MUST be 0; +0x70 is D3D11_SUBRESOURCE_DATA* pInitialData!)
void init_fb2017_tex2d_desc(uint8_t desc[0xB0],
                            const char* name,
                            uint32_t width,
                            uint32_t height,
                            uint32_t fb_format,
                            uint32_t bind_flags) {
    std::memset(desc, 0, 0xB0);
    auto set_u32 = [desc](size_t off, uint32_t val) {
        std::memcpy(desc + off, &val, sizeof(val));
    };
    auto set_u64 = [desc](size_t off, uint64_t val) {
        std::memcpy(desc + off, &val, sizeof(val));
    };
    const uint32_t name_len = name ? static_cast<uint32_t>(std::strlen(name)) : 0u;
    std::memcpy(desc + 0x00, &name, sizeof(name));
    set_u32(0x08, name_len);
    set_u64(0x10, 1ull);  // usage = 1 -> D3D11_USAGE_DEFAULT
    set_u32(0x20, 0u);    // TextureType_2d
    set_u32(0x24, fb_format);
    set_u32(0x28, bind_flags);
    set_u32(0x2C, width);
    set_u32(0x30, height);
    set_u32(0x34, 1u);    // ArraySize = 1
    set_u32(0x38, 1u);    // SampleDesc.Count = 1 (color & depth)
    set_u32(0x3C, 0u);    // SampleDesc.Quality = 0
    set_u32(0x40, 1u);    // MipLevels = 1
}

bool create_eye_native_rt(int eye_idx,
                          uintptr_t dx11,
                          uintptr_t arena,
                          int32_t tier,
                          uint32_t width,
                          uint32_t height,
                          bool hdr_float16,
                          NativeEyeTargets& dst,
                          DXGI_FORMAT& out_dxgi_fmt) {
    out_dxgi_fmt = DXGI_FORMAT_UNKNOWN;
    auto create_tex = reinterpret_cast<CreateTextureFn>(g_sym.dx11_create_texture_fn);
    auto rtv_desc_ctor = reinterpret_cast<RtvDescCtorFn>(g_sym.rtv_desc_ctor_fn);
    auto create_rtv = reinterpret_cast<CreateRtvFn>(g_sym.dx11_create_rtv_fn);

    const char* color_name = (eye_idx == 0) ? "SWBF2VR_EyeL_Color" : "SWBF2VR_EyeR_Color";
    const char* depth_name = (eye_idx == 0) ? "SWBF2VR_EyeL_Depth" : "SWBF2VR_EyeR_Depth";
    const char* rtv_name = (eye_idx == 0) ? "SWBF2VR_EyeL_RTV" : "SWBF2VR_EyeR_RTV";

    // RenderFormat_R16G16B16A16_FLOAT (0x28) matches Frostbite's HDR10_Float scRGB pipeline;
    // RenderFormat_R8G8B8A8_UNORM (0x12) matches SDR swapchains (verified in Dx11Display 0x141619DC0/E35).
    alignas(16) uint8_t color_desc[0xB0]{};
    const uint32_t color_bind = (tier >= 4) ? 0xA8u : 0x28u;
    const uint32_t want_fb_fmt = hdr_float16 ? 0x28u : 0x12u;
    init_fb2017_tex2d_desc(color_desc, color_name, width, height, want_fb_fmt, color_bind);

    uintptr_t color_tex = create_tex(arena, color_desc);
    if (!is_valid_user_ptr(color_tex) && hdr_float16) {
        log::write("frostbite: native RT eye%d HDR format 0x28 failed, falling back to 0x12", eye_idx);
        init_fb2017_tex2d_desc(color_desc, color_name, width, height, 0x12u, color_bind);
        color_tex = create_tex(arena, color_desc);
    }
    if (!is_valid_user_ptr(color_tex)) {
        log::write("frostbite: native RT eye%d createTexture(color %ux%u) returned null",
                   eye_idx, width, height);
        return false;
    }
    fb_add_ref(color_tex);
    dst.color_tex[eye_idx] = color_tex;

    uintptr_t d3d_ptr = 0;
    if (!read_val(color_tex, offsets::kDx11TextureD3D11ResourceOffset, d3d_ptr) ||
        !is_valid_user_ptr(d3d_ptr)) {
        log::write("frostbite: native RT eye%d invalid ID3D11Texture2D* at +0xF8", eye_idx);
        return false;
    }
    auto* d3d_tex = reinterpret_cast<ID3D11Texture2D*>(d3d_ptr);
    D3D11_TEXTURE2D_DESC td{};
    d3d_tex->GetDesc(&td);
    if (td.Width != width || td.Height != height) {
        log::write("frostbite: native RT eye%d D3D11 desc mismatch %ux%u != %ux%u",
                   eye_idx, td.Width, td.Height, width, height);
        return false;
    }
    dst.d3d_color_tex[eye_idx] = d3d_tex;
    out_dxgi_fmt = td.Format;

    // Depth texture: Frostbite 2017 standard depth-stencil format 0x7A (D32_FLOAT_S8X24_UINT)
    // with fallback to 0x78 (D24_UNORM_S8_UINT) if needed.
    alignas(16) uint8_t depth_desc[0xB0]{};
    init_fb2017_tex2d_desc(depth_desc, depth_name, width, height, 0x7Au, 0x48u);
    uintptr_t depth_tex = create_tex(arena, depth_desc);
    if (!is_valid_user_ptr(depth_tex)) {
        init_fb2017_tex2d_desc(depth_desc, depth_name, width, height, 0x78u, 0x48u);
        depth_tex = create_tex(arena, depth_desc);
    }
    if (!is_valid_user_ptr(depth_tex)) {
        log::write("frostbite: native RT eye%d createTexture(depth %ux%u) returned null",
                   eye_idx, width, height);
        return false;
    }
    fb_add_ref(depth_tex);
    dst.depth_tex[eye_idx] = depth_tex;
    uintptr_t d3d_depth_ptr = 0;
    if (read_val(depth_tex, offsets::kDx11TextureD3D11ResourceOffset, d3d_depth_ptr) &&
        is_valid_user_ptr(d3d_depth_ptr)) {
        dst.d3d_depth_tex[eye_idx] = reinterpret_cast<ID3D11Texture2D*>(d3d_depth_ptr);
    }

    alignas(16) uint8_t rtv_desc[0xE0]{};
    rtv_desc_ctor(rtv_desc);
    const uint32_t rtv_name_len = static_cast<uint32_t>(std::strlen(rtv_name));
    std::memcpy(rtv_desc + 0x00, &rtv_name, sizeof(rtv_name));
    std::memcpy(rtv_desc + 0x08, &rtv_name_len, sizeof(rtv_name_len));
    std::memcpy(rtv_desc + 0x10, &color_tex, sizeof(color_tex));
    std::memcpy(rtv_desc + 0x50, &depth_tex, sizeof(depth_tex));

    const uintptr_t rtv = create_rtv(dx11, arena, rtv_desc);
    if (!is_valid_user_ptr(rtv)) {
        log::write("frostbite: native RT eye%d createRenderTargetView returned null", eye_idx);
        return false;
    }
    fb_add_ref(rtv);
    dst.rtv[eye_idx] = rtv;

    uint32_t rtv_w = 0;
    uint32_t rtv_h = 0;
    uint32_t color_cnt = 0;
    uintptr_t d3d_rtv0 = 0;
    if (!read_val(rtv, offsets::kDx11RtvWidthOffset, rtv_w) ||
        !read_val(rtv, offsets::kDx11RtvHeightOffset, rtv_h) ||
        !read_val(rtv, offsets::kDx11RtvColorCountOffset, color_cnt) ||
        !read_val(rtv, offsets::kDx11RtvD3D11Rtv0Offset, d3d_rtv0) ||
        rtv_w != width || rtv_h != height || color_cnt != 1u || !is_valid_user_ptr(d3d_rtv0)) {
        log::write("frostbite: native RT eye%d RTV verify failed (w=%u h=%u cnt=%u d3dRtv=0x%llX)",
                   eye_idx, rtv_w, rtv_h, color_cnt, static_cast<unsigned long long>(d3d_rtv0));
        return false;
    }
    return true;
}

}  // namespace

bool ensure_native_eye_targets(uint32_t width, uint32_t height, bool hdr_float16, NativeEyeTargets& out) {
    out = NativeEyeTargets{};
    std::lock_guard<std::mutex> lock(g_native_rt_mutex);
    if (g_active_rt.valid && g_active_rt.width == width && g_active_rt.height == height &&
        g_active_rt.hdr_float16 == hdr_float16) {
        out = g_active_rt;
        return true;
    }
    const uint64_t now_ms = GetTickCount64();
    if (g_failed_rt_ms != 0 &&
        g_failed_rt_width == width && g_failed_rt_height == height && g_failed_rt_hdr == hdr_float16 &&
        now_ms >= g_failed_rt_ms && (now_ms - g_failed_rt_ms) < 5000ull) {
        if (g_active_rt.valid) {
            out = g_active_rt;
            return true;
        }
        return false;
    }
    if (!g_sym.resolved ||
        g_sym.dx11_create_texture_fn == 0 ||
        g_sym.dx11_create_rtv_fn == 0 ||
        g_sym.rtv_desc_ctor_fn == 0 ||
        width < 256 || height < 256 || width > 4096 || height > 4096) {
        return false;
    }

    const uintptr_t dx11 = get_dx11_renderer();
    uintptr_t arena = 0;
    int32_t tier = 0;
    if (!is_valid_user_ptr(dx11) ||
        !read_val(dx11, offsets::kDx11RendererArenaOffset, arena) || !is_valid_user_ptr(arena) ||
        !read_val(dx11, offsets::kDx11RendererTierOffset, tier)) {
        log::write("frostbite: native RT missing Dx11Renderer/arena (dx11=0x%llX arena=0x%llX)",
                   static_cast<unsigned long long>(dx11), static_cast<unsigned long long>(arena));
        return false;
    }

    NativeEyeTargets next{};
    next.width = width;
    next.height = height;
    next.hdr_float16 = hdr_float16;
    DXGI_FORMAT dxgi_fmt[2]{DXGI_FORMAT_UNKNOWN, DXGI_FORMAT_UNKNOWN};
    {
        crash::Scope crash_scope(crash::Step::CreateEyeTargets);
        for (int i = 0; i < 2; ++i) {
            if (!create_eye_native_rt(i, dx11, arena, tier, width, height, hdr_float16, next, dxgi_fmt[i])) {
                release_native_rt_objects(next);
                g_failed_rt_width = width;
                g_failed_rt_height = height;
                g_failed_rt_hdr = hdr_float16;
                g_failed_rt_ms = now_ms;
                if (g_active_rt.valid) {
                    log::write("frostbite: native RT resize %ux%u failed — keeping previous %ux%u targets",
                               width, height, g_active_rt.width, g_active_rt.height);
                    out = g_active_rt;
                    return true;
                }
                return false;
            }
        }
    }
    next.valid = true;
    g_failed_rt_ms = 0;

    if (g_active_rt.valid) {
        g_retired_rts.push_back({g_active_rt, 8u});
        g_active_rt = NativeEyeTargets{};
    }
    g_active_rt = next;
    out = g_active_rt;
    log::write("frostbite: created native per-eye RTs %ux%u hdr=%d dxgiFmt=%d/%d (rtv0=0x%llX rtv1=0x%llX tex0=%p tex1=%p)",
               width, height, hdr_float16 ? 1 : 0,
               static_cast<int>(dxgi_fmt[0]), static_cast<int>(dxgi_fmt[1]),
               static_cast<unsigned long long>(next.rtv[0]),
               static_cast<unsigned long long>(next.rtv[1]),
               next.d3d_color_tex[0], next.d3d_color_tex[1]);
    return true;
}

void tick_deferred_rt_releases() {
    std::lock_guard<std::mutex> lock(g_native_rt_mutex);
    for (size_t i = 0; i < g_retired_rts.size();) {
        if (g_retired_rts[i].frames_left > 1u) {
            --g_retired_rts[i].frames_left;
            ++i;
        } else {
            release_native_rt_objects(g_retired_rts[i].rt);
            g_retired_rts[i] = g_retired_rts.back();
            g_retired_rts.pop_back();
        }
    }
}

void release_native_eye_targets() {
    std::lock_guard<std::mutex> lock(g_native_rt_mutex);
    if (g_active_rt.valid) {
        g_retired_rts.push_back({g_active_rt, 8u});
        g_active_rt = NativeEyeTargets{};
    }
}

ClientState client_state_from_u32(uint32_t raw) {
    if (raw <= 17u) {
        return static_cast<ClientState>(raw);
    }
    return ClientState::Unknown;
}

const char* client_state_name(ClientState state) {
    switch (state) {
        case ClientState::WaitingForStaticBundleLoad: return "WaitingForStaticBundleLoad";
        case ClientState::LoadProfileOptions: return "LoadProfileOptions";
        case ClientState::LostConnection: return "LostConnection";
        case ClientState::WaitingForUnload: return "WaitingForUnload";
        case ClientState::Startup: return "Startup";
        case ClientState::StartServer: return "StartServer";
        case ClientState::WaitingForLevel: return "WaitingForLevel";
        case ClientState::StartLoadingLevel: return "StartLoadingLevel";
        case ClientState::WaitingForLevelLoaded: return "WaitingForLevelLoaded";
        case ClientState::WaitingForLevelLink: return "WaitingForLevelLink";
        case ClientState::LevelLinked: return "LevelLinked";
        case ClientState::WaitingForGhosts: return "WaitingForGhosts";
        case ClientState::Ingame: return "Ingame";
        case ClientState::LeaveIngame: return "LeaveIngame";
        case ClientState::ConnectToServer: return "ConnectToServer";
        case ClientState::ShuttingDown: return "ShuttingDown";
        case ClientState::Shutdown: return "Shutdown";
        case ClientState::None: return "None";
        case ClientState::Unknown:
        default:
            return "Unknown";
    }
}

bool is_client_state_transition_reset(ClientState state) {
    switch (state) {
        case ClientState::LostConnection:
        case ClientState::WaitingForUnload:
        case ClientState::WaitingForLevel:
        case ClientState::StartLoadingLevel:
        case ClientState::LeaveIngame:
        case ClientState::ShuttingDown:
        case ClientState::Shutdown:
            return true;
        default:
            return false;
    }
}

bool is_client_state_frontend_or_loading(ClientState state) {
    switch (state) {
        case ClientState::WaitingForStaticBundleLoad:
        case ClientState::LoadProfileOptions:
        case ClientState::WaitingForUnload:
        case ClientState::Startup:
        case ClientState::WaitingForLevel:
        case ClientState::StartLoadingLevel:
        case ClientState::WaitingForLevelLoaded:
        case ClientState::WaitingForLevelLink:
        case ClientState::LevelLinked:
        case ClientState::WaitingForGhosts:
        case ClientState::LeaveIngame:
            return true;
        default:
            return false;
    }
}

void notify_client_state_transition(uintptr_t client_ptr, uint32_t new_state, uint32_t old_state) {
    if (is_valid_user_ptr(client_ptr)) {
        g_client_ptr.store(client_ptr, std::memory_order_release);
    }
    const ClientState next_st = client_state_from_u32(new_state);
    const ClientState prev_st = client_state_from_u32(old_state);
    g_last_client_state.store(static_cast<int32_t>(next_st), std::memory_order_release);
    g_client_state_gen.fetch_add(1, std::memory_order_acq_rel);
    log::write("engine: ClientState %s -> %s (raw %u->%u)",
               client_state_name(prev_st),
               client_state_name(next_st),
               old_state,
               new_state);
}

ClientState get_client_state() {
    const uintptr_t client = g_client_ptr.load(std::memory_order_acquire);
    if (is_valid_user_ptr(client)) {
        uint32_t raw = 0xFFFFFFFFu;
        if (read_val(client, offsets::kClientStateOffset, raw) && raw <= 17u) {
            return client_state_from_u32(raw);
        }
    }
    return static_cast<ClientState>(g_last_client_state.load(std::memory_order_acquire));
}

uint64_t get_client_state_generation() {
    return g_client_state_gen.load(std::memory_order_acquire);
}

TaaRebuildStep step_taa_rebuild_state(TaaRebuildPhase cur_phase, bool want_taa, bool trigger_rebuild) {
    TaaRebuildStep out{};
    if (!want_taa) {
        out.next_phase = TaaRebuildPhase::Idle;
        return out;
    }
    if (trigger_rebuild && cur_phase == TaaRebuildPhase::Idle) {
        out.next_phase = TaaRebuildPhase::ForceNoneOneFrame;
        out.write_none_now = true;
        return out;
    }
    if (cur_phase == TaaRebuildPhase::ForceNoneOneFrame) {
        out.next_phase = TaaRebuildPhase::RestoreTaa;
        out.write_taa_now = true;
        return out;
    }
    out.next_phase = TaaRebuildPhase::Idle;
    return out;
}

void request_taa_module_rebuild() {
    g_taa_rebuild_requested.store(true, std::memory_order_release);
}

void tick_taa_module_rebuild(const VrQualityConfig& quality) {
    const auto cur_phase = static_cast<TaaRebuildPhase>(g_taa_rebuild_phase.load(std::memory_order_acquire));
    const bool trigger = g_taa_rebuild_requested.exchange(false, std::memory_order_acq_rel);
    if (cur_phase == TaaRebuildPhase::Idle && !trigger) {
        return;
    }
    const bool want_taa = (quality.aa_mode == offsets::kAaModeTemporalAA);
    const TaaRebuildStep step = step_taa_rebuild_state(cur_phase, want_taa, trigger);
    g_taa_rebuild_phase.store(static_cast<int>(step.next_phase), std::memory_order_release);

    if (!g_sym.resolved || !g_fld.typeinfo_resolved) {
        return;
    }
    const uintptr_t wrs = get_world_render_settings();
    if (!wrs) {
        return;
    }
    std::lock_guard<std::mutex> vlock(g_vr_clean_mutex);
    if (step.write_none_now) {
        // 1-frame None pulse forces WorldRenderer (0x140EAF05C..0x140EAF071) to destroy any
        // stale Theater-mode Root0 TemporalAARenderModule before recreating both eyes identically.
        write_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, g_fld.aa_none);
    } else if (step.write_taa_now) {
        write_val<uint8_t>(wrs, g_fld.wrs_taa_history_sharpening, 1u);
        write_val<float>(wrs, g_fld.wrs_taa_sharpness, std::clamp(quality.taa_sharpness, 0.0f, 2.0f));
        write_val<float>(wrs, g_fld.wrs_taa_disocclusion_factor, 1.0f);
        write_val<float>(wrs, g_fld.wrs_taa_motion_sharpening, std::clamp(quality.taa_motion_sharpening, 0.0f, 2.0f));
        write_val<float>(wrs, g_fld.wrs_taa_responsiveness, std::clamp(quality.taa_responsiveness, 0.0f, 1.0f));
        write_val<float>(wrs, g_fld.wrs_taa_antiflicker_strength, std::clamp(quality.taa_antiflicker, 0.0f, 1.0f));
        write_val<uint32_t>(wrs, g_fld.wrs_post_process_aa_mode, g_fld.aa_taa);
        log::write("frostbite: completed 1-frame TAA rebuild (Root0/Root1 parity active)");
    }
}

bool get_render_view_near_far(float& out_near, float& out_far, bool& out_reversed_z) {
    out_near = 0.06f;
    out_far = 10000.0f;
    out_reversed_z = true;
    const uintptr_t rv = get_render_view_fast();
    if (!rv) {
        return false;
    }
    float near_p = 0.0f;
    float far_p = 0.0f;
    uint8_t rev_z = 1u;
    if (!read_val(rv, offsets::kRvNearPlane, near_p) || !std::isfinite(near_p) || near_p <= 0.001f) {
        return false;
    }
    read_val(rv, offsets::kRvFarPlane, far_p);
    read_val(rv, offsets::kRvReversedZ, rev_z);
    out_near = std::clamp(near_p, 0.01f, 2.0f);
    out_far = (std::isfinite(far_p) && far_p > out_near + 1.0f) ? std::min(far_p, 50000.0f) : 10000.0f;
    out_reversed_z = (rev_z != 0u);
    return true;
}

}  // namespace swbf2vr::engine
