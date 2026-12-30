#include "common/math.hpp"

#include <algorithm>
#include <cmath>

namespace swbf2vr::math {

Quat normalize(const Quat& q) {
    const float len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (len < 1e-6f) {
        return {0.0f, 0.0f, 0.0f, 1.0f};
    }
    const float inv = 1.0f / len;
    return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

Quat conjugate(const Quat& q) {
    return {-q.x, -q.y, -q.z, q.w};
}

Quat mul(const Quat& a, const Quat& b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
}

Vec3 rotate_vec3(const Quat& q, const Vec3& v) {
    const Quat nq = normalize(q);
    const Quat vq{v.x, v.y, v.z, 0.0f};
    const Quat r = mul(mul(nq, vq), conjugate(nq));
    return {r.x, r.y, r.z};
}

Mat4 mat4_mul(const Mat4& a, const Mat4& b) {
    Mat4 out{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += a.m[r * 4 + k] * b.m[k * 4 + c];
            }
            out.m[r * 4 + c] = sum;
        }
    }
    return out;
}

Mat4 mat4_transpose(const Mat4& a) {
    Mat4 out{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out.m[c * 4 + r] = a.m[r * 4 + c];
        }
    }
    return out;
}

float extract_yaw_rad(const Quat& q) {
    const Quat nq = normalize(q);
    const Vec3 forward = rotate_vec3(nq, {0.0f, 0.0f, -1.0f});
    // Forward at yaw = 0 points along (0, 0, -1).
    return std::atan2(-forward.x, -forward.z);
}

Quat quat_from_yaw_rad(float yaw_rad) {
    const float half = yaw_rad * 0.5f;
    return {0.0f, std::sin(half), 0.0f, std::cos(half)};
}

Quat quat_from_pitch_rad(float pitch_rad) {
    const float half = pitch_rad * 0.5f;
    return {std::sin(half), 0.0f, 0.0f, std::cos(half)};
}

Quat quat_from_roll_rad(float roll_rad) {
    const float half = roll_rad * 0.5f;
    return {0.0f, 0.0f, std::sin(half), std::cos(half)};
}

float wrap_angle_pi(float rad) {
    return std::remainder(rad, 6.2831853071795864769f);
}

float wrap_angle_2pi(float rad) {
    float w = std::fmod(rad, 6.2831853071795864769f);
    if (w < 0.0f) {
        w += 6.2831853071795864769f;
    }
    return w;
}

void extract_euler_yxz(const Quat& q, float& out_yaw, float& out_pitch, float& out_roll) {
    const Quat nq = normalize(q);
    const Vec3 fwd = rotate_vec3(nq, {0.0f, 0.0f, -1.0f});
    out_pitch = std::asin(std::clamp(fwd.y, -1.0f, 1.0f));
    out_yaw = (std::fabs(fwd.y) < 0.9999f) ? std::atan2(-fwd.x, -fwd.z) : 0.0f;
    const Quat q_yp = mul(quat_from_yaw_rad(out_yaw), quat_from_pitch_rad(out_pitch));
    Quat q_r = normalize(mul(conjugate(q_yp), nq));
    if (q_r.w < 0.0f) {
        q_r.x = -q_r.x;
        q_r.y = -q_r.y;
        q_r.z = -q_r.z;
        q_r.w = -q_r.w;
    }
    out_roll = 2.0f * std::atan2(q_r.z, q_r.w);
}

void compute_theater_quad_pose(const Vec3& anchor_pos,
                               float anchor_yaw_rad,
                               float distance_m,
                               float height_offset_m,
                               Vec3& out_pos,
                               Quat& out_orient) {
    const Quat yaw_q = quat_from_yaw_rad(anchor_yaw_rad);
    const Vec3 forward = rotate_vec3(yaw_q, {0.0f, 0.0f, -1.0f});
    out_pos = {
        anchor_pos.x + forward.x * distance_m,
        anchor_pos.y + height_offset_m,
        anchor_pos.z + forward.z * distance_m,
    };
    // Quad normal faces +Z locally; rotating by yaw_q keeps it facing the viewer.
    out_orient = normalize(yaw_q);
}

void compose_vr_camera_transform(const float game_transform[16],
                                 const Vec3& rel_eye_pos,
                                 const Quat& rel_eye_orient,
                                 float world_scale,
                                 float out_transform[16]) {
    const Vec3 right_g{game_transform[0], game_transform[1], game_transform[2]};
    const Vec3 up_g{game_transform[4], game_transform[5], game_transform[6]};
    const Vec3 back_g{game_transform[8], game_transform[9], game_transform[10]};
    const Vec3 pos_g{game_transform[12], game_transform[13], game_transform[14]};

    const float len_xz = std::hypot(back_g.x, back_g.z);
    const bool upright = (std::fabs(right_g.y) < 0.05f && up_g.y > 0.02f && len_xz > 0.02f);
    if (upright) {
        const Vec3 back_h{back_g.x / len_xz, 0.0f, back_g.z / len_xz};
        const Vec3 up_h{0.0f, 1.0f, 0.0f};
        const Vec3 right_h{back_h.z, 0.0f, -back_h.x};

        const float game_pitch = std::atan2(-back_g.y, len_xz);
        float rel_yaw = 0.0f;
        float rel_pitch = 0.0f;
        float rel_roll = 0.0f;
        extract_euler_yxz(rel_eye_orient, rel_yaw, rel_pitch, rel_roll);

        const float total_pitch = std::clamp(game_pitch + rel_pitch, -1.55f, 1.55f);
        const Quat q_total = normalize(
            mul(mul(quat_from_yaw_rad(rel_yaw),
                    quat_from_pitch_rad(total_pitch)),
                quat_from_roll_rad(rel_roll)));
        const Vec3 basis_e[3] = {
            rotate_vec3(q_total, {1.0f, 0.0f, 0.0f}),
            rotate_vec3(q_total, {0.0f, 1.0f, 0.0f}),
            rotate_vec3(q_total, {0.0f, 0.0f, 1.0f}),
        };

        for (int row = 0; row < 3; ++row) {
            const Vec3& b = basis_e[row];
            out_transform[row * 4 + 0] = b.x * right_h.x + b.y * up_h.x + b.z * back_h.x;
            out_transform[row * 4 + 1] = b.x * right_h.y + b.y * up_h.y + b.z * back_h.y;
            out_transform[row * 4 + 2] = b.x * right_h.z + b.y * up_h.z + b.z * back_h.z;
            out_transform[row * 4 + 3] = 0.0f;
        }

        out_transform[12] = pos_g.x + (rel_eye_pos.x * right_h.x + rel_eye_pos.y * up_h.x + rel_eye_pos.z * back_h.x) * world_scale;
        out_transform[13] = pos_g.y + (rel_eye_pos.x * right_h.y + rel_eye_pos.y * up_h.y + rel_eye_pos.z * back_h.y) * world_scale;
        out_transform[14] = pos_g.z + (rel_eye_pos.x * right_h.z + rel_eye_pos.y * up_h.z + rel_eye_pos.z * back_h.z) * world_scale;
        out_transform[15] = 0.0f;
        return;
    }

    const Quat q = normalize(rel_eye_orient);
    const Vec3 basis_e[3] = {
        rotate_vec3(q, {1.0f, 0.0f, 0.0f}),
        rotate_vec3(q, {0.0f, 1.0f, 0.0f}),
        rotate_vec3(q, {0.0f, 0.0f, 1.0f}),
    };

    for (int row = 0; row < 3; ++row) {
        const Vec3& b = basis_e[row];
        out_transform[row * 4 + 0] = b.x * right_g.x + b.y * up_g.x + b.z * back_g.x;
        out_transform[row * 4 + 1] = b.x * right_g.y + b.y * up_g.y + b.z * back_g.y;
        out_transform[row * 4 + 2] = b.x * right_g.z + b.y * up_g.z + b.z * back_g.z;
        out_transform[row * 4 + 3] = 0.0f;
    }

    out_transform[12] = pos_g.x + (rel_eye_pos.x * right_g.x + rel_eye_pos.y * up_g.x + rel_eye_pos.z * back_g.x) * world_scale;
    out_transform[13] = pos_g.y + (rel_eye_pos.x * right_g.y + rel_eye_pos.y * up_g.y + rel_eye_pos.z * back_g.y) * world_scale;
    out_transform[14] = pos_g.z + (rel_eye_pos.x * right_g.z + rel_eye_pos.y * up_g.z + rel_eye_pos.z * back_g.z) * world_scale;
    out_transform[15] = 0.0f;
}

void build_frostbite_asym_projection(float angle_left_rad,
                                     float angle_right_rad,
                                     float angle_up_rad,
                                     float angle_down_rad,
                                     float orig_m22,
                                     float orig_m32,
                                     Mat4& out_proj,
                                     Mat4& out_proj_inv) {
    const float tan_l = std::tan(angle_left_rad);
    const float tan_r = std::tan(angle_right_rad);
    const float tan_u = std::tan(angle_up_rad);
    const float tan_d = std::tan(angle_down_rad);

    const float w = tan_r - tan_l;
    const float h = tan_u - tan_d;
    const float sx = (std::fabs(w) > 1e-5f) ? (2.0f / w) : 1.0f;
    const float sy = (std::fabs(h) > 1e-5f) ? (2.0f / h) : 1.0f;
    const float ox = (std::fabs(w) > 1e-5f) ? ((tan_r + tan_l) / w) : 0.0f;
    const float oy = (std::fabs(h) > 1e-5f) ? ((tan_u + tan_d) / h) : 0.0f;

    const float m32 = (std::fabs(orig_m32) < 1e-7f) ? 0.1f : orig_m32;
    const float m22 = orig_m22;

    out_proj.m = {
        sx,   0.0f, 0.0f,  0.0f,
        0.0f, sy,   0.0f,  0.0f,
        ox,   oy,   m22,  -1.0f,
        0.0f, 0.0f, m32,   0.0f,
    };

    out_proj_inv.m = {
        1.0f / sx, 0.0f,      0.0f,  0.0f,
        0.0f,      1.0f / sy, 0.0f,  0.0f,
        0.0f,      0.0f,      0.0f,  1.0f / m32,
        ox / sx,   oy / sy,  -1.0f,  m22 / m32,
    };
}

FrostbiteProjParams compute_frostbite_proj_params(float angle_left_rad,
                                                  float angle_right_rad,
                                                  float angle_up_rad,
                                                  float angle_down_rad) {
    const float tan_l = std::tan(angle_left_rad);
    const float tan_r = std::tan(angle_right_rad);
    const float tan_u = std::tan(angle_up_rad);
    const float tan_d = std::tan(angle_down_rad);

    const float w = std::max(1e-5f, tan_r - tan_l);
    const float h = std::max(1e-5f, tan_u - tan_d);

    FrostbiteProjParams out{};
    out.fov_y_rad = 2.0f * std::atan(0.5f * h);
    out.fov_x_rad = 2.0f * std::atan(0.5f * w);
    out.aspect = w / h;
    out.off_x = 0.5f * (tan_r + tan_l) / w;
    out.off_y = 0.5f * (tan_u + tan_d) / h;
    return out;
}

Vec3 compute_gun_reticle_world_point(const Vec3& anchor_pos,
                                     const Vec3& eye_center_pos,
                                     const Vec3& aim_dir,
                                     float depth_m,
                                     float world_scale) {
    const float ws = std::clamp(world_scale, 0.25f, 4.0f);
    const float depth_xr = std::clamp(depth_m, 1.0f, 100.0f) / ws;
    const float dx = eye_center_pos.x - anchor_pos.x;
    const float dy = eye_center_pos.y - anchor_pos.y;
    const float dz = eye_center_pos.z - anchor_pos.z;
    const float along = dx * aim_dir.x + dy * aim_dir.y + dz * aim_dir.z;
    const float t = std::max(0.5f, along + depth_xr);
    return {
        anchor_pos.x + aim_dir.x * t,
        anchor_pos.y + aim_dir.y * t,
        anchor_pos.z + aim_dir.z * t,
    };
}

bool project_world_point_to_eye_uv(const Vec3& world_point,
                                   const Vec3& eye_pos,
                                   const Quat& eye_orient,
                                   float angle_left_rad,
                                   float angle_right_rad,
                                   float angle_up_rad,
                                   float angle_down_rad,
                                   float& out_u,
                                   float& out_v) {
    const Vec3 v_world{
        world_point.x - eye_pos.x,
        world_point.y - eye_pos.y,
        world_point.z - eye_pos.z,
    };
    const Vec3 v_eye = rotate_vec3(conjugate(eye_orient), v_world);
    if (v_eye.z >= -0.05f) {
        return false;
    }

    const float inv_z = 1.0f / (-v_eye.z);
    const float tx = v_eye.x * inv_z;
    const float ty = v_eye.y * inv_z;

    const float tl = std::tan(angle_left_rad);
    const float tr = std::tan(angle_right_rad);
    const float tu = std::tan(angle_up_rad);
    const float td = std::tan(angle_down_rad);
    const float w = tr - tl;
    const float h = tu - td;
    if (w < 1e-5f || h < 1e-5f) {
        return false;
    }

    out_u = (tx - tl) / w;
    out_v = (tu - ty) / h;
    return (out_u >= -0.05f && out_u <= 1.05f && out_v >= -0.05f && out_v <= 1.05f);
}

bool compute_projective_frustum_corner_rays(const float corners_8x4[32],
                                            Vec3& out_bl,
                                            Vec3& out_br,
                                            Vec3& out_tr,
                                            Vec3& out_tl,
                                            float* out_len_ratio) {
    if (!corners_8x4) {
        return false;
    }

    auto diff_corner = [&](int near_idx, int far_idx) -> Vec3 {
        const float* cn = corners_8x4 + near_idx * 4;
        const float* cf = corners_8x4 + far_idx * 4;
        return {cn[0] - cf[0], cn[1] - cf[1], cn[2] - cf[2]};
    };

    const Vec3 d_bl = diff_corner(0, 1);
    const Vec3 d_tl = diff_corner(2, 3);
    const Vec3 d_br = diff_corner(4, 5);
    const Vec3 d_tr = diff_corner(6, 7);

    auto vec_len = [](const Vec3& v) -> float {
        return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    };

    const float len_bl = vec_len(d_bl);
    const float len_br = vec_len(d_br);
    const float len_tr = vec_len(d_tr);
    const float len_tl = vec_len(d_tl);

    if (!std::isfinite(len_bl) || !std::isfinite(len_br) ||
        !std::isfinite(len_tr) || !std::isfinite(len_tl) ||
        len_bl <= 1e-4f || len_br <= 1e-4f || len_tr <= 1e-4f || len_tl <= 1e-4f) {
        return false;
    }

    const float max_len = std::max(std::max(len_bl, len_br), std::max(len_tr, len_tl));
    const float min_len = std::min(std::min(len_bl, len_br), std::min(len_tr, len_tl));
    const float inv = 1.0f / max_len;

    out_bl = {d_bl.x * inv, d_bl.y * inv, d_bl.z * inv};
    out_br = {d_br.x * inv, d_br.y * inv, d_br.z * inv};
    out_tr = {d_tr.x * inv, d_tr.y * inv, d_tr.z * inv};
    out_tl = {d_tl.x * inv, d_tl.y * inv, d_tl.z * inv};

    if (out_len_ratio) {
        *out_len_ratio = max_len / min_len;
    }
    return true;
}

bool compute_two_handed_aim_quat(const Vec3& primary_pos,
                                 const Quat& primary_orient,
                                 const Vec3& support_pos,
                                 Quat& out_orient,
                                 float min_dist_m,
                                 float max_dist_m) {
    const Vec3 diff{
        support_pos.x - primary_pos.x,
        support_pos.y - primary_pos.y,
        support_pos.z - primary_pos.z,
    };
    const float dist = std::sqrt(diff.x * diff.x + diff.y * diff.y + diff.z * diff.z);
    if (!std::isfinite(dist) || dist < min_dist_m || dist > max_dist_m || dist < 1e-4f) {
        return false;
    }
    const Vec3 dir{diff.x / dist, diff.y / dist, diff.z / dist};
    const Quat n_pri = normalize(primary_orient);
    const Vec3 pri_fwd = rotate_vec3(n_pri, {0.0f, 0.0f, -1.0f});
    const float alignment = dir.x * pri_fwd.x + dir.y * pri_fwd.y + dir.z * pri_fwd.z;
    if (alignment < 0.20f) {
        return false;
    }

    float pri_yaw = 0.0f;
    float pri_pitch = 0.0f;
    float pri_roll = 0.0f;
    extract_euler_yxz(n_pri, pri_yaw, pri_pitch, pri_roll);

    const float aim_pitch = std::asin(std::clamp(dir.y, -1.0f, 1.0f));
    const float aim_yaw = (std::fabs(dir.y) < 0.9999f) ? std::atan2(-dir.x, -dir.z) : pri_yaw;
    out_orient = normalize(
        mul(mul(quat_from_yaw_rad(aim_yaw), quat_from_pitch_rad(aim_pitch)),
            quat_from_roll_rad(pri_roll)));
    return true;
}

void PoseSmoother::update(Vec3& pos, Quat& orient, float dt_s, int level) {
    if (level <= 0 || !(dt_s > 0.0f) || dt_s > 0.1f) {
        primed_ = false;
    }
    const Vec3 d{pos.x - pos_.x, pos.y - pos_.y, pos.z - pos_.z};
    const float dist = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    if (!primed_ || dist > 0.5f) {
        primed_ = level > 0;
        pos_ = pos;
        orient_ = orient;
        speed_ = 0.0f;
        turn_rate_ = 0.0f;
        return;
    }
    constexpr float kTwoPi = 6.283185307f;
    auto alpha = [dt_s](float cutoff_hz) { return 1.0f / (1.0f + 1.0f / (kTwoPi * cutoff_hz * dt_s)); };
    struct Tune { float min_hz, per_mps, per_radps; };
    constexpr Tune kTune[3] = {{5.0f, 60.0f, 16.0f}, {2.5f, 30.0f, 8.0f}, {1.2f, 15.0f, 4.0f}};
    const Tune& tune = kTune[std::clamp(level, 1, 3) - 1];

    Quat q = orient;
    float dot = q.x * orient_.x + q.y * orient_.y + q.z * orient_.z + q.w * orient_.w;
    if (dot < 0.0f) {
        q = {-q.x, -q.y, -q.z, -q.w};
        dot = -dot;
    }
    const float angle = 2.0f * std::acos(std::clamp(dot, 0.0f, 1.0f));
    const float as = alpha(8.0f);
    speed_ += as * (dist / dt_s - speed_);
    turn_rate_ += as * (angle / dt_s - turn_rate_);
    const float ap = alpha(tune.min_hz + tune.per_mps * speed_);
    const float ar = alpha(tune.min_hz + tune.per_radps * turn_rate_);
    pos_ = {pos_.x + ap * d.x, pos_.y + ap * d.y, pos_.z + ap * d.z};
    orient_ = normalize({orient_.x + ar * (q.x - orient_.x), orient_.y + ar * (q.y - orient_.y),
                         orient_.z + ar * (q.z - orient_.z), orient_.w + ar * (q.w - orient_.w)});
    pos = pos_;
    orient = orient_;
}

Vec3 clamp_locked_hand_offset(const Vec3& hand_from_head_raw, float hand_y_bias, float world_scale) {
    const float ws = std::clamp(world_scale, 0.25f, 4.0f);
    // Keep normal hip/chest/ADS hand positions 1:1 while capping extreme forward/upward/sideways
    // reach so Frostbite's 141-bone 1P soldier rig (torso/collar behind kGripPivot at z=-0.32m)
    // stays behind the 4cm near clip plane even when fully stretching out the arm while firing.
    Vec3 hand_h{
        std::clamp(hand_from_head_raw.x * ws, -0.40f * ws, 0.40f * ws),
        std::clamp(hand_from_head_raw.y * ws, -0.45f * ws, 0.12f * ws) + hand_y_bias * ws,
        std::clamp(hand_from_head_raw.z * ws, -0.40f * ws, 0.25f * ws),
    };

    // Head/chin clearance cylinder: radius 0.22m around eye center down to y = -0.22m (chin/neck).
    constexpr float kHeadClearRadius = 0.22f;
    constexpr float kChinClearY = -0.22f;
    if (hand_h.y > kChinClearY * ws) {
        const float min_r = kHeadClearRadius * ws;
        const float r_xz = std::hypot(hand_h.x, hand_h.z);
        if (r_xz < min_r) {
            if (r_xz > 1e-4f) {
                const float s = min_r / r_xz;
                hand_h.x *= s;
                hand_h.z *= s;
            } else {
                hand_h.z = -min_r;
            }
        }
    }
    return hand_h;
}

bool compute_first_person_weapon_mesh_delta(const float base_transform[16],
                                            const FirstPersonWeaponDelta& delta,
                                            float world_scale,
                                            float out_world_delta[16],
                                            float* out_inv_world_delta) {
    auto write_identity = [](float m[16]) {
        for (int i = 0; i < 16; ++i) {
            m[i] = 0.0f;
        }
        m[0] = m[5] = m[10] = m[15] = 1.0f;
    };
    if (out_world_delta) {
        write_identity(out_world_delta);
    }
    if (out_inv_world_delta) {
        write_identity(out_inv_world_delta);
    }
    if (!base_transform || !out_world_delta) {
        return false;
    }

    const bool has_local_offset =
        std::fabs(delta.base_y_offset) > 1e-5f ||
        std::fabs(delta.base_z_offset) > 1e-5f ||
        std::fabs(delta.grip_offset.x) > 1e-5f ||
        std::fabs(delta.grip_offset.y) > 1e-5f ||
        std::fabs(delta.grip_offset.z) > 1e-5f;
    if (!delta.cancel_head_translation && !delta.apply_hand_6dof && !has_local_offset) {
        return false;
    }

    auto dot3 = [](const Vec3& a, const Vec3& b) -> float {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    };

    const Vec3 right_g{base_transform[0], base_transform[1], base_transform[2]};
    const Vec3 up_g{base_transform[4], base_transform[5], base_transform[6]};
    const Vec3 back_g{base_transform[8], base_transform[9], base_transform[10]};
    const Vec3 pos_g{base_transform[12], base_transform[13], base_transform[14]};

    const float ws = std::clamp(world_scale, 0.25f, 4.0f);
    const Quat inv_aim_yaw = quat_from_yaw_rad(-delta.aim_yaw_rad);

    const float len_xz = std::hypot(back_g.x, back_g.z);
    const bool upright = (std::fabs(right_g.y) < 0.05f && up_g.y > 0.02f && len_xz > 0.02f);
    Vec3 right_h{1.0f, 0.0f, 0.0f};
    Vec3 up_h{0.0f, 1.0f, 0.0f};
    Vec3 back_h{0.0f, 0.0f, 1.0f};
    if (upright) {
        back_h = {back_g.x / len_xz, 0.0f, back_g.z / len_xz};
        right_h = {back_h.z, 0.0f, -back_h.x};
    }

    auto horiz_to_base_local = [&](const Vec3& v_h) -> Vec3 {
        if (!upright) {
            return v_h;
        }
        const Vec3 v_world{
            v_h.x * right_h.x + v_h.y * up_h.x + v_h.z * back_h.x,
            v_h.x * right_h.y + v_h.y * up_h.y + v_h.z * back_h.y,
            v_h.x * right_h.z + v_h.y * up_h.z + v_h.z * back_h.z,
        };
        return {dot3(v_world, right_g), dot3(v_world, up_g), dot3(v_world, back_g)};
    };

    // Approximate grip pivot of Frostbite's native 1P blaster in T_base local space (origin = soldier eye).
    constexpr Vec3 kGripPivot{0.15f, -0.18f, -0.32f};

    // Live head center offset relative to T_base origin in horizontal aim-yaw frame.
    Vec3 head_h{0.0f, 0.0f, 0.0f};
    if (delta.cancel_head_translation) {
        const Vec3 hh = rotate_vec3(inv_aim_yaw, delta.head_offset_world);
        head_h = {hh.x * ws, hh.y * ws, hh.z * ws};
    }

    Quat local_rot{0.0f, 0.0f, 0.0f, 1.0f};
    Vec3 target_grip_local{};
    Vec3 off_weapon{0.0f, 0.0f, 0.0f};

    const bool locked = delta.apply_hand_6dof && delta.lock_grip_to_hand;
    if (locked) {
        // Place the blaster grip directly at the player's physical 6DOF hand in world space
        // (for both right-handed and left-handed users) with body-safe reach clamping and
        // head/chin clearance protection so full arm extension never pulls the 1P torso into view.
        const Vec3 hand_from_head_raw = rotate_vec3(inv_aim_yaw, delta.hand_offset_from_head);
        const float hand_y_bias = delta.base_y_offset * 0.5f;  // Aligns OpenXR aim/pose palm to grip & lowers from chin
        const Vec3 hand_h = clamp_locked_hand_offset(hand_from_head_raw, hand_y_bias, ws);

        const Vec3 total_h{head_h.x + hand_h.x, head_h.y + hand_h.y, head_h.z + hand_h.z};
        target_grip_local = horiz_to_base_local(total_h);

        // Exact orientation delta from T_base (aim_yaw, aim_pitch) to live 6DOF hand_orient (yaw, pitch, roll).
        const Quat q_aim = mul(quat_from_yaw_rad(delta.aim_yaw_rad), quat_from_pitch_rad(delta.aim_pitch_rad));
        const Quat inv_aim = conjugate(q_aim);
        float hy = 0.0f, hp = 0.0f, hr = 0.0f;
        extract_euler_yxz(delta.hand_orient, hy, hp, hr);
        const float dy = std::clamp(wrap_angle_pi(hy - delta.aim_yaw_rad), -0.50f, 0.50f);
        const float dp = std::clamp(hp - delta.aim_pitch_rad, -0.50f, 0.50f);
        const float clamped_roll = std::clamp(hr, -0.75f, 0.75f);
        const Quat q_live_hand = mul(mul(quat_from_yaw_rad(delta.aim_yaw_rad + dy),
                                         quat_from_pitch_rad(delta.aim_pitch_rad + dp)),
                                     quat_from_roll_rad(clamped_roll));
        local_rot = normalize(mul(inv_aim, q_live_hand));

        // Weapon-local user grip offsets (Grip Left/Right, Down/Up, Back/Fwd) + forward buttstock clearance.
        off_weapon = {
            delta.grip_offset.x * ws,
            delta.grip_offset.y * ws,
            (-delta.grip_offset.z + delta.base_z_offset) * ws,
        };
    } else if (delta.apply_hand_6dof) {
        // Unlocked fallback (horizontal reach delta + grip-pivoted roll).
        const Vec3 rest_offset{delta.left_handed ? -0.16f : 0.16f, -0.24f, -0.32f};
        const Vec3 hand_rel_h = rotate_vec3(inv_aim_yaw, delta.hand_offset_from_head);
        Vec3 d_h = head_h;
        d_h.x += std::clamp((hand_rel_h.x - rest_offset.x) * ws, -0.35f, 0.35f);
        d_h.y += std::clamp((hand_rel_h.y - rest_offset.y) * ws, -0.25f, 0.30f);
        d_h.z += std::clamp((hand_rel_h.z - rest_offset.z) * ws, -0.30f, 0.30f);
        const Vec3 d_local = horiz_to_base_local(d_h);
        target_grip_local = {
            kGripPivot.x + d_local.x,
            kGripPivot.y + d_local.y + delta.base_y_offset * ws,
            kGripPivot.z + d_local.z + delta.base_z_offset * ws,
        };
        const float roll = std::clamp(delta.hand_roll_rad, -1.35f, 1.35f);
        local_rot = quat_from_roll_rad(roll);
        off_weapon = {
            delta.grip_offset.x * ws,
            delta.grip_offset.y * ws,
            -delta.grip_offset.z * ws,
        };
    } else {
        // Head-Aim: attach to live head center, lowered from chin height to chest height by base_y_offset.
        const Vec3 head_local = horiz_to_base_local(head_h);
        target_grip_local = {
            kGripPivot.x + head_local.x + delta.grip_offset.x * ws,
            kGripPivot.y + head_local.y + (delta.base_y_offset + delta.grip_offset.y) * ws,
            kGripPivot.z + head_local.z + (delta.base_z_offset - delta.grip_offset.z) * ws,
        };
    }

    // Forward local matrix T_local (row-vector): v' = rotate(local_rot, v - kGripPivot + off_weapon) + target_grip_local
    const Vec3 fx = rotate_vec3(local_rot, {1.0f, 0.0f, 0.0f});
    const Vec3 fy = rotate_vec3(local_rot, {0.0f, 1.0f, 0.0f});
    const Vec3 fz = rotate_vec3(local_rot, {0.0f, 0.0f, 1.0f});
    const Vec3 pre_shift{
        off_weapon.x - kGripPivot.x,
        off_weapon.y - kGripPivot.y,
        off_weapon.z - kGripPivot.z,
    };
    const Vec3 rot_pre = rotate_vec3(local_rot, pre_shift);
    const Vec3 f_trans{
        rot_pre.x + target_grip_local.x,
        rot_pre.y + target_grip_local.y,
        rot_pre.z + target_grip_local.z,
    };
    // Perform the T_base^-1 * T_local * T_base conjugation in double precision so large Frostbite
    // world coordinates (hundreds to thousands of meters) avoid float32 cancellation jitter.
    auto mat4d_mul = [](const double a[16], const double b[16], double out[16]) {
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k) {
                    sum += a[r * 4 + k] * b[k * 4 + c];
                }
                out[r * 4 + c] = sum;
            }
        }
    };

    const double m_base_d[16] = {
        right_g.x, right_g.y, right_g.z, 0.0,
        up_g.x,    up_g.y,    up_g.z,    0.0,
        back_g.x,  back_g.y,  back_g.z,  0.0,
        pos_g.x,   pos_g.y,   pos_g.z,   1.0,
    };
    const double d_pr = static_cast<double>(pos_g.x) * right_g.x + static_cast<double>(pos_g.y) * right_g.y + static_cast<double>(pos_g.z) * right_g.z;
    const double d_pu = static_cast<double>(pos_g.x) * up_g.x    + static_cast<double>(pos_g.y) * up_g.y    + static_cast<double>(pos_g.z) * up_g.z;
    const double d_pb = static_cast<double>(pos_g.x) * back_g.x  + static_cast<double>(pos_g.y) * back_g.y  + static_cast<double>(pos_g.z) * back_g.z;
    const double m_base_inv_d[16] = {
        right_g.x, up_g.x, back_g.x, 0.0,
        right_g.y, up_g.y, back_g.y, 0.0,
        right_g.z, up_g.z, back_g.z, 0.0,
        -d_pr,     -d_pu,  -d_pb,    1.0,
    };
    const double t_local_d[16] = {
        fx.x, fx.y, fx.z, 0.0,
        fy.x, fy.y, fy.z, 0.0,
        fz.x, fz.y, fz.z, 0.0,
        f_trans.x, f_trans.y, f_trans.z, 1.0,
    };

    double tmp_d[16]{}, m_world_d[16]{};
    mat4d_mul(m_base_inv_d, t_local_d, tmp_d);
    mat4d_mul(tmp_d, m_base_d, m_world_d);
    for (int i = 0; i < 16; ++i) {
        out_world_delta[i] = static_cast<float>(m_world_d[i]);
    }
    out_world_delta[3] = 0.0f;
    out_world_delta[7] = 0.0f;
    out_world_delta[11] = 0.0f;
    out_world_delta[15] = 1.0f;

    if (out_inv_world_delta) {
        // Exact inverse: v = rotate(conjugate(local_rot), v' - target_grip_local) + kGripPivot - off_weapon
        const Quat inv_rot = conjugate(local_rot);
        const Vec3 ix = rotate_vec3(inv_rot, {1.0f, 0.0f, 0.0f});
        const Vec3 iy = rotate_vec3(inv_rot, {0.0f, 1.0f, 0.0f});
        const Vec3 iz = rotate_vec3(inv_rot, {0.0f, 0.0f, 1.0f});
        const Vec3 neg_rot_target = rotate_vec3(inv_rot, target_grip_local);
        const double t_local_inv_d[16] = {
            ix.x, ix.y, ix.z, 0.0,
            iy.x, iy.y, iy.z, 0.0,
            iz.x, iz.y, iz.z, 0.0,
            static_cast<double>(kGripPivot.x) - off_weapon.x - neg_rot_target.x,
            static_cast<double>(kGripPivot.y) - off_weapon.y - neg_rot_target.y,
            static_cast<double>(kGripPivot.z) - off_weapon.z - neg_rot_target.z,
            1.0,
        };
        double tmp_inv_d[16]{}, m_world_inv_d[16]{};
        mat4d_mul(m_base_inv_d, t_local_inv_d, tmp_inv_d);
        mat4d_mul(tmp_inv_d, m_base_d, m_world_inv_d);
        for (int i = 0; i < 16; ++i) {
            out_inv_world_delta[i] = static_cast<float>(m_world_inv_d[i]);
        }
        out_inv_world_delta[3] = 0.0f;
        out_inv_world_delta[7] = 0.0f;
        out_inv_world_delta[11] = 0.0f;
        out_inv_world_delta[15] = 1.0f;
    }

    return true;
}

void transform_frostbite_linear_transform(const float src_tf[16],
                                          const float world_delta[16],
                                          float dst_tf[16]) {
    if (!src_tf || !world_delta || !dst_tf) {
        return;
    }
    const float rx = world_delta[0], ry = world_delta[1], rz = world_delta[2];
    const float ux = world_delta[4], uy = world_delta[5], uz = world_delta[6];
    const float fx = world_delta[8], fy = world_delta[9], fz = world_delta[10];
    const float tx = world_delta[12], ty = world_delta[13], tz = world_delta[14];

    float out[16]{};
    // Rows 0..2 are basis vectors (w = 0)
    for (int row = 0; row < 3; ++row) {
        const float x = src_tf[row * 4 + 0];
        const float y = src_tf[row * 4 + 1];
        const float z = src_tf[row * 4 + 2];
        out[row * 4 + 0] = x * rx + y * ux + z * fx;
        out[row * 4 + 1] = x * ry + y * uy + z * fy;
        out[row * 4 + 2] = x * rz + y * uz + z * fz;
        out[row * 4 + 3] = src_tf[row * 4 + 3];
    }
    // Row 3 is world translation (w = 1)
    {
        const float x = src_tf[12];
        const float y = src_tf[13];
        const float z = src_tf[14];
        out[12] = x * rx + y * ux + z * fx + tx;
        out[13] = x * ry + y * uy + z * fy + ty;
        out[14] = x * rz + y * uz + z * fz + tz;
        out[15] = src_tf[15];
    }
    for (int i = 0; i < 16; ++i) {
        dst_tf[i] = out[i];
    }
}

void transform_frostbite_point3(const float src_pt[3],
                                const float world_delta[16],
                                float dst_pt[3]) {
    if (!src_pt || !world_delta || !dst_pt) {
        return;
    }
    const float x = src_pt[0];
    const float y = src_pt[1];
    const float z = src_pt[2];
    dst_pt[0] = x * world_delta[0] + y * world_delta[4] + z * world_delta[8] + world_delta[12];
    dst_pt[1] = x * world_delta[1] + y * world_delta[5] + z * world_delta[9] + world_delta[13];
    dst_pt[2] = x * world_delta[2] + y * world_delta[6] + z * world_delta[10] + world_delta[14];
}

void transform_frostbite_bone_3x4(const float src_bone[12],
                                  const float world_delta[16],
                                  bool add_translation,
                                  float dst_bone[12]) {
    if (!src_bone || !world_delta || !dst_bone) {
        return;
    }
    const float rx = world_delta[0], ry = world_delta[1], rz = world_delta[2];
    const float ux = world_delta[4], uy = world_delta[5], uz = world_delta[6];
    const float fx = world_delta[8], fy = world_delta[9], fz = world_delta[10];
    const float tx = add_translation ? world_delta[12] : 0.0f;
    const float ty = add_translation ? world_delta[13] : 0.0f;
    const float tz = add_translation ? world_delta[14] : 0.0f;

    // Each bone is 3 rows of float4; column k = (src[k], src[4+k], src[8+k]).
    // Verified against Frostbite skinning upload at 0x140F599FA..0x140F59B98:
    //   new_col_k = col_k.x * right + col_k.y * up + col_k.z * forward (+ trans for k == 3).
    float out[12]{};
    for (int col = 0; col < 4; ++col) {
        const float cx = src_bone[0 + col];
        const float cy = src_bone[4 + col];
        const float cz = src_bone[8 + col];
        const float add_x = (col == 3) ? tx : 0.0f;
        const float add_y = (col == 3) ? ty : 0.0f;
        const float add_z = (col == 3) ? tz : 0.0f;
        out[0 + col] = cx * rx + cy * ux + cz * fx + add_x;
        out[4 + col] = cx * ry + cy * uy + cz * fy + add_y;
        out[8 + col] = cx * rz + cy * uz + cz * fz + add_z;
    }
    for (int i = 0; i < 12; ++i) {
        dst_bone[i] = out[i];
    }
}

void compute_first_person_weapon_view_transform(const float base_transform[16],
                                                const float eye_transform[16],
                                                const FirstPersonWeaponDelta& delta,
                                                float world_scale,
                                                float out_fp_transform[16]) {
    if (!eye_transform || !out_fp_transform) {
        return;
    }
    float world_delta[16]{};
    float inv_world_delta[16]{};
    if (!compute_first_person_weapon_mesh_delta(base_transform, delta, world_scale,
                                                world_delta, inv_world_delta)) {
        for (int i = 0; i < 16; ++i) {
            out_fp_transform[i] = eye_transform[i];
        }
        out_fp_transform[3] = 0.0f;
        out_fp_transform[7] = 0.0f;
        out_fp_transform[11] = 0.0f;
        out_fp_transform[15] = 0.0f;
        return;
    }

    Mat4 m_eye{};
    m_eye.m = {
        eye_transform[0],  eye_transform[1],  eye_transform[2],  0.0f,
        eye_transform[4],  eye_transform[5],  eye_transform[6],  0.0f,
        eye_transform[8],  eye_transform[9],  eye_transform[10], 0.0f,
        eye_transform[12], eye_transform[13], eye_transform[14], 1.0f,
    };
    Mat4 m_inv{};
    for (int i = 0; i < 16; ++i) {
        m_inv.m[i] = inv_world_delta[i];
    }

    // T_fp = T_eye * M_world_delta^-1 (inverse camera shift matching forward 1P mesh transform).
    const Mat4 t_fp = mat4_mul(m_eye, m_inv);
    for (int i = 0; i < 16; ++i) {
        out_fp_transform[i] = t_fp.m[i];
    }
    out_fp_transform[3] = 0.0f;
    out_fp_transform[7] = 0.0f;
    out_fp_transform[11] = 0.0f;
    out_fp_transform[15] = 0.0f;
}

void VrCameraComfortStabilizer::reset() {
    primed_ = false;
    respawn_pending_ = false;
    active_ = false;
    blending_out_ = false;
    post_respawn_grace_s_ = 0.0f;
    recent_infantry_s_ = 0.0f;
    unmatched_s_ = 0.0f;
    unmatched_min_y_ = 0.0f;
    unmatched_max_y_ = 0.0f;
    unmatched_yaw_span_ = 0.0f;
    unmatched_horiz_dist_ = 0.0f;
    matched_recovery_s_ = 0.0f;
    active_elapsed_s_ = 0.0f;
    vignette_ = 0.0f;
    prev_raw_pos_ = {};
    prev_raw_yaw_ = 0.0f;
    prev_raw_pitch_ = 0.0f;
    prev_vy_ = 0.0f;
    stable_pos_ = {};
    stable_yaw_ = 0.0f;
    stable_pitch_ = 0.0f;
}

void VrCameraComfortStabilizer::notify_respawn() {
    respawn_pending_ = true;
    post_respawn_grace_s_ = 1.2f;
}

CameraComfortOutput VrCameraComfortStabilizer::update(const float raw_tf[16],
                                                      float dt_s,
                                                      bool infantry_aim_live,
                                                      bool aim_matched,
                                                      float out_tf[16]) {
    CameraComfortOutput res{};
    if (!raw_tf || !out_tf) {
        return res;
    }

    auto copy_raw = [&]() {
        for (int i = 0; i < 16; ++i) {
            out_tf[i] = raw_tf[i];
        }
    };

    const Vec3 right_g{raw_tf[0], raw_tf[1], raw_tf[2]};
    const Vec3 up_g{raw_tf[4], raw_tf[5], raw_tf[6]};
    const Vec3 back_g{raw_tf[8], raw_tf[9], raw_tf[10]};
    const Vec3 pos_g{raw_tf[12], raw_tf[13], raw_tf[14]};

    const float len_xz = std::hypot(back_g.x, back_g.z);
    const float raw_yaw = (len_xz > 0.15f) ? std::atan2(back_g.x, back_g.z) : prev_raw_yaw_;
    const float raw_pitch = std::atan2(-back_g.y, len_xz);
    const float roll_mag = std::fabs(right_g.y);

    if (!primed_ || respawn_pending_) {
        copy_raw();
        prev_raw_pos_ = pos_g;
        prev_raw_yaw_ = raw_yaw;
        prev_raw_pitch_ = raw_pitch;
        prev_vy_ = 0.0f;
        stable_pos_ = pos_g;
        stable_yaw_ = raw_yaw;
        stable_pitch_ = raw_pitch;
        active_ = false;
        blending_out_ = false;
        unmatched_s_ = 0.0f;
        unmatched_min_y_ = pos_g.y;
        unmatched_max_y_ = pos_g.y;
        unmatched_yaw_span_ = 0.0f;
        unmatched_horiz_dist_ = 0.0f;
        matched_recovery_s_ = 0.0f;
        active_elapsed_s_ = 0.0f;
        vignette_ = 0.0f;
        recent_infantry_s_ = infantry_aim_live ? 3.5f : 0.0f;
        respawn_pending_ = false;
        primed_ = true;
        return res;
    }

    const float dt = std::clamp(std::isfinite(dt_s) ? dt_s : 0.0111f, 0.001f, 0.10f);
    if (post_respawn_grace_s_ > 0.0f) {
        post_respawn_grace_s_ = std::max(0.0f, post_respawn_grace_s_ - dt);
    }
    const float dx = pos_g.x - prev_raw_pos_.x;
    const float dy = pos_g.y - prev_raw_pos_.y;
    const float dz = pos_g.z - prev_raw_pos_.z;
    const float jump_dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    const bool hard_cut = (jump_dist > 2.5f);
    res.hard_cut = hard_cut;

    const float vy = hard_cut ? 0.0f : (dy / dt);
    const float ay = hard_cut ? 0.0f : ((vy - prev_vy_) / dt);
    const float pitch_rate = hard_cut ? 0.0f : (std::fabs(raw_pitch - prev_raw_pitch_) / dt);
    const float dyaw_abs = hard_cut ? 0.0f : std::fabs(wrap_angle_pi(raw_yaw - prev_raw_yaw_));
    const float horiz_step = hard_cut ? 0.0f : std::hypot(dx, dz);

    // IMPORTANT: Never use up_g.y < 0.95 to detect roll! When looking up or down by >18 deg with
    // zero roll, up_g.y == cos(pitch) drops below 0.95 (e.g. 0.50 at 60 deg). True camera roll is
    // strictly |right_g.y| (sin(roll)) or an inverted/upside-down camera (up_g.y < -0.05).
    const bool is_tilted = (roll_mag > 0.12f || up_g.y < -0.05f);
    const bool is_violent_motion = (!hard_cut && (std::fabs(vy) > 1.8f || std::fabs(ay) > 16.0f || pitch_rate > 2.2f));

    // Gate on recent on-foot infantry gameplay so Starfighter/vehicle 6DOF roll/pitch is never touched.
    const float horiz_speed = (dt > 1e-4f) ? (horiz_step / dt) : 0.0f;
    if (infantry_aim_live && aim_matched && !is_tilted) {
        recent_infantry_s_ = 3.5f;
    } else if (infantry_aim_live && !active_ && recent_infantry_s_ > 0.0f) {
        // Keep recent-infantry gate alive while on foot (incl. 3P or brief aim decoupling).
        recent_infantry_s_ = std::max(recent_infantry_s_, 2.0f);
    } else if (active_ && infantry_aim_live) {
        recent_infantry_s_ = std::max(recent_infantry_s_, 3.5f);
    } else if (!infantry_aim_live && !hard_cut && horiz_speed > 4.0f && !is_tilted) {
        // Smooth vehicle/speeder/starfighter cruise: release infantry gate immediately.
        recent_infantry_s_ = 0.0f;
    } else {
        const float decay_mul = infantry_aim_live ? 1.0f : 4.0f;
        recent_infantry_s_ = std::max(0.0f, recent_infantry_s_ - dt * decay_mul);
    }

    if (recent_infantry_s_ <= 0.0f) {
        active_ = false;
        blending_out_ = false;
        unmatched_s_ = 0.0f;
        unmatched_min_y_ = pos_g.y;
        unmatched_max_y_ = pos_g.y;
        unmatched_yaw_span_ = 0.0f;
        unmatched_horiz_dist_ = 0.0f;
        matched_recovery_s_ = 0.0f;
        active_elapsed_s_ = 0.0f;
        vignette_ = std::max(0.0f, vignette_ - 4.0f * dt);
        prev_raw_pos_ = pos_g;
        prev_raw_yaw_ = raw_yaw;
        prev_raw_pitch_ = raw_pitch;
        prev_vy_ = vy;
        stable_pos_ = pos_g;
        stable_yaw_ = raw_yaw;
        stable_pitch_ = raw_pitch;
        copy_raw();
        res.active = false;
        res.vignette_strength = vignette_;
        return res;
    }

    if (!aim_matched) {
        if (unmatched_s_ == 0.0f || hard_cut) {
            unmatched_min_y_ = pos_g.y;
            unmatched_max_y_ = pos_g.y;
            unmatched_yaw_span_ = 0.0f;
            unmatched_horiz_dist_ = 0.0f;
        } else {
            unmatched_min_y_ = std::min(unmatched_min_y_, pos_g.y);
            unmatched_max_y_ = std::max(unmatched_max_y_, pos_g.y);
            unmatched_yaw_span_ += dyaw_abs;
            unmatched_horiz_dist_ += horiz_step;
        }
        unmatched_s_ += dt;
        matched_recovery_s_ = 0.0f;
    } else if (!is_tilted) {
        unmatched_s_ = 0.0f;
        unmatched_min_y_ = pos_g.y;
        unmatched_max_y_ = pos_g.y;
        unmatched_yaw_span_ = 0.0f;
        unmatched_horiz_dist_ = 0.0f;
        matched_recovery_s_ += dt;
    } else {
        matched_recovery_s_ = 0.0f;
    }

    if (!active_) {
        // NEVER trigger death/ragdoll stabilization while aim_matched == true (player is alive and
        // actively aiming their soldier; freezing camera position while alive causes the player's
        // own 1P lower-body mesh to walk out in front of the camera).
        // Also suppress non-tilted triggers during Frostbite's ~1s post-respawn zoom-in camera settle.
        const bool grace_clear = (post_respawn_grace_s_ <= 0.0f);
        const bool trigger_tilt = !aim_matched && is_tilted;
        const bool trigger_drop = grace_clear && !aim_matched && unmatched_s_ >= 0.055f && is_violent_motion;
        const bool trigger_fall_span = grace_clear && !aim_matched && unmatched_s_ >= 0.055f && unmatched_s_ <= 1.2f &&
                                       ((unmatched_max_y_ - unmatched_min_y_) > 0.45f);
        // Also catch Frostbite's pure horizontal 180-deg semicircle death orbit around the body
        // even when there is no initial vertical drop or camera roll. Require BOTH sustained yaw
        // sweep AND horizontal translation while decoupled from the soldier aimer (>~8 deg) so
        // fast standing/sprinting/hand-aim turns never false-trigger and freeze the camera behind the body.
        const bool trigger_orbit = grace_clear && !aim_matched && unmatched_s_ >= 0.25f &&
                                   unmatched_yaw_span_ > 0.38f && unmatched_horiz_dist_ > 0.70f;
        if (trigger_tilt || trigger_drop || trigger_fall_span || trigger_orbit) {
            res.trigger_reason = trigger_tilt ? "tilt"
                               : trigger_drop ? "drop"
                               : trigger_fall_span ? "fall"
                               : "orbit";
            active_ = true;
            blending_out_ = false;
            active_elapsed_s_ = 0.0f;
            if (hard_cut) {
                stable_pos_ = pos_g;
                stable_yaw_ = raw_yaw;
                stable_pitch_ = 0.0f;
            } else {
                // Anchor rock-solid at the calm pre-impact standing eye pose (clamped pitch, 0 roll).
                stable_pitch_ = std::clamp(stable_pitch_, -0.85f, 0.85f);
            }
        }
    }

    if (!active_) {
        prev_raw_pos_ = pos_g;
        prev_raw_yaw_ = raw_yaw;
        prev_raw_pitch_ = raw_pitch;
        prev_vy_ = vy;
        stable_pos_ = pos_g;
        stable_yaw_ = raw_yaw;
        stable_pitch_ = raw_pitch;
        vignette_ = std::max(0.0f, vignette_ - 4.0f * dt);
        copy_raw();
        res.active = false;
        res.vignette_strength = vignette_;
        return res;
    }

    // Instant clean disengage when a >2.5m teleport cut lands directly on a live, upright soldier (respawn).
    if (hard_cut && aim_matched && !is_tilted) {
        active_ = false;
        blending_out_ = false;
        active_elapsed_s_ = 0.0f;
        vignette_ = 0.0f;
        prev_raw_pos_ = pos_g;
        prev_raw_yaw_ = raw_yaw;
        prev_raw_pitch_ = raw_pitch;
        prev_vy_ = 0.0f;
        stable_pos_ = pos_g;
        stable_yaw_ = raw_yaw;
        stable_pitch_ = raw_pitch;
        copy_raw();
        res.active = false;
        res.vignette_strength = 0.0f;
        return res;
    }

    active_elapsed_s_ += dt;

    // Fast smooth recovery when player regains normal upright infantry control (e.g. after combat roll / knockdown).
    if (aim_matched && !is_tilted && matched_recovery_s_ >= 0.05f) {
        blending_out_ = true;
    } else if (!aim_matched || is_tilted) {
        blending_out_ = false;
    }

    if (blending_out_) {
        const float alpha = std::min(1.0f, 18.0f * dt);
        stable_pos_.x += (pos_g.x - stable_pos_.x) * alpha;
        stable_pos_.y += (pos_g.y - stable_pos_.y) * alpha;
        stable_pos_.z += (pos_g.z - stable_pos_.z) * alpha;
        stable_yaw_ = wrap_angle_pi(stable_yaw_ + wrap_angle_pi(raw_yaw - stable_yaw_) * alpha);
        stable_pitch_ += (raw_pitch - stable_pitch_) * alpha;
        vignette_ = std::max(0.0f, vignette_ - 6.0f * dt);

        const float pos_err = std::sqrt(
            (pos_g.x - stable_pos_.x) * (pos_g.x - stable_pos_.x) +
            (pos_g.y - stable_pos_.y) * (pos_g.y - stable_pos_.y) +
            (pos_g.z - stable_pos_.z) * (pos_g.z - stable_pos_.z));
        const float ang_err = std::max(std::fabs(wrap_angle_pi(raw_yaw - stable_yaw_)),
                                       std::fabs(raw_pitch - stable_pitch_));
        if (pos_err < 0.02f && ang_err < 0.02f) {
            active_ = false;
            blending_out_ = false;
            prev_raw_pos_ = pos_g;
            prev_raw_yaw_ = raw_yaw;
            prev_raw_pitch_ = raw_pitch;
            prev_vy_ = vy;
            stable_pos_ = pos_g;
            stable_yaw_ = raw_yaw;
            stable_pitch_ = raw_pitch;
            copy_raw();
            res.active = false;
            res.vignette_strength = vignette_;
            return res;
        }
    } else if (hard_cut) {
        // Hard cut to distant killer-cam or overview (>2.5m jump): snap cleanly in 1 frame with
        // level horizon, then remain completely stationary (no orbiting/chasing).
        stable_pos_ = pos_g;
        stable_yaw_ = raw_yaw;
        stable_pitch_ = 0.0f;
        active_elapsed_s_ = 0.0f;
        vignette_ = std::max(vignette_, 0.40f);
    } else {
        // Keep the VR camera 100% stationary at the pre-death eye anchor (0 m/s translation,
        // 0 rad/s forced yaw/pitch/roll). Frostbite's 10-second death cam pulls back and orbits
        // in a ~180-deg semicircle around the fallen body — chasing pos_g or raw_yaw at all
        // induces severe lateral/yaw vection in VR. The player retains full 1:1 6DOF HMD head
        // tracking on top of this rock-solid anchor.
        const bool impact_window = (active_elapsed_s_ < 0.75f);
        const float target_vig = impact_window ? 0.40f : 0.0f;
        const float vig_rate = (target_vig > vignette_) ? 12.0f : 2.5f;
        vignette_ += (target_vig - vignette_) * std::min(1.0f, vig_rate * dt);
    }

    // Build exact right-handed orthonormal upright Frostbite LinearTransform (roll == 0).
    const float sy = std::sin(stable_yaw_);
    const float cy = std::cos(stable_yaw_);
    const float sp = std::sin(stable_pitch_);
    const float cp = std::cos(stable_pitch_);

    out_tf[0]  = cy;          out_tf[1]  = 0.0f;  out_tf[2]  = -sy;         out_tf[3]  = 0.0f;
    out_tf[4]  = sy * sp;     out_tf[5]  = cp;    out_tf[6]  = cy * sp;     out_tf[7]  = 0.0f;
    out_tf[8]  = sy * cp;     out_tf[9]  = -sp;   out_tf[10] = cy * cp;     out_tf[11] = 0.0f;
    out_tf[12] = stable_pos_.x;
    out_tf[13] = stable_pos_.y;
    out_tf[14] = stable_pos_.z;
    out_tf[15] = 0.0f;

    prev_raw_pos_ = pos_g;
    prev_raw_yaw_ = raw_yaw;
    prev_raw_pitch_ = raw_pitch;
    prev_vy_ = vy;

    res.active = true;
    res.locked = !blending_out_;
    res.vignette_strength = std::clamp(vignette_, 0.0f, 0.55f);
    return res;
}

Vec3 compute_muzzle_in_aim_space(const FirstPersonWeaponDelta& delta,
                                 float right_m,
                                 float up_m,
                                 float forward_m,
                                 float world_scale) {
    // Matches SWBF2017's compute_first_person_weapon_mesh_delta() locked 6DOF weapon placement
    // (including hand_y_bias, head/chin clearance cylinder, base_z_offset, and local_rot) so
    // Fire From Gun shots originate directly at the drawn barrel tip.
    const float ws = std::clamp(world_scale, 0.25f, 4.0f);
    const Quat inv_aim_yaw = quat_from_yaw_rad(-delta.aim_yaw_rad);

    Vec3 head_h{0.0f, 0.0f, 0.0f};
    if (delta.cancel_head_translation) {
        const Vec3 hh = rotate_vec3(inv_aim_yaw, delta.head_offset_world);
        head_h = {hh.x * ws, hh.y * ws, hh.z * ws};
    }

    const Vec3 hand_from_head_raw = rotate_vec3(inv_aim_yaw, delta.hand_offset_from_head);
    const float hand_y_bias = delta.base_y_offset * 0.5f;
    const Vec3 hand_h = clamp_locked_hand_offset(hand_from_head_raw, hand_y_bias, ws);

    const Vec3 total_h{head_h.x + hand_h.x, head_h.y + hand_h.y, head_h.z + hand_h.z};
    const Vec3 target_grip_local = rotate_vec3(quat_from_pitch_rad(-delta.aim_pitch_rad), total_h);

    const Quat q_aim = mul(quat_from_yaw_rad(delta.aim_yaw_rad), quat_from_pitch_rad(delta.aim_pitch_rad));
    const Quat inv_aim = conjugate(q_aim);
    float hy = 0.0f, hp = 0.0f, hr = 0.0f;
    extract_euler_yxz(delta.hand_orient, hy, hp, hr);
    const float dy = std::clamp(wrap_angle_pi(hy - delta.aim_yaw_rad), -0.50f, 0.50f);
    const float dp = std::clamp(hp - delta.aim_pitch_rad, -0.50f, 0.50f);
    const float clamped_roll = std::clamp(hr, -0.75f, 0.75f);
    const Quat q_live_hand = mul(mul(quat_from_yaw_rad(delta.aim_yaw_rad + dy),
                                     quat_from_pitch_rad(delta.aim_pitch_rad + dp)),
                                 quat_from_roll_rad(clamped_roll));
    const Quat local_rot = normalize(mul(inv_aim, q_live_hand));

    const Vec3 along = rotate_vec3(local_rot, {
        (delta.grip_offset.x + right_m) * ws,
        (delta.grip_offset.y + up_m) * ws,
        (-delta.grip_offset.z + delta.base_z_offset - forward_m) * ws,
    });
    return {
        target_grip_local.x + along.x,
        target_grip_local.y + along.y,
        target_grip_local.z + along.z,
    };
}

bool fit_eye_size(uint32_t base_w, uint32_t base_h, float scale, uint32_t max_w, uint32_t max_h,
                  uint32_t& out_w, uint32_t& out_h) {
    if (base_w == 0 || base_h == 0 || max_w < 256 || max_h < 256) {
        out_w = 0;
        out_h = 0;
        return false;
    }
    const double sc = static_cast<double>(std::clamp(scale, 0.25f, 1.0f));
    double w = static_cast<double>(base_w) * sc;
    double h = static_cast<double>(base_h) * sc;
    const uint32_t cap_w = max_w & ~7u;
    const uint32_t cap_h = max_h & ~7u;
    bool shrunk = false;
    if (w > static_cast<double>(cap_w) || h > static_cast<double>(cap_h)) {
        const double fit = std::min(static_cast<double>(cap_w) / w, static_cast<double>(cap_h) / h);
        w *= fit;
        h *= fit;
        shrunk = true;
    }
    auto snap8 = [](double v, uint32_t cap) -> uint32_t {
        const uint32_t r = static_cast<uint32_t>(std::lround(v));
        const uint32_t a = (r + 4u) & ~7u;
        return std::clamp(a, 256u, cap);
    };
    out_w = snap8(w, cap_w);
    out_h = snap8(h, cap_h);
    return shrunk;
}

void rotate_move_to_aim_frame(float& x, float& y, float head_yaw_rad, float aim_yaw_rad) {
    if (!std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(head_yaw_rad) || !std::isfinite(aim_yaw_rad)) {
        return;
    }
    const float delta = wrap_angle_pi(head_yaw_rad - aim_yaw_rad);
    if (std::fabs(delta) < 1e-4f) {
        return;
    }
    const float c = std::cos(delta);
    const float s = std::sin(delta);
    const float nx = x * c - y * s;
    const float ny = x * s + y * c;
    x = std::clamp(nx, -1.0f, 1.0f);
    y = std::clamp(ny, -1.0f, 1.0f);
}

}  // namespace swbf2vr::math
