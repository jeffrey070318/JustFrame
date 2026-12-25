/**
 * @file ballistic_solver.cpp
 * @brief 空气阻力弹道迭代解算与陀螺目标装甲板选板实现。
 */

#include "ballistic_solver.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {
namespace {

bool EvalAirDragZ(float k, float g, float v0, float dist, float pitch, float &z_out,
                  float &t_out) noexcept {
    const float cp = std::cos(pitch);
    const float sp = std::sin(pitch);
    if (cp <= 1e-4f || v0 <= 1e-3f) {
        return false;
    }

    const float t = (k > 1e-6f) ? ((std::exp(k * dist) - 1.0f) / (k * v0 * cp)) : (dist / (v0 * cp));
    if (!std::isfinite(t) || t <= 0.0f) {
        return false;
    }

    z_out = v0 * sp * t - 0.5f * g * t * t;
    t_out = t;
    return true;
}

} // namespace

bool BallisticSolver::SolvePitch(const BallisticConfig &cfg, float horiz_dist_m, float target_z_m,
                                 float &pitch_rad_out, float &flight_time_s_out) noexcept {
    if (cfg.bullet_speed_m_s <= 0.5f || horiz_dist_m <= 1e-3f || !std::isfinite(horiz_dist_m) ||
        !std::isfinite(target_z_m)) {
        return false;
    }

    const float g = (cfg.gravity_m_s2 > 0.0f) ? cfg.gravity_m_s2 : 9.81f;
    const float k = (cfg.air_drag_k > 0.0f) ? cfg.air_drag_k : 0.0f;
    const uint8_t iters = (cfg.max_iter > 0u) ? cfg.max_iter : 15u;

    float z_aim = target_z_m - cfg.z_bias_m;
    float pitch = std::atan2(z_aim, horiz_dist_m);
    float t_flight = horiz_dist_m / cfg.bullet_speed_m_s;

    for (uint8_t i = 0u; i < iters; ++i) {
        float z_actual = 0.0f;
        if (!EvalAirDragZ(k, g, cfg.bullet_speed_m_s, horiz_dist_m, pitch, z_actual, t_flight)) {
            return false;
        }

        const float dz = (target_z_m - cfg.z_bias_m) - z_actual;
        z_aim += dz;
        pitch = std::atan2(z_aim, horiz_dist_m);
        if (std::fabs(dz) < 1e-4f) {
            break;
        }
    }

    pitch_rad_out = pitch;
    flight_time_s_out = t_flight;
    return std::isfinite(pitch) && std::isfinite(t_flight);
}

bool BallisticSolver::SolveTarget(const BallisticConfig &cfg, const BallisticTarget &target,
                                  float cur_yaw_rad, BallisticSolution &out) noexcept {
    if (cfg.bullet_speed_m_s <= 0.5f) {
        return false;
    }

    out = {};
    const uint8_t count =
        (target.armor_count >= 2u && target.armor_count <= 4u) ? target.armor_count : 4u;

    /* 以旋转中心距离估算飞行时间并外推目标位姿。 */
    const float dist0 = std::hypot(target.xc_m, target.yc_m);
    const float t_est = dist0 / cfg.bullet_speed_m_s + cfg.system_delay_s;

    const float xc = target.xc_m + target.vx_m_s * t_est;
    const float yc = target.yc_m + target.vy_m_s * t_est;
    const float zc = target.zc_m + target.vz_m_s * t_est;
    const float yaw_pred = target.yaw_rad + target.v_yaw_rad_s * t_est;

    /* 选择朝向枪口且相对当前云台 Yaw 切换代价最小的装甲板。 */
    uint8_t best_idx = 0u;
    float best_cost = 1e9f;
    float best_x = xc;
    float best_y = yc;
    float best_z = zc;

    const float step_rad = kTwoPi / static_cast<float>(count);
    for (uint8_t i = 0u; i < count; ++i) {
        const float a_yaw = WrapRad(yaw_pred + static_cast<float>(i) * step_rad);
        const float r = ((i % 2u) == 0u) ? target.r1_m : target.r2_m;
        const float ax = xc - r * std::cos(a_yaw);
        const float ay = yc - r * std::sin(a_yaw);
        const float az = zc + (((i % 2u) == 0u) ? 0.0f : target.dz_m);
        const float aim_yaw = std::atan2(ay, ax);
        const float facing_err = std::fabs(AngleDiffRad(a_yaw, aim_yaw));
        const float slew_err = std::fabs(AngleDiffRad(aim_yaw, cur_yaw_rad));
        const float cost = facing_err + 0.25f * slew_err;
        if (cost < best_cost) {
            best_cost = cost;
            best_idx = i;
            best_x = ax;
            best_y = ay;
            best_z = az;
        }
    }

    const float horiz_dist = std::hypot(best_x, best_y);
    float pitch = 0.0f;
    float t_flight = 0.0f;
    if (!SolvePitch(cfg, horiz_dist, best_z, pitch, t_flight)) {
        return false;
    }

    out.aim_x_m = best_x;
    out.aim_y_m = best_y;
    out.aim_z_m = best_z;
    out.yaw_rad = std::atan2(best_y, best_x);
    out.pitch_rad = pitch;
    out.flight_time_s = t_flight;
    out.chosen_armor = best_idx;
    out.valid = true;
    return true;
}

} // namespace jf
