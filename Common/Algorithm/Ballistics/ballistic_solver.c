/**
 * @file ballistic_solver.c
 * @brief 空气阻力弹道迭代解算与陀螺目标装甲板选板实现。
 */

#include "ballistic_solver.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool eval_air_drag_z(float k, float g, float v0, float dist, float pitch,
                            float *z_out, float *t_out)
{
    const float cp = cosf(pitch);
    const float sp = sinf(pitch);
    if (cp <= 1e-4f || v0 <= 1e-3f)
        return false;

    float t = 0.0f;
    if (k > 1e-6f)
    {
        const float term = expf(k * dist) - 1.0f;
        t = term / (k * v0 * cp);
    }
    else
    {
        t = dist / (v0 * cp);
    }

    if (!isfinite(t) || t <= 0.0f)
        return false;

    *z_out = v0 * sp * t - 0.5f * g * t * t;
    *t_out = t;
    return true;
}

bool ballistic_solve_pitch(const ballistic_cfg_t *cfg, float horiz_dist_m, float target_z_m,
                           float *pitch_rad_out, float *flight_time_s_out)
{
    if (cfg == NULL || pitch_rad_out == NULL || flight_time_s_out == NULL ||
        cfg->bullet_speed_m_s <= 0.5f || horiz_dist_m <= 1e-3f ||
        !isfinite(horiz_dist_m) || !isfinite(target_z_m))
        return false;

    const float g = (cfg->gravity_m_s2 > 0.0f) ? cfg->gravity_m_s2 : 9.81f;
    const float k = (cfg->air_drag_k > 0.0f) ? cfg->air_drag_k : 0.0f;
    const uint8_t iters = (cfg->max_iter > 0u) ? cfg->max_iter : 15u;

    float z_aim = target_z_m - cfg->z_bias_m;
    float pitch = atan2f(z_aim, horiz_dist_m);
    float t_flight = horiz_dist_m / cfg->bullet_speed_m_s;

    for (uint8_t i = 0u; i < iters; ++i)
    {
        float z_actual = 0.0f;
        if (!eval_air_drag_z(k, g, cfg->bullet_speed_m_s, horiz_dist_m, pitch, &z_actual, &t_flight))
            return false;

        const float dz = (target_z_m - cfg->z_bias_m) - z_actual;
        z_aim += dz;
        pitch = atan2f(z_aim, horiz_dist_m);
        if (fabsf(dz) < 1e-4f)
            break;
    }

    *pitch_rad_out = pitch;
    *flight_time_s_out = t_flight;
    return isfinite(pitch) && isfinite(t_flight);
}

bool ballistic_solve_target(const ballistic_cfg_t *cfg, const ballistic_target_t *target,
                            float cur_yaw_rad, ballistic_solution_t *out)
{
    if (cfg == NULL || target == NULL || out == NULL || cfg->bullet_speed_m_s <= 0.5f)
        return false;

    memset(out, 0, sizeof(*out));
    const uint8_t count = (target->armor_count >= 2u && target->armor_count <= 4u)
                              ? target->armor_count
                              : 4u;

    /* 先以旋转中心距离估算飞行时间并外推目标位姿。 */
    const float dist0 = hypotf(target->xc_m, target->yc_m);
    float t_est = dist0 / cfg->bullet_speed_m_s + cfg->system_delay_s;

    float xc = target->xc_m + target->vx_m_s * t_est;
    float yc = target->yc_m + target->vy_m_s * t_est;
    float zc = target->zc_m + target->vz_m_s * t_est;
    float yaw_pred = target->yaw_rad + target->v_yaw_rad_s * t_est;

    /* 选择朝向枪口且相对当前云台 Yaw 切换代价最小的装甲板。 */
    uint8_t best_idx = 0u;
    float best_cost = 1e9f;
    float best_x = xc;
    float best_y = yc;
    float best_z = zc;

    const float step_rad = MATH_TWO_PI / (float)count;
    for (uint8_t i = 0u; i < count; ++i)
    {
        const float a_yaw = math_wrap_rad(yaw_pred + (float)i * step_rad);
        const float r = ((i % 2u) == 0u) ? target->r1_m : target->r2_m;
        const float ax = xc - r * cosf(a_yaw);
        const float ay = yc - r * sinf(a_yaw);
        const float az = zc + (((i % 2u) == 0u) ? 0.0f : target->dz_m);
        const float aim_yaw = atan2f(ay, ax);
        const float facing_err = fabsf(math_angle_diff_rad(a_yaw, aim_yaw));
        const float slew_err = fabsf(math_angle_diff_rad(aim_yaw, cur_yaw_rad));
        const float cost = facing_err + 0.25f * slew_err;
        if (cost < best_cost)
        {
            best_cost = cost;
            best_idx = i;
            best_x = ax;
            best_y = ay;
            best_z = az;
        }
    }

    const float horiz_dist = hypotf(best_x, best_y);
    float pitch = 0.0f;
    float t_flight = 0.0f;
    if (!ballistic_solve_pitch(cfg, horiz_dist, best_z, &pitch, &t_flight))
        return false;

    out->aim_x_m = best_x;
    out->aim_y_m = best_y;
    out->aim_z_m = best_z;
    out->yaw_rad = atan2f(best_y, best_x);
    out->pitch_rad = pitch;
    out->flight_time_s = t_flight;
    out->chosen_armor = best_idx;
    out->valid = true;
    return true;
}
