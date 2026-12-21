/**
 * @file observe_physical.c
 * @brief IMU 杆臂补偿、欧拉角导数、防打滑速度融合 KF 与迟滞触地检测实现。
 */

#include "observe_physical.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

void observe_lever_accel(const float a_imu[3], const float omega[3], const float alpha[3],
                         const float lever_r_m[3], float a_ref_out[3])
{
    if (a_imu == NULL || omega == NULL || alpha == NULL || lever_r_m == NULL || a_ref_out == NULL)
        return;

    float tang[3];
    float wxr[3];
    float cent[3];
    math_vec3_cross(alpha, lever_r_m, tang);
    math_vec3_cross(omega, lever_r_m, wxr);
    math_vec3_cross(omega, wxr, cent);

    for (uint8_t i = 0u; i < 3u; ++i)
        a_ref_out[i] = a_imu[i] - tang[i] - cent[i];
}

bool observe_euler_rates(float roll_rad, float pitch_rad, const float omega_body[3],
                         float euler_rates_out[3])
{
    if (omega_body == NULL || euler_rates_out == NULL)
        return false;

    const float cp = cosf(pitch_rad);
    if (fabsf(cp) < 1e-4f)
        return false;

    const float sr = sinf(roll_rad);
    const float cr = cosf(roll_rad);
    const float tp = tanf(pitch_rad);

    euler_rates_out[0] = omega_body[0] + sr * tp * omega_body[1] + cr * tp * omega_body[2];
    euler_rates_out[1] = cr * omega_body[1] - sr * omega_body[2];
    euler_rates_out[2] = (sr / cp) * omega_body[1] + (cr / cp) * omega_body[2];
    return true;
}

bool observe_vel_init(observe_vel_t *ov, const observe_vel_cfg_t *cfg)
{
    if (ov == NULL || cfg == NULL || cfg->r_wheel <= 0.0f)
        return false;
    memset(ov, 0, sizeof(*ov));
    ov->cfg = *cfg;
    ov->p[0][0] = 1.0f;
    ov->p[1][1] = 0.5f;
    ov->initialized = true;
    return true;
}

void observe_vel_reset(observe_vel_t *ov, float init_vel_m_s)
{
    if (ov == NULL || !ov->initialized)
        return;
    ov->vel_m_s = isfinite(init_vel_m_s) ? init_vel_m_s : 0.0f;
    ov->accel_bias_m_s2 = 0.0f;
    ov->p[0][0] = 1.0f;
    ov->p[0][1] = 0.0f;
    ov->p[1][0] = 0.0f;
    ov->p[1][1] = 0.5f;
    ov->slip_mask = 0u;
}

static bool vel_scalar_update(observe_vel_t *ov, float z_vel)
{
    const float innov = z_vel - ov->vel_m_s;
    const float s = ov->p[0][0] + ov->cfg.r_wheel;
    if (s <= 1e-12f)
        return false;

    if (ov->cfg.slip_sigma_th > 0.0f && fabsf(innov) > ov->cfg.slip_sigma_th * sqrtf(s))
        return false;

    const float k0 = ov->p[0][0] / s;
    const float k1 = ov->p[1][0] / s;

    ov->vel_m_s += k0 * innov;
    ov->accel_bias_m_s2 += k1 * innov;

    const float p00 = (1.0f - k0) * ov->p[0][0];
    const float p01 = (1.0f - k0) * ov->p[0][1];
    const float p10 = ov->p[1][0] - k1 * ov->p[0][0];
    const float p11 = ov->p[1][1] - k1 * ov->p[0][1];

    ov->p[0][0] = p00;
    ov->p[0][1] = 0.5f * (p01 + p10);
    ov->p[1][0] = ov->p[0][1];
    ov->p[1][1] = fmaxf(p11, 1e-9f);
    return true;
}

float observe_vel_update(observe_vel_t *ov, float accel_x_m_s2,
                         float wheel_v_l_m_s, float wheel_v_r_m_s, float dt_s)
{
    if (ov == NULL || !ov->initialized || !isfinite(dt_s) || dt_s <= 0.0f)
        return (ov != NULL) ? ov->vel_m_s : 0.0f;

    /* 状态预测：v_k = v_{k-1} + (a - b_a)*dt, b_k = b_{k-1}，F = [[1, -dt], [0, 1]]。 */
    ov->vel_m_s += (accel_x_m_s2 - ov->accel_bias_m_s2) * dt_s;

    const float p00 = ov->p[0][0];
    const float p01 = ov->p[0][1];
    const float p11 = ov->p[1][1];

    ov->p[0][0] = p00 - 2.0f * dt_s * p01 + dt_s * dt_s * p11 + ov->cfg.q_vel * dt_s;
    ov->p[0][1] = p01 - dt_s * p11;
    ov->p[1][0] = ov->p[0][1];
    ov->p[1][1] = p11 + ov->cfg.q_bias * dt_s;

    ov->slip_mask = 0u;
    if (isfinite(wheel_v_l_m_s) && !vel_scalar_update(ov, wheel_v_l_m_s))
        ov->slip_mask |= (1u << 0);
    if (isfinite(wheel_v_r_m_s) && !vel_scalar_update(ov, wheel_v_r_m_s))
        ov->slip_mask |= (1u << 1);

    return ov->vel_m_s;
}

bool observe_contact_init(observe_contact_t *oc, const observe_contact_cfg_t *cfg, bool init_contact)
{
    if (oc == NULL || cfg == NULL || cfg->contact_off_n > cfg->contact_on_n)
        return false;
    memset(oc, 0, sizeof(*oc));
    oc->cfg = *cfg;
    oc->in_contact = init_contact;
    oc->initialized = true;
    return true;
}

bool observe_contact_update(observe_contact_t *oc, float fn_n, uint32_t dt_ms)
{
    if (oc == NULL || !oc->initialized || !isfinite(fn_n))
        return false;

    if (oc->in_contact)
    {
        if (fn_n <= oc->cfg.contact_off_n)
        {
            oc->off_ms += dt_ms;
            if (oc->off_ms >= oc->cfg.off_hold_ms)
            {
                oc->in_contact = false;
                oc->off_ms = 0u;
                oc->on_ms = 0u;
            }
        }
        else
        {
            oc->off_ms = 0u;
        }
    }
    else
    {
        if (fn_n >= oc->cfg.contact_on_n)
        {
            oc->on_ms += dt_ms;
            if (oc->on_ms >= oc->cfg.on_hold_ms)
            {
                oc->in_contact = true;
                oc->on_ms = 0u;
                oc->off_ms = 0u;
            }
        }
        else
        {
            oc->on_ms = 0u;
        }
    }

    return oc->in_contact;
}
