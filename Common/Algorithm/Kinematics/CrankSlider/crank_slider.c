/**
 * @file crank_slider.c
 * @brief 曲柄-连杆-滑块机构正逆运动学实现。
 */

#include "crank_slider.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool crank_slider_init(crank_slider_t *cs, const crank_slider_cfg_t *cfg)
{
    if (cs == NULL || cfg == NULL || cfg->crank_len_m <= 0.0f ||
        cfg->rod_len_m <= (cfg->crank_len_m + fabsf(cfg->offset_m)))
        return false;

    memset(cs, 0, sizeof(*cs));
    cs->cfg = *cfg;
    if (cs->cfg.min_abs_dy_dtheta <= 0.0f)
        cs->cfg.min_abs_dy_dtheta = 1e-4f;
    cs->valid = true;
    return true;
}

bool crank_slider_forward(const crank_slider_t *cs, float theta_rad,
                          float *y_m_out, float *dy_dtheta_out)
{
    if (cs == NULL || !cs->valid || !isfinite(theta_rad))
        return false;

    const float l1 = cs->cfg.crank_len_m;
    const float l2 = cs->cfg.rod_len_m;
    const float x = l1 * cosf(theta_rad) - cs->cfg.offset_m;
    const float rad2 = l2 * l2 - x * x;
    if (rad2 <= 1e-12f)
        return false;

    const float root = sqrtf(rad2);
    if (y_m_out != NULL)
        *y_m_out = l1 * sinf(theta_rad) + root;
    if (dy_dtheta_out != NULL)
        *dy_dtheta_out = l1 * cosf(theta_rad) + (x * l1 * sinf(theta_rad)) / root;
    return true;
}

bool crank_slider_delta_inverse(const crank_slider_t *cs, float cur_theta_rad,
                                float delta_y_m, float *delta_theta_rad_out)
{
    if (cs == NULL || !cs->valid || delta_theta_rad_out == NULL || !isfinite(delta_y_m))
        return false;

    float dy_dt = 0.0f;
    if (!crank_slider_forward(cs, cur_theta_rad, NULL, &dy_dt))
        return false;
    if (fabsf(dy_dt) < cs->cfg.min_abs_dy_dtheta)
        return false;

    *delta_theta_rad_out = delta_y_m / dy_dt;
    return true;
}
