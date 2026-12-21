/**
 * @file ldob.c
 * @brief 线性扰动观测器（LDOB）实现。
 */

#include "ldob.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool ldob_init(ldob_t *dob, const ldob_cfg_t *cfg)
{
    if (dob == NULL || cfg == NULL || cfg->nominal_j <= 0.0f || cfg->q_cutoff_hz <= 0.0f)
        return false;
    memset(dob, 0, sizeof(*dob));
    dob->cfg = *cfg;
    dob->initialized = true;
    return true;
}

void ldob_reset(ldob_t *dob, float init_vel)
{
    if (dob == NULL || !dob->initialized)
        return;
    dob->q_u = 0.0f;
    dob->q_model = 0.0f;
    dob->q_vel = isfinite(init_vel) ? init_vel : 0.0f;
    dob->dist_est_nm = 0.0f;
    dob->has_prev = true;
}

float ldob_update(ldob_t *dob, float u_applied_nm, float vel_rad_s, float dt_s)
{
    if (dob == NULL || !dob->initialized || !isfinite(u_applied_nm) ||
        !isfinite(vel_rad_s) || !isfinite(dt_s) || dt_s <= 0.0f)
        return 0.0f;

    if (!dob->has_prev)
    {
        dob->q_vel = vel_rad_s;
        dob->q_u = u_applied_nm;
        dob->has_prev = true;
        dob->dist_est_nm = 0.0f;
        return 0.0f;
    }

    /* 利用恒等式 Q(s)*s*w = wc*(w - Q(s)*w)，完全避免直接对带噪角速度求数值微分。 */
    const float wc = MATH_TWO_PI * dob->cfg.q_cutoff_hz;
    const float alpha = (wc * dt_s) / (1.0f + wc * dt_s);

    dob->q_vel += alpha * (vel_rad_s - dob->q_vel);
    dob->q_u += alpha * (u_applied_nm - dob->q_u);

    const float q_acc = wc * (vel_rad_s - dob->q_vel);
    const float tau_nom = dob->cfg.nominal_j * q_acc + dob->cfg.nominal_b * dob->q_vel;
    float d_hat = dob->q_u - tau_nom;

    if (dob->cfg.max_dist_nm > 0.0f)
        d_hat = math_abs_clamp(d_hat, dob->cfg.max_dist_nm);

    dob->dist_est_nm = d_hat;
    return d_hat;
}
