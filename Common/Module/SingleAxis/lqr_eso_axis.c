/**
 * @file lqr_eso_axis.c
 * @brief 单轴转台/云台 LQR+LQI+3阶ESO+摩擦前馈控制器实现。
 */

#include "lqr_eso_axis.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool lqr_eso_axis_init(lqr_eso_axis_t *ctrl, const lqr_eso_axis_cfg_t *cfg)
{
    if (ctrl == NULL || cfg == NULL || cfg->inertia_kg_m2 <= 0.0f || cfg->max_torque_nm <= 0.0f)
        return false;

    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = *cfg;
    if (ctrl->cfg.coulomb_vel_eps <= 0.0f)
        ctrl->cfg.coulomb_vel_eps = 0.05f;
    ctrl->initialized = true;
    return true;
}

void lqr_eso_axis_reset(lqr_eso_axis_t *ctrl, float pos_rad, float vel_rad_s)
{
    if (ctrl == NULL || !ctrl->initialized)
        return;
    ctrl->z1_pos = isfinite(pos_rad) ? pos_rad : 0.0f;
    ctrl->z2_vel = isfinite(vel_rad_s) ? vel_rad_s : 0.0f;
    ctrl->z3_dist_acc = 0.0f;
    ctrl->integral_nm = 0.0f;
    ctrl->last_out_nm = 0.0f;
}

float lqr_eso_axis_step(lqr_eso_axis_t *ctrl,
                        float pos_ref_rad, float vel_ref_rad_s, float acc_ref_rad_s2,
                        float pos_meas_rad, float vel_meas_rad_s, float rel_vel_rad_s,
                        float dt_s)
{
    if (ctrl == NULL || !ctrl->initialized || !isfinite(dt_s) || dt_s <= 0.0f)
        return 0.0f;

    const lqr_eso_axis_cfg_t *c = &ctrl->cfg;
    const float inv_j = 1.0f / c->inertia_kg_m2;

    /* 3 阶线性 ESO：极点配置在 -omega_o（beta1=3*wo, beta2=3*wo^2, beta3=wo^3）。 */
    float dist_comp_nm = 0.0f;
    if (c->eso_omega_o > 0.0f)
    {
        const float wo = c->eso_omega_o;
        const float obs_err = c->angle_wrap
                                  ? math_angle_diff_rad(pos_meas_rad, ctrl->z1_pos)
                                  : (pos_meas_rad - ctrl->z1_pos);
        const float b1 = 3.0f * wo;
        const float b2 = 3.0f * wo * wo;
        const float b3 = wo * wo * wo;

        const float dz1 = ctrl->z2_vel + b1 * obs_err;
        const float dz2 = ctrl->z3_dist_acc + inv_j * ctrl->last_out_nm + b2 * obs_err;
        const float dz3 = b3 * obs_err;

        ctrl->z1_pos = c->angle_wrap ? math_wrap_rad(ctrl->z1_pos + dz1 * dt_s)
                                     : (ctrl->z1_pos + dz1 * dt_s);
        ctrl->z2_vel += dz2 * dt_s;
        ctrl->z3_dist_acc += dz3 * dt_s;

        dist_comp_nm = -c->inertia_kg_m2 * ctrl->z3_dist_acc;
        if (c->eso_dist_limit_nm > 0.0f)
            dist_comp_nm = math_abs_clamp(dist_comp_nm, c->eso_dist_limit_nm);
    }

    const float pos_err = c->angle_wrap
                              ? math_angle_diff_rad(pos_ref_rad, pos_meas_rad)
                              : (pos_ref_rad - pos_meas_rad);
    const float vel_err = vel_ref_rad_s - vel_meas_rad_s;

    /* 前馈项：惯量加速度 + 粘性阻尼 + 平滑库仑摩擦。 */
    const float tau_ff = c->inertia_kg_m2 * acc_ref_rad_s2 +
                         c->viscous_b * rel_vel_rad_s +
                         c->coulomb_nm * tanhf(rel_vel_rad_s / c->coulomb_vel_eps);

    const float tau_pd = c->k_pos * pos_err + c->k_vel * vel_err;
    const float unsat = tau_pd + ctrl->integral_nm + tau_ff + dist_comp_nm;

    /* 条件抗饱和积分更新。 */
    const bool pushing_sat = (unsat > c->max_torque_nm && pos_err > 0.0f) ||
                             (unsat < -c->max_torque_nm && pos_err < 0.0f);
    if (!pushing_sat && c->k_int > 0.0f)
    {
        ctrl->integral_nm += c->k_int * pos_err * dt_s;
        if (c->int_limit_nm > 0.0f)
            ctrl->integral_nm = math_abs_clamp(ctrl->integral_nm, c->int_limit_nm);
    }

    float out = math_abs_clamp(tau_pd + ctrl->integral_nm + tau_ff + dist_comp_nm, c->max_torque_nm);

    if (c->max_slew_nm_s > 0.0f)
    {
        const float max_step = c->max_slew_nm_s * dt_s;
        out = ctrl->last_out_nm + math_abs_clamp(out - ctrl->last_out_nm, max_step);
    }

    ctrl->last_out_nm = out;
    return out;
}
