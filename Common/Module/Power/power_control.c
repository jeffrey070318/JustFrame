/**
 * @file power_control.c
 * @brief 自适应底盘功率闭环模块实现（电源预算规划 + 五重保护 RLS 辨识 + 多策略限功分配）。
 */

#include "power_control.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool power_ctrl_init_rls(power_ctrl_t *pc)
{
    rls_cfg_t rcfg;
    memset(&rcfg, 0, sizeof(rcfg));
    rcfg.dim = 2u;
    rcfg.lambda = (pc->cfg.rls_lambda > 0.0f && pc->cfg.rls_lambda <= 1.0f)
                      ? pc->cfg.rls_lambda
                      : 0.9995f;
    rcfg.init_p_diag = (pc->cfg.rls_init_p > 0.0f) ? pc->cfg.rls_init_p : 1e-3f;
    rcfg.min_phi_norm2 = (pc->cfg.rls_min_phi_norm2 > 0.0f) ? pc->cfg.rls_min_phi_norm2 : 1.0f;
    rcfg.max_abs_innov = (pc->cfg.rls_max_abs_innov_w > 0.0f) ? pc->cfg.rls_max_abs_innov_w : 80.0f;
    rcfg.max_p_trace = (pc->cfg.rls_max_p_trace > 0.0f) ? pc->cfg.rls_max_p_trace : 10.0f;

    const float ki0 = pc->models[0].k_i;
    const float kw0 = pc->models[0].k_w;
    rcfg.use_bounds = true;
    rcfg.theta_min[0] = (pc->cfg.ki_min > 0.0f) ? pc->cfg.ki_min : 1e-6f;
    rcfg.theta_max[0] = (pc->cfg.ki_max > rcfg.theta_min[0]) ? pc->cfg.ki_max : 5.0f;
    rcfg.theta_min[1] = (pc->cfg.kw_min > 0.0f) ? pc->cfg.kw_min : 1e-7f;
    rcfg.theta_max[1] = (pc->cfg.kw_max > rcfg.theta_min[1]) ? pc->cfg.kw_max : 0.1f;

    const float init_theta[2] = {ki0, kw0};
    return rls_init(&pc->rls, &rcfg, init_theta);
}

bool power_ctrl_init(power_ctrl_t *pc, const power_ctrl_cfg_t *cfg)
{
    if (pc == NULL || cfg == NULL ||
        !power_limit_model_valid(cfg->init_models, cfg->motor_count))
        return false;

    memset(pc, 0, sizeof(*pc));
    pc->cfg = *cfg;
    if (pc->cfg.rls_min_power_w <= 0.0f)
        pc->cfg.rls_min_power_w = 5.0f;

    memcpy(pc->models, cfg->init_models, sizeof(power_motor_model_t) * cfg->motor_count);

    if (!power_planner_init(&pc->planner, &cfg->planner))
        return false;

    if (cfg->enable_rls)
    {
        if (!power_ctrl_init_rls(pc))
            return false;
        pc->rls_ready = true;
    }

    pc->initialized = true;
    return true;
}

void power_ctrl_reset_rls(power_ctrl_t *pc)
{
    if (pc == NULL || !pc->initialized || !pc->rls_ready)
        return;

    memcpy(pc->models, pc->cfg.init_models, sizeof(power_motor_model_t) * pc->cfg.motor_count);
    const float init_theta[2] = {pc->models[0].k_i, pc->models[0].k_w};
    rls_reset(&pc->rls, init_theta);
}

bool power_ctrl_step(power_ctrl_t *pc, const power_ctrl_in_t *in, power_ctrl_out_t *out)
{
    if (pc == NULL || !pc->initialized || in == NULL || out == NULL)
        return false;

    memset(out, 0, sizeof(*out));
    const uint8_t n = pc->cfg.motor_count;

    /* 在线辨识铜损系数 k_i 与铁损风摩系数 k_w，经五重门控防低激励发散。 */
    if (pc->rls_ready && in->measured_power_valid &&
        isfinite(in->measured_power_w) && in->measured_power_w >= pc->cfg.rls_min_power_w)
    {
        float mech_plus_p0 = 0.0f;
        float sum_i2 = 0.0f;
        float sum_w2 = 0.0f;
        bool valid_meas = true;

        for (uint8_t i = 0u; i < n; ++i)
        {
            const float cur = in->meas_current_a[i];
            const float spd = in->speed_rad_s[i];
            if (!isfinite(cur) || !isfinite(spd))
            {
                valid_meas = false;
                break;
            }
            mech_plus_p0 += pc->models[i].k_t * cur * spd + pc->models[i].p0;
            sum_i2 += cur * cur;
            sum_w2 += spd * spd;
        }

        if (valid_meas)
        {
            const float phi[2] = {sum_i2, sum_w2};
            const float y = in->measured_power_w - mech_plus_p0;
            if (rls_update(&pc->rls, phi, y))
            {
                out->rls_updated = true;
                for (uint8_t i = 0u; i < n; ++i)
                {
                    pc->models[i].k_i = pc->rls.theta[0];
                    pc->models[i].k_w = pc->rls.theta[1];
                }
            }
        }
    }

    if (!power_planner_step(&pc->planner, &in->planner, &out->plan))
        return false;

    const float budget_w = out->plan.budget_power_w;
    out->move_scale = 1.0f;

    if (pc->cfg.alloc_mode == POWER_ALLOC_PRIORITY)
    {
        float i_out[POWER_LIMIT_MAX_MOTORS] = {0};
        float move_scale = 0.0f;
        if (!power_allocate_priority(pc->models, in->speed_rad_s, in->stab_current_a,
                                     in->move_current_a, n, budget_w, i_out, &move_scale))
            return false;

        float total_req[POWER_LIMIT_MAX_MOTORS] = {0};
        for (uint8_t i = 0u; i < n; ++i)
            total_req[i] = in->stab_current_a[i] + in->move_current_a[i];

        float req_w = 0.0f;
        float out_w = 0.0f;
        (void)power_limit_estimate(pc->models, total_req, in->speed_rad_s, n, &req_w);
        (void)power_limit_estimate(pc->models, i_out, in->speed_rad_s, n, &out_w);

        out->move_scale = move_scale;
        out->limit.state = (move_scale < 0.9999f) ? POWER_LIMIT_SCALED : POWER_LIMIT_OK;
        out->limit.scale = move_scale;
        out->limit.request_w = req_w;
        out->limit.output_w = out_w;
        memcpy(out->limit.scaled_current_a, i_out, sizeof(float) * n);
    }
    else if (pc->cfg.alloc_mode == POWER_ALLOC_WEIGHTED)
    {
        const float *err = in->has_err_abs ? in->err_abs : NULL;
        out->limit = power_limit_solve_weighted(pc->models, in->req_current_a, in->speed_rad_s,
                                                err, n, budget_w,
                                                pc->cfg.weighted_conf_low,
                                                pc->cfg.weighted_conf_high);
        if (out->limit.state == POWER_LIMIT_INVALID)
            return false;
    }
    else
    {
        out->limit = power_limit_solve(pc->models, in->req_current_a, in->speed_rad_s, n, budget_w);
        if (out->limit.state == POWER_LIMIT_INVALID)
            return false;
    }

    out->est_ki = pc->models[0].k_i;
    out->est_kw = pc->models[0].k_w;
    if (pc->rls_ready)
    {
        out->rls_accept_count = pc->rls.accept_count;
        out->rls_reject_count = pc->rls.reject_count;
    }
    return true;
}
