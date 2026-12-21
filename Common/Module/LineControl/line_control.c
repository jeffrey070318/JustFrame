/**
 * @file line_control.c
 * @brief 双模拟/多路灰度循迹控制实现。
 */

#include "line_control.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool line_ctrl_init(line_ctrl_t *lc, const line_ctrl_cfg_t *cfg)
{
    if (lc == NULL || cfg == NULL || cfg->max_turn <= 0.0f)
        return false;
    memset(lc, 0, sizeof(*lc));
    lc->cfg = *cfg;
    lc->initialized = true;
    return true;
}

void line_ctrl_reset(line_ctrl_t *lc)
{
    if (lc == NULL)
        return;
    lc->last_err = 0.0f;
    lc->d_filtered = 0.0f;
    lc->last_turn = 0.0f;
    lc->lost_ms = 0u;
    lc->lost = false;
}

bool line_ctrl_update_dual(line_ctrl_t *lc, float left_black, float right_black,
                           float dt_s, line_ctrl_out_t *out)
{
    if (lc == NULL || !lc->initialized || out == NULL || !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    const float lb = math_clamp(left_black, 0.0f, 1.0f);
    const float rb = math_clamp(right_black, 0.0f, 1.0f);
    const float sum = lb + rb;

    float err = 0.0f;
    float turn = 0.0f;

    if (sum < lc->cfg.lost_thresh)
    {
        lc->lost = true;
        lc->lost_ms += (uint32_t)(dt_s * 1000.0f + 0.5f);
        if (lc->cfg.turn_hold_ms > 0u && lc->lost_ms < lc->cfg.turn_hold_ms)
        {
            const float decay = 1.0f - (float)lc->lost_ms / (float)lc->cfg.turn_hold_ms;
            turn = lc->last_turn * decay;
        }
        else
        {
            turn = 0.0f;
        }
        err = lc->last_err;
    }
    else
    {
        lc->lost = false;
        lc->lost_ms = 0u;
        const float raw_err = (lb - rb) / fmaxf(sum, 1e-4f);
        if (fabsf(raw_err) <= lc->cfg.deadband)
            err = 0.0f;
        else
            err = raw_err - math_sign(raw_err) * lc->cfg.deadband;

        const float raw_d = (err - lc->last_err) / dt_s;
        if (lc->cfg.d_lpf_tau_s > 0.0f)
        {
            const float alpha = dt_s / (lc->cfg.d_lpf_tau_s + dt_s);
            lc->d_filtered += alpha * (raw_d - lc->d_filtered);
        }
        else
        {
            lc->d_filtered = raw_d;
        }

        turn = math_abs_clamp(lc->cfg.kp * err + lc->cfg.kd * lc->d_filtered, lc->cfg.max_turn);
        lc->last_err = err;
        lc->last_turn = turn;
    }

    const float fwd = fmaxf(lc->cfg.min_speed, lc->cfg.base_speed - lc->cfg.curve_slow_gain * fabsf(err));
    out->left_speed = fwd - turn;
    out->right_speed = fwd + turn;
    out->error = err;
    out->turn_out = turn;
    out->line_lost = lc->lost;
    return true;
}

bool line_ctrl_weighted_error(uint16_t bits, uint8_t count, float *err_out, uint8_t *active_cnt_out)
{
    if (count < 2u || count > 16u || err_out == NULL)
        return false;

    const float mid = 0.5f * (float)(count - 1u);
    float acc = 0.0f;
    uint8_t active = 0u;
    for (uint8_t i = 0u; i < count; ++i)
    {
        if ((bits & (uint16_t)(1u << i)) != 0u)
        {
            acc += ((float)i - mid) / mid;
            active += 1u;
        }
    }

    if (active_cnt_out != NULL)
        *active_cnt_out = active;
    if (active == 0u)
        return false;

    *err_out = acc / (float)active;
    return true;
}
