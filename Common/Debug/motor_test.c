/**
 * @file motor_test.c
 * @brief 通用单电机台架安全自检状态机实现。
 */

#include "motor_test.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void motor_test_trip(motor_test_t *mt, uint32_t err_bit)
{
    mt->fault_mask |= err_bit;
    mt->state = MOTOR_TEST_FAULT;
    mt->vel_ref_rad_s = 0.0f;
    mt->integral = 0.0f;
    mt->output = 0.0f;
}

bool motor_test_init(motor_test_t *mt, const motor_test_cfg_t *cfg)
{
    if (mt == NULL || cfg == NULL || cfg->max_output <= 0.0f)
        return false;

    memset(mt, 0, sizeof(*mt));
    mt->cfg = *cfg;
    if (mt->cfg.max_temp_c <= 0.0f)
        mt->cfg.max_temp_c = 70.0f;
    if (mt->cfg.stall_out_ratio <= 0.0f || mt->cfg.stall_out_ratio > 1.0f)
        mt->cfg.stall_out_ratio = 0.8f;
    mt->state = MOTOR_TEST_IDLE;
    mt->initialized = true;
    return true;
}

void motor_test_start(motor_test_t *mt)
{
    if (mt == NULL || !mt->initialized || mt->state == MOTOR_TEST_FAULT)
        return;
    mt->vel_ref_rad_s = 0.0f;
    mt->integral = 0.0f;
    mt->stall_ms = 0u;
    mt->state = MOTOR_TEST_RUNNING;
}

void motor_test_stop(motor_test_t *mt)
{
    if (mt == NULL || !mt->initialized)
        return;
    if (mt->state == MOTOR_TEST_RUNNING)
        mt->state = MOTOR_TEST_IDLE;
    mt->vel_ref_rad_s = 0.0f;
    mt->integral = 0.0f;
    mt->output = 0.0f;
    mt->stall_ms = 0u;
}

void motor_test_clear_fault(motor_test_t *mt)
{
    if (mt == NULL || !mt->initialized)
        return;
    mt->fault_mask = MOTOR_TEST_ERR_NONE;
    mt->state = MOTOR_TEST_IDLE;
    mt->vel_ref_rad_s = 0.0f;
    mt->integral = 0.0f;
    mt->output = 0.0f;
    mt->stall_ms = 0u;
}

float motor_test_step(motor_test_t *mt, const motor_test_feedback_t *fb,
                      float dt_s, uint32_t now_ms)
{
    if (mt == NULL || !mt->initialized || fb == NULL)
        return 0.0f;

    if (mt->state != MOTOR_TEST_RUNNING)
    {
        mt->output = 0.0f;
        return 0.0f;
    }

    if (!isfinite(dt_s) || dt_s <= 0.0f ||
        (mt->cfg.max_dt_s > 0.0f && dt_s > mt->cfg.max_dt_s))
    {
        motor_test_trip(mt, MOTOR_TEST_ERR_DT_OVERRUN);
        return 0.0f;
    }

    if (!fb->tx_ok)
    {
        motor_test_trip(mt, MOTOR_TEST_ERR_TX_FAIL);
        return 0.0f;
    }

    if (!fb->online || (mt->cfg.offline_ms > 0u && (now_ms - fb->last_rx_ms) > mt->cfg.offline_ms))
    {
        motor_test_trip(mt, MOTOR_TEST_ERR_OFFLINE);
        return 0.0f;
    }

    if (fb->temp_c >= mt->cfg.max_temp_c)
    {
        motor_test_trip(mt, MOTOR_TEST_ERR_OVERTEMP);
        return 0.0f;
    }

    /* 斜坡逼近目标速度并执行带条件抗饱和的 PI 速度环。 */
    if (mt->cfg.ramp_acc_rad_s2 > 0.0f)
    {
        const float step = mt->cfg.ramp_acc_rad_s2 * dt_s;
        const float diff = mt->cfg.target_vel_rad_s - mt->vel_ref_rad_s;
        if (diff > step)
            mt->vel_ref_rad_s += step;
        else if (diff < -step)
            mt->vel_ref_rad_s -= step;
        else
            mt->vel_ref_rad_s = mt->cfg.target_vel_rad_s;
    }
    else
    {
        mt->vel_ref_rad_s = mt->cfg.target_vel_rad_s;
    }

    const float err = mt->vel_ref_rad_s - fb->vel_rad_s;
    const float raw_unsat = mt->cfg.kp * err + mt->integral;
    const bool pushing_sat = (raw_unsat > mt->cfg.max_output && err > 0.0f) ||
                             (raw_unsat < -mt->cfg.max_output && err < 0.0f);
    if (!pushing_sat)
        mt->integral = math_abs_clamp(mt->integral + mt->cfg.ki * err * dt_s, mt->cfg.max_output);

    mt->output = math_abs_clamp(mt->cfg.kp * err + mt->integral, mt->cfg.max_output);

    /* 堵转判定：高输出低转速持续达到 stall_time_ms。 */
    if (mt->cfg.stall_time_ms > 0u)
    {
        const bool stalled = (fabsf(mt->output) >= mt->cfg.stall_out_ratio * mt->cfg.max_output) &&
                             (fabsf(fb->vel_rad_s) <= mt->cfg.stall_vel_rad_s);
        if (stalled)
        {
            mt->stall_ms += (uint32_t)(dt_s * 1000.0f + 0.5f);
            if (mt->stall_ms >= mt->cfg.stall_time_ms)
            {
                motor_test_trip(mt, MOTOR_TEST_ERR_STALL);
                return 0.0f;
            }
        }
        else
        {
            mt->stall_ms = 0u;
        }
    }

    return mt->output;
}
