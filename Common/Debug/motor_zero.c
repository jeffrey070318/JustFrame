/**
 * @file motor_zero.c
 * @brief DM / DJI 电机零点观测与标定状态机实现（EmberProbe Live Watch 面板驱动）。
 */

#include "motor_zero.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define MOTOR_ZERO_DEFAULT_SETTLE_MS         200u
#define MOTOR_ZERO_DEFAULT_DM_POLL_MS        20u
#define MOTOR_ZERO_DEFAULT_HW_DISABLE_MS     20u
#define MOTOR_ZERO_DEFAULT_HW_SAVE_MS        120u
#define MOTOR_ZERO_DEFAULT_HW_VERIFY_MS      400u
#define MOTOR_ZERO_DEFAULT_MAX_VEL_RAD_S     0.05f
#define MOTOR_ZERO_DEFAULT_MAX_JITTER_RAD    0.015f
#define MOTOR_ZERO_DEFAULT_HW_VERIFY_TOL_RAD 0.03f
#define MOTOR_ZERO_DJI_ECD_COUNTS            8192u
#define MOTOR_ZERO_VERIFY_MIN_FRAMES         2u
#define MOTOR_ZERO_FAIL_NONE                 0xFFu

typedef struct
{
    bool online;
    uint8_t err_state;
    uint16_t raw_ecd;
    uint16_t zero_ecd;
    float raw_pos_rad;
    float zero_offset_rad;
    float mech_rad;
    float vel_rad_s;
    uint32_t rx_count;
} motor_zero_snap_t;

static void motor_zero_clear_panel(volatile motor_zero_panel_t *panel)
{
    volatile uint8_t *dst = (volatile uint8_t *)panel;
    for (size_t i = 0u; i < sizeof(*panel); ++i)
        dst[i] = 0u;
    panel->fail_idx = MOTOR_ZERO_FAIL_NONE;
}

static void motor_zero_reset_pair_peaks(motor_zero_t *mz)
{
    for (uint8_t i = 0u; i < mz->pair_count; ++i)
        mz->pair_max_diff_deg[i] = 0.0f;
}

static void motor_zero_finish(motor_zero_t *mz, motor_zero_result_t result, uint8_t fail_idx)
{
    mz->phase = MOTOR_ZERO_PHASE_IDLE;
    mz->active_cmd = MOTOR_ZERO_CMD_NONE;
    mz->active_mask = 0u;
    mz->panel->phase = (uint8_t)MOTOR_ZERO_PHASE_IDLE;
    mz->panel->result = (uint8_t)result;
    mz->panel->fail_idx = fail_idx;
    mz->panel->cmd_seq = mz->panel->cmd_seq + 1u;
}

static void motor_zero_capture_snapshots(const motor_zero_t *mz,
                                         motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS])
{
    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        const motor_zero_entry_cfg_t *entry = &mz->motors[i];
        motor_zero_snap_t *s = &snaps[i];
        memset(s, 0, sizeof(*s));

        if (entry->type == MOTOR_ZERO_DEV_DM)
        {
            dm_motor_state_t st;
            dm_motor_get_state(entry->dev.dm, &st);
            s->online = st.online;
            s->err_state = (uint8_t)st.err_state;
            s->raw_pos_rad = st.raw_pos_rad;
            s->zero_offset_rad = entry->dev.dm->cfg.zero_offset_rad;
            s->mech_rad = st.pos_rad;
            s->vel_rad_s = st.vel_rad_s;
            s->rx_count = st.rx_count;
            continue;
        }

        dji_motor_state_t st;
        dji_motor_get_state(entry->dev.dji, &st);
        s->online = st.online;
        s->raw_ecd = st.raw_ecd;
        s->zero_ecd = entry->dev.dji->cfg.zero_ecd;
        s->raw_pos_rad = ((float)st.raw_ecd * MATH_TWO_PI) / (float)MOTOR_ZERO_DJI_ECD_COUNTS;
        s->mech_rad = st.total_angle_rad;
        s->vel_rad_s = st.vel_rad_s;
        s->rx_count = st.rx_count;
    }
}

static void motor_zero_sync_panel(motor_zero_t *mz,
                                  const motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS],
                                  bool armed)
{
    volatile motor_zero_panel_t *p = mz->panel;
    p->armed = armed ? 1u : 0u;
    p->phase = (uint8_t)mz->phase;
    p->motor_count = mz->motor_count;
    p->pair_count = mz->pair_count;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        volatile motor_zero_motor_view_t *mv = &p->motors[i];
        mv->type = (uint8_t)mz->motors[i].type;
        mv->online = snaps[i].online ? 1u : 0u;
        mv->err_state = snaps[i].err_state;
        mv->calibrated = ((mz->calibrated_mask & (1u << i)) != 0u) ? 1u : 0u;
        mv->raw_ecd = snaps[i].raw_ecd;
        mv->zero_ecd = snaps[i].zero_ecd;
        mv->raw_pos_rad = snaps[i].raw_pos_rad;
        mv->zero_offset_rad = snaps[i].zero_offset_rad;
        mv->mech_angle_deg = snaps[i].mech_rad * MATH_RAD_TO_DEG;
        mv->vel_rad_s = snaps[i].vel_rad_s;
    }

    for (uint8_t i = 0u; i < mz->pair_count; ++i)
    {
        const motor_zero_pair_cfg_t *pc = &mz->pairs[i];
        volatile motor_zero_pair_view_t *pv = &p->pairs[i];
        const bool both_online = snaps[pc->left_idx].online && snaps[pc->right_idx].online;

        pv->left_idx = pc->left_idx;
        pv->right_idx = pc->right_idx;
        pv->valid = both_online ? 1u : 0u;

        if (!both_online)
            continue;

        const float left_rad = snaps[pc->left_idx].mech_rad;
        const float right_rad = snaps[pc->right_idx].mech_rad;
        const float diff_rad =
            pc->mirror ? ((left_rad + right_rad) - pc->mirror_sum_rad) : (left_rad - right_rad);
        const float diff_deg = diff_rad * MATH_RAD_TO_DEG;
        const float abs_diff_deg = fabsf(diff_deg);

        if (abs_diff_deg > mz->pair_max_diff_deg[i])
            mz->pair_max_diff_deg[i] = abs_diff_deg;

        pv->diff_deg = diff_deg;
        pv->max_abs_diff_deg = mz->pair_max_diff_deg[i];
    }
}

static void motor_zero_poll_dm_keepalive(motor_zero_t *mz, uint32_t mask, uint32_t now_ms)
{
    if (mz->has_dm_polled && (uint32_t)(now_ms - mz->last_dm_poll_ms) < mz->dm_poll_period_ms)
        return;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mask & (1u << i)) == 0u || mz->motors[i].type != MOTOR_ZERO_DEV_DM)
            continue;
        (void)dm_motor_disable(mz->motors[i].dev.dm);
    }
    mz->last_dm_poll_ms = now_ms;
    mz->has_dm_polled = true;
}

static uint16_t motor_zero_compute_dji_zero_ecd(const dji_motor_t *dji,
                                                float mean_raw_rad,
                                                float ref_angle_rad)
{
    const float sign = dji->cfg.reverse ? -1.0f : 1.0f;
    const float gear = (dji->cfg.gear_ratio > 0.0f) ? dji->cfg.gear_ratio : 1.0f;
    const float zero_rad = math_wrap_2pi(mean_raw_rad - sign * ref_angle_rad * gear);
    const long counts = lroundf(zero_rad * ((float)MOTOR_ZERO_DJI_ECD_COUNTS / MATH_TWO_PI));
    const uint32_t wrapped =
        (uint32_t)(((counts % (long)MOTOR_ZERO_DJI_ECD_COUNTS) +
                    (long)MOTOR_ZERO_DJI_ECD_COUNTS) %
                   (long)MOTOR_ZERO_DJI_ECD_COUNTS);
    return (uint16_t)wrapped;
}

static void motor_zero_begin_settle(motor_zero_t *mz, motor_zero_cmd_t cmd,
                                    uint32_t mask, uint32_t now_ms)
{
    memset(mz->work, 0, sizeof(mz->work));
    mz->active_cmd = cmd;
    mz->active_mask = mask;
    mz->phase = MOTOR_ZERO_PHASE_SETTLE;
    mz->phase_start_ms = now_ms;
    mz->panel->result = (uint8_t)MOTOR_ZERO_RES_BUSY;
    mz->panel->fail_idx = MOTOR_ZERO_FAIL_NONE;
}

static void motor_zero_handle_cmd(motor_zero_t *mz, bool armed, uint32_t now_ms)
{
    const uint16_t raw_cmd = mz->panel->cmd;
    if (raw_cmd == (uint16_t)MOTOR_ZERO_CMD_NONE)
        return;

    /* 立即自清零命令槽，防止 Live Watch 维持旧值导致重复写 Flash。 */
    mz->panel->cmd = (uint16_t)MOTOR_ZERO_CMD_NONE;

    if (mz->phase != MOTOR_ZERO_PHASE_IDLE)
        return;

    if (raw_cmd == (uint16_t)MOTOR_ZERO_CMD_RESET_PAIR_MAX)
    {
        motor_zero_reset_pair_peaks(mz);
        motor_zero_finish(mz, MOTOR_ZERO_RES_OK, MOTOR_ZERO_FAIL_NONE);
        return;
    }

    if (!armed)
    {
        motor_zero_finish(mz, MOTOR_ZERO_RES_NOT_ARMED, MOTOR_ZERO_FAIL_NONE);
        return;
    }

    if (raw_cmd == (uint16_t)MOTOR_ZERO_CMD_SAVE_STORE)
    {
        const bsp_status_t st = motor_zero_save_store(mz);
        if (st == BSP_OK)
            motor_zero_finish(mz, MOTOR_ZERO_RES_OK, MOTOR_ZERO_FAIL_NONE);
        else if (st == BSP_ERR_UNSUPPORTED)
            motor_zero_finish(mz, MOTOR_ZERO_RES_NO_STORE, MOTOR_ZERO_FAIL_NONE);
        else
            motor_zero_finish(mz, MOTOR_ZERO_RES_STORE_FAIL, MOTOR_ZERO_FAIL_NONE);
        return;
    }

    if (raw_cmd != (uint16_t)MOTOR_ZERO_CMD_HW_ZERO &&
        raw_cmd != (uint16_t)MOTOR_ZERO_CMD_SOFT_ZERO)
    {
        motor_zero_finish(mz, MOTOR_ZERO_RES_UNSUPPORTED, MOTOR_ZERO_FAIL_NONE);
        return;
    }

    const uint32_t valid_mask = (1u << mz->motor_count) - 1u;
    const uint32_t target_mask = mz->panel->target_mask;
    if (target_mask == 0u || (target_mask & ~valid_mask) != 0u)
    {
        motor_zero_finish(mz, MOTOR_ZERO_RES_INVALID_TARGET, MOTOR_ZERO_FAIL_NONE);
        return;
    }

    if (raw_cmd == (uint16_t)MOTOR_ZERO_CMD_HW_ZERO)
    {
        for (uint8_t i = 0u; i < mz->motor_count; ++i)
        {
            if ((target_mask & (1u << i)) != 0u && mz->motors[i].type != MOTOR_ZERO_DEV_DM)
            {
                motor_zero_finish(mz, MOTOR_ZERO_RES_UNSUPPORTED, i);
                return;
            }
        }
    }

    motor_zero_begin_settle(mz, (motor_zero_cmd_t)raw_cmd, target_mask, now_ms);
}

static bool motor_zero_step_settle(motor_zero_t *mz,
                                   const motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS],
                                   uint32_t now_ms)
{
    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mz->active_mask & (1u << i)) == 0u)
            continue;

        if (!snaps[i].online)
        {
            motor_zero_finish(mz, MOTOR_ZERO_RES_OFFLINE, i);
            return false;
        }
        if (fabsf(snaps[i].vel_rad_s) > mz->max_vel_rad_s)
        {
            motor_zero_finish(mz, MOTOR_ZERO_RES_MOVING, i);
            return false;
        }

        motor_zero_slot_work_t *w = &mz->work[i];
        if (mz->motors[i].type == MOTOR_ZERO_DEV_DM)
        {
            const float pos = snaps[i].raw_pos_rad;
            if (w->samples == 0u)
            {
                w->dm_min_rad = pos;
                w->dm_max_rad = pos;
            }
            else
            {
                if (pos < w->dm_min_rad)
                    w->dm_min_rad = pos;
                if (pos > w->dm_max_rad)
                    w->dm_max_rad = pos;
            }
            if ((w->dm_max_rad - w->dm_min_rad) > mz->max_jitter_rad)
            {
                motor_zero_finish(mz, MOTOR_ZERO_RES_MOVING, i);
                return false;
            }
            w->dm_sum_rad += pos;
            w->samples++;
            continue;
        }

        /* DJI 编码器使用单位圆向量累积，避免 0 / 8191 跨零处算术平均翻转 180°。 */
        const float theta = snaps[i].raw_pos_rad;
        if (w->samples == 0u)
            w->dji_first_rad = theta;

        const float dev_rad = fabsf(math_angle_diff_rad(theta, w->dji_first_rad));
        if (dev_rad > w->dji_max_dev_rad)
            w->dji_max_dev_rad = dev_rad;
        if (w->dji_max_dev_rad > mz->max_jitter_rad)
        {
            motor_zero_finish(mz, MOTOR_ZERO_RES_MOVING, i);
            return false;
        }

        w->dji_sum_cos += cosf(theta);
        w->dji_sum_sin += sinf(theta);
        w->samples++;
    }

    if ((uint32_t)(now_ms - mz->phase_start_ms) < mz->settle_ms)
        return false;

    if (mz->active_cmd == MOTOR_ZERO_CMD_SOFT_ZERO)
    {
        for (uint8_t i = 0u; i < mz->motor_count; ++i)
        {
            if ((mz->active_mask & (1u << i)) == 0u)
                continue;

            const motor_zero_slot_work_t *w = &mz->work[i];
            if (mz->motors[i].type == MOTOR_ZERO_DEV_DM)
            {
                const float mean_raw = w->dm_sum_rad / (float)w->samples;
                const float offset = mean_raw - mz->motors[i].ref_angle_rad;
                (void)dm_motor_set_zero_offset(mz->motors[i].dev.dm, offset);
            }
            else
            {
                const float mean_raw = math_wrap_2pi(atan2f(w->dji_sum_sin, w->dji_sum_cos));
                const uint16_t zero_ecd = motor_zero_compute_dji_zero_ecd(
                    mz->motors[i].dev.dji, mean_raw, mz->motors[i].ref_angle_rad);
                (void)dji_motor_set_zero_ecd(mz->motors[i].dev.dji, zero_ecd);
            }
            mz->calibrated_mask |= (1u << i);
        }
        motor_zero_reset_pair_peaks(mz);
        motor_zero_finish(mz, MOTOR_ZERO_RES_OK, MOTOR_ZERO_FAIL_NONE);
        return true;
    }

    /* DM 硬件设零前先显式发 0xFD 失能，确保电机退出闭环态。 */
    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mz->active_mask & (1u << i)) == 0u)
            continue;
        if (dm_motor_disable(mz->motors[i].dev.dm) != BSP_OK)
        {
            motor_zero_finish(mz, MOTOR_ZERO_RES_TX_FAIL, i);
            return false;
        }
    }
    mz->phase = MOTOR_ZERO_PHASE_HW_DISABLE;
    mz->phase_start_ms = now_ms;
    return false;
}

static void motor_zero_step_hw_disable(motor_zero_t *mz, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - mz->phase_start_ms) < mz->hw_disable_wait_ms)
        return;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mz->active_mask & (1u << i)) == 0u)
            continue;
        if (dm_motor_save_zero(mz->motors[i].dev.dm) != BSP_OK)
        {
            motor_zero_finish(mz, MOTOR_ZERO_RES_TX_FAIL, i);
            return;
        }
    }
    mz->phase = MOTOR_ZERO_PHASE_HW_SAVE;
    mz->phase_start_ms = now_ms;
}

static void motor_zero_step_hw_save(motor_zero_t *mz,
                                    const motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS],
                                    uint32_t now_ms)
{
    if ((uint32_t)(now_ms - mz->phase_start_ms) < mz->hw_save_wait_ms)
        return;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mz->active_mask & (1u << i)) == 0u)
            continue;
        mz->work[i].verify_base_rx = snaps[i].rx_count;
        mz->work[i].verify_ok = false;
        (void)dm_motor_disable(mz->motors[i].dev.dm);
    }

    mz->phase = MOTOR_ZERO_PHASE_HW_VERIFY;
    mz->phase_start_ms = now_ms;
    mz->last_dm_poll_ms = now_ms;
    mz->has_dm_polled = true;
}

static bool motor_zero_step_hw_verify(motor_zero_t *mz,
                                      const motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS],
                                      uint32_t now_ms)
{
    uint32_t pending_mask = 0u;
    uint8_t first_pending = MOTOR_ZERO_FAIL_NONE;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((mz->active_mask & (1u << i)) == 0u || mz->work[i].verify_ok)
            continue;

        /* 要求至少收到 2 帧设零后的有效反馈，跨越 dm_motor 的单帧毛刺拦截窗口后再判定残差。 */
        const uint32_t rx_delta = snaps[i].rx_count - mz->work[i].verify_base_rx;
        if (rx_delta >= MOTOR_ZERO_VERIFY_MIN_FRAMES &&
            fabsf(snaps[i].raw_pos_rad) <= mz->hw_verify_tol_rad)
        {
            mz->work[i].verify_ok = true;
            continue;
        }

        pending_mask |= (1u << i);
        if (first_pending == MOTOR_ZERO_FAIL_NONE)
            first_pending = i;
    }

    if (pending_mask == 0u)
    {
        for (uint8_t i = 0u; i < mz->motor_count; ++i)
        {
            if ((mz->active_mask & (1u << i)) == 0u)
                continue;
            (void)dm_motor_set_zero_offset(mz->motors[i].dev.dm, -mz->motors[i].ref_angle_rad);
            mz->calibrated_mask |= (1u << i);
        }
        motor_zero_reset_pair_peaks(mz);
        motor_zero_finish(mz, MOTOR_ZERO_RES_OK, MOTOR_ZERO_FAIL_NONE);
        return true;
    }

    if ((uint32_t)(now_ms - mz->phase_start_ms) >= mz->hw_verify_timeout_ms)
    {
        motor_zero_finish(mz, MOTOR_ZERO_RES_VERIFY_FAIL, first_pending);
        return false;
    }

    motor_zero_poll_dm_keepalive(mz, pending_mask, now_ms);
    return false;
}

bsp_status_t motor_zero_init(motor_zero_t *mz, const motor_zero_cfg_t *cfg,
                             volatile motor_zero_panel_t *panel)
{
    if (mz == NULL || cfg == NULL || panel == NULL || cfg->motors == NULL ||
        cfg->motor_count == 0u || cfg->motor_count > MOTOR_ZERO_MAX_MOTORS ||
        cfg->pair_count > MOTOR_ZERO_MAX_PAIRS)
        return BSP_ERR_INVALID_ARG;

    if (cfg->pair_count > 0u && cfg->pairs == NULL)
        return BSP_ERR_INVALID_ARG;

    for (uint8_t i = 0u; i < cfg->motor_count; ++i)
    {
        const motor_zero_entry_cfg_t *e = &cfg->motors[i];
        if (!isfinite(e->ref_angle_rad))
            return BSP_ERR_INVALID_ARG;
        if (e->type == MOTOR_ZERO_DEV_DM)
        {
            if (e->dev.dm == NULL || !e->dev.dm->initialized)
                return BSP_ERR_INVALID_ARG;
        }
        else if (e->type == MOTOR_ZERO_DEV_DJI)
        {
            if (e->dev.dji == NULL || !e->dev.dji->initialized)
                return BSP_ERR_INVALID_ARG;
        }
        else
        {
            return BSP_ERR_INVALID_ARG;
        }
    }

    for (uint8_t i = 0u; i < cfg->pair_count; ++i)
    {
        const motor_zero_pair_cfg_t *p = &cfg->pairs[i];
        if (p->left_idx >= cfg->motor_count || p->right_idx >= cfg->motor_count ||
            p->left_idx == p->right_idx || !isfinite(p->mirror_sum_rad))
            return BSP_ERR_INVALID_ARG;
    }

    memset(mz, 0, sizeof(*mz));
    memcpy(mz->motors, cfg->motors, sizeof(motor_zero_entry_cfg_t) * cfg->motor_count);
    if (cfg->pair_count > 0u)
        memcpy(mz->pairs, cfg->pairs, sizeof(motor_zero_pair_cfg_t) * cfg->pair_count);

    mz->motor_count = cfg->motor_count;
    mz->pair_count = cfg->pair_count;
    mz->store = cfg->store;
    mz->panel = panel;

    mz->settle_ms = (cfg->settle_ms > 0u) ? cfg->settle_ms : MOTOR_ZERO_DEFAULT_SETTLE_MS;
    mz->dm_poll_period_ms =
        (cfg->dm_poll_period_ms > 0u) ? cfg->dm_poll_period_ms : MOTOR_ZERO_DEFAULT_DM_POLL_MS;
    mz->hw_disable_wait_ms =
        (cfg->hw_disable_wait_ms > 0u) ? cfg->hw_disable_wait_ms : MOTOR_ZERO_DEFAULT_HW_DISABLE_MS;
    mz->hw_save_wait_ms =
        (cfg->hw_save_wait_ms > 0u) ? cfg->hw_save_wait_ms : MOTOR_ZERO_DEFAULT_HW_SAVE_MS;
    mz->hw_verify_timeout_ms = (cfg->hw_verify_timeout_ms > 0u)
                                   ? cfg->hw_verify_timeout_ms
                                   : MOTOR_ZERO_DEFAULT_HW_VERIFY_MS;
    mz->max_vel_rad_s = (isfinite(cfg->max_vel_rad_s) && cfg->max_vel_rad_s > 0.0f)
                            ? cfg->max_vel_rad_s
                            : MOTOR_ZERO_DEFAULT_MAX_VEL_RAD_S;
    mz->max_jitter_rad = (isfinite(cfg->max_jitter_rad) && cfg->max_jitter_rad > 0.0f)
                             ? cfg->max_jitter_rad
                             : MOTOR_ZERO_DEFAULT_MAX_JITTER_RAD;
    mz->hw_verify_tol_rad = (isfinite(cfg->hw_verify_tol_rad) && cfg->hw_verify_tol_rad > 0.0f)
                                ? cfg->hw_verify_tol_rad
                                : MOTOR_ZERO_DEFAULT_HW_VERIFY_TOL_RAD;

    motor_zero_clear_panel(panel);
    panel->motor_count = mz->motor_count;
    panel->pair_count = mz->pair_count;
    mz->initialized = true;
    return BSP_OK;
}

bsp_status_t motor_zero_load_store(motor_zero_t *mz)
{
    if (mz == NULL || !mz->initialized)
        return BSP_ERR_INVALID_ARG;
    if (mz->store == NULL)
        return BSP_ERR_UNSUPPORTED;

    motor_zero_store_blob_t blob;
    const bsp_status_t st = param_store_load(mz->store, &blob, sizeof(blob));
    if (st != BSP_OK)
        return st;
    if (blob.motor_count != mz->motor_count)
        return BSP_ERR_INVALID_ARG;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if ((blob.valid_mask & (1u << i)) == 0u)
            continue;

        if (mz->motors[i].type == MOTOR_ZERO_DEV_DM)
        {
            if (dm_motor_set_zero_offset(mz->motors[i].dev.dm, blob.dm_zero_offset_rad[i]) ==
                BSP_OK)
                mz->calibrated_mask |= (1u << i);
        }
        else
        {
            if (dji_motor_set_zero_ecd(mz->motors[i].dev.dji, blob.dji_zero_ecd[i]) == BSP_OK)
                mz->calibrated_mask |= (1u << i);
        }
    }

    mz->panel->store_loaded = 1u;
    return BSP_OK;
}

bsp_status_t motor_zero_save_store(motor_zero_t *mz)
{
    if (mz == NULL || !mz->initialized)
        return BSP_ERR_INVALID_ARG;
    if (mz->store == NULL)
        return BSP_ERR_UNSUPPORTED;

    motor_zero_store_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.motor_count = mz->motor_count;
    blob.valid_mask = (1u << mz->motor_count) - 1u;

    for (uint8_t i = 0u; i < mz->motor_count; ++i)
    {
        if (mz->motors[i].type == MOTOR_ZERO_DEV_DM)
            blob.dm_zero_offset_rad[i] = mz->motors[i].dev.dm->cfg.zero_offset_rad;
        else
            blob.dji_zero_ecd[i] = mz->motors[i].dev.dji->cfg.zero_ecd;
    }

    const bsp_status_t st = param_store_save(mz->store, &blob, sizeof(blob));
    if (st == BSP_OK)
        mz->panel->store_loaded = 1u;
    return st;
}

bool motor_zero_is_armed(const motor_zero_t *mz)
{
    if (mz == NULL || !mz->initialized || mz->panel == NULL)
        return false;
    return mz->panel->arm_magic == MOTOR_ZERO_ARM_MAGIC;
}

void motor_zero_poll(motor_zero_t *mz, uint32_t now_ms)
{
    if (mz == NULL || !mz->initialized)
        return;

    const bool armed = (mz->panel->arm_magic == MOTOR_ZERO_ARM_MAGIC);
    if (!armed)
    {
        mz->has_dm_polled = false;
        if (mz->phase != MOTOR_ZERO_PHASE_IDLE)
            motor_zero_finish(mz, MOTOR_ZERO_RES_NOT_ARMED, MOTOR_ZERO_FAIL_NONE);
    }

    motor_zero_snap_t snaps[MOTOR_ZERO_MAX_MOTORS];
    motor_zero_capture_snapshots(mz, snaps);

    motor_zero_handle_cmd(mz, armed, now_ms);

    bool need_resnapshot = false;
    if (armed)
    {
        switch (mz->phase)
        {
        case MOTOR_ZERO_PHASE_IDLE:
            motor_zero_poll_dm_keepalive(mz, (1u << mz->motor_count) - 1u, now_ms);
            break;

        case MOTOR_ZERO_PHASE_SETTLE:
            motor_zero_poll_dm_keepalive(mz, (1u << mz->motor_count) - 1u, now_ms);
            need_resnapshot = motor_zero_step_settle(mz, snaps, now_ms);
            break;

        case MOTOR_ZERO_PHASE_HW_DISABLE:
            motor_zero_step_hw_disable(mz, now_ms);
            break;

        case MOTOR_ZERO_PHASE_HW_SAVE:
            motor_zero_step_hw_save(mz, snaps, now_ms);
            break;

        case MOTOR_ZERO_PHASE_HW_VERIFY:
            need_resnapshot = motor_zero_step_hw_verify(mz, snaps, now_ms);
            break;

        default:
            motor_zero_finish(mz, MOTOR_ZERO_RES_IDLE, MOTOR_ZERO_FAIL_NONE);
            break;
        }
    }

    if (need_resnapshot)
        motor_zero_capture_snapshots(mz, snaps);

    motor_zero_sync_panel(mz, snaps, armed);
}
