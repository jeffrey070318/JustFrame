/**
 * @file shoot_control.c
 * @brief 发射机构控制、掉速检弹、弹速闭环微调、低余热降频与点射状态机实现。
 */

#include "shoot_control.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool shoot_ctrl_init(shoot_ctrl_t *sc, const shoot_ctrl_cfg_t *cfg)
{
    if (sc == NULL || cfg == NULL || cfg->fric_target_rad_s <= 0.0f)
        return false;

    memset(sc, 0, sizeof(*sc));
    sc->cfg = *cfg;
    if (sc->cfg.heat_per_bullet <= 0.0f)
        sc->cfg.heat_per_bullet = 10.0f;
    if (sc->cfg.unjam_duration_ms == 0u)
        sc->cfg.unjam_duration_ms = 120u;
    if (sc->cfg.jam_detect_ms == 0u)
        sc->cfg.jam_detect_ms = 150u;
    if (sc->cfg.max_unjam_retries == 0u)
        sc->cfg.max_unjam_retries = 3u;
    if (sc->cfg.fric_drop_cooldown_ms == 0u)
        sc->cfg.fric_drop_cooldown_ms = 40u;
    if (sc->cfg.heat_throttle_min_ratio <= 0.0f || sc->cfg.heat_throttle_min_ratio > 1.0f)
        sc->cfg.heat_throttle_min_ratio = 0.25f;

    sc->state = SHOOT_STATE_IDLE;
    sc->initialized = true;
    return true;
}

void shoot_ctrl_clear_fault(shoot_ctrl_t *sc)
{
    if (sc == NULL || !sc->initialized)
        return;
    sc->state = SHOOT_STATE_IDLE;
    sc->jam_timer_ms = 0u;
    sc->unjam_timer_ms = 0u;
    sc->unjam_retries = 0u;
    sc->burst_remaining = 0u;
}

void shoot_ctrl_request_burst(shoot_ctrl_t *sc, uint16_t count)
{
    if (sc == NULL || !sc->initialized || count == 0u)
        return;
    const uint32_t sum = (uint32_t)sc->burst_remaining + (uint32_t)count;
    sc->burst_remaining = (sum > UINT16_MAX) ? UINT16_MAX : (uint16_t)sum;
}

void shoot_ctrl_cancel_burst(shoot_ctrl_t *sc)
{
    if (sc == NULL || !sc->initialized)
        return;
    sc->burst_remaining = 0u;
}

bool shoot_ctrl_step(shoot_ctrl_t *sc, const shoot_ctrl_in_t *in, float dt_s, shoot_ctrl_out_t *out)
{
    if (sc == NULL || !sc->initialized || in == NULL || out == NULL || !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    const uint32_t dt_ms = (uint32_t)(dt_s * 1000.0f + 0.5f);

    /* 基于裁判 0x0207 实测弹速闭环微调摩擦轮目标转速，限制微调幅值防跑飞。 */
    if (in->bullet_speed_valid && isfinite(in->bullet_speed_m_s) &&
        in->bullet_speed_m_s > 0.0f && sc->cfg.bullet_speed_target_m_s > 0.0f &&
        sc->cfg.bullet_speed_kp > 0.0f && sc->cfg.fric_trim_max_rad_s > 0.0f)
    {
        const float err_v = sc->cfg.bullet_speed_target_m_s - in->bullet_speed_m_s;
        sc->fric_trim_rad_s = math_abs_clamp(sc->fric_trim_rad_s + sc->cfg.bullet_speed_kp * err_v,
                                             sc->cfg.fric_trim_max_rad_s);
    }

    const float fric_target_eff = fmaxf(0.0f, sc->cfg.fric_target_rad_s + sc->fric_trim_rad_s);

    /* 摩擦轮掉速发弹检测（仅在发弹态且过消抖冷却期后触发）。 */
    if (sc->fric_drop_cool_ms > dt_ms)
        sc->fric_drop_cool_ms -= dt_ms;
    else
        sc->fric_drop_cool_ms = 0u;

    bool fric_drop_shot = false;
    if (sc->state == SHOOT_STATE_FIRING && sc->cfg.fric_drop_detect_rad_s > 0.0f &&
        sc->fric_drop_cool_ms == 0u &&
        (fric_target_eff - in->fric_meas_rad_s) >= sc->cfg.fric_drop_detect_rad_s)
    {
        fric_drop_shot = true;
        sc->fric_drop_cool_ms = sc->cfg.fric_drop_cooldown_ms;
    }

    const bool shot_detected = in->bullet_fired_event || fric_drop_shot;
    if (shot_detected)
    {
        sc->total_fired_count++;
        if (sc->burst_remaining > 0u)
            sc->burst_remaining--;
    }

    /* 本地热量冷却与发弹累加，并向上与裁判热量取保守最大值防超热扣血。 */
    sc->local_heat = fmaxf(0.0f, sc->local_heat - fmaxf(0.0f, in->cooling_rate_per_s) * dt_s);
    if (shot_detected)
        sc->local_heat += sc->cfg.heat_per_bullet;
    if (in->referee_heat_valid)
        sc->local_heat = fmaxf(sc->local_heat, in->referee_heat);

    const float remain_heat = in->heat_limit - sc->local_heat - sc->cfg.heat_margin;
    const bool heat_ok = (in->heat_limit <= 0.0f) || (remain_heat >= sc->cfg.heat_per_bullet);

    /* 低余热连续降频：剩余热量低于 heat_throttle_start 时平滑衰减拨弹转速，减少硬截断顿挫。 */
    float feed_scale = 1.0f;
    if (in->heat_limit > 0.0f && sc->cfg.heat_throttle_start > sc->cfg.heat_per_bullet &&
        remain_heat < sc->cfg.heat_throttle_start)
    {
        const float span = sc->cfg.heat_throttle_start - sc->cfg.heat_per_bullet;
        const float t = math_clamp((remain_heat - sc->cfg.heat_per_bullet) / span, 0.0f, 1.0f);
        feed_scale = math_lerp(sc->cfg.heat_throttle_min_ratio, 1.0f, t);
    }

    /* 摩擦轮斜坡转速规划。 */
    const float fric_goal = (in->fric_enable && sc->state != SHOOT_STATE_FAULT)
                                ? fric_target_eff
                                : 0.0f;
    if (sc->cfg.fric_ramp_rad_s2 > 0.0f)
    {
        const float step = sc->cfg.fric_ramp_rad_s2 * dt_s;
        sc->fric_ref_rad_s += math_abs_clamp(fric_goal - sc->fric_ref_rad_s, step);
    }
    else
    {
        sc->fric_ref_rad_s = fric_goal;
    }

    const bool fric_ready = in->fric_enable &&
                            (fabsf(in->fric_meas_rad_s - fric_target_eff) <= sc->cfg.fric_ready_tol_rad_s);
    const bool want_fire = in->fire_req || (sc->burst_remaining > 0u);

    float feeder_ref = 0.0f;

    if (sc->state == SHOOT_STATE_FAULT)
    {
        feeder_ref = 0.0f;
    }
    else if (!in->fric_enable)
    {
        sc->state = SHOOT_STATE_IDLE;
        sc->jam_timer_ms = 0u;
        sc->unjam_timer_ms = 0u;
        sc->unjam_retries = 0u;
        sc->burst_remaining = 0u;
        feeder_ref = 0.0f;
    }
    else if (sc->state == SHOOT_STATE_UNJAM)
    {
        feeder_ref = sc->cfg.unjam_vel_rad_s;
        sc->unjam_timer_ms += dt_ms;
        if (sc->unjam_timer_ms >= sc->cfg.unjam_duration_ms)
        {
            sc->unjam_timer_ms = 0u;
            sc->jam_timer_ms = 0u;
            sc->state = fric_ready ? SHOOT_STATE_READY : SHOOT_STATE_SPINUP;
        }
    }
    else if (!fric_ready)
    {
        sc->state = SHOOT_STATE_SPINUP;
        sc->jam_timer_ms = 0u;
        feeder_ref = 0.0f;
    }
    else if (want_fire && heat_ok)
    {
        sc->state = SHOOT_STATE_FIRING;
        feeder_ref = sc->cfg.feed_vel_rad_s * feed_scale;

        /* 堵转判定：电流超阈值且拨弹转速低迷。 */
        const bool jammed = (fabsf(in->feeder_current) >= sc->cfg.jam_current_th) &&
                            (fabsf(in->feeder_vel_rad_s) <= sc->cfg.jam_vel_th_rad_s);
        if (jammed)
        {
            sc->jam_timer_ms += dt_ms;
            if (sc->jam_timer_ms >= sc->cfg.jam_detect_ms)
            {
                sc->jam_timer_ms = 0u;
                sc->unjam_retries += 1u;
                if (sc->unjam_retries > sc->cfg.max_unjam_retries)
                {
                    sc->state = SHOOT_STATE_FAULT;
                    sc->burst_remaining = 0u;
                    feeder_ref = 0.0f;
                }
                else
                {
                    sc->state = SHOOT_STATE_UNJAM;
                    sc->unjam_timer_ms = 0u;
                    feeder_ref = sc->cfg.unjam_vel_rad_s;
                }
            }
        }
        else
        {
            sc->jam_timer_ms = 0u;
            sc->unjam_retries = 0u;
        }
    }
    else
    {
        sc->state = SHOOT_STATE_READY;
        sc->jam_timer_ms = 0u;
        feeder_ref = 0.0f;
    }

    out->state = sc->state;
    out->fric_ref_rad_s = sc->fric_ref_rad_s;
    out->feeder_ref_rad_s = feeder_ref;
    out->local_heat = sc->local_heat;
    out->fric_trim_rad_s = sc->fric_trim_rad_s;
    out->heat_allow_fire = heat_ok;
    out->shot_detected = shot_detected;
    out->unjam_count = sc->unjam_retries;
    out->burst_remaining = sc->burst_remaining;
    out->total_fired_count = sc->total_fired_count;
    return true;
}
