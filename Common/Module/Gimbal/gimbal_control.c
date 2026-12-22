/**
 * @file gimbal_control.c
 * @brief 单 Yaw 与大小 Yaw 云台级联闭环、惯性系限位映射、解耦前馈与降级保护实现。
 */

#include "gimbal_control.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float gimbal_pid_step_ff(pid_t *pid, float ref, float meas, float ff, float dt_s)
{
    const float err = (pid->cfg.error_period > 0.0f)
                          ? math_angle_diff_rad(ref, meas)
                          : (ref - meas);
    const pid_input_t in = {
        .measure = meas,
        .ref = ref,
        .dt_s = dt_s,
        .feedforward = ff,
        .schedule = fabsf(err)
    };
    return pid_step(pid, &in);
}

static bool gimbal_step_dual_yaw(gimbal_ctrl_t *g, const gimbal_ctrl_in_t *in,
                                 gimbal_mode_t active, bool use_imu, bool prev_use_imu,
                                 float small_yaw_rel, float big_yaw_enc, float big_yaw_world,
                                 float yaw_meas, float yaw_vel_meas, float dt_s,
                                 gimbal_ctrl_out_t *out)
{
    const gimbal_big_yaw_mode_t big_mode = in->big_yaw_mode;
    const bool enc_follow = (!use_imu && big_mode == GIMBAL_BIG_YAW_FOLLOW_SMALL);
    const bool prev_enc_follow = (!prev_use_imu && g->last_big_yaw_mode == GIMBAL_BIG_YAW_FOLLOW_SMALL);
    const bool big_uses_world = (use_imu && big_mode != GIMBAL_BIG_YAW_LOCK_CHASSIS);
    const float big_meas = big_uses_world ? big_yaw_world : big_yaw_enc;

    const bool frame_changed = (g->last_active_mode == GIMBAL_MODE_RELAX || prev_use_imu != use_imu);
    const bool big_mode_changed = (g->last_big_yaw_mode != big_mode);

    /* 控制坐标系或大 Yaw 模式切换时对齐目标并清历史，防止阶跃甩头。 */
    if (frame_changed || enc_follow != prev_enc_follow)
    {
        g->yaw_ref_rad = yaw_meas;
        pid_reset(&g->yaw_angle_pid, yaw_meas);
        pid_reset(&g->yaw_vel_pid, yaw_vel_meas);
    }
    if (frame_changed || big_mode_changed)
    {
        g->big_yaw_ref_rad = big_meas;
        pid_reset(&g->big_yaw_angle_pid, big_meas);
        if (g->has_big_yaw_vel_pid)
            pid_reset(&g->big_yaw_vel_pid, in->big_yaw_enc_vel_rad_s);
    }
    g->last_active_mode = active;
    g->last_big_yaw_mode = big_mode;

    const bool has_small_limit = (g->cfg.small_yaw_max_rad > g->cfg.small_yaw_min_rad);
    const bool use_delta = (in->use_delta_target && active != GIMBAL_MODE_AUTO_AIM);
    const float follow_center = has_small_limit
                                    ? math_clamp(g->cfg.big_yaw_follow_offset_rad,
                                                 g->cfg.small_yaw_min_rad, g->cfg.small_yaw_max_rad)
                                    : math_wrap_rad(g->cfg.big_yaw_follow_offset_rad);
    const float yaw_v_ff = isfinite(in->yaw_vel_ff_rad_s) ? in->yaw_vel_ff_rad_s : 0.0f;
    const float yaw_a_ff = isfinite(in->yaw_acc_ff_rad_s2) ? in->yaw_acc_ff_rad_s2 : 0.0f;
    const float big_v_ff = isfinite(in->big_yaw_vel_ff_rad_s) ? in->big_yaw_vel_ff_rad_s : 0.0f;
    const float big_a_ff = isfinite(in->big_yaw_acc_ff_rad_s2) ? in->big_yaw_acc_ff_rad_s2 : 0.0f;
    const float chassis_wz = isfinite(in->chassis_wz_rad_s) ? in->chassis_wz_rad_s : 0.0f;
    const float big_torque_meas = isfinite(in->big_yaw_torque_meas) ? in->big_yaw_torque_meas : 0.0f;

    float small_yaw_eff_ref = follow_center;
    float small_yaw_v_ff_eff = 0.0f;
    bool small_yaw_limited = false;

    if (enc_follow)
    {
        /* ENCODER 降级跟随模式：小 Yaw 回中，大 Yaw 接管 360° 偏航跟踪。 */
        g->yaw_ref_rad = follow_center;
    }
    if (!enc_follow)
    {
        g->yaw_ref_rad = use_delta ? math_wrap_rad(g->yaw_ref_rad + in->yaw_target_rad)
                                   : math_wrap_rad(in->yaw_target_rad);
        small_yaw_eff_ref = g->yaw_ref_rad;
        small_yaw_v_ff_eff = yaw_v_ff;

        /* 将小 Yaw 相对大 Yaw 的机械限位映射到当前控制系，防止越界与外环积分饱和。 */
        if (has_small_limit)
        {
            const float win_origin = use_imu ? big_yaw_world : 0.0f;
            const float delta_des = math_angle_diff_rad(g->yaw_ref_rad, win_origin);
            const float delta_clamped =
                math_clamp(delta_des, g->cfg.small_yaw_min_rad, g->cfg.small_yaw_max_rad);
            small_yaw_limited = (delta_clamped != delta_des);
            small_yaw_eff_ref = math_wrap_rad(win_origin + delta_clamped);

            const bool push_outward =
                (delta_des > g->cfg.small_yaw_max_rad && yaw_v_ff > 0.0f) ||
                (delta_des < g->cfg.small_yaw_min_rad && yaw_v_ff < 0.0f);
            if (small_yaw_limited && push_outward)
                small_yaw_v_ff_eff = 0.0f;

            /* 非跟随模式下增量目标随限位回夹，避免反向拨杆出现死行程。 */
            if (use_delta && big_mode != GIMBAL_BIG_YAW_FOLLOW_SMALL)
                g->yaw_ref_rad = small_yaw_eff_ref;
        }
    }

    const float small_yaw_angle_vel_ref =
        gimbal_pid_step_ff(&g->yaw_angle_pid, small_yaw_eff_ref, yaw_meas,
                           small_yaw_v_ff_eff, dt_s);

    float big_yaw_eff_ref = g->big_yaw_ref_rad;
    float big_yaw_outer_ff = 0.0f;

    if (enc_follow)
    {
        g->big_yaw_ref_rad = use_delta ? math_wrap_rad(g->big_yaw_ref_rad + in->yaw_target_rad)
                                       : math_wrap_rad(in->yaw_target_rad);
        big_yaw_eff_ref = g->big_yaw_ref_rad;
        big_yaw_outer_ff = yaw_v_ff;
    }
    if (!enc_follow && big_mode == GIMBAL_BIG_YAW_FOLLOW_SMALL)
    {
        /* ref - big_yaw_world == wrap(small_yaw_rel - follow_offset)，既保持归中误差又保留大 Yaw 实测阻尼。 */
        big_yaw_eff_ref = math_wrap_rad(yaw_meas - g->cfg.big_yaw_follow_offset_rad);
        g->big_yaw_ref_rad = big_yaw_eff_ref;
        const float small_to_big_src = small_yaw_angle_vel_ref + (yaw_v_ff - small_yaw_v_ff_eff);
        big_yaw_outer_ff = g->cfg.small_to_big_vel_ff_gain * small_to_big_src;
    }
    if (!enc_follow && big_mode == GIMBAL_BIG_YAW_INDEPENDENT)
    {
        const bool big_delta = (in->big_yaw_use_delta && active != GIMBAL_MODE_AUTO_AIM);
        g->big_yaw_ref_rad = big_delta ? math_wrap_rad(g->big_yaw_ref_rad + in->big_yaw_target_rad)
                                       : math_wrap_rad(in->big_yaw_target_rad);
        big_yaw_eff_ref = g->big_yaw_ref_rad;
        big_yaw_outer_ff = big_v_ff;
    }
    if (!enc_follow && big_mode == GIMBAL_BIG_YAW_LOCK_CHASSIS)
    {
        g->big_yaw_ref_rad = math_wrap_rad(in->big_yaw_target_rad);
        big_yaw_eff_ref = g->big_yaw_ref_rad;
        big_yaw_outer_ff = 0.0f;
    }

    const float big_yaw_outer_vel =
        gimbal_pid_step_ff(&g->big_yaw_angle_pid, big_yaw_eff_ref, big_meas,
                           big_yaw_outer_ff, dt_s);

    /* 世界系闭环下减去底盘自旋 wz，使大 Yaw 相对惯性空间稳向。 */
    const float wz_comp = big_uses_world ? (g->cfg.big_yaw_chassis_wz_ff_gain * chassis_wz) : 0.0f;
    float big_yaw_motor_vel_ref = big_yaw_outer_vel - wz_comp;
    if (g->cfg.big_yaw_max_vel_rad_s > 0.0f)
        big_yaw_motor_vel_ref = math_abs_clamp(big_yaw_motor_vel_ref, g->cfg.big_yaw_max_vel_rad_s);

    /* 还原大 Yaw 限幅后的实际世界角速度，供大->小惯性解耦前馈使用。 */
    const float big_yaw_world_vel_eff =
        !use_imu ? 0.0f
                 : (big_uses_world ? (big_yaw_motor_vel_ref + wz_comp)
                                   : (big_yaw_motor_vel_ref + chassis_wz));

    const float big_yaw_ff = g->cfg.big_yaw_inertia_kg_m2 * big_a_ff +
                             g->cfg.big_yaw_damping_nm_s * big_yaw_motor_vel_ref;
    float big_yaw_out = g->has_big_yaw_vel_pid
                            ? gimbal_pid_step_ff(&g->big_yaw_vel_pid, big_yaw_motor_vel_ref,
                                                 in->big_yaw_enc_vel_rad_s, big_yaw_ff, dt_s)
                            : big_yaw_ff;
    if (g->cfg.big_yaw_max_out > 0.0f)
        big_yaw_out = math_abs_clamp(big_yaw_out, g->cfg.big_yaw_max_out);

    const float small_yaw_vel_ref =
        small_yaw_angle_vel_ref + g->cfg.big_to_small_vel_ff_gain * big_yaw_world_vel_eff;
    const float small_yaw_ff = g->cfg.yaw_inertia_kg_m2 * yaw_a_ff +
                               g->cfg.yaw_damping_nm_s * small_yaw_vel_ref +
                               g->cfg.big_to_small_torque_ff_gain * big_torque_meas;
    float small_yaw_out =
        gimbal_pid_step_ff(&g->yaw_vel_pid, small_yaw_vel_ref, yaw_vel_meas, small_yaw_ff, dt_s);
    if (g->cfg.yaw_max_out > 0.0f)
        small_yaw_out = math_abs_clamp(small_yaw_out, g->cfg.yaw_max_out);

    /* 硬限位兜底：触达边界时切断继续向外推的力矩，允许反向回拉脱困。 */
    if (has_small_limit &&
        ((small_yaw_rel >= g->cfg.small_yaw_max_rad && small_yaw_out > 0.0f) ||
         (small_yaw_rel <= g->cfg.small_yaw_min_rad && small_yaw_out < 0.0f)))
    {
        small_yaw_out = 0.0f;
        small_yaw_limited = true;
    }

    out->yaw_ref_rad = small_yaw_eff_ref;
    out->yaw_vel_ref_rad_s = small_yaw_vel_ref;
    out->yaw_out = small_yaw_out;
    out->big_yaw_ref_rad = big_yaw_eff_ref;
    out->big_yaw_vel_ref_rad_s = big_yaw_motor_vel_ref;
    out->big_yaw_out = big_yaw_out;
    out->small_yaw_limited = small_yaw_limited;
    return true;
}

bool gimbal_ctrl_init(gimbal_ctrl_t *g, const gimbal_ctrl_cfg_t *cfg)
{
    if (g == NULL || cfg == NULL ||
        (cfg->yaw_type != GIMBAL_YAW_SINGLE && cfg->yaw_type != GIMBAL_YAW_DUAL))
        return false;

    memset(g, 0, sizeof(*g));
    g->cfg = *cfg;

    /* Yaw 外环强制启用 2*pi 周期误差环绕（调用方未填时自动补齐）。 */
    pid_cfg_t yaw_ang_cfg = cfg->yaw_angle_pid;
    if (yaw_ang_cfg.error_period <= 0.0f)
        yaw_ang_cfg.error_period = MATH_TWO_PI;

    if (!pid_init(&g->yaw_angle_pid, &yaw_ang_cfg) ||
        !pid_init(&g->yaw_vel_pid, &cfg->yaw_vel_pid) ||
        !pid_init(&g->pitch_angle_pid, &cfg->pitch_angle_pid) ||
        !pid_init(&g->pitch_vel_pid, &cfg->pitch_vel_pid))
        return false;

    if (cfg->yaw_type == GIMBAL_YAW_DUAL)
    {
        pid_cfg_t big_ang_cfg = cfg->big_yaw_angle_pid;
        if (big_ang_cfg.error_period <= 0.0f)
            big_ang_cfg.error_period = MATH_TWO_PI;
        if (!pid_init(&g->big_yaw_angle_pid, &big_ang_cfg))
            return false;

        const bool has_big_vel =
            (cfg->big_yaw_vel_pid.kp != 0.0f) || (cfg->big_yaw_vel_pid.ki != 0.0f) ||
            (cfg->big_yaw_vel_pid.kd != 0.0f) ||
            (cfg->big_yaw_vel_pid.gain.source != PID_GAIN_FIXED);
        if (has_big_vel)
        {
            if (!pid_init(&g->big_yaw_vel_pid, &cfg->big_yaw_vel_pid))
                return false;
            g->has_big_yaw_vel_pid = true;
        }
    }

    g->last_active_mode = GIMBAL_MODE_RELAX;
    g->last_big_yaw_mode = GIMBAL_BIG_YAW_FOLLOW_SMALL;
    g->initialized = true;
    return true;
}

void gimbal_ctrl_reset(gimbal_ctrl_t *g, float yaw_rad, float pitch_rad)
{
    if (g == NULL || !g->initialized)
        return;

    g->yaw_ref_rad = math_wrap_rad(yaw_rad);
    g->pitch_ref_rad = isfinite(pitch_rad) ? pitch_rad : 0.0f;
    pid_reset(&g->yaw_angle_pid, g->yaw_ref_rad);
    pid_reset(&g->yaw_vel_pid, 0.0f);
    pid_reset(&g->pitch_angle_pid, g->pitch_ref_rad);
    pid_reset(&g->pitch_vel_pid, 0.0f);

    if (g->cfg.yaw_type == GIMBAL_YAW_DUAL)
    {
        g->big_yaw_ref_rad = g->yaw_ref_rad;
        pid_reset(&g->big_yaw_angle_pid, g->big_yaw_ref_rad);
        if (g->has_big_yaw_vel_pid)
            pid_reset(&g->big_yaw_vel_pid, 0.0f);
    }

    g->last_active_mode = GIMBAL_MODE_RELAX;
    g->last_big_yaw_mode = GIMBAL_BIG_YAW_FOLLOW_SMALL;
}

bool gimbal_ctrl_step(gimbal_ctrl_t *g, const gimbal_ctrl_in_t *in, float dt_s,
                      gimbal_ctrl_out_t *out)
{
    if (g == NULL || !g->initialized || in == NULL || out == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    const bool is_dual = (g->cfg.yaw_type == GIMBAL_YAW_DUAL);
    if (is_dual && in->big_yaw_mode != GIMBAL_BIG_YAW_FOLLOW_SMALL &&
        in->big_yaw_mode != GIMBAL_BIG_YAW_INDEPENDENT &&
        in->big_yaw_mode != GIMBAL_BIG_YAW_LOCK_CHASSIS)
        return false;

    memset(out, 0, sizeof(*out));

    const bool req_imu = (in->mode == GIMBAL_MODE_IMU || in->mode == GIMBAL_MODE_AUTO_AIM);
    const bool imu_fallback = req_imu && !in->imu_valid;
    const gimbal_mode_t active = imu_fallback ? GIMBAL_MODE_ENCODER : in->mode;
    const bool use_imu = (active == GIMBAL_MODE_IMU || active == GIMBAL_MODE_AUTO_AIM);

    const float small_yaw_rel = is_dual ? math_angle_diff_rad(in->yaw_enc_rad, g->cfg.small_yaw_zero_rad)
                                        : math_wrap_rad(in->yaw_enc_rad);
    const float big_yaw_enc = math_wrap_rad(in->big_yaw_enc_rad);
    const float yaw_imu = math_wrap_rad(in->yaw_imu_rad);
    const float big_yaw_world = use_imu ? math_angle_diff_rad(yaw_imu, small_yaw_rel) : big_yaw_enc;

    const float yaw_meas = use_imu ? yaw_imu : small_yaw_rel;
    const float pitch_meas = use_imu ? in->pitch_imu_rad : in->pitch_enc_rad;
    const float yaw_vel_meas = use_imu ? in->yaw_gyro_rad_s : in->yaw_enc_vel_rad_s;
    const float pitch_vel_meas = use_imu ? in->pitch_gyro_rad_s : in->pitch_enc_vel_rad_s;

    /* 机体系 Pitch 机械限位按实时 (pitch_imu - pitch_enc) 映射到惯性系，坡道不撞限位且不丢行程。 */
    const bool has_pitch_limit = (g->cfg.pitch_max_rad > g->cfg.pitch_min_rad);
    const float pitch_offset = use_imu ? (in->pitch_imu_rad - in->pitch_enc_rad) : 0.0f;
    const float pitch_lo = g->cfg.pitch_min_rad + pitch_offset;
    const float pitch_hi = g->cfg.pitch_max_rad + pitch_offset;

    out->active_mode = active;
    out->imu_fallback = imu_fallback;
    out->pitch_min_active_rad = pitch_lo;
    out->pitch_max_active_rad = pitch_hi;
    if (is_dual)
    {
        out->small_yaw_rel_rad = small_yaw_rel;
        out->big_yaw_world_rad = big_yaw_world;
    }

    if (active == GIMBAL_MODE_RELAX)
    {
        gimbal_ctrl_reset(g, yaw_meas, pitch_meas);
        if (is_dual)
        {
            g->big_yaw_ref_rad = big_yaw_world;
            pid_reset(&g->big_yaw_angle_pid, big_yaw_world);
            out->big_yaw_ref_rad = g->big_yaw_ref_rad;
        }
        out->yaw_ref_rad = g->yaw_ref_rad;
        out->pitch_ref_rad = g->pitch_ref_rad;
        return true;
    }

    const bool prev_use_imu =
        (g->last_active_mode == GIMBAL_MODE_IMU || g->last_active_mode == GIMBAL_MODE_AUTO_AIM);

    /* Pitch 闭环在单/双 Yaw 构型下完全一致。 */
    if (g->last_active_mode == GIMBAL_MODE_RELAX || prev_use_imu != use_imu)
    {
        g->pitch_ref_rad = pitch_meas;
        pid_reset(&g->pitch_angle_pid, pitch_meas);
        pid_reset(&g->pitch_vel_pid, pitch_vel_meas);
    }

    const bool use_delta = (in->use_delta_target && active != GIMBAL_MODE_AUTO_AIM);
    g->pitch_ref_rad = use_delta ? (g->pitch_ref_rad + in->pitch_target_rad) : in->pitch_target_rad;
    if (has_pitch_limit)
        g->pitch_ref_rad = math_clamp(g->pitch_ref_rad, pitch_lo, pitch_hi);

    const float pitch_v_ff = isfinite(in->pitch_vel_ff_rad_s) ? in->pitch_vel_ff_rad_s : 0.0f;
    const float pitch_a_ff = isfinite(in->pitch_acc_ff_rad_s2) ? in->pitch_acc_ff_rad_s2 : 0.0f;
    const float pitch_vel_ref =
        gimbal_pid_step_ff(&g->pitch_angle_pid, g->pitch_ref_rad, pitch_meas, pitch_v_ff, dt_s);
    const float pitch_grav_ff =
        g->cfg.pitch_gravity_nm * cosf(pitch_meas + g->cfg.pitch_gravity_offset_rad);
    const float pitch_ff = pitch_grav_ff +
                           g->cfg.pitch_inertia_kg_m2 * pitch_a_ff +
                           g->cfg.pitch_damping_nm_s * pitch_vel_ref;
    float pitch_out =
        gimbal_pid_step_ff(&g->pitch_vel_pid, pitch_vel_ref, pitch_vel_meas, pitch_ff, dt_s);
    if (g->cfg.pitch_max_out > 0.0f)
        pitch_out = math_abs_clamp(pitch_out, g->cfg.pitch_max_out);

    out->pitch_ref_rad = g->pitch_ref_rad;
    out->pitch_vel_ref_rad_s = pitch_vel_ref;
    out->pitch_out = pitch_out;

    if (is_dual)
    {
        return gimbal_step_dual_yaw(g, in, active, use_imu, prev_use_imu,
                                    small_yaw_rel, big_yaw_enc, big_yaw_world,
                                    yaw_meas, yaw_vel_meas, dt_s, out);
    }

    if (g->last_active_mode == GIMBAL_MODE_RELAX || prev_use_imu != use_imu)
    {
        g->yaw_ref_rad = yaw_meas;
        pid_reset(&g->yaw_angle_pid, yaw_meas);
        pid_reset(&g->yaw_vel_pid, yaw_vel_meas);
    }
    g->last_active_mode = active;

    g->yaw_ref_rad = use_delta ? math_wrap_rad(g->yaw_ref_rad + in->yaw_target_rad)
                               : math_wrap_rad(in->yaw_target_rad);

    const float yaw_v_ff = isfinite(in->yaw_vel_ff_rad_s) ? in->yaw_vel_ff_rad_s : 0.0f;
    const float yaw_a_ff = isfinite(in->yaw_acc_ff_rad_s2) ? in->yaw_acc_ff_rad_s2 : 0.0f;
    const float yaw_vel_ref =
        gimbal_pid_step_ff(&g->yaw_angle_pid, g->yaw_ref_rad, yaw_meas, yaw_v_ff, dt_s);
    const float yaw_ff = g->cfg.yaw_inertia_kg_m2 * yaw_a_ff +
                         g->cfg.yaw_damping_nm_s * yaw_vel_ref;
    float yaw_out =
        gimbal_pid_step_ff(&g->yaw_vel_pid, yaw_vel_ref, yaw_vel_meas, yaw_ff, dt_s);
    if (g->cfg.yaw_max_out > 0.0f)
        yaw_out = math_abs_clamp(yaw_out, g->cfg.yaw_max_out);

    out->yaw_ref_rad = g->yaw_ref_rad;
    out->yaw_vel_ref_rad_s = yaw_vel_ref;
    out->yaw_out = yaw_out;
    return true;
}
