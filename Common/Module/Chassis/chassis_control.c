/**
 * @file chassis_control.c
 * @brief 硬件无关轮式底盘通用控制编排实现。
 */

#include "chassis_control.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool chassis_init_kinematics(chassis_ctrl_t *ch, const chassis_ctrl_cfg_t *cfg)
{
    switch (cfg->kin_type)
    {
    case CHASSIS_KIN_OMNI4:
        ch->wheel_count = 4u;
        return omni4_init(&ch->kin.omni4, &cfg->kin.omni4);
    case CHASSIS_KIN_OMNI3:
        ch->wheel_count = 3u;
        return omni3_init(&ch->kin.omni3, &cfg->kin.omni3);
    case CHASSIS_KIN_MECANUM:
        ch->wheel_count = 4u;
        return mecanum_init(&ch->kin.mecanum, &cfg->kin.mecanum);
    case CHASSIS_KIN_SWERVE:
        ch->wheel_count = 4u;
        return swerve_init(&ch->kin.swerve, &cfg->kin.swerve);
    case CHASSIS_KIN_DIFFERENTIAL:
        ch->wheel_count = 2u;
        return diff_kin_init(&ch->kin.diff, &cfg->kin.diff);
    default:
        return false;
    }
}

static bool chassis_solve_inverse(const chassis_ctrl_t *ch, float vx, float vy, float wz,
                                  const float *cur_steer, float wheel_out[CHASSIS_MAX_WHEELS],
                                  float steer_out[CHASSIS_MAX_WHEELS], float *scale_out)
{
    memset(wheel_out, 0, sizeof(float) * CHASSIS_MAX_WHEELS);
    memset(steer_out, 0, sizeof(float) * CHASSIS_MAX_WHEELS);
    float scale = 1.0f;
    bool ok = false;

    switch (ch->cfg.kin_type)
    {
    case CHASSIS_KIN_OMNI4:
        ok = omni4_inverse(&ch->kin.omni4, vx, vy, wz, wheel_out, &scale);
        break;
    case CHASSIS_KIN_OMNI3:
        ok = omni3_inverse(&ch->kin.omni3, vx, vy, wz, wheel_out, &scale);
        break;
    case CHASSIS_KIN_MECANUM:
        ok = mecanum_inverse(&ch->kin.mecanum, vx, vy, wz, wheel_out, &scale);
        break;
    case CHASSIS_KIN_SWERVE:
        ok = swerve_inverse(&ch->kin.swerve, vx, vy, wz, cur_steer, steer_out, wheel_out, &scale);
        break;
    case CHASSIS_KIN_DIFFERENTIAL:
        ok = diff_kin_inverse(&ch->kin.diff, vx, wz, &wheel_out[0], &wheel_out[1], &scale);
        break;
    default:
        return false;
    }

    if (scale_out != NULL)
        *scale_out = scale;
    return ok;
}

bool chassis_ctrl_init(chassis_ctrl_t *ch, const chassis_ctrl_cfg_t *cfg)
{
    if (ch == NULL || cfg == NULL)
        return false;

    memset(ch, 0, sizeof(*ch));
    ch->cfg = *cfg;

    if (!chassis_init_kinematics(ch, cfg))
        return false;

    if (ch->cfg.decel_xy_m_s2 <= 0.0f)
        ch->cfg.decel_xy_m_s2 = ch->cfg.accel_xy_m_s2;
    if (ch->cfg.decel_wz_rad_s2 <= 0.0f)
        ch->cfg.decel_wz_rad_s2 = ch->cfg.accel_wz_rad_s2;
    if (ch->cfg.spin_trans_decay < 0.0f)
        ch->cfg.spin_trans_decay = 0.0f;
    if (ch->cfg.spin_trans_decay > 0.9f)
        ch->cfg.spin_trans_decay = 0.9f;
    ch->cfg.spin_buf_min_scale = math_clamp(ch->cfg.spin_buf_min_scale, 0.0f, 1.0f);

    if (cfg->follow_pid.kp != 0.0f || cfg->follow_pid.ki != 0.0f || cfg->follow_pid.kd != 0.0f)
    {
        if (!pid_init(&ch->follow_pid, &cfg->follow_pid))
            return false;
        ch->has_follow_pid = true;
    }

    math_asym_ramp_init(&ch->ramp_vx, ch->cfg.accel_xy_m_s2, ch->cfg.decel_xy_m_s2, 0.0f);
    math_asym_ramp_init(&ch->ramp_vy, ch->cfg.accel_xy_m_s2, ch->cfg.decel_xy_m_s2, 0.0f);
    math_asym_ramp_init(&ch->ramp_wz, ch->cfg.accel_wz_rad_s2, ch->cfg.decel_wz_rad_s2, 0.0f);
    ch->last_mode = CHASSIS_MODE_RELAX;
    ch->initialized = true;
    return true;
}

void chassis_ctrl_reset(chassis_ctrl_t *ch)
{
    if (ch == NULL || !ch->initialized)
        return;

    ch->ramp_vx.out = 0.0f;
    ch->ramp_vy.out = 0.0f;
    ch->ramp_wz.out = 0.0f;
    if (ch->has_follow_pid)
        pid_reset(&ch->follow_pid, 0.0f);
    ch->last_mode = CHASSIS_MODE_RELAX;
}

static float chassis_compute_spin_wz(const chassis_ctrl_t *ch, const chassis_ctrl_in_t *in,
                                     float vx_cmd, float vy_cmd)
{
    const float base = fabsf(ch->cfg.spin_wz_rad_s);
    if (base <= 0.0f)
        return 0.0f;

    float scale = 1.0f;

    if (ch->cfg.spin_trans_decay > 0.0f && ch->cfg.max_vx_m_s > 1e-4f)
    {
        const float v_norm = math_clamp(hypotf(vx_cmd, vy_cmd) / ch->cfg.max_vx_m_s, 0.0f, 1.0f);
        scale *= (1.0f - ch->cfg.spin_trans_decay * v_norm);
    }

    if (in->buffer_energy_valid && ch->cfg.spin_buf_high_j > ch->cfg.spin_buf_low_j)
    {
        const float t = math_clamp(
            (in->buffer_energy_j - ch->cfg.spin_buf_low_j) /
                (ch->cfg.spin_buf_high_j - ch->cfg.spin_buf_low_j),
            0.0f, 1.0f);
        const float buf_scale = math_lerp(ch->cfg.spin_buf_min_scale, 1.0f, t);
        scale *= buf_scale;
    }

    const float dir = (in->spin_dir < 0) ? -1.0f : 1.0f;
    return dir * base * scale;
}

bool chassis_ctrl_step(chassis_ctrl_t *ch, const chassis_ctrl_in_t *in, float dt_s,
                       chassis_ctrl_out_t *out)
{
    if (ch == NULL || !ch->initialized || in == NULL || out == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    memset(out, 0, sizeof(*out));
    out->mode = in->mode;
    out->wheel_count = ch->wheel_count;
    out->kin_scale = 1.0f;

    if (in->mode == CHASSIS_MODE_RELAX)
    {
        chassis_ctrl_reset(ch);
        out->relaxed = true;
        return true;
    }

    if (in->mode != ch->last_mode && ch->has_follow_pid)
        pid_reset(&ch->follow_pid, 0.0f);
    ch->last_mode = in->mode;

    float vx_in = isfinite(in->vx_cmd_m_s) ? in->vx_cmd_m_s : 0.0f;
    float vy_in = isfinite(in->vy_cmd_m_s) ? in->vy_cmd_m_s : 0.0f;
    float wz_in = isfinite(in->wz_cmd_rad_s) ? in->wz_cmd_rad_s : 0.0f;

    if (ch->cfg.max_vx_m_s > 0.0f)
        vx_in = math_abs_clamp(vx_in, ch->cfg.max_vx_m_s);
    if (ch->cfg.max_vy_m_s > 0.0f)
        vy_in = math_abs_clamp(vy_in, ch->cfg.max_vy_m_s);

    float vx_body_tgt = vx_in;
    float vy_body_tgt = vy_in;
    float wz_body_tgt = wz_in;

    if (in->mode == CHASSIS_MODE_FOLLOW)
    {
        (void)math_rotate_2d(vx_in, vy_in, in->gimbal_yaw_rad, &vx_body_tgt, &vy_body_tgt);

        float err_rad = math_angle_diff_rad(in->gimbal_yaw_rad, ch->cfg.follow_offset_rad);
        if (ch->cfg.follow_bidirectional)
        {
            if (err_rad > MATH_HALF_PI)
                err_rad = math_wrap_rad(err_rad - MATH_PI);
            else if (err_rad < -MATH_HALF_PI)
                err_rad = math_wrap_rad(err_rad + MATH_PI);
        }

        wz_body_tgt = ch->has_follow_pid ? pid_update(&ch->follow_pid, err_rad, 0.0f, dt_s) : 0.0f;
    }
    else if (in->mode == CHASSIS_MODE_SPIN)
    {
        /* 小陀螺按实测底盘角速度对投影角做相位超前补偿，抑制高速自旋下的平移轨迹偏斜。 */
        const float wz_meas = isfinite(in->chassis_wz_meas) ? in->chassis_wz_meas : 0.0f;
        const float proj_yaw = in->gimbal_yaw_rad - wz_meas * ch->cfg.spin_phase_lead_s;
        (void)math_rotate_2d(vx_in, vy_in, proj_yaw, &vx_body_tgt, &vy_body_tgt);
        wz_body_tgt = chassis_compute_spin_wz(ch, in, vx_in, vy_in);
    }

    if (ch->cfg.max_wz_rad_s > 0.0f)
        wz_body_tgt = math_abs_clamp(wz_body_tgt, ch->cfg.max_wz_rad_s);

    out->vx_body_ref_m_s = math_asym_ramp_update(&ch->ramp_vx, vx_body_tgt, dt_s);
    out->vy_body_ref_m_s = math_asym_ramp_update(&ch->ramp_vy, vy_body_tgt, dt_s);
    out->wz_body_ref_rad_s = math_asym_ramp_update(&ch->ramp_wz, wz_body_tgt, dt_s);

    const float *cur_steer = in->has_steer_meas ? in->steer_meas_rad : NULL;
    return chassis_solve_inverse(ch, out->vx_body_ref_m_s, out->vy_body_ref_m_s,
                                 out->wz_body_ref_rad_s, cur_steer,
                                 out->wheel_rad_s, out->steer_rad, &out->kin_scale);
}

bool chassis_ctrl_forward(const chassis_ctrl_t *ch, const float wheel_rad_s[CHASSIS_MAX_WHEELS],
                          const float steer_rad[CHASSIS_MAX_WHEELS],
                          float *vx_out, float *vy_out, float *wz_out)
{
    if (ch == NULL || !ch->initialized || wheel_rad_s == NULL ||
        vx_out == NULL || vy_out == NULL || wz_out == NULL)
        return false;

    *vx_out = 0.0f;
    *vy_out = 0.0f;
    *wz_out = 0.0f;

    switch (ch->cfg.kin_type)
    {
    case CHASSIS_KIN_OMNI4:
        return omni4_forward(&ch->kin.omni4, wheel_rad_s, vx_out, vy_out, wz_out);
    case CHASSIS_KIN_OMNI3:
        return omni3_forward(&ch->kin.omni3, wheel_rad_s, vx_out, vy_out, wz_out);
    case CHASSIS_KIN_MECANUM:
        return mecanum_forward(&ch->kin.mecanum, wheel_rad_s, vx_out, vy_out, wz_out);
    case CHASSIS_KIN_SWERVE:
        if (steer_rad == NULL)
            return false;
        return swerve_forward(&ch->kin.swerve, steer_rad, wheel_rad_s, vx_out, vy_out, wz_out);
    case CHASSIS_KIN_DIFFERENTIAL:
        return diff_kin_forward(&ch->kin.diff, wheel_rad_s[0], wheel_rad_s[1], vx_out, wz_out);
    default:
        return false;
    }
}
