/**
 * @file five_bar.c
 * @brief 平面五连杆（共轴对称闭式 + 通用双髋距）正逆运动学、雅可比与 VMC 映射实现。
 */

#include "five_bar.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define FIVE_BAR_DEFAULT_MARGIN_M 0.003f
#define FIVE_BAR_DEFAULT_DET_MIN  1e-5f
#define FIVE_BAR_DEFAULT_COND_MAX 100.0f
#define FIVE_BAR_BD_EPS_M         1e-4f
#define FIVE_BAR_JAC_SIN_MIN      0.02f
#define FIVE_BAR_JAC_L0_MIN       0.02f

static float wrap_positive_2pi(float angle)
{
    float wrapped = remainderf(angle, MATH_TWO_PI);
    if (wrapped < 0.0f)
        wrapped += MATH_TWO_PI;
    return wrapped;
}

static bool state_jacobian_usable(const five_bar_state_t *state)
{
    return state != NULL &&
           state->status != FIVE_BAR_ERR_NONFINITE &&
           state->status != FIVE_BAR_ERR_UNREACHABLE &&
           isfinite(state->jt[0][0]) && isfinite(state->jt[0][1]) &&
           isfinite(state->jt[1][0]) && isfinite(state->jt[1][1]);
}

bool five_bar_init(five_bar_t *fb, const five_bar_cfg_t *cfg)
{
    if (fb == NULL)
        return false;
    memset(fb, 0, sizeof(*fb));

    if (cfg == NULL ||
        !isfinite(cfg->l1_m) || !(cfg->l1_m > 0.0f) ||
        !isfinite(cfg->l2_m) || !(cfg->l2_m > 0.0f) ||
        !isfinite(cfg->l3_m) || !(cfg->l3_m > 0.0f) ||
        !isfinite(cfg->l4_m) || !(cfg->l4_m > 0.0f) ||
        !isfinite(cfg->l5_m) || cfg->l5_m < 0.0f ||
        !isfinite(cfg->l0_min_m) || cfg->l0_min_m < 0.0f ||
        !isfinite(cfg->l0_max_m) || cfg->l0_max_m < 0.0f ||
        !isfinite(cfg->dead_point_margin_m) || cfg->dead_point_margin_m < 0.0f ||
        !isfinite(cfg->det_min) || cfg->det_min < 0.0f ||
        !isfinite(cfg->cond_max) || cfg->cond_max < 0.0f)
        return false;

    if (cfg->l0_min_m > 0.0f && cfg->l0_max_m > 0.0f && cfg->l0_min_m > cfg->l0_max_m)
        return false;

    if (cfg->cond_max > 0.0f && cfg->cond_max < 2.0f)
        return false;

    fb->cfg = *cfg;
    fb->dead_point_margin_m = (cfg->dead_point_margin_m > 0.0f)
                                  ? cfg->dead_point_margin_m
                                  : FIVE_BAR_DEFAULT_MARGIN_M;
    fb->det_min = (cfg->det_min > 0.0f) ? cfg->det_min : FIVE_BAR_DEFAULT_DET_MIN;
    fb->cond_max = (cfg->cond_max > 0.0f) ? cfg->cond_max : FIVE_BAR_DEFAULT_COND_MAX;
    fb->coaxial_symmetric = (cfg->l5_m == 0.0f) &&
                            fabsf(cfg->l1_m - cfg->l4_m) <= 1e-6f &&
                            fabsf(cfg->l2_m - cfg->l3_m) <= 1e-6f &&
                            (cfg->l2_m > cfg->l1_m + 1e-4f);
    fb->valid = true;
    return true;
}

five_bar_status_t five_bar_forward(const five_bar_t *fb, float phi1_rad, float phi4_rad,
                                   five_bar_state_t *state_out)
{
    if (state_out == NULL)
        return FIVE_BAR_ERR_NONFINITE;

    memset(state_out, 0, sizeof(*state_out));
    state_out->status = FIVE_BAR_ERR_NONFINITE;

    if (fb == NULL || !fb->valid || !isfinite(phi1_rad) || !isfinite(phi4_rad))
        return FIVE_BAR_ERR_NONFINITE;

    const float l1 = fb->cfg.l1_m;
    const float l2 = fb->cfg.l2_m;
    const float l3 = fb->cfg.l3_m;
    const float l4 = fb->cfg.l4_m;
    const float half_l5 = 0.5f * fb->cfg.l5_m;

    const float xb = -half_l5 + l1 * cosf(phi1_rad);
    const float yb = l1 * sinf(phi1_rad);
    const float xd = half_l5 + l4 * cosf(phi4_rad);
    const float yd = l4 * sinf(phi4_rad);
    const float dx = xd - xb;
    const float dy = yd - yb;
    const float l_bd = hypotf(dx, dy);

    if (!isfinite(l_bd) ||
        !(l_bd > fabsf(l2 - l3) + FIVE_BAR_BD_EPS_M && l_bd < l2 + l3 - FIVE_BAR_BD_EPS_M))
    {
        state_out->status = FIVE_BAR_ERR_UNREACHABLE;
        return FIVE_BAR_ERR_UNREACHABLE;
    }

    if (fb->coaxial_symmetric)
    {
        /* 共轴对称无 0/0 闭式解：半张角 half = (phi1 - phi4)/2 ∈ (0, pi)，j12 = j22 = 0.5 恒定。 */
        const float half = 0.5f * wrap_positive_2pi(phi1_rad - phi4_rad);
        const float s = sinf(half);
        const float c = cosf(half);
        const float root = sqrtf(fmaxf(1e-12f, l2 * l2 - l1 * l1 * s * s));
        const float l0 = l1 * c + root;
        const float phi0_raw = phi4_rad + half;
        const float cos_p0 = cosf(phi0_raw);
        const float sin_p0 = sinf(phi0_raw);
        const float phi0 = atan2f(sin_p0, cos_p0);
        const float beta = atan2f(l1 * s, root);
        const float j_axial = -0.5f * l1 * s * (1.0f + (l1 * c) / root);

        state_out->xc_m = l0 * cos_p0;
        state_out->yc_m = l0 * sin_p0;
        state_out->l0_m = l0;
        state_out->phi0_rad = phi0;
        state_out->phi2_rad = remainderf(phi0 - beta, MATH_TWO_PI);
        state_out->phi3_rad = remainderf(phi0 + beta, MATH_TWO_PI);
        state_out->jt[0][0] = j_axial;
        state_out->jt[0][1] = 0.5f;
        state_out->jt[1][0] = -j_axial;
        state_out->jt[1][1] = 0.5f;
    }
    if (!fb->coaxial_symmetric)
    {
        const float a0 = 2.0f * l2 * dx;
        const float b0 = 2.0f * l2 * dy;
        const float c0 = l2 * l2 + l_bd * l_bd - l3 * l3;
        const float disc = a0 * a0 + b0 * b0 - c0 * c0;
        if (!isfinite(disc) || !(disc > 0.0f))
        {
            state_out->status = FIVE_BAR_ERR_UNREACHABLE;
            return FIVE_BAR_ERR_UNREACHABLE;
        }

        const float phi2 = atan2f(b0, a0) + atan2f(sqrtf(disc), c0);
        const float xc = xb + l2 * cosf(phi2);
        const float yc = yb + l2 * sinf(phi2);
        const float phi3 = atan2f(yc - yd, xc - xd);
        const float l0 = hypotf(xc, yc);
        const float phi0 = atan2f(yc, xc);

        /* 近奇异位形采用光滑阻尼倒数，防止极端位形除零导致上层观测器溢出。 */
        const float sin_diff = sinf(phi3 - phi2);
        const float inv_sin = (fabsf(sin_diff) >= FIVE_BAR_JAC_SIN_MIN)
                                  ? (1.0f / sin_diff)
                                  : (sin_diff / (FIVE_BAR_JAC_SIN_MIN * FIVE_BAR_JAC_SIN_MIN));
        const float inv_l0 = (l0 >= FIVE_BAR_JAC_L0_MIN)
                                 ? (1.0f / l0)
                                 : ((l0 > 0.0f) ? (l0 / (FIVE_BAR_JAC_L0_MIN * FIVE_BAR_JAC_L0_MIN)) : 0.0f);

        const float a1 = l1 * sinf(phi1_rad - phi2) * inv_sin;
        const float a4 = l4 * sinf(phi3 - phi4_rad) * inv_sin;

        state_out->xc_m = xc;
        state_out->yc_m = yc;
        state_out->l0_m = l0;
        state_out->phi0_rad = phi0;
        state_out->phi2_rad = remainderf(phi2, MATH_TWO_PI);
        state_out->phi3_rad = remainderf(phi3, MATH_TWO_PI);
        state_out->jt[0][0] = a1 * sinf(phi0 - phi3);
        state_out->jt[0][1] = a1 * cosf(phi0 - phi3) * inv_l0;
        state_out->jt[1][0] = a4 * sinf(phi0 - phi2);
        state_out->jt[1][1] = a4 * cosf(phi0 - phi2) * inv_l0;
    }

    if (!isfinite(state_out->xc_m) || !isfinite(state_out->yc_m) ||
        !isfinite(state_out->l0_m) || !isfinite(state_out->phi0_rad) ||
        !isfinite(state_out->jt[0][0]) || !isfinite(state_out->jt[0][1]) ||
        !isfinite(state_out->jt[1][0]) || !isfinite(state_out->jt[1][1]))
        return FIVE_BAR_ERR_NONFINITE;

    const float det = state_out->jt[0][0] * state_out->jt[1][1] -
                      state_out->jt[0][1] * state_out->jt[1][0];
    state_out->det = det;

    /* 校验两侧两连杆的几何死点安全裕量（l5 = 0 时 d1 = d4 = l0）。 */
    const float margin = fb->dead_point_margin_m;
    const float d1 = (half_l5 == 0.0f) ? state_out->l0_m : hypotf(state_out->xc_m + half_l5, state_out->yc_m);
    const float d4 = (half_l5 == 0.0f) ? state_out->l0_m : hypotf(state_out->xc_m - half_l5, state_out->yc_m);
    if (!(d1 > fabsf(l1 - l2) + margin && d1 < l1 + l2 - margin &&
          d4 > fabsf(l4 - l3) + margin && d4 < l4 + l3 - margin))
    {
        state_out->status = FIVE_BAR_ERR_OUT_OF_RANGE;
        return FIVE_BAR_ERR_OUT_OF_RANGE;
    }

    const float norm_sq = state_out->jt[0][0] * state_out->jt[0][0] +
                          state_out->jt[0][1] * state_out->jt[0][1] +
                          state_out->jt[1][0] * state_out->jt[1][0] +
                          state_out->jt[1][1] * state_out->jt[1][1];
    if (!isfinite(det) || !isfinite(norm_sq) ||
        fabsf(det) < fb->det_min || (norm_sq / fabsf(det)) > fb->cond_max)
    {
        state_out->status = FIVE_BAR_ERR_SINGULAR;
        return FIVE_BAR_ERR_SINGULAR;
    }

    state_out->status = FIVE_BAR_OK;
    return FIVE_BAR_OK;
}

bool five_bar_inverse(const five_bar_t *fb, float l0_m, float phi0_rad, bool enforce_limits,
                      float *phi1_rad_out, float *phi4_rad_out)
{
    if (fb == NULL || !fb->valid || phi1_rad_out == NULL || phi4_rad_out == NULL ||
        !isfinite(l0_m) || !isfinite(phi0_rad) || !(l0_m > 0.0f))
        return false;

    if (enforce_limits)
    {
        if (fb->cfg.l0_min_m > 0.0f && l0_m < fb->cfg.l0_min_m)
            return false;
        if (fb->cfg.l0_max_m > 0.0f && l0_m > fb->cfg.l0_max_m)
            return false;
    }

    const float l1 = fb->cfg.l1_m;
    const float l2 = fb->cfg.l2_m;
    const float l3 = fb->cfg.l3_m;
    const float l4 = fb->cfg.l4_m;
    const float half_l5 = 0.5f * fb->cfg.l5_m;

    float d1 = l0_m;
    float d4 = l0_m;
    float gamma1 = phi0_rad;
    float gamma4 = phi0_rad;

    if (half_l5 > 0.0f)
    {
        const float xc = l0_m * cosf(phi0_rad);
        const float yc = l0_m * sinf(phi0_rad);
        const float dx1 = xc + half_l5;
        const float dx4 = xc - half_l5;
        d1 = hypotf(dx1, yc);
        d4 = hypotf(dx4, yc);
        if (!isfinite(d1) || !isfinite(d4) || !(d1 > 0.0f) || !(d4 > 0.0f))
            return false;
        /* 以 phi0_rad 为连续基准累加最短角差，保持多圈连续性不发生 2*pi 跳变。 */
        gamma1 = phi0_rad + math_angle_diff_rad(atan2f(yc, dx1), phi0_rad);
        gamma4 = phi0_rad + math_angle_diff_rad(atan2f(yc, dx4), phi0_rad);
    }

    if (!(d1 > fabsf(l1 - l2) && d1 < l1 + l2 && d4 > fabsf(l4 - l3) && d4 < l4 + l3))
        return false;

    const float cos1 = (d1 * d1 + l1 * l1 - l2 * l2) / (2.0f * l1 * d1);
    const float cos4 = (d4 * d4 + l4 * l4 - l3 * l3) / (2.0f * l4 * d4);
    if (!(fabsf(cos1) < 1.0f) || !(fabsf(cos4) < 1.0f))
        return false;

    const float p1 = gamma1 + acosf(cos1);
    const float p4 = gamma4 - acosf(cos4);
    if (!isfinite(p1) || !isfinite(p4))
        return false;

    *phi1_rad_out = p1;
    *phi4_rad_out = p4;
    return true;
}

bool five_bar_velocity_forward(const five_bar_state_t *state, float dphi1_rad_s, float dphi4_rad_s,
                               float *dl0_m_s_out, float *dphi0_rad_s_out)
{
    if (!state_jacobian_usable(state) || dl0_m_s_out == NULL || dphi0_rad_s_out == NULL ||
        !isfinite(dphi1_rad_s) || !isfinite(dphi4_rad_s))
        return false;

    /* J^T 按列读即为速度雅可比 J。 */
    const float dl0 = state->jt[0][0] * dphi1_rad_s + state->jt[1][0] * dphi4_rad_s;
    const float dphi0 = state->jt[0][1] * dphi1_rad_s + state->jt[1][1] * dphi4_rad_s;
    if (!isfinite(dl0) || !isfinite(dphi0))
        return false;

    *dl0_m_s_out = dl0;
    *dphi0_rad_s_out = dphi0;
    return true;
}

bool five_bar_force_to_torque(const five_bar_state_t *state, float f0_n, float tp_nm,
                              float *t1_nm_out, float *t4_nm_out)
{
    if (!state_jacobian_usable(state) || t1_nm_out == NULL || t4_nm_out == NULL ||
        !isfinite(f0_n) || !isfinite(tp_nm))
        return false;

    const float t1 = state->jt[0][0] * f0_n + state->jt[0][1] * tp_nm;
    const float t4 = state->jt[1][0] * f0_n + state->jt[1][1] * tp_nm;
    if (!isfinite(t1) || !isfinite(t4))
        return false;

    *t1_nm_out = t1;
    *t4_nm_out = t4;
    return true;
}

bool five_bar_torque_to_force(const five_bar_t *fb, const five_bar_state_t *state,
                              float t1_nm, float t4_nm, float *f0_n_out, float *tp_nm_out)
{
    if (fb == NULL || !fb->valid || !state_jacobian_usable(state) ||
        f0_n_out == NULL || tp_nm_out == NULL || !isfinite(t1_nm) || !isfinite(t4_nm))
        return false;

    const float det = state->det;
    if (!isfinite(det) || fabsf(det) <= fb->det_min)
        return false;

    const float inv_det = 1.0f / det;
    const float f0 = (state->jt[1][1] * t1_nm - state->jt[0][1] * t4_nm) * inv_det;
    const float tp = (-state->jt[1][0] * t1_nm + state->jt[0][0] * t4_nm) * inv_det;
    if (!isfinite(f0) || !isfinite(tp))
        return false;

    *f0_n_out = f0;
    *tp_nm_out = tp;
    return true;
}

void five_bar_scale_torques(float *t1_nm, float *t4_nm, float max_abs_torque_nm)
{
    if (t1_nm == NULL || t4_nm == NULL || !isfinite(max_abs_torque_nm) || max_abs_torque_nm <= 0.0f)
        return;
    const float peak = fmaxf(fabsf(*t1_nm), fabsf(*t4_nm));
    if (peak > max_abs_torque_nm)
    {
        const float s = max_abs_torque_nm / peak;
        *t1_nm *= s;
        *t4_nm *= s;
    }
}

float five_bar_ground_normal_force(const five_bar_state_t *state,
                                   float f0_n, float f_passive_n, float tp_nm,
                                   float leg_tilt_rad, float wheel_mass_kg,
                                   float wheel_az_m_s2, float gravity_m_s2)
{
    if (state == NULL || state->l0_m <= 1e-5f)
        return 0.0f;
    const float f_axial = f0_n + f_passive_n;
    return f_axial * cosf(leg_tilt_rad) +
           (tp_nm * sinf(leg_tilt_rad)) / state->l0_m +
           wheel_mass_kg * (gravity_m_s2 + wheel_az_m_s2);
}
