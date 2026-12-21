/**
 * @file serial_leg_cad.c
 * @brief 串联/闭链轮腿正逆运动学与解析雅可比实现。
 */

#include "serial_leg_cad.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool serial_leg_init(serial_leg_t *leg, const serial_leg_cfg_t *cfg)
{
    if (leg == NULL || cfg == NULL || cfg->l1_m <= 0.0f || cfg->l2_m <= 0.0f)
        return false;

    memset(leg, 0, sizeof(*leg));
    leg->cfg = *cfg;
    if (leg->cfg.det_min <= 0.0f)
        leg->cfg.det_min = 1e-5f;
    leg->valid = true;
    return true;
}

bool serial_leg_forward(const serial_leg_t *leg, float q1_rad, float q2_rad,
                        serial_leg_state_t *out)
{
    if (leg == NULL || !leg->valid || out == NULL || !isfinite(q1_rad) || !isfinite(q2_rad))
        return false;

    const float l1 = leg->cfg.l1_m;
    const float l2 = leg->cfg.l2_m;
    const float c1 = cosf(q1_rad);
    const float s1 = sinf(q1_rad);
    const float c12 = cosf(q1_rad + q2_rad);
    const float s12 = sinf(q1_rad + q2_rad);

    const float x = l1 * c1 + l2 * c12;
    const float y = l1 * s1 + l2 * s12;
    const float l0 = hypotf(x, y);
    if (l0 < 1e-6f)
        return false;

    const float phi0 = atan2f(y, x);

    /* 笛卡尔雅可比 J_xy = [[-l1*s1-l2*s12, -l2*s12], [l1*c1+l2*c12, l2*c12]]。 */
    const float jx1 = -y;
    const float jx2 = -l2 * s12;
    const float jy1 = x;
    const float jy2 = l2 * c12;

    /* 极坐标雅可比 d(l0, phi0)/d(x, y) * J_xy。 */
    const float dl0_dq1 = (x * jx1 + y * jy1) / l0;
    const float dl0_dq2 = (x * jx2 + y * jy2) / l0;
    const float dphi_dq1 = (-y * jx1 + x * jy1) / (l0 * l0);
    const float dphi_dq2 = (-y * jx2 + x * jy2) / (l0 * l0);

    out->x_m = x;
    out->y_m = y;
    out->l0_m = l0;
    out->phi0_rad = phi0;
    out->jt[0][0] = dl0_dq1;
    out->jt[0][1] = dphi_dq1;
    out->jt[1][0] = dl0_dq2;
    out->jt[1][1] = dphi_dq2;
    out->det = dl0_dq1 * dphi_dq2 - dl0_dq2 * dphi_dq1;
    out->singular = (fabsf(out->det) < leg->cfg.det_min);
    return true;
}

bool serial_leg_inverse(const serial_leg_t *leg, float l0_m, float phi0_rad, bool elbow_up,
                        float *q1_rad_out, float *q2_rad_out)
{
    if (leg == NULL || !leg->valid || q1_rad_out == NULL || q2_rad_out == NULL ||
        !isfinite(l0_m) || !isfinite(phi0_rad) || l0_m <= 1e-6f)
        return false;

    const float l1 = leg->cfg.l1_m;
    const float l2 = leg->cfg.l2_m;
    const float cos_q2 = (l0_m * l0_m - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
    if (cos_q2 < -1.0f || cos_q2 > 1.0f)
        return false;

    const float q2 = elbow_up ? -acosf(cos_q2) : acosf(cos_q2);
    const float k1 = l1 + l2 * cosf(q2);
    const float k2 = l2 * sinf(q2);
    const float q1 = math_wrap_rad(phi0_rad - atan2f(k2, k1));

    *q1_rad_out = q1;
    *q2_rad_out = q2;
    return true;
}

bool serial_leg_force_to_torque(const serial_leg_state_t *st, float f0_n, float tp_nm,
                                float *tau1_nm_out, float *tau2_nm_out)
{
    if (st == NULL || tau1_nm_out == NULL || tau2_nm_out == NULL ||
        !isfinite(f0_n) || !isfinite(tp_nm))
        return false;

    *tau1_nm_out = st->jt[0][0] * f0_n + st->jt[0][1] * tp_nm;
    *tau2_nm_out = st->jt[1][0] * f0_n + st->jt[1][1] * tp_nm;
    return true;
}

bool serial_leg_torque_to_force(const serial_leg_state_t *st, float tau1_nm, float tau2_nm,
                                float *f0_n_out, float *tp_nm_out)
{
    if (st == NULL || st->singular || f0_n_out == NULL || tp_nm_out == NULL ||
        !isfinite(tau1_nm) || !isfinite(tau2_nm))
        return false;

    const float inv_det = 1.0f / st->det;
    *f0_n_out = (st->jt[1][1] * tau1_nm - st->jt[0][1] * tau2_nm) * inv_det;
    *tp_nm_out = (-st->jt[1][0] * tau1_nm + st->jt[0][0] * tau2_nm) * inv_det;
    return true;
}

bool serial_leg_circle_intersect(float x1, float y1, float r1,
                                 float x2, float y2, float r2,
                                 bool left_branch, float *xo, float *yo)
{
    if (xo == NULL || yo == NULL || r1 <= 0.0f || r2 <= 0.0f)
        return false;

    const float dx = x2 - x1;
    const float dy = y2 - y1;
    const float d = hypotf(dx, dy);
    if (d < 1e-6f || d > (r1 + r2) || d < fabsf(r1 - r2))
        return false;

    const float a = (r1 * r1 - r2 * r2 + d * d) / (2.0f * d);
    const float h2 = r1 * r1 - a * a;
    if (h2 < 0.0f)
        return false;
    const float h = sqrtf(h2);

    const float xm = x1 + a * dx / d;
    const float ym = y1 + a * dy / d;
    const float sign = left_branch ? 1.0f : -1.0f;
    *xo = xm - sign * h * dy / d;
    *yo = ym + sign * h * dx / d;
    return true;
}
