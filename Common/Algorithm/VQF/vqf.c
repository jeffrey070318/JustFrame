/**
 * @file vqf_filter.c
 * @brief 六轴 VQF 姿态解算实现（无偏航耦合倾角修正 + 静止/运动双模式陀螺零偏估计）。
 */

#include "vqf.h"
#include <math.h>
#include <string.h>

#define VQF_PI_F 3.14159265358979323846f
#define VQF_PI_D 3.14159265358979323846
#define VQF_SQRT2_D 1.41421356237309504880
#define VQF_DEG2RAD_F (VQF_PI_F / 180.0f)
#define VQF_RAD2DEG_F (180.0f / VQF_PI_F)

static inline vqf_real_t VqfSquare(vqf_real_t x) { return x * x; }
static inline vqf_real_t VqfMax(vqf_real_t a, vqf_real_t b) { return a > b ? a : b; }

static inline void VqfClip(vqf_real_t vec[], size_t n, vqf_real_t lo, vqf_real_t hi)
{
    for (size_t i = 0u; i < n; ++i)
    {
        if (vec[i] < lo) vec[i] = lo;
        else if (vec[i] > hi) vec[i] = hi;
    }
}

static inline void VqfNormalize3(vqf_real_t vec[3])
{
    const vqf_real_t s = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2];
    if (s < 1e-12f) return;
    const vqf_real_t inv = 1.0f / sqrtf(s);
    vec[0] *= inv;
    vec[1] *= inv;
    vec[2] *= inv;
}

static inline void VqfNormalize4(vqf_real_t vec[4])
{
    const vqf_real_t s = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2] + vec[3] * vec[3];
    if (s < 1e-12f) return;
    const vqf_real_t inv = 1.0f / sqrtf(s);
    vec[0] *= inv;
    vec[1] *= inv;
    vec[2] *= inv;
    vec[3] *= inv;
}

static inline void VqfQuatMultiply(const vqf_real_t q1[4], const vqf_real_t q2[4], vqf_real_t out[4])
{
    const vqf_real_t w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    const vqf_real_t x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    const vqf_real_t y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    const vqf_real_t z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

static inline void VqfQuatRotate(const vqf_real_t q[4], const vqf_real_t v[3], vqf_real_t out[3])
{
    const vqf_real_t tx = 2.0f * (q[2] * v[2] - q[3] * v[1]);
    const vqf_real_t ty = 2.0f * (q[3] * v[0] - q[1] * v[2]);
    const vqf_real_t tz = 2.0f * (q[1] * v[1] - q[2] * v[0]);

    out[0] = v[0] + q[0] * tx + (q[2] * tz - q[3] * ty);
    out[1] = v[1] + q[0] * ty + (q[3] * tx - q[1] * tz);
    out[2] = v[2] + q[0] * tz + (q[1] * ty - q[2] * tx);
}

/* 二阶 Butterworth 直接 II 型单步更新（利用 b1 = 2*b0、b2 = b0 约简乘法）。 */
static inline vqf_real_t VqfFilterStep(vqf_real_t x, const vqf_double_t b[3],
                                       const vqf_double_t a[2], vqf_double_t state[2])
{
    const vqf_double_t b0_x = b[0] * (vqf_double_t)x;
    const vqf_double_t y = b0_x + state[0];
    state[0] = 2.0 * b0_x - a[0] * y + state[1];
    state[1] = b0_x - a[1] * y;
    return (vqf_real_t)y;
}

static void VqfFilterInitState(vqf_real_t x0, const vqf_double_t b[3],
                               const vqf_double_t a[2], vqf_double_t out[2])
{
    out[0] = (vqf_double_t)x0 * (1.0 - b[0]);
    out[1] = (vqf_double_t)x0 * (b[2] - a[1]);
}

/* 初始预热段内用累计均值消除二阶 IIR 阶跃瞬态，满 tau 后切入稳态滤波器。 */
static void VqfFilterVec(const vqf_real_t x[], size_t n, vqf_real_t tau, vqf_real_t ts,
                         const vqf_double_t b[3], const vqf_double_t a[2],
                         vqf_double_t state[], vqf_real_t out[])
{
    if (isnan(state[0]))
    {
        if (isnan(state[1]))
        {
            state[1] = 0.0;
            for (size_t i = 0u; i < n; ++i)
                state[2u + i] = 0.0;
        }
        state[1] += 1.0;
        for (size_t i = 0u; i < n; ++i)
        {
            state[2u + i] += (vqf_double_t)x[i];
            out[i] = (vqf_real_t)(state[2u + i] / state[1]);
        }
        if (state[1] * (vqf_double_t)ts >= (vqf_double_t)tau)
        {
            for (size_t i = 0u; i < n; ++i)
                VqfFilterInitState(out[i], b, a, state + 2u * i);
        }
        return;
    }
    for (size_t i = 0u; i < n; ++i)
        out[i] = VqfFilterStep(x[i], b, a, state + 2u * i);
}

static void VqfFilterCoeffs(vqf_real_t tau, vqf_real_t ts,
                            vqf_double_t out_b[3], vqf_double_t out_a[2])
{
    const vqf_double_t fc = (VQF_SQRT2_D / (2.0 * VQF_PI_D)) / (vqf_double_t)tau;
    const vqf_double_t c = tan(VQF_PI_D * fc * (vqf_double_t)ts);
    const vqf_double_t d = c * c + VQF_SQRT2_D * c + 1.0;
    const vqf_double_t b0 = (c * c) / d;
    out_b[0] = b0;
    out_b[1] = 2.0 * b0;
    out_b[2] = b0;
    out_a[0] = 2.0 * (c * c - 1.0) / d;
    out_a[1] = (1.0 - VQF_SQRT2_D * c + c * c) / d;
}

static inline void VqfMat3ScaledIdentity(vqf_real_t scale, vqf_real_t out[9])
{
    out[0] = scale; out[1] = 0.0f;  out[2] = 0.0f;
    out[3] = 0.0f;  out[4] = scale; out[5] = 0.0f;
    out[6] = 0.0f;  out[7] = 0.0f;  out[8] = scale;
}

static inline void VqfMat3Mul(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = a[0] * b[0] + a[1] * b[3] + a[2] * b[6];
    tmp[1] = a[0] * b[1] + a[1] * b[4] + a[2] * b[7];
    tmp[2] = a[0] * b[2] + a[1] * b[5] + a[2] * b[8];

    tmp[3] = a[3] * b[0] + a[4] * b[3] + a[5] * b[6];
    tmp[4] = a[3] * b[1] + a[4] * b[4] + a[5] * b[7];
    tmp[5] = a[3] * b[2] + a[4] * b[5] + a[5] * b[8];

    tmp[6] = a[6] * b[0] + a[7] * b[3] + a[8] * b[6];
    tmp[7] = a[6] * b[1] + a[7] * b[4] + a[8] * b[7];
    tmp[8] = a[6] * b[2] + a[7] * b[5] + a[8] * b[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline void VqfMat3MulTpsFirst(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = a[0] * b[0] + a[3] * b[3] + a[6] * b[6];
    tmp[1] = a[0] * b[1] + a[3] * b[4] + a[6] * b[7];
    tmp[2] = a[0] * b[2] + a[3] * b[5] + a[6] * b[8];

    tmp[3] = a[1] * b[0] + a[4] * b[3] + a[7] * b[6];
    tmp[4] = a[1] * b[1] + a[4] * b[4] + a[7] * b[7];
    tmp[5] = a[1] * b[2] + a[4] * b[5] + a[7] * b[8];

    tmp[6] = a[2] * b[0] + a[5] * b[3] + a[8] * b[6];
    tmp[7] = a[2] * b[1] + a[5] * b[4] + a[8] * b[7];
    tmp[8] = a[2] * b[2] + a[5] * b[5] + a[8] * b[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline void VqfMat3MulTpsSecond(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    tmp[1] = a[0] * b[3] + a[1] * b[4] + a[2] * b[5];
    tmp[2] = a[0] * b[6] + a[1] * b[7] + a[2] * b[8];

    tmp[3] = a[3] * b[0] + a[4] * b[1] + a[5] * b[2];
    tmp[4] = a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
    tmp[5] = a[3] * b[6] + a[4] * b[7] + a[5] * b[8];

    tmp[6] = a[6] * b[0] + a[7] * b[1] + a[8] * b[2];
    tmp[7] = a[6] * b[3] + a[7] * b[4] + a[8] * b[5];
    tmp[8] = a[6] * b[6] + a[7] * b[7] + a[8] * b[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline bool VqfMat3Inv(const vqf_real_t in[9], vqf_real_t out[9])
{
    const vqf_double_t a = (vqf_double_t)in[4] * in[8] - (vqf_double_t)in[5] * in[7];
    const vqf_double_t d = (vqf_double_t)in[2] * in[7] - (vqf_double_t)in[1] * in[8];
    const vqf_double_t g = (vqf_double_t)in[1] * in[5] - (vqf_double_t)in[2] * in[4];
    const vqf_double_t b = (vqf_double_t)in[5] * in[6] - (vqf_double_t)in[3] * in[8];
    const vqf_double_t e = (vqf_double_t)in[0] * in[8] - (vqf_double_t)in[2] * in[6];
    const vqf_double_t h = (vqf_double_t)in[2] * in[3] - (vqf_double_t)in[0] * in[5];
    const vqf_double_t c = (vqf_double_t)in[3] * in[7] - (vqf_double_t)in[4] * in[6];
    const vqf_double_t f = (vqf_double_t)in[1] * in[6] - (vqf_double_t)in[0] * in[7];
    const vqf_double_t k = (vqf_double_t)in[0] * in[4] - (vqf_double_t)in[1] * in[3];

    const vqf_double_t det = (vqf_double_t)in[0] * a + (vqf_double_t)in[1] * b + (vqf_double_t)in[2] * c;
    if (!isfinite(det) || fabs(det) <= 1e-12)
    {
        memset(out, 0, 9u * sizeof(vqf_real_t));
        return false;
    }
    const vqf_double_t inv_det = 1.0 / det;
    out[0] = (vqf_real_t)(a * inv_det); out[1] = (vqf_real_t)(d * inv_det); out[2] = (vqf_real_t)(g * inv_det);
    out[3] = (vqf_real_t)(b * inv_det); out[4] = (vqf_real_t)(e * inv_det); out[5] = (vqf_real_t)(h * inv_det);
    out[6] = (vqf_real_t)(c * inv_det); out[7] = (vqf_real_t)(f * inv_det); out[8] = (vqf_real_t)(k * inv_det);
    return true;
}

vqf_params_t vqf_default_params(void)
{
    return (vqf_params_t){
        .tau_acc_s = 3.0f,
        .motion_bias_est_enabled = true,
        .rest_bias_est_enabled = true,
        .bias_sigma_init_dps = 0.5f,
        .bias_forgetting_time_s = 100.0f,
        .bias_clip_dps = 2.0f,
        .bias_sigma_motion_dps = 0.1f,
        .bias_vertical_forgetting_factor = 0.0001f,
        .bias_sigma_rest_dps = 0.03f,
        .rest_min_time_s = 1.5f,
        .rest_filter_tau_s = 0.5f,
        .rest_th_gyr_dps = 2.0f,
        .rest_th_acc_mps2 = 0.5f,
    };
}

static bool VqfParamsValid(float dt_s, const vqf_params_t *p)
{
    if (p == NULL || !isfinite(dt_s) || !(dt_s > 0.0f) || dt_s > 0.1f)
        return false;
    return isfinite(p->tau_acc_s) && p->tau_acc_s > 0.0f &&
           isfinite(p->bias_sigma_init_dps) && p->bias_sigma_init_dps > 0.0f &&
           isfinite(p->bias_forgetting_time_s) && p->bias_forgetting_time_s > 0.0f &&
           isfinite(p->bias_clip_dps) && p->bias_clip_dps >= 0.0f &&
           isfinite(p->bias_sigma_motion_dps) && p->bias_sigma_motion_dps > 0.0f &&
           isfinite(p->bias_vertical_forgetting_factor) && p->bias_vertical_forgetting_factor >= 0.0f &&
           isfinite(p->bias_sigma_rest_dps) && p->bias_sigma_rest_dps > 0.0f &&
           isfinite(p->rest_min_time_s) && p->rest_min_time_s > 0.0f &&
           isfinite(p->rest_filter_tau_s) && p->rest_filter_tau_s > 0.0f &&
           isfinite(p->rest_th_gyr_dps) && p->rest_th_gyr_dps > 0.0f &&
           isfinite(p->rest_th_acc_mps2) && p->rest_th_acc_mps2 > 0.0f;
}

void vqf_reset(vqf_t *f)
{
    if (f == NULL || !f->initialized)
        return;

    f->gyr_quat[0] = 1.0f; f->gyr_quat[1] = 0.0f; f->gyr_quat[2] = 0.0f; f->gyr_quat[3] = 0.0f;
    f->acc_quat[0] = 1.0f; f->acc_quat[1] = 0.0f; f->acc_quat[2] = 0.0f; f->acc_quat[3] = 0.0f;
    f->q[0] = 1.0f; f->q[1] = 0.0f; f->q[2] = 0.0f; f->q[3] = 0.0f;
    f->rest_detected = false;
    f->yaw_initialized = false;
    memset(f->last_acc_lp, 0, sizeof(f->last_acc_lp));
    memset(f->bias_rad_s, 0, sizeof(f->bias_rad_s));
    VqfMat3ScaledIdentity(f->bias_p0, f->bias_p);

    for (size_t i = 0u; i < 6u; ++i)
    {
        f->acc_lp_state[i] = NAN;
        f->rest_gyr_lp_state[i] = NAN;
        f->rest_acc_lp_state[i] = NAN;
    }
    for (size_t i = 0u; i < 18u; ++i)
        f->motion_r_lp_state[i] = NAN;
    for (size_t i = 0u; i < 4u; ++i)
        f->motion_bias_lp_state[i] = NAN;
    for (size_t i = 0u; i < 3u; ++i)
    {
        f->rest_last_gyr_lp[i] = NAN;
        f->rest_last_acc_lp[i] = 0.0f;
    }
    f->rest_last_sq_dev[0] = 0.0f;
    f->rest_last_sq_dev[1] = 0.0f;
    f->rest_time_s = 0.0f;

    memset(f->euler_rad, 0, sizeof(f->euler_rad));
    f->yaw_laps = 0;
    f->last_yaw_rad = 0.0f;
    f->yaw_total_rad = 0.0f;
    memset(f->r_mat, 0, sizeof(f->r_mat));
    f->r_mat[0][0] = 1.0f;
    f->r_mat[1][1] = 1.0f;
    f->r_mat[2][2] = 1.0f;
}

bool vqf_init_with_params(vqf_t *f, float dt_s, const vqf_params_t *params)
{
    if (f == NULL)
        return false;
    memset(f, 0, sizeof(*f));
    if (!VqfParamsValid(dt_s, params))
        return false;

    f->params = *params;
    f->gyr_ts_s = dt_s;
    f->acc_ts_s = dt_s;

    VqfFilterCoeffs(f->params.tau_acc_s, f->acc_ts_s, f->acc_lp_b, f->acc_lp_a);
    f->bias_p0 = VqfSquare(f->params.bias_sigma_init_dps * 100.0f);
    f->bias_v = VqfSquare(0.1f * 100.0f) * f->acc_ts_s / f->params.bias_forgetting_time_s;

    const vqf_real_t p_motion = VqfSquare(f->params.bias_sigma_motion_dps * 100.0f);
    f->bias_motion_w = VqfSquare(p_motion) / f->bias_v + p_motion;
    f->bias_vertical_w = f->bias_motion_w / VqfMax(f->params.bias_vertical_forgetting_factor, 1e-10f);

    const vqf_real_t p_rest = VqfSquare(f->params.bias_sigma_rest_dps * 100.0f);
    f->bias_rest_w = VqfSquare(p_rest) / f->bias_v + p_rest;

    VqfFilterCoeffs(f->params.rest_filter_tau_s, f->gyr_ts_s, f->rest_gyr_lp_b, f->rest_gyr_lp_a);
    VqfFilterCoeffs(f->params.rest_filter_tau_s, f->acc_ts_s, f->rest_acc_lp_b, f->rest_acc_lp_a);

    f->initialized = true;
    vqf_reset(f);
    return true;
}

bool vqf_init(vqf_t *f, float dt_s)
{
    const vqf_params_t defaults = vqf_default_params();
    return vqf_init_with_params(f, dt_s, &defaults);
}

void vqf_update(vqf_t *f, const float gyro_rad_s[3], const float accel_m_s2[3])
{
    if (gyro_rad_s == NULL || accel_m_s2 == NULL)
        return;
    const float gx = gyro_rad_s[0], gy = gyro_rad_s[1], gz = gyro_rad_s[2];
    const float ax = accel_m_s2[0], ay = accel_m_s2[1], az = accel_m_s2[2];

    if (f == NULL || !f->initialized)
        return;
    if (!isfinite(gx + gy + gz + ax + ay + az))
        return;

    const vqf_real_t gyr[3] = {gx, gy, gz};
    const vqf_real_t acc[3] = {ax, ay, az};

    /* 陀螺静止残差检测与四元数积分。 */
    if (f->params.rest_bias_est_enabled)
    {
        VqfFilterVec(gyr, 3u, f->params.rest_filter_tau_s, f->gyr_ts_s,
                     f->rest_gyr_lp_b, f->rest_gyr_lp_a,
                     f->rest_gyr_lp_state, f->rest_last_gyr_lp);
        f->rest_last_sq_dev[0] =
            VqfSquare(gyr[0] - f->rest_last_gyr_lp[0]) +
            VqfSquare(gyr[1] - f->rest_last_gyr_lp[1]) +
            VqfSquare(gyr[2] - f->rest_last_gyr_lp[2]);

        const vqf_real_t bias_clip = f->params.bias_clip_dps * VQF_DEG2RAD_F;
        if (f->rest_last_sq_dev[0] >= VqfSquare(f->params.rest_th_gyr_dps * VQF_DEG2RAD_F) ||
            fabsf(f->rest_last_gyr_lp[0]) > bias_clip ||
            fabsf(f->rest_last_gyr_lp[1]) > bias_clip ||
            fabsf(f->rest_last_gyr_lp[2]) > bias_clip)
        {
            f->rest_time_s = 0.0f;
            f->rest_detected = false;
        }
    }

    const vqf_real_t gyr_no_bias[3] = {
        gyr[0] - f->bias_rad_s[0],
        gyr[1] - f->bias_rad_s[1],
        gyr[2] - f->bias_rad_s[2],
    };
    const vqf_real_t gyr_norm_sq =
        gyr_no_bias[0] * gyr_no_bias[0] +
        gyr_no_bias[1] * gyr_no_bias[1] +
        gyr_no_bias[2] * gyr_no_bias[2];

    if (gyr_norm_sq > 1e-12f)
    {
        const vqf_real_t gyr_norm = sqrtf(gyr_norm_sq);
        const vqf_real_t half_angle = 0.5f * gyr_norm * f->gyr_ts_s;
        vqf_real_t c, s_norm;

        /* 小角度用四阶泰勒展开，在单精度下无精度损失且避免三角函数开销。 */
        if (half_angle < 0.1f)
        {
            const vqf_real_t ha2 = half_angle * half_angle;
            c = 1.0f - 0.5f * ha2 + (1.0f / 24.0f) * ha2 * ha2;
            s_norm = (0.5f * f->gyr_ts_s) * (1.0f - (1.0f / 6.0f) * ha2 + (1.0f / 120.0f) * ha2 * ha2);
        }
        else
        {
            c = cosf(half_angle);
            s_norm = sinf(half_angle) / gyr_norm;
        }

        const vqf_real_t step_q[4] = {
            c,
            s_norm * gyr_no_bias[0],
            s_norm * gyr_no_bias[1],
            s_norm * gyr_no_bias[2],
        };
        VqfQuatMultiply(f->gyr_quat, step_q, f->gyr_quat);
        VqfNormalize4(f->gyr_quat);
    }

    /* 零加速度矢量跳过倾角修正与零偏更新。 */
    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f)
        return;

    if (f->params.rest_bias_est_enabled)
    {
        VqfFilterVec(acc, 3u, f->params.rest_filter_tau_s, f->acc_ts_s,
                     f->rest_acc_lp_b, f->rest_acc_lp_a,
                     f->rest_acc_lp_state, f->rest_last_acc_lp);
        f->rest_last_sq_dev[1] =
            VqfSquare(acc[0] - f->rest_last_acc_lp[0]) +
            VqfSquare(acc[1] - f->rest_last_acc_lp[1]) +
            VqfSquare(acc[2] - f->rest_last_acc_lp[2]);

        if (f->rest_last_sq_dev[1] >= VqfSquare(f->params.rest_th_acc_mps2))
        {
            f->rest_time_s = 0.0f;
            f->rest_detected = false;
        }
        else
        {
            f->rest_time_s += f->acc_ts_s;
            if (f->rest_time_s >= f->params.rest_min_time_s)
                f->rest_detected = true;
        }
    }

    /* 惯性系重力低通 + 无偏航耦合倾角修正（acc_corr_q[3] = 0）。 */
    vqf_real_t acc_earth[3];
    VqfQuatRotate(f->gyr_quat, acc, acc_earth);
    VqfFilterVec(acc_earth, 3u, f->params.tau_acc_s, f->acc_ts_s,
                 f->acc_lp_b, f->acc_lp_a, f->acc_lp_state, f->last_acc_lp);

    VqfQuatRotate(f->acc_quat, f->last_acc_lp, acc_earth);
    VqfNormalize3(acc_earth);

    vqf_real_t acc_corr_q[4];
    const vqf_real_t q_w = sqrtf(fmaxf((acc_earth[2] + 1.0f) * 0.5f, 0.0f));
    if (q_w > 1e-6f)
    {
        const vqf_real_t half_inv_qw = 0.5f / q_w;
        acc_corr_q[0] = q_w;
        acc_corr_q[1] = acc_earth[1] * half_inv_qw;
        acc_corr_q[2] = -acc_earth[0] * half_inv_qw;
        acc_corr_q[3] = 0.0f;
    }
    else
    {
        acc_corr_q[0] = 0.0f;
        acc_corr_q[1] = 1.0f;
        acc_corr_q[2] = 0.0f;
        acc_corr_q[3] = 0.0f;
    }
    VqfQuatMultiply(acc_corr_q, f->acc_quat, f->acc_quat);
    VqfNormalize4(f->acc_quat);

    /* 静止 / 运动双模式 3x3 卡尔曼陀螺零偏估计。 */
    if (f->params.motion_bias_est_enabled || f->params.rest_bias_est_enabled)
    {
        const vqf_real_t bias_clip = f->params.bias_clip_dps * VQF_DEG2RAD_F;
        vqf_real_t acc_gyr_q[4], r_mat[9], bias_lp[2];

        VqfQuatMultiply(f->acc_quat, f->gyr_quat, acc_gyr_q);

        const vqf_real_t q0 = acc_gyr_q[0], q1 = acc_gyr_q[1], q2 = acc_gyr_q[2], q3 = acc_gyr_q[3];
        const vqf_real_t x2 = q1 + q1, y2 = q2 + q2, z2 = q3 + q3;
        const vqf_real_t xx = q1 * x2, yy = q2 * y2, zz = q3 * z2;
        const vqf_real_t xy = q1 * y2, xz = q1 * z2, yz = q2 * z2;
        const vqf_real_t wx = q0 * x2, wy = q0 * y2, wz = q0 * z2;

        r_mat[0] = 1.0f - (yy + zz);
        r_mat[1] = xy - wz;
        r_mat[2] = xz + wy;
        r_mat[3] = xy + wz;
        r_mat[4] = 1.0f - (xx + zz);
        r_mat[5] = yz - wx;
        r_mat[6] = xz - wy;
        r_mat[7] = yz + wx;
        r_mat[8] = 1.0f - (xx + yy);

        bias_lp[0] = r_mat[0] * f->bias_rad_s[0] + r_mat[1] * f->bias_rad_s[1] + r_mat[2] * f->bias_rad_s[2];
        bias_lp[1] = r_mat[3] * f->bias_rad_s[0] + r_mat[4] * f->bias_rad_s[1] + r_mat[5] * f->bias_rad_s[2];

        VqfFilterVec(r_mat, 9u, f->params.tau_acc_s, f->acc_ts_s,
                     f->acc_lp_b, f->acc_lp_a, f->motion_r_lp_state, r_mat);
        VqfFilterVec(bias_lp, 2u, f->params.tau_acc_s, f->acc_ts_s,
                     f->acc_lp_b, f->acc_lp_a, f->motion_bias_lp_state, bias_lp);

        vqf_real_t w[3] = {-1.0f, -1.0f, -1.0f};
        vqf_real_t e[3] = {0.0f, 0.0f, 0.0f};
        bool is_rest_update = false;

        if (f->rest_detected && f->params.rest_bias_est_enabled)
        {
            e[0] = f->rest_last_gyr_lp[0] - f->bias_rad_s[0];
            e[1] = f->rest_last_gyr_lp[1] - f->bias_rad_s[1];
            e[2] = f->rest_last_gyr_lp[2] - f->bias_rad_s[2];
            w[0] = w[1] = w[2] = f->bias_rest_w;
            is_rest_update = true;
        }
        else if (f->params.motion_bias_est_enabled)
        {
            const vqf_real_t inv_ts = 1.0f / f->acc_ts_s;
            e[0] = -acc_earth[1] * inv_ts + bias_lp[0] -
                   (r_mat[0] * f->bias_rad_s[0] + r_mat[1] * f->bias_rad_s[1] + r_mat[2] * f->bias_rad_s[2]);
            e[1] = acc_earth[0] * inv_ts + bias_lp[1] -
                   (r_mat[3] * f->bias_rad_s[0] + r_mat[4] * f->bias_rad_s[1] + r_mat[5] * f->bias_rad_s[2]);
            e[2] = -(r_mat[6] * f->bias_rad_s[0] + r_mat[7] * f->bias_rad_s[1] + r_mat[8] * f->bias_rad_s[2]);
            w[0] = f->bias_motion_w;
            w[1] = f->bias_motion_w;
            w[2] = f->bias_vertical_w;
        }

        if (f->bias_p[0] < f->bias_p0) f->bias_p[0] += f->bias_v;
        if (f->bias_p[4] < f->bias_p0) f->bias_p[4] += f->bias_v;
        if (f->bias_p[8] < f->bias_p0) f->bias_p[8] += f->bias_v;

        if (w[0] >= 0.0f)
        {
            VqfClip(e, 3u, -bias_clip, bias_clip);
            vqf_real_t k_gain[9];
            bool inv_ok;

            if (is_rest_update)
            {
                /* 静止态观测矩阵 R = I，省去两侧旋转矩阵乘法。 */
                memcpy(k_gain, f->bias_p, sizeof(k_gain));
                k_gain[0] += w[0];
                k_gain[4] += w[1];
                k_gain[8] += w[2];
                inv_ok = VqfMat3Inv(k_gain, k_gain);
                if (inv_ok)
                    VqfMat3Mul(f->bias_p, k_gain, k_gain);
            }
            else
            {
                VqfMat3MulTpsSecond(f->bias_p, r_mat, k_gain);
                VqfMat3Mul(r_mat, k_gain, k_gain);
                k_gain[0] += w[0];
                k_gain[4] += w[1];
                k_gain[8] += w[2];
                inv_ok = VqfMat3Inv(k_gain, k_gain);
                if (inv_ok)
                {
                    VqfMat3MulTpsFirst(r_mat, k_gain, k_gain);
                    VqfMat3Mul(f->bias_p, k_gain, k_gain);
                }
            }

            if (inv_ok)
            {
                f->bias_rad_s[0] += k_gain[0] * e[0] + k_gain[1] * e[1] + k_gain[2] * e[2];
                f->bias_rad_s[1] += k_gain[3] * e[0] + k_gain[4] * e[1] + k_gain[5] * e[2];
                f->bias_rad_s[2] += k_gain[6] * e[0] + k_gain[7] * e[1] + k_gain[8] * e[2];

                if (is_rest_update)
                {
                    VqfMat3Mul(k_gain, f->bias_p, k_gain);
                }
                else
                {
                    VqfMat3Mul(k_gain, r_mat, k_gain);
                    VqfMat3Mul(k_gain, f->bias_p, k_gain);
                }

                for (size_t i = 0u; i < 9u; ++i)
                    f->bias_p[i] -= k_gain[i];
                VqfClip(f->bias_rad_s, 3u, -bias_clip, bias_clip);
            }
        }
    }
}

void vqf_output(vqf_t *f)
{
    if (f == NULL || !f->initialized)
        return;

    VqfQuatMultiply(f->acc_quat, f->gyr_quat, f->q);
    VqfNormalize4(f->q);

    const float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];
    const float x2 = q1 + q1, y2 = q2 + q2, z2 = q3 + q3;
    const float xx = q1 * x2, yy = q2 * y2, zz = q3 * z2;
    const float xy = q1 * y2, xz = q1 * z2, yz = q2 * z2;
    const float wx = q0 * x2, wy = q0 * y2, wz = q0 * z2;

    f->r_mat[0][0] = 1.0f - (yy + zz);
    f->r_mat[0][1] = xy - wz;
    f->r_mat[0][2] = xz + wy;
    f->r_mat[1][0] = xy + wz;
    f->r_mat[1][1] = 1.0f - (xx + zz);
    f->r_mat[1][2] = yz - wx;
    f->r_mat[2][0] = xz - wy;
    f->r_mat[2][1] = yz + wx;
    f->r_mat[2][2] = 1.0f - (xx + yy);

    float sinp = 2.0f * (q0 * q2 - q1 * q3);
    if (sinp > 1.0f) sinp = 1.0f;
    else if (sinp < -1.0f) sinp = -1.0f;

    f->euler_rad[0] = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - (xx + yy));
    f->euler_rad[1] = asinf(sinp);
    f->euler_rad[2] = atan2f(2.0f * (q1 * q2 + q0 * q3), 1.0f - (yy + zz));

    if (!f->yaw_initialized)
    {
        f->last_yaw_rad = f->euler_rad[2];
        f->yaw_total_rad = f->euler_rad[2];
        f->yaw_laps = 0;
        f->yaw_initialized = true;
        return;
    }

    float yaw_diff = f->euler_rad[2] - f->last_yaw_rad;
    if (yaw_diff > VQF_PI_F)
    {
        yaw_diff -= 2.0f * VQF_PI_F;
        f->yaw_laps--;
    }
    else if (yaw_diff < -VQF_PI_F)
    {
        yaw_diff += 2.0f * VQF_PI_F;
        f->yaw_laps++;
    }
    f->yaw_total_rad += yaw_diff;
    f->last_yaw_rad = f->euler_rad[2];
}
