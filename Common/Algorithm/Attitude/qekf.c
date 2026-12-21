/**
 * @file qekf.c
 * @brief 6 状态四元数 EKF（四元数 + 陀螺零偏）纯 C 零外部矩阵库实现。
 */

#include "qekf.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool invert_3x3(const float a[3][3], float inv[3][3])
{
    const float c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    const float c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
    const float c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    const float det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if (!isfinite(det) || fabsf(det) < 1e-12f)
        return false;

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[1][0] = c01 * inv_det;
    inv[2][0] = c02 * inv_det;

    inv[0][1] = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]) * inv_det;
    inv[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv_det;
    inv[2][1] = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]) * inv_det;

    inv[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv_det;
    inv[1][2] = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]) * inv_det;
    inv[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv_det;
    return true;
}

static void qekf_extract_euler(qekf_t *ekf)
{
    const float w = ekf->q[0];
    const float x = ekf->q[1];
    const float y = ekf->q[2];
    const float z = ekf->q[3];

    const float sinr_cosp = 2.0f * (w * x + y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    ekf->euler_rad[0] = atan2f(sinr_cosp, cosr_cosp);

    const float sinp = math_clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
    ekf->euler_rad[1] = asinf(sinp);

    const float siny_cosp = 2.0f * (w * z + x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    const float yaw = atan2f(siny_cosp, cosy_cosp);

    const float dyaw = yaw - ekf->last_yaw_rad;
    if (dyaw < -MATH_PI)
        ekf->yaw_rounds += 1;
    else if (dyaw > MATH_PI)
        ekf->yaw_rounds -= 1;
    ekf->last_yaw_rad = yaw;
    ekf->euler_rad[2] = yaw;
    ekf->yaw_total_rad = yaw + (float)ekf->yaw_rounds * MATH_TWO_PI;
}

void qekf_default_cfg(qekf_cfg_t *cfg)
{
    if (cfg == NULL)
        return;
    cfg->q_quat = 10.0f;
    cfg->q_bias = 0.001f;
    cfg->r_accel = 100000.0f;
    cfg->lambda = 0.9996f;
    cfg->chi_square_th = 0.5f;
    cfg->acc_lpf_tau_s = 0.005f;
    cfg->bias_limit_rad_s = 0.1f;
}

void qekf_reset(qekf_t *ekf)
{
    if (ekf == NULL)
        return;
    const qekf_cfg_t cfg = ekf->cfg;
    memset(ekf, 0, sizeof(*ekf));
    ekf->cfg = cfg;
    ekf->q[0] = 1.0f;
    for (uint8_t i = 0u; i < 6u; ++i)
        ekf->p[i][i] = (i < 4u) ? 10000.0f : 100.0f;
    ekf->initialized = true;
}

bool qekf_init(qekf_t *ekf, const qekf_cfg_t *cfg)
{
    if (ekf == NULL)
        return false;
    if (cfg != NULL)
        ekf->cfg = *cfg;
    else
        qekf_default_cfg(&ekf->cfg);

    if (ekf->cfg.lambda <= 0.0f || ekf->cfg.lambda > 1.0f)
        ekf->cfg.lambda = 0.9996f;
    if (ekf->cfg.r_accel <= 0.0f)
        ekf->cfg.r_accel = 100000.0f;
    if (ekf->cfg.bias_limit_rad_s <= 0.0f)
        ekf->cfg.bias_limit_rad_s = 0.1f;

    qekf_reset(ekf);
    return true;
}

bool qekf_update(qekf_t *ekf, const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s)
{
    if (ekf == NULL || !ekf->initialized || gyro_rad_s == NULL || accel_m_s2 == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    const float half_dt = 0.5f * dt_s;
    const float gx = gyro_rad_s[0] - ekf->gyro_bias[0];
    const float gy = gyro_rad_s[1] - ekf->gyro_bias[1];
    const float gz = gyro_rad_s[2] - ekf->gyro_bias[2];

    const float q0 = ekf->q[0];
    const float q1 = ekf->q[1];
    const float q2 = ekf->q[2];
    const float q3 = ekf->q[3];

    /* 构造 6x6 状态转移矩阵 F（四元数运动学 + 零偏随机游走）。 */
    float F[6][6];
    memset(F, 0, sizeof(F));
    for (uint8_t i = 0u; i < 6u; ++i)
        F[i][i] = 1.0f;

    F[0][1] = -gx * half_dt; F[0][2] = -gy * half_dt; F[0][3] = -gz * half_dt;
    F[1][0] =  gx * half_dt; F[1][2] =  gz * half_dt; F[1][3] = -gy * half_dt;
    F[2][0] =  gy * half_dt; F[2][1] = -gz * half_dt; F[2][3] =  gx * half_dt;
    F[3][0] =  gz * half_dt; F[3][1] =  gy * half_dt; F[3][2] = -gx * half_dt;

    /* 四元数对陀螺零偏偏导 -0.5*dt*Omega(q)。 */
    F[0][4] =  q1 * half_dt; F[0][5] =  q2 * half_dt;
    F[1][4] = -q0 * half_dt; F[1][5] =  q3 * half_dt;
    F[2][4] = -q3 * half_dt; F[2][5] = -q0 * half_dt;
    F[3][4] =  q2 * half_dt; F[3][5] = -q1 * half_dt;

    /* 预测四元数并归一化。 */
    float qp[4] = {
        q0 + half_dt * (-q1 * gx - q2 * gy - q3 * gz),
        q1 + half_dt * ( q0 * gx + q2 * gz - q3 * gy),
        q2 + half_dt * ( q0 * gy - q1 * gz + q3 * gx),
        q3 + half_dt * ( q0 * gz + q1 * gy - q2 * gx),
    };
    const float qn = sqrtf(qp[0] * qp[0] + qp[1] * qp[1] + qp[2] * qp[2] + qp[3] * qp[3]);
    if (!isfinite(qn) || qn < 1e-9f)
        return false;
    for (uint8_t i = 0u; i < 4u; ++i)
        qp[i] /= qn;

    /* 协方差预测 P- = F * P * F^T + Q。 */
    float fp[6][6];
    float pm[6][6];
    for (uint8_t i = 0u; i < 6u; ++i)
    {
        for (uint8_t j = 0u; j < 6u; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < 6u; ++k)
                sum += F[i][k] * ekf->p[k][j];
            fp[i][j] = sum;
        }
    }
    for (uint8_t i = 0u; i < 6u; ++i)
    {
        for (uint8_t j = 0u; j < 6u; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < 6u; ++k)
                sum += fp[i][k] * F[j][k];
            pm[i][j] = sum;
        }
    }

    for (uint8_t i = 0u; i < 4u; ++i)
        pm[i][i] += ekf->cfg.q_quat * dt_s;
    pm[4][4] = pm[4][4] / ekf->cfg.lambda + ekf->cfg.q_bias * dt_s;
    pm[5][5] = pm[5][5] / ekf->cfg.lambda + ekf->cfg.q_bias * dt_s;

    /* 加速度低通与归一化。 */
    if (!ekf->acc_lpf_init || ekf->cfg.acc_lpf_tau_s <= 0.0f)
    {
        memcpy(ekf->acc_lpf, accel_m_s2, sizeof(ekf->acc_lpf));
        ekf->acc_lpf_init = true;
    }
    else
    {
        const float alpha = dt_s / (ekf->cfg.acc_lpf_tau_s + dt_s);
        for (uint8_t i = 0u; i < 3u; ++i)
            ekf->acc_lpf[i] += alpha * (accel_m_s2[i] - ekf->acc_lpf[i]);
    }

    float z[3];
    ekf->accel_accepted = false;
    if (math_vec3_normalize(ekf->acc_lpf, z))
    {
        /* 预测重力方向 h(q) 与量测雅可比 H(3x6)。 */
        const float h[3] = {
            2.0f * (qp[1] * qp[3] - qp[0] * qp[2]),
            2.0f * (qp[0] * qp[1] + qp[2] * qp[3]),
            qp[0] * qp[0] - qp[1] * qp[1] - qp[2] * qp[2] + qp[3] * qp[3],
        };
        const float innov[3] = {z[0] - h[0], z[1] - h[1], z[2] - h[2]};

        float H[3][6];
        memset(H, 0, sizeof(H));
        H[0][0] = -2.0f * qp[2]; H[0][1] =  2.0f * qp[3]; H[0][2] = -2.0f * qp[0]; H[0][3] = 2.0f * qp[1];
        H[1][0] =  2.0f * qp[1]; H[1][1] =  2.0f * qp[0]; H[1][2] =  2.0f * qp[3]; H[1][3] = 2.0f * qp[2];
        H[2][0] =  2.0f * qp[0]; H[2][1] = -2.0f * qp[1]; H[2][2] = -2.0f * qp[2]; H[2][3] = 2.0f * qp[3];

        /* 新息协方差 S = H * P- * H^T + R。 */
        float ph_t[6][3];
        for (uint8_t i = 0u; i < 6u; ++i)
        {
            for (uint8_t j = 0u; j < 3u; ++j)
            {
                float sum = 0.0f;
                for (uint8_t k = 0u; k < 4u; ++k)
                    sum += pm[i][k] * H[j][k];
                ph_t[i][j] = sum;
            }
        }

        float S[3][3];
        for (uint8_t i = 0u; i < 3u; ++i)
        {
            for (uint8_t j = 0u; j < 3u; ++j)
            {
                float sum = 0.0f;
                for (uint8_t k = 0u; k < 4u; ++k)
                    sum += H[i][k] * ph_t[k][j];
                S[i][j] = sum + ((i == j) ? ekf->cfg.r_accel : 0.0f);
            }
        }

        float S_inv[3][3];
        if (invert_3x3(S, S_inv))
        {
            /* 卡方检验：判定是否存在剧烈运动加速度。 */
            float chi = 0.0f;
            for (uint8_t i = 0u; i < 3u; ++i)
            {
                for (uint8_t j = 0u; j < 3u; ++j)
                    chi += innov[i] * S_inv[i][j] * innov[j];
            }
            ekf->chi_square = chi;

            const bool pass = (!ekf->converged) || (chi < ekf->cfg.chi_square_th);
            if (chi < 0.1f * ekf->cfg.chi_square_th)
                ekf->converged = true;

            if (pass)
            {
                float K[6][3];
                for (uint8_t i = 0u; i < 6u; ++i)
                {
                    for (uint8_t j = 0u; j < 3u; ++j)
                    {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 3u; ++k)
                            sum += ph_t[i][k] * S_inv[k][j];
                        K[i][j] = sum;
                    }
                }

                float dx[6] = {0};
                for (uint8_t i = 0u; i < 6u; ++i)
                    dx[i] = K[i][0] * innov[0] + K[i][1] * innov[1] + K[i][2] * innov[2];

                /* 仅用加速度计修正横滚/俯仰与 XY 零偏，不污染 Z 轴零偏。 */
                for (uint8_t i = 0u; i < 4u; ++i)
                    qp[i] += dx[i];
                ekf->gyro_bias[0] = math_abs_clamp(ekf->gyro_bias[0] + dx[4], ekf->cfg.bias_limit_rad_s);
                ekf->gyro_bias[1] = math_abs_clamp(ekf->gyro_bias[1] + dx[5], ekf->cfg.bias_limit_rad_s);

                /* 更新协方差 P = (I - K*H) * P-。 */
                float kh[6][6];
                for (uint8_t i = 0u; i < 6u; ++i)
                {
                    for (uint8_t j = 0u; j < 6u; ++j)
                    {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 3u; ++k)
                            sum += K[i][k] * H[k][j];
                        kh[i][j] = ((i == j) ? 1.0f : 0.0f) - sum;
                    }
                }

                for (uint8_t i = 0u; i < 6u; ++i)
                {
                    for (uint8_t j = 0u; j < 6u; ++j)
                    {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 6u; ++k)
                            sum += kh[i][k] * pm[k][j];
                        ekf->p[i][j] = sum;
                    }
                }

                ekf->accel_accepted = true;
            }
            else
            {
                memcpy(ekf->p, pm, sizeof(pm));
            }
        }
        else
        {
            memcpy(ekf->p, pm, sizeof(pm));
        }
    }
    else
    {
        memcpy(ekf->p, pm, sizeof(pm));
    }

    const float qn2 = sqrtf(qp[0] * qp[0] + qp[1] * qp[1] + qp[2] * qp[2] + qp[3] * qp[3]);
    if (!isfinite(qn2) || qn2 < 1e-9f)
        return false;
    for (uint8_t i = 0u; i < 4u; ++i)
        ekf->q[i] = qp[i] / qn2;

    qekf_extract_euler(ekf);
    return true;
}
