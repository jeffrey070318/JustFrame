/**
 * @file mahony.c
 * @brief 六轴 Mahony 互补滤波实现。
 */

#include "mahony.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void mahony_compute_euler(mahony_t *f)
{
    const float w = f->q[0];
    const float x = f->q[1];
    const float y = f->q[2];
    const float z = f->q[3];

    const float sinr_cosp = 2.0f * (w * x + y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    f->euler_rad[0] = atan2f(sinr_cosp, cosr_cosp);

    const float sinp = math_clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
    f->euler_rad[1] = asinf(sinp);

    const float siny_cosp = 2.0f * (w * z + x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    f->euler_rad[2] = atan2f(siny_cosp, cosy_cosp);
}

void mahony_init(mahony_t *f, float kp, float ki)
{
    if (f == NULL)
        return;

    memset(f, 0, sizeof(*f));
    f->kp = (isfinite(kp) && kp >= 0.0f) ? kp : 0.5f;
    f->ki = (isfinite(ki) && ki >= 0.0f) ? ki : 0.0f;
    f->q[0] = 1.0f;
    f->initialized = true;
}

void mahony_reset(mahony_t *f)
{
    if (f == NULL)
        return;
    mahony_init(f, f->kp, f->ki);
}

bool mahony_update(mahony_t *f, const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s)
{
    if (f == NULL || !f->initialized || gyro_rad_s == NULL || accel_m_s2 == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    float gx = gyro_rad_s[0];
    float gy = gyro_rad_s[1];
    float gz = gyro_rad_s[2];
    float ax = accel_m_s2[0];
    float ay = accel_m_s2[1];
    float az = accel_m_s2[2];
    if (!isfinite(gx + gy + gz + ax + ay + az))
        return false;

    const float acc_norm_sq = ax * ax + ay * ay + az * az;
    if (acc_norm_sq > 1e-6f)
    {
        const float inv_acc = 1.0f / sqrtf(acc_norm_sq);
        ax *= inv_acc;
        ay *= inv_acc;
        az *= inv_acc;

        /* 机体系下的估计重力方向（世界系 +Z 经四元数共轭投影到机体系）。 */
        const float vx = 2.0f * (f->q[1] * f->q[3] - f->q[0] * f->q[2]);
        const float vy = 2.0f * (f->q[0] * f->q[1] + f->q[2] * f->q[3]);
        const float vz = f->q[0] * f->q[0] - f->q[1] * f->q[1] -
                         f->q[2] * f->q[2] + f->q[3] * f->q[3];

        /* 叉积误差：accel × v_est */
        const float ex = ay * vz - az * vy;
        const float ey = az * vx - ax * vz;
        const float ez = ax * vy - ay * vx;

        if (f->ki > 0.0f)
        {
            f->err_int[0] += f->ki * ex * dt_s;
            f->err_int[1] += f->ki * ey * dt_s;
            f->err_int[2] += f->ki * ez * dt_s;
            gx += f->err_int[0];
            gy += f->err_int[1];
            gz += f->err_int[2];
        }

        gx += f->kp * ex;
        gy += f->kp * ey;
        gz += f->kp * ez;
    }

    const float half_dt = 0.5f * dt_s;
    const float q0 = f->q[0];
    const float q1 = f->q[1];
    const float q2 = f->q[2];
    const float q3 = f->q[3];

    f->q[0] += (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    f->q[1] += ( q0 * gx + q2 * gz - q3 * gy) * half_dt;
    f->q[2] += ( q0 * gy - q1 * gz + q3 * gx) * half_dt;
    f->q[3] += ( q0 * gz + q1 * gy - q2 * gx) * half_dt;

    const float q_norm_sq = f->q[0] * f->q[0] + f->q[1] * f->q[1] +
                            f->q[2] * f->q[2] + f->q[3] * f->q[3];
    if (!isfinite(q_norm_sq) || q_norm_sq < 1e-12f)
    {
        mahony_reset(f);
        return false;
    }

    const float inv_q = 1.0f / sqrtf(q_norm_sq);
    f->q[0] *= inv_q;
    f->q[1] *= inv_q;
    f->q[2] *= inv_q;
    f->q[3] *= inv_q;

    mahony_compute_euler(f);
    return true;
}
