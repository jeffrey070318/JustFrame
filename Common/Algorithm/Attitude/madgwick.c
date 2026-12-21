/**
 * @file madgwick.c
 * @brief Madgwick 6 轴梯度下降 AHRS 实现。
 */

#include "madgwick.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>

bool madgwick_init(madgwick_t *m, float beta)
{
    if (m == NULL || !isfinite(beta) || beta < 0.0f)
        return false;
    m->beta = beta;
    madgwick_reset(m);
    m->initialized = true;
    return true;
}

void madgwick_reset(madgwick_t *m)
{
    if (m == NULL)
        return;
    m->q[0] = 1.0f;
    m->q[1] = 0.0f;
    m->q[2] = 0.0f;
    m->q[3] = 0.0f;
    m->euler_rad[0] = 0.0f;
    m->euler_rad[1] = 0.0f;
    m->euler_rad[2] = 0.0f;
}

bool madgwick_update_imu(madgwick_t *m, const float gyro_rad_s[3],
                         const float accel_m_s2[3], float dt_s)
{
    if (m == NULL || !m->initialized || gyro_rad_s == NULL || accel_m_s2 == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    float q0 = m->q[0];
    float q1 = m->q[1];
    float q2 = m->q[2];
    float q3 = m->q[3];

    const float gx = gyro_rad_s[0];
    const float gy = gyro_rad_s[1];
    const float gz = gyro_rad_s[2];

    float qdot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qdot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qdot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qdot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    float a[3];
    if (math_vec3_normalize(accel_m_s2, a))
    {
        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q0 = 4.0f * q0;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;
        const float _8q1 = 8.0f * q1;
        const float _8q2 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        float s0 = _4q0 * q2q2 + _2q2 * a[0] + _4q0 * q1q1 - _2q1 * a[1];
        float s1 = _4q1 * q3q3 - _2q3 * a[0] + 4.0f * q0q0 * q1 - _2q0 * a[1] - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * a[2];
        float s2 = 4.0f * q0q0 * q2 + _2q0 * a[0] + _4q2 * q3q3 - _2q3 * a[1] - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * a[2];
        float s3 = 4.0f * q1q1 * q3 - _2q1 * a[0] + 4.0f * q2q2 * q3 - _2q2 * a[1];

        const float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        if (sn > 1e-9f)
        {
            const float inv = 1.0f / sn;
            qdot0 -= m->beta * s0 * inv;
            qdot1 -= m->beta * s1 * inv;
            qdot2 -= m->beta * s2 * inv;
            qdot3 -= m->beta * s3 * inv;
        }
    }

    q0 += qdot0 * dt_s;
    q1 += qdot1 * dt_s;
    q2 += qdot2 * dt_s;
    q3 += qdot3 * dt_s;

    const float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (!isfinite(qn) || qn < 1e-9f)
        return false;

    m->q[0] = q0 / qn;
    m->q[1] = q1 / qn;
    m->q[2] = q2 / qn;
    m->q[3] = q3 / qn;

    m->euler_rad[0] = atan2f(2.0f * (m->q[0] * m->q[1] + m->q[2] * m->q[3]),
                             1.0f - 2.0f * (m->q[1] * m->q[1] + m->q[2] * m->q[2]));
    m->euler_rad[1] = asinf(math_clamp(2.0f * (m->q[0] * m->q[2] - m->q[3] * m->q[1]), -1.0f, 1.0f));
    m->euler_rad[2] = atan2f(2.0f * (m->q[0] * m->q[3] + m->q[1] * m->q[2]),
                             1.0f - 2.0f * (m->q[2] * m->q[2] + m->q[3] * m->q[3]));
    return true;
}
