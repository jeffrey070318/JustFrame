/**
 * @file math_utils.h
 * @brief 零硬件依赖的通用数学工具、角度环绕、一阶低通滤波与斜坡限速器。
 */

#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MATH_PI         3.14159265358979323846f
#define MATH_TWO_PI     6.28318530717958647692f
#define MATH_HALF_PI    1.57079632679489661923f
#define MATH_DEG_TO_RAD 0.01745329251994329577f
#define MATH_RAD_TO_DEG 57.2957795130823208768f

static inline float math_clamp(float x, float lo, float hi)
{
    if (!isfinite(x))
        return 0.0f;
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static inline float math_abs_clamp(float x, float max_abs)
{
    return math_clamp(x, -max_abs, max_abs);
}

static inline float math_deadband(float x, float half_width)
{
    if (!isfinite(x) || fabsf(x) < half_width)
        return 0.0f;
    return x;
}

static inline float math_sign(float x)
{
    if (x > 0.0f)
        return 1.0f;
    if (x < 0.0f)
        return -1.0f;
    return 0.0f;
}

static inline float math_lerp(float a, float b, float t)
{
    return a + (b - a) * t;
}

/* 将任意弧度角归一化至 [-pi, pi)。 */
static inline float math_wrap_rad(float rad)
{
    if (!isfinite(rad))
        return 0.0f;
    float r = fmodf(rad + MATH_PI, MATH_TWO_PI);
    if (r < 0.0f)
        r += MATH_TWO_PI;
    return r - MATH_PI;
}

/* 将任意弧度角归一化至 [0, 2*pi)。 */
static inline float math_wrap_2pi(float rad)
{
    if (!isfinite(rad))
        return 0.0f;
    float r = fmodf(rad, MATH_TWO_PI);
    if (r < 0.0f)
        r += MATH_TWO_PI;
    return r;
}

/* 计算 target - current 的最短有向角差（rad），范围 [-pi, pi)。 */
static inline float math_angle_diff_rad(float target_rad, float current_rad)
{
    return math_wrap_rad(target_rad - current_rad);
}

/* 二维向量逆时针旋转（angle_rad 单位 rad；云台相对底盘逆时针偏角 theta 时，v_c = Rz(theta) * v_g）。 */
static inline bool math_rotate_2d(float x, float y, float angle_rad, float *x_out, float *y_out)
{
    if (x_out == NULL || y_out == NULL || !isfinite(x) || !isfinite(y) || !isfinite(angle_rad))
        return false;
    const float c = cosf(angle_rad);
    const float s = sinf(angle_rad);
    *x_out = x * c - y * s;
    *y_out = x * s + y * c;
    return true;
}

/* 一阶低通滤波器（RC 时间常数 tau_s，单位 s）。 */
typedef struct
{
    float tau_s;
    float out;
    bool initialized;
} math_lpf_t;

static inline void math_lpf_init(math_lpf_t *f, float tau_s, float init_val)
{
    f->tau_s = (isfinite(tau_s) && tau_s > 0.0f) ? tau_s : 0.0f;
    f->out = isfinite(init_val) ? init_val : 0.0f;
    f->initialized = true;
}

static inline void math_lpf_init_cutoff(math_lpf_t *f, float cutoff_hz, float init_val)
{
    const float tau = (isfinite(cutoff_hz) && cutoff_hz > 0.0f)
                          ? (1.0f / (MATH_TWO_PI * cutoff_hz))
                          : 0.0f;
    math_lpf_init(f, tau, init_val);
}

static inline float math_lpf_update(math_lpf_t *f, float input, float dt_s)
{
    if (!isfinite(input))
        return f->out;
    if (!f->initialized || f->tau_s <= 0.0f || !isfinite(dt_s) || dt_s <= 0.0f)
    {
        f->out = input;
        f->initialized = true;
        return f->out;
    }
    const float alpha = dt_s / (f->tau_s + dt_s);
    f->out += alpha * (input - f->out);
    return f->out;
}

/* 斜坡限速器（限制输出每秒最大变化速率 max_rate_per_s）。 */
typedef struct
{
    float max_rate_per_s;
    float min_val;
    float max_val;
    float out;
    bool has_limits;
} math_ramp_t;

static inline void math_ramp_init(math_ramp_t *r, float max_rate_per_s, float init_val)
{
    r->max_rate_per_s = (isfinite(max_rate_per_s) && max_rate_per_s > 0.0f) ? max_rate_per_s : 0.0f;
    r->min_val = 0.0f;
    r->max_val = 0.0f;
    r->out = isfinite(init_val) ? init_val : 0.0f;
    r->has_limits = false;
}

static inline void math_ramp_set_limits(math_ramp_t *r, float min_val, float max_val)
{
    r->min_val = min_val;
    r->max_val = max_val;
    r->has_limits = (min_val <= max_val);
    if (r->has_limits)
        r->out = math_clamp(r->out, min_val, max_val);
}

static inline float math_ramp_update(math_ramp_t *r, float target, float dt_s)
{
    if (!isfinite(target) || !isfinite(dt_s) || dt_s <= 0.0f)
        return r->out;
    if (r->has_limits)
        target = math_clamp(target, r->min_val, r->max_val);

    if (r->max_rate_per_s <= 0.0f)
    {
        r->out = target;
        return r->out;
    }

    const float max_step = r->max_rate_per_s * dt_s;
    const float diff = target - r->out;
    if (diff > max_step)
        r->out += max_step;
    else if (diff < -max_step)
        r->out -= max_step;
    else
        r->out = target;
    return r->out;
}

/* 三次 Hermite 平滑插值，输入 t 自动限幅至 [0, 1]，输出 [0, 1]。 */
static inline float math_smoothstep(float t)
{
    const float u = math_clamp(t, 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

/* 非对称加减速斜坡限速器：允许分别配置正向增量速率与负向减速速率（均 >= 0，单位/s）。 */
typedef struct
{
    float accel_rate;
    float decel_rate;
    float out;
} math_asym_ramp_t;

static inline void math_asym_ramp_init(math_asym_ramp_t *r, float accel_rate,
                                       float decel_rate, float init_val)
{
    r->accel_rate = (isfinite(accel_rate) && accel_rate > 0.0f) ? accel_rate : 0.0f;
    r->decel_rate = (isfinite(decel_rate) && decel_rate > 0.0f) ? decel_rate : 0.0f;
    r->out = isfinite(init_val) ? init_val : 0.0f;
}

static inline float math_asym_ramp_update(math_asym_ramp_t *r, float target, float dt_s)
{
    if (!isfinite(target) || !isfinite(dt_s) || dt_s <= 0.0f)
        return r->out;

    const float diff = target - r->out;
    const bool expanding = (fabsf(target) > fabsf(r->out)) && ((target * r->out) >= 0.0f);
    const float rate = expanding ? r->accel_rate : r->decel_rate;
    if (rate <= 0.0f)
    {
        r->out = target;
        return r->out;
    }

    const float max_step = rate * dt_s;
    if (diff > max_step)
        r->out += max_step;
    else if (diff < -max_step)
        r->out -= max_step;
    else
        r->out = target;
    return r->out;
}

/* 三维向量基础运算。 */
static inline float math_vec3_dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void math_vec3_cross(const float a[3], const float b[3], float out[3])
{
    const float x = a[1] * b[2] - a[2] * b[1];
    const float y = a[2] * b[0] - a[0] * b[2];
    const float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

static inline float math_vec3_norm(const float v[3])
{
    return sqrtf(math_vec3_dot(v, v));
}

static inline bool math_vec3_normalize(const float v[3], float out[3])
{
    const float n = math_vec3_norm(v);
    if (!isfinite(n) || n < 1e-12f)
        return false;
    const float inv = 1.0f / n;
    out[0] = v[0] * inv;
    out[1] = v[1] * inv;
    out[2] = v[2] * inv;
    return true;
}

/* 单位四元数 q={w,x,y,z} 旋转三维向量：v_out = q * v * q^-1（机体系到世界系）。 */
static inline void math_quat_rotate_vec3(const float q[4], const float v[3], float out[3])
{
    const float w = q[0];
    const float qv[3] = {q[1], q[2], q[3]};
    float t[3];
    float c[3];
    math_vec3_cross(qv, v, t);
    t[0] *= 2.0f;
    t[1] *= 2.0f;
    t[2] *= 2.0f;
    math_vec3_cross(qv, t, c);
    out[0] = v[0] + w * t[0] + c[0];
    out[1] = v[1] + w * t[1] + c[1];
    out[2] = v[2] + w * t[2] + c[2];
}

/* 单位四元数逆旋转三维向量：v_out = q^-1 * v * q（世界系到机体系）。 */
static inline void math_quat_inv_rotate_vec3(const float q[4], const float v[3], float out[3])
{
    const float q_conj[4] = {q[0], -q[1], -q[2], -q[3]};
    math_quat_rotate_vec3(q_conj, v, out);
}

/* IEEE-754 半精度 float16 与单精度 float 互转（常用于 CAN 紧凑打包与硬件四元数解析）。 */
static inline float math_float16_to_float(uint16_t h)
{
    const uint32_t sign = ((uint32_t)(h & 0x8000u)) << 16;
    const uint32_t exp = (uint32_t)((h >> 10) & 0x1Fu);
    const uint32_t mant = (uint32_t)(h & 0x03FFu);
    uint32_t bits = 0u;

    if (exp == 0u)
    {
        if (mant == 0u)
        {
            bits = sign;
        }
        else
        {
            uint32_t m = mant;
            uint32_t e = 127u - 14u;
            while ((m & 0x0400u) == 0u)
            {
                m <<= 1;
                e -= 1u;
            }
            m &= 0x03FFu;
            bits = sign | (e << 23) | (m << 13);
        }
    }
    else if (exp == 31u)
    {
        bits = sign | 0x7F800000u | (mant << 13);
    }
    else
    {
        bits = sign | ((exp + (127u - 15u)) << 23) | (mant << 13);
    }

    union
    {
        uint32_t u;
        float f;
    } cvt;
    cvt.u = bits;
    return cvt.f;
}

static inline uint16_t math_float_to_float16(float x)
{
    union
    {
        uint32_t u;
        float f;
    } cvt;
    cvt.f = x;

    const uint16_t sign = (uint16_t)((cvt.u >> 16) & 0x8000u);
    const int32_t exp = (int32_t)((cvt.u >> 23) & 0xFFu) - 127;
    const uint32_t mant = cvt.u & 0x007FFFFFu;

    if (exp == 128)
        return (uint16_t)(sign | 0x7C00u | ((mant != 0u) ? 0x0200u : 0u));
    if (exp > 15)
        return (uint16_t)(sign | 0x7C00u);
    if (exp < -14)
        return sign;

    return (uint16_t)(sign | ((uint16_t)(exp + 15) << 10) | (uint16_t)(mant >> 13));
}


#ifdef __cplusplus
}
#endif

#endif
