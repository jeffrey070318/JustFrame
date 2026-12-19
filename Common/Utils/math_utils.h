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

#endif
