/**
 * @file zero_check.h
 * @brief 周期性编码器与航向角多圈过零展开器（零硬件依赖，支持任意正周期）。
 */

#ifndef ZERO_CHECK_H
#define ZERO_CHECK_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float period;       /* 单圈量程（如 8192.0f、360.0f、2*pi） */
    float half_period;
    float last_raw;
    int32_t rounds;
    float continuous;
    bool initialized;
} zero_check_t;

static inline bool zero_check_init(zero_check_t *zc, float period)
{
    if (zc == NULL || !isfinite(period) || period <= 0.0f)
        return false;
    zc->period = period;
    zc->half_period = 0.5f * period;
    zc->last_raw = 0.0f;
    zc->rounds = 0;
    zc->continuous = 0.0f;
    zc->initialized = false;
    return true;
}

static inline void zero_check_reset(zero_check_t *zc, float raw_val)
{
    if (zc == NULL || !isfinite(raw_val))
        return;
    zc->last_raw = raw_val;
    zc->rounds = 0;
    zc->continuous = raw_val;
    zc->initialized = true;
}

/* 输入单圈原始值，自动检测跨零跳变并输出连续多圈值。 */
static inline float zero_check_update(zero_check_t *zc, float raw_val)
{
    if (zc == NULL || !isfinite(raw_val) || zc->period <= 0.0f)
        return (zc != NULL) ? zc->continuous : 0.0f;

    if (!zc->initialized)
    {
        zero_check_reset(zc, raw_val);
        return zc->continuous;
    }

    const float diff = raw_val - zc->last_raw;
    if (diff < -zc->half_period)
        zc->rounds += 1;
    else if (diff > zc->half_period)
        zc->rounds -= 1;

    zc->last_raw = raw_val;
    zc->continuous = raw_val + (float)zc->rounds * zc->period;
    return zc->continuous;
}


#ifdef __cplusplus
}
#endif

#endif
