/**
 * @file median_filter.h
 * @brief 奇数窗口滑动中值滤波器（支持窗长 3 .. 15，抑制脉冲野值）。
 */

#ifndef MEDIAN_FILTER_H
#define MEDIAN_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MEDIAN_FILTER_MAX_WINDOW 15u

typedef struct
{
    float buf[MEDIAN_FILTER_MAX_WINDOW];
    uint8_t window;
    uint8_t count;
    uint8_t cursor;
    bool initialized;
} median_filter_t;

/* window 须为 [3, 15] 范围内的奇数。 */
bool median_filter_init(median_filter_t *mf, uint8_t window);
void median_filter_reset(median_filter_t *mf);
float median_filter_update(median_filter_t *mf, float sample);


#ifdef __cplusplus
}
#endif

#endif
