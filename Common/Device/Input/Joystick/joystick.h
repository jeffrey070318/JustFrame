/**
 * @file joystick.h
 * @brief 模拟 ADC 摇杆通道驱动（4 点滑动平均滤波 + 中心偏置校准 + 死区去偏 + 归一化 [-1.0, 1.0]）。
 */

#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_adc.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t raw_min;    /* 有效最小 ADC 值（如 0） */
    uint16_t raw_center; /* 中心静止 ADC 值（如 2048） */
    uint16_t raw_max;    /* 有效最大 ADC 值（如 4095） */
    uint16_t deadband;   /* 中心死区半宽（ADC LSB） */
    bool invert;
    bsp_adc_cfg_t adc;   /* 可选硬件 ADC 绑定：adc.unit != 0 时自动调用 bsp_adc_open */
} joystick_axis_cfg_t;

typedef struct
{
    joystick_axis_cfg_t cfg;
    bsp_adc_dev_t *adc;
    uint16_t hist[4];
    uint8_t hist_count;
    uint8_t hist_idx;
    float norm_val;      /* 归一化输出 [-1.0, 1.0] */
    bool initialized;
} joystick_axis_t;

bool joystick_axis_init(joystick_axis_t *ax, const joystick_axis_cfg_t *cfg);
float joystick_axis_update(joystick_axis_t *ax, uint16_t raw_adc);
bool joystick_axis_read_update(joystick_axis_t *ax, float *norm_out);


#ifdef __cplusplus
}
#endif

#endif
