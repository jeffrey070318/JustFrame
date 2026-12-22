/**
 * @file hcsr04.h
 * @brief HC-SR04 非阻塞超声波测距驱动（DWT 10 us Trig + EXTI 双边沿微秒飞行时间测量）。
 */

#ifndef HCSR04_H
#define HCSR04_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_gpio_pin_t trig_pin;
    bsp_gpio_pin_t echo_pin;
    float min_dist_m; /* 默认 0.02 m */
    float max_dist_m; /* 默认 4.00 m */
} hcsr04_cfg_t;

typedef struct
{
    hcsr04_cfg_t cfg;
    volatile uint64_t rise_us;
    volatile bool measuring;
    volatile bool waiting_fall;
    volatile float dist_m;
    volatile bool valid;
    bool initialized;
} hcsr04_t;

bsp_status_t hcsr04_init(hcsr04_t *dev, const hcsr04_cfg_t *cfg);

/* 发送 10 us Trig 触发脉冲（若上次测量未结束且未超时则直接返回 BSP_ERR_BUSY）。 */
bsp_status_t hcsr04_trigger(hcsr04_t *dev);

bool hcsr04_get_distance(const hcsr04_t *dev, float *dist_m_out);


#ifdef __cplusplus
}
#endif

#endif
