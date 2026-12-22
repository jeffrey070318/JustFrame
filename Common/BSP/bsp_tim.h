/**
 * @file bsp_tim.h
 * @brief 平台无关硬件定时器周期中断接口，支持运行期重设频率与注册带上下文回调。
 */

#ifndef BSP_TIM_H
#define BSP_TIM_H

#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 定时器周期更新回调，在定时器中断上下文执行，禁止阻塞与动态内存分配。 */
typedef void (*bsp_tim_cb_t)(void *ctx);

/* 启动指定定时器周期中断；timer_id 为物理序号（如 2 表示 TIM2），freq_hz 为 0 时沿用 .ioc 默认频率。 */
bsp_status_t bsp_tim_start_it(uint8_t timer_id, uint32_t freq_hz, bsp_tim_cb_t cb, void *ctx);

/* 停止指定定时器周期中断并解绑回调。 */
bsp_status_t bsp_tim_stop_it(uint8_t timer_id);


#ifdef __cplusplus
}
#endif

#endif
