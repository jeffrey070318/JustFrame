/**
 * @file bsp_dwt.h
 * @brief 高精度周期计时、64 位单调微秒时间轴、超时判定与代码段耗时统计接口。
 */

#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 64 位绝对微秒超时器，避免 32 位周期计数器回绕导致误判。 */
typedef struct
{
    uint64_t start_us;
    uint64_t duration_us;
} bsp_dwt_timeout_t;

/* 代码段耗时统计，单位 us。 */
typedef struct
{
    uint32_t start_tick;
    float last_us;
    float max_us;
} bsp_dwt_profiler_t;

/* 初始化 DWT 周期计数器；cpu_freq_mhz 为内核主频（单位 MHz，如 H723 为 480）。 */
void bsp_dwt_init(uint32_t cpu_freq_mhz);

/* 返回距上次调用的时间间隔（单位 s），并更新 *cnt_last；可用于任务和中断。 */
float bsp_dwt_delta_s(uint32_t *cnt_last);
double bsp_dwt_delta_s64(uint32_t *cnt_last);

/* 返回上电以来的单调时间，单位分别为 us / ms / s；内部在短临界区内维护 64 位无回绕计数。 */
uint64_t bsp_dwt_now_us(void);
double bsp_dwt_now_ms(void);
double bsp_dwt_now_s(void);

/* 忙等微秒延时；禁止在实时控制循环或中断上下文长时间调用。 */
void bsp_dwt_delay_us(uint32_t us);

/* 设置超时点（duration_ms <= 0 表示立即到期）及查询是否到期。 */
void bsp_dwt_timeout_start(bsp_dwt_timeout_t *timeout, float duration_ms);
bool bsp_dwt_timeout_expired(const bsp_dwt_timeout_t *timeout);

/* 成对测量代码段执行耗时（单位 us），并自动记录历史峰值。 */
void bsp_dwt_profile_begin(bsp_dwt_profiler_t *profiler);
void bsp_dwt_profile_end(bsp_dwt_profiler_t *profiler);


#ifdef __cplusplus
}
#endif

#endif
