/**
 * @file bsp_fault.h
 * @brief 致命异常（HardFault/NMI/Assert）安全停机钩子注册与触发接口，零 HAL 依赖。
 */

#ifndef BSP_FAULT_H
#define BSP_FAULT_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_FAULT_MAX_HOOKS 8u

typedef enum
{
    BSP_FAULT_NONE = 0u,
    BSP_FAULT_HARDFAULT = 1u,
    BSP_FAULT_MEMMANAGE = 2u,
    BSP_FAULT_BUSFAULT = 3u,
    BSP_FAULT_USAGEFAULT = 4u,
    BSP_FAULT_ASSERT = 5u,
    BSP_FAULT_CRITICAL_SAFETY = 6u
} bsp_fault_reason_t;

/* 安全停机回调：可能在异常上下文执行，禁止阻塞、延时与动态内存分配。 */
typedef void (*bsp_fault_safe_stop_fn_t)(void *ctx);

/* 清空所有已注册安全停机回调及最近故障记录（常用于上电初始化或主机测试复位）。 */
void bsp_fault_reset(void);

/* 注册安全停机回调（如紧急关闭 PWM/电机使能）；同回调同上下文重复注册自动去重。 */
bsp_status_t bsp_fault_register_safe_stop(bsp_fault_safe_stop_fn_t fn, void *ctx);

/* 注销已注册的安全停机回调。 */
bsp_status_t bsp_fault_unregister_safe_stop(bsp_fault_safe_stop_fn_t fn, void *ctx);

/* 记录故障原因并依次执行全部安全停机回调（可重入保护，防止级联异常死循环）。 */
void bsp_fault_trigger(bsp_fault_reason_t reason, uint32_t detail);

/* 查询最近一次触发的故障原因、附加码及触发次数。 */
bsp_fault_reason_t bsp_fault_last_reason(void);
uint32_t bsp_fault_last_detail(void);
uint32_t bsp_fault_trigger_count(void);


#ifdef __cplusplus
}
#endif

#endif
