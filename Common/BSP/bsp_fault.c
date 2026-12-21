/**
 * @file bsp_fault.c
 * @brief 致命异常安全停机回调表实现（无动态内存分配，支持防重入保护）。
 */

#include "bsp_fault.h"
#include <stddef.h>

typedef struct
{
    bsp_fault_safe_stop_fn_t fn;
    void *ctx;
} fault_hook_t;

static fault_hook_t s_hooks[BSP_FAULT_MAX_HOOKS];
static volatile bsp_fault_reason_t s_last_reason = BSP_FAULT_NONE;
static volatile uint32_t s_last_detail = 0u;
static volatile uint32_t s_trigger_count = 0u;
static volatile bool s_in_fault = false;

void bsp_fault_reset(void)
{
    for (uint8_t i = 0u; i < BSP_FAULT_MAX_HOOKS; ++i)
    {
        s_hooks[i].fn = NULL;
        s_hooks[i].ctx = NULL;
    }
    s_last_reason = BSP_FAULT_NONE;
    s_last_detail = 0u;
    s_trigger_count = 0u;
    s_in_fault = false;
}

bsp_status_t bsp_fault_register_safe_stop(bsp_fault_safe_stop_fn_t fn, void *ctx)
{
    if (fn == NULL)
        return BSP_ERR_INVALID_ARG;

    for (uint8_t i = 0u; i < BSP_FAULT_MAX_HOOKS; ++i)
    {
        if (s_hooks[i].fn == fn && s_hooks[i].ctx == ctx)
            return BSP_OK;
    }

    for (uint8_t i = 0u; i < BSP_FAULT_MAX_HOOKS; ++i)
    {
        if (s_hooks[i].fn == NULL)
        {
            s_hooks[i].fn = fn;
            s_hooks[i].ctx = ctx;
            return BSP_OK;
        }
    }

    return BSP_ERR_NO_MEM;
}

bsp_status_t bsp_fault_unregister_safe_stop(bsp_fault_safe_stop_fn_t fn, void *ctx)
{
    if (fn == NULL)
        return BSP_ERR_INVALID_ARG;

    for (uint8_t i = 0u; i < BSP_FAULT_MAX_HOOKS; ++i)
    {
        if (s_hooks[i].fn == fn && s_hooks[i].ctx == ctx)
        {
            s_hooks[i].fn = NULL;
            s_hooks[i].ctx = NULL;
            return BSP_OK;
        }
    }

    return BSP_ERR_INVALID_ARG;
}

void bsp_fault_trigger(bsp_fault_reason_t reason, uint32_t detail)
{
    s_last_reason = reason;
    s_last_detail = detail;
    s_trigger_count += 1u;

    if (s_in_fault)
        return;

    s_in_fault = true;
    for (uint8_t i = 0u; i < BSP_FAULT_MAX_HOOKS; ++i)
    {
        if (s_hooks[i].fn != NULL)
            s_hooks[i].fn(s_hooks[i].ctx);
    }
    s_in_fault = false;
}

bsp_fault_reason_t bsp_fault_last_reason(void)
{
    return s_last_reason;
}

uint32_t bsp_fault_last_detail(void)
{
    return s_last_detail;
}

uint32_t bsp_fault_trigger_count(void)
{
    return s_trigger_count;
}
