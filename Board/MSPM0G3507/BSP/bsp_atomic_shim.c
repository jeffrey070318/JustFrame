/**
 * @file bsp_atomic_shim.c
 * @brief Cortex-M0+（armv6-m）无 LDREX/STREX 指令时的 __atomic_* 弱符号补齐，使用 PRIMASK 保存/恢复确保嵌套临界区安全。
 */

#include <stdbool.h>
#include <stdint.h>
#include "ti_msp_dl_config.h"

static inline uint32_t atomic_lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void atomic_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

#define DEFINE_ATOMIC_OPS(SUFFIX, TYPE)                                                            \
    __attribute__((weak)) TYPE __atomic_load_##SUFFIX(const volatile void *ptr, int memorder)      \
    {                                                                                              \
        (void)memorder;                                                                            \
        const uint32_t p = atomic_lock();                                                          \
        const TYPE val = *(const volatile TYPE *)ptr;                                              \
        atomic_unlock(p);                                                                          \
        return val;                                                                                \
    }                                                                                              \
    __attribute__((weak)) void __atomic_store_##SUFFIX(volatile void *ptr, TYPE val, int memorder) \
    {                                                                                              \
        (void)memorder;                                                                            \
        const uint32_t p = atomic_lock();                                                          \
        *(volatile TYPE *)ptr = val;                                                               \
        atomic_unlock(p);                                                                          \
    }                                                                                              \
    __attribute__((weak)) TYPE __atomic_exchange_##SUFFIX(volatile void *ptr, TYPE val,            \
                                                          int memorder)                            \
    {                                                                                              \
        (void)memorder;                                                                            \
        const uint32_t p = atomic_lock();                                                          \
        const TYPE prev = *(volatile TYPE *)ptr;                                                   \
        *(volatile TYPE *)ptr = val;                                                               \
        atomic_unlock(p);                                                                          \
        return prev;                                                                               \
    }                                                                                              \
    __attribute__((weak)) bool __atomic_compare_exchange_##SUFFIX(                                 \
        volatile void *ptr, void *expected, TYPE desired, bool weak, int succ, int fail)           \
    {                                                                                              \
        (void)weak;                                                                                \
        (void)succ;                                                                                \
        (void)fail;                                                                                \
        const uint32_t p = atomic_lock();                                                          \
        const TYPE cur = *(volatile TYPE *)ptr;                                                    \
        const TYPE exp = *(TYPE *)expected;                                                        \
        bool ok = false;                                                                           \
        if (cur == exp)                                                                            \
        {                                                                                          \
            *(volatile TYPE *)ptr = desired;                                                       \
            ok = true;                                                                             \
        }                                                                                          \
        else                                                                                       \
        {                                                                                          \
            *(TYPE *)expected = cur;                                                               \
        }                                                                                          \
        atomic_unlock(p);                                                                          \
        return ok;                                                                                 \
    }                                                                                              \
    __attribute__((weak)) TYPE __atomic_fetch_add_##SUFFIX(volatile void *ptr, TYPE val,           \
                                                           int memorder)                           \
    {                                                                                              \
        (void)memorder;                                                                            \
        const uint32_t p = atomic_lock();                                                          \
        const TYPE prev = *(volatile TYPE *)ptr;                                                   \
        *(volatile TYPE *)ptr = (TYPE)(prev + val);                                                \
        atomic_unlock(p);                                                                          \
        return prev;                                                                               \
    }                                                                                              \
    __attribute__((weak)) TYPE __atomic_fetch_sub_##SUFFIX(volatile void *ptr, TYPE val,           \
                                                           int memorder)                           \
    {                                                                                              \
        (void)memorder;                                                                            \
        const uint32_t p = atomic_lock();                                                          \
        const TYPE prev = *(volatile TYPE *)ptr;                                                   \
        *(volatile TYPE *)ptr = (TYPE)(prev - val);                                                \
        atomic_unlock(p);                                                                          \
        return prev;                                                                               \
    }

DEFINE_ATOMIC_OPS(1, unsigned char)
DEFINE_ATOMIC_OPS(2, unsigned short)
DEFINE_ATOMIC_OPS(4, unsigned int)
