/**
 * @file syscalls.c
 * @brief newlib-nano 最小系统调用桩，保留 _sbrk 主栈保护边界防止堆碰撞主栈。
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "ti_msp_dl_config.h"

#define MSPM0_MAIN_STACK_GUARD_BYTES 2048u

extern char __heap_start__;
extern char __StackTop;

void *_sbrk(ptrdiff_t increment)
{
    static uintptr_t s_heap_end;
    const uintptr_t heap_start = (uintptr_t)&__heap_start__;
    const uintptr_t heap_limit = (uintptr_t)&__StackTop - MSPM0_MAIN_STACK_GUARD_BYTES;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uintptr_t current = (s_heap_end == 0u) ? heap_start : s_heap_end;
    uintptr_t next = current;

    if (increment >= 0)
    {
        const uintptr_t inc = (uintptr_t)increment;
        if (current > heap_limit || inc > (heap_limit - current))
        {
            __set_PRIMASK(primask);
            errno = ENOMEM;
            return (void *)-1;
        }
        next = current + inc;
    }
    if (increment < 0)
    {
        const uintptr_t dec = (uintptr_t)(-(increment + 1)) + 1u;
        if (current < heap_start || dec > (current - heap_start))
        {
            __set_PRIMASK(primask);
            errno = ENOMEM;
            return (void *)-1;
        }
        next = current - dec;
    }

    s_heap_end = next;
    __set_PRIMASK(primask);
    return (void *)current;
}

int _close(int file)
{
    (void)file;
    errno = EBADF;
    return -1;
}

int _fstat(int file, struct stat *st)
{
    (void)file;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

off_t _lseek(int file, off_t offset, int whence)
{
    (void)file;
    (void)offset;
    (void)whence;
    errno = ESPIPE;
    return (off_t)-1;
}

ssize_t _read(int file, void *ptr, size_t len)
{
    (void)file;
    (void)ptr;
    (void)len;
    errno = EIO;
    return -1;
}

ssize_t _write(int file, const void *ptr, size_t len)
{
    (void)file;
    (void)ptr;
    return (ssize_t)len;
}
