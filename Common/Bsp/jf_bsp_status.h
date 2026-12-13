/**
 * @file jf_bsp_status.h
 * @brief JustFrame 统一状态返回码定义，跨 BSP、Device 与 System 共用。
 */

#ifndef JF_BSP_STATUS_H
#define JF_BSP_STATUS_H

typedef enum
{
    JF_OK = 0,
    JF_ERR_INVALID_ARG = -1,
    JF_ERR_BUSY = -2,
    JF_ERR_TIMEOUT = -3,
    JF_ERR_NO_MEM = -4,
    JF_ERR_UNSUPPORTED = -5,
    JF_ERR_IO = -6,
    JF_ERR_NOT_READY = -7
} jf_status_t;

#endif
