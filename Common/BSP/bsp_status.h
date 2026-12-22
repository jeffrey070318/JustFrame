/**
 * @file bsp_status.h
 * @brief BSP 层统一状态返回码定义。
 */

#ifndef BSP_STATUS_H
#define BSP_STATUS_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BSP_OK = 0,
    BSP_ERR_INVALID_ARG = -1,
    BSP_ERR_BUSY = -2,
    BSP_ERR_TIMEOUT = -3,
    BSP_ERR_NO_MEM = -4,
    BSP_ERR_UNSUPPORTED = -5,
    BSP_ERR_IO = -6,
    BSP_ERR_NOT_READY = -7
} bsp_status_t;


#ifdef __cplusplus
}
#endif

#endif
