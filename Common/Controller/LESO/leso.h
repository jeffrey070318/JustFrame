/**
 * @file leso.h
 * @brief 连续时间全状态线性扩张状态观测器（LESO），用于估计状态与输入通道匹配总扰动。
 *
 * 模型形式：xhat' = A*xhat + B*(u_applied + dhat) + offset + Lx*(y - xhat)
 *          dhat' = Ld*(y - xhat)
 * 前向欧拉离散化，u_applied 必须传入上一拍经全部限幅后的实际执行器输入。
 */

#ifndef LESO_H
#define LESO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LESO_MAX_STATES 10u
#define LESO_MAX_INPUTS 4u

typedef enum
{
    LESO_OK = 0,
    LESO_DISABLED,
    LESO_ERR_ARG,
    LESO_ERR_CFG,
    LESO_ERR_DATA,
    LESO_ERR_NOT_INIT
} leso_status_t;

typedef struct
{
    uint8_t nx;
    uint8_t nu;
    float sample_time_s;
    float a[LESO_MAX_STATES][LESO_MAX_STATES];
    float b[LESO_MAX_STATES][LESO_MAX_INPUTS];
    float offset[LESO_MAX_STATES];
    float lx[LESO_MAX_STATES][LESO_MAX_STATES];
    float ld[LESO_MAX_INPUTS][LESO_MAX_STATES];
    float disturbance_limit[LESO_MAX_INPUTS];
} leso_cfg_t;

typedef struct
{
    float state[LESO_MAX_STATES];
    float disturbance[LESO_MAX_INPUTS];
} leso_out_t;

typedef struct
{
    leso_cfg_t cfg;
    float state[LESO_MAX_STATES];
    float disturbance[LESO_MAX_INPUTS];
    bool initialized;
} leso_t;

leso_status_t leso_init(leso_t *obs, const leso_cfg_t *cfg, const float initial[LESO_MAX_STATES]);
leso_status_t leso_reset(leso_t *obs, const float initial[LESO_MAX_STATES]);
leso_status_t leso_update(leso_t *obs, const float measurement[LESO_MAX_STATES],
                          const float applied[LESO_MAX_INPUTS], float dt_s,
                          bool enabled, leso_out_t *out);


#ifdef __cplusplus
}
#endif

#endif
