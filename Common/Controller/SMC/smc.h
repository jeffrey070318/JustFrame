/**
 * @file smc.h
 * @brief 二阶系统滑模控制器（ddx = gx * u，带饱和边界层、死区与数值安全保护）。
 */

#ifndef SMC_H
#define SMC_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float c;         /* 滑模面斜率 C (> 0) */
    float k;         /* 趋近律切换增益 K (>= 0) */
    float epsilon;   /* 指数趋近增益 (>= 0) */
    float phi;       /* 边界层厚度 (> 0，默认 1.0) */
    float error_eps; /* 误差死区 (>= 0) */
    float u_max;     /* 控制输出限幅 (>= 0) */
    float gx;        /* 控制输入增益 (|gx| >= 1e-6) */
} smc_cfg_t;

typedef struct
{
    smc_cfg_t cfg;
    float error;
    float error_last;
    float dref;
    float ddref;
    float ref_last;
    float s;
    float u;
    bool ref_ready;
    bool valid;
} smc_t;

bool smc_init(smc_t *smc, const smc_cfg_t *cfg);
void smc_reset(smc_t *smc, float ref, float dref);
float smc_update(smc_t *smc, float x, float dx, float ref, float dt_s);


#ifdef __cplusplus
}
#endif

#endif
