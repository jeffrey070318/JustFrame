/**
 * @file td_fhan.h
 * @brief 韩京清非线性最速跟踪微分器（TD fhan），用于平滑安排过渡过程并提取干净微分信号。
 */

#ifndef TD_FHAN_H
#define TD_FHAN_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float r;   /* 速度因子（最大跟踪加速度），须 > 0 */
    float h0;  /* 滤波因子 [s]（通常取 2~5 倍采样周期） */
    float x1;  /* 跟踪输出值 */
    float x2;  /* 跟踪微分值 dx1/dt */
    bool initialized;
} td_fhan_t;

bool td_fhan_init(td_fhan_t *td, float r, float h0, float init_val);
void td_fhan_reset(td_fhan_t *td, float init_val);
float td_fhan_update(td_fhan_t *td, float target, float dt_s);


#ifdef __cplusplus
}
#endif

#endif
