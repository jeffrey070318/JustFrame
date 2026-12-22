/**
 * @file lms_filter.h
 * @brief 零动态分配 LMS / NLMS 自适应滤波器，适用于工频与窄带干扰对消、自适应降噪与系统辨识。
 */

#ifndef LMS_FILTER_H
#define LMS_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float mu;         /* 步长因子：NLMS 推荐 (0, 1.0]，标准 LMS 需按输入功率缩放 */
    float eps;        /* NLMS 分母防除零正则项（<= 0 时默认 1e-6f） */
    float leak;       /* 权值泄漏因子 [0, 0.1)，0 表示无泄漏 */
    bool normalized;  /* true 启用 NLMS 归一化步长 */
} lms_filter_cfg_t;

typedef struct
{
    float *weights;
    float *state;
    uint16_t num_taps;
    uint16_t cursor;
    float mu;
    float eps;
    float leak;
    bool normalized;
    bool initialized;
} lms_filter_t;

/* 绑定外部权值数组与等长输入状态缓冲，初始化时清零。 */
bool lms_filter_init(lms_filter_t *f, float *weights_buf, float *state_buf,
                     uint16_t num_taps, const lms_filter_cfg_t *cfg);

void lms_filter_reset(lms_filter_t *f);

/* 单拍更新：x 为参考输入，desired 为期望/主通道信号；返回误差 e = desired - y，y_out 可为 NULL。 */
float lms_filter_update(lms_filter_t *f, float x, float desired, float *y_out);


#ifdef __cplusplus
}
#endif

#endif
