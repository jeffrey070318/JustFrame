/**
 * @file iir_sos.h
 * @brief 多节二阶节级联（SOS，Direct Form II Transposed）IIR 滤波器，支持外部系数导入与板端在线巴特沃斯设计。
 */

#ifndef IIR_SOS_H
#define IIR_SOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "biquad_filter.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IIR_SOS_MAX_STAGES 8u

/* 单节二阶节系数，字段顺序与 MATLAB/SciPy sos 矩阵行 [b0, b1, b2, a0, a1, a2] 一致。 */
typedef struct
{
    float b0;
    float b1;
    float b2;
    float a0;
    float a1;
    float a2;
} iir_sos_section_t;

typedef struct
{
    biquad_filter_t stages[IIR_SOS_MAX_STAGES];
    uint8_t num_stages;
    float gain;
    bool initialized;
} iir_sos_t;

/* 从外部 SOS 系数表初始化（1 <= num_stages <= IIR_SOS_MAX_STAGES，每节 a0 须非零）。 */
bool iir_sos_init(iir_sos_t *f, const iir_sos_section_t *sections, uint8_t num_stages, float gain);

/* 板端在线设计偶数阶巴特沃斯低通滤波器（order 为 2..16 的偶数，0 < cutoff_hz < 0.499 * sample_hz）。 */
bool iir_sos_init_butter_lpf(iir_sos_t *f, uint8_t order, float sample_hz, float cutoff_hz);

/* 板端在线设计偶数阶巴特沃斯高通滤波器（order 为 2..16 的偶数，0 < cutoff_hz < 0.499 * sample_hz）。 */
bool iir_sos_init_butter_hpf(iir_sos_t *f, uint8_t order, float sample_hz, float cutoff_hz);

/* 按直流稳态初值重置各级延迟状态。 */
void iir_sos_reset(iir_sos_t *f, float init_val);

float iir_sos_update(iir_sos_t *f, float x);

/* 批量滤波（允许 out == in 原位处理）。 */
void iir_sos_process_block(iir_sos_t *f, const float *in, float *out, size_t len);


#ifdef __cplusplus
}
#endif

#endif
