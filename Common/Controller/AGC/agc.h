/**
 * @file agc.h
 * @brief 自动增益稳幅（AGC）闭环控制器：由采样缓冲区峰峰值闭环步进调节增益/DAC 输出。
 */

#ifndef JF_AGC_H
#define JF_AGC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float target_vpp;  /* 目标峰峰值 [V 或 LSB] */
    float deadband;    /* 允许误差死区半宽 */
    float step_gain;   /* 步进比例系数（或单拍步长比例） */
    float min_out;     /* 控制量下限 */
    float max_out;     /* 控制量上限 */
    bool invert_dir;   /* true 表示提高输出会降低信号幅值（衰减型 VGA） */
} agc_cfg_t;

typedef struct
{
    agc_cfg_t cfg;
    float out;
    float last_vpp;
    bool locked;
    bool initialized;
} agc_t;

bool agc_init(agc_t *agc, const agc_cfg_t *cfg, float init_out);
float agc_calc_vpp_u16(const uint16_t *samples, size_t count, float scale_per_lsb);
float agc_step(agc_t *agc, float measured_vpp);


#ifdef __cplusplus
}
#endif

#endif
