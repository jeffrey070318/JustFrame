/**
 * @file signal_generator.h
 * @brief 控制系统台架测试激励发生器（正弦、阶跃、方波、斜坡、锯齿、脉冲波）。
 */

#ifndef SIGNAL_GENERATOR_H
#define SIGNAL_GENERATOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SIG_GEN_STEP = 0u,
    SIG_GEN_SINE,
    SIG_GEN_SQUARE,
    SIG_GEN_RAMP,
    SIG_GEN_SAWTOOTH,
    SIG_GEN_PULSE
} sig_gen_wave_t;

typedef struct
{
    sig_gen_wave_t wave;
    float amplitude;   /* 幅值 */
    float offset;      /* 直流偏置 */
    float freq_hz;     /* 周期波频率 [Hz]（阶跃/斜坡可为 0） */
    float duty_ratio;  /* 方波/脉冲占空比 (0, 1)，0 时默认 0.5 */
    float phase_rad;   /* 初相位 [rad] */
    float ramp_rate;   /* 斜坡模式变化速率 [unit/s] */
    float start_time_s;/* 阶跃/斜坡起跳延时 [s] */
} sig_gen_cfg_t;

typedef struct
{
    sig_gen_cfg_t cfg;
    float elapsed_s;
    bool initialized;
} sig_gen_t;

bool sig_gen_init(sig_gen_t *sg, const sig_gen_cfg_t *cfg);
void sig_gen_reset(sig_gen_t *sg);

/* 推进时间步 dt_s [s] 并返回当前激励值。 */
float sig_gen_step(sig_gen_t *sg, float dt_s);

/* 直接计算给定时刻 t_s [s] 的波形值（无状态）。 */
float sig_gen_eval(const sig_gen_cfg_t *cfg, float t_s);


#ifdef __cplusplus
}
#endif

#endif
