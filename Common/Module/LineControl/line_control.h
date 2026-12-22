/**
 * @file line_control.h
 * @brief 双模拟/多路灰度循迹控制算法（死区重映射、丢线转向保持线性衰减、微分滤波与入弯降速）。
 */

#ifndef LINE_CONTROL_H
#define LINE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float base_speed;       /* 直线基础速度（任意统一速度单位） */
    float min_speed;        /* 急弯最低速度下限 */
    float curve_slow_gain;  /* 按 |err| 降速比例系数 */
    float kp;               /* 转向比例增益 */
    float kd;               /* 转向微分增益 */
    float max_turn;         /* 差速转向输出限幅 */
    float deadband;         /* 归一化偏差死区半宽 */
    float d_lpf_tau_s;      /* 微分项一阶低通时间常数 [s] */
    float lost_thresh;      /* 两路黑度之和低于该值判定丢线（如 0.15） */
    uint32_t turn_hold_ms;  /* 丢线后转向保持线性衰减总时长 [ms] */
} line_ctrl_cfg_t;

typedef struct
{
    line_ctrl_cfg_t cfg;
    float last_err;
    float d_filtered;
    float last_turn;
    uint32_t lost_ms;
    bool lost;
    bool initialized;
} line_ctrl_t;

typedef struct
{
    float left_speed;
    float right_speed;
    float error;
    float turn_out;
    bool line_lost;
} line_ctrl_out_t;

bool line_ctrl_init(line_ctrl_t *lc, const line_ctrl_cfg_t *cfg);
void line_ctrl_reset(line_ctrl_t *lc);

/* 输入左右归一化黑度 [0..1]（黑线为 1，白底为 0），输出左右轮目标速度。 */
bool line_ctrl_update_dual(line_ctrl_t *lc, float left_black, float right_black,
                           float dt_s, line_ctrl_out_t *out);

/* 多路数字灰度加权偏差计算：bits bit[i]=1 表示第 i 路检测到黑线，输出归一化偏差 [-1, 1]。 */
bool line_ctrl_weighted_error(uint16_t bits, uint8_t count, float *err_out, uint8_t *active_cnt_out);


#ifdef __cplusplus
}
#endif

#endif
