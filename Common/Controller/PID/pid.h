/**
 * @file pid.h
 * @brief 通用 PID 控制器（显式 dt_s、支持位置/增量式、微分先行、抗饱和、积分分离、变速积分、滤波与周期环绕）。
 */

#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    PID_MODE_POSITION = 0,
    PID_MODE_INCREMENTAL
} pid_mode_t;

typedef struct
{
    float kp;
    float ki;
    float kd;
    float max_out;                 /* 输出限幅（> 0 生效） */
    float integral_limit;          /* 积分项输出限幅（> 0 生效） */
    float derivative_limit;        /* 微分项输出限幅（> 0 生效） */
    float deadband;                /* 误差死区半宽（>= 0） */
    float error_period;            /* 0=线性；角度环绕填 2*pi 或 360 */
    float integral_sep_threshold;  /* 积分分离阈值：|err| > threshold 时暂停积分（0 关闭） */
    float var_int_a;               /* 变速积分线性衰减区宽 A（A > 0 时启用） */
    float var_int_b;               /* 变速积分全速作用区 B（>= 0） */
    float d_lpf_tau_s;             /* 微分项一阶低通时间常数（s，0 关闭） */
    float out_lpf_tau_s;           /* 输出一阶低通时间常数（s，0 关闭） */
    pid_mode_t mode;
    bool derivative_on_measure;    /* true=微分先行（对 -measure 求导，消除设定阶跃冲击） */
    bool trapezoidal_integral;     /* true=梯形积分，false=矩形积分 */
    bool anti_windup;              /* true=条件抗饱和（输出饱和且误差同向时不累积积分） */
} pid_cfg_t;

typedef struct
{
    pid_cfg_t cfg;
    float p_out;
    float i_out;
    float d_out;
    float out;
    float err;
    float last_err;
    float prev_err;
    float last_measure;
    bool has_history;
    bool saturated;
} pid_t;

bool pid_init(pid_t *pid, const pid_cfg_t *cfg);
void pid_reset(pid_t *pid);

/* 执行单步 PID 计算（dt_s > 0，单位 s）；非法输入返回 0 且不破坏历史状态。 */
float pid_update(pid_t *pid, float ref, float measure, float dt_s);

/* 带前馈项的单步 PID 计算（前馈计入最终输出限幅与抗饱和判断）。 */
float pid_update_ff(pid_t *pid, float ref, float measure, float feedforward, float dt_s);

#endif
