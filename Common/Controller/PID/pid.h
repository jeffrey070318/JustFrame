/**
 * @file pid.h
 * @brief 全功能统一 PID 控制器：显式周期、按实例配置、零 HAL/RTOS 依赖。
 *
 * 支持位置/增量式、四结构与二自由度（2-DOF）设定值加权、矩形/梯形/变速/分离积分、
 * 条件冻结与反算抗饱和（含下游外部限幅跟踪）、无扰热切换、查表与 5x5 模糊在线调参、
 * 外部误差/速度注入以及完整运行诊断。
 */

#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    PID_FORM_POSITION = 0,
    PID_FORM_INCREMENTAL
} pid_form_t;

/* 设定值加权结构：PID(b=1,c=1)、PI_D(b=1,c=0 微分先行)、I_PD(b=0,c=0)、TWO_DOF(自定义 b,c)。 */
typedef enum
{
    PID_STRUCT_PID = 0,
    PID_STRUCT_PI_D,
    PID_STRUCT_I_PD,
    PID_STRUCT_TWO_DOF
} pid_struct_t;

typedef enum
{
    PID_AW_NONE = 0,
    PID_AW_CONDITIONAL,
    PID_AW_BACK_CALC
} pid_antiwindup_t;

/* 积分分离策略：HOLD 冻结并保留输出，MUTE 输出屏蔽但保留历史，RESET 清零历史。 */
typedef enum
{
    PID_SEP_OFF = 0,
    PID_SEP_HOLD,
    PID_SEP_MUTE,
    PID_SEP_RESET
} pid_separation_t;

typedef enum
{
    PID_INT_RECTANGULAR = 0,
    PID_INT_TRAPEZOIDAL
} pid_int_method_t;

typedef enum
{
    PID_GAIN_FIXED = 0,
    PID_GAIN_TABLE,
    PID_GAIN_FUZZY
} pid_gain_source_t;

typedef enum
{
    PID_STATUS_OK = 0,
    PID_STATUS_BAD_CONFIG,
    PID_STATUS_BAD_INPUT,
    PID_STATUS_NUMERIC,
    PID_STATUS_TRACK_UNREACHABLE
} pid_status_t;

typedef struct
{
    float kp;
    float ki;
    float kd;
} pid_gains_t;

typedef struct
{
    float point;
    pid_gains_t gains;
} pid_gain_entry_t;

/* NB/NS/ZO/PS/PB，行=e，列=de/dt；三个 5x5 矩阵依次给出 Kp/Ki/Kd 修正量。 */
typedef struct
{
    float delta[3][5][5];
} pid_fuzzy_rules_t;

typedef struct
{
    float error_scale;
    float rate_scale;
    float rate_rc_s;
    pid_gains_t delta_scale;
    pid_gains_t min_gains;
    pid_gains_t max_gains;
    const pid_fuzzy_rules_t *rules;
} pid_fuzzy_cfg_t;

typedef struct
{
    pid_gain_source_t source;
    const pid_gain_entry_t *table;
    uint16_t count;
    bool smooth_interp; /* true 时查表使用三次 Hermite S 曲线插值，false 保持线性插值 */
    pid_fuzzy_cfg_t fuzzy;
} pid_gain_cfg_t;

typedef struct
{
    pid_separation_t separation;
    float sep_threshold;
    pid_int_method_t method;
    float limit;         /* 积分硬限幅（单位同输出；0 表示不额外限幅） */
    bool changing_rate;  /* 启用变速积分（仅同向加剧积分时衰减） */
    float coef_a;        /* 变速积分线性衰减区宽 A */
    float coef_b;        /* 变速积分全速作用区 B */
} pid_integral_cfg_t;

typedef struct
{
    pid_antiwindup_t mode;
    float tracking_time_s;       /* 反算时间常数 Tt [s]；离散系数 1 - exp(-dt / Tt) */
    bool allow_zero_ki_tracking; /* Ki=0 时显式允许 I 作为跟踪偏置 */
} pid_antiwindup_cfg_t;

/* 零值初始化即可作为标准固定增益位置式 PID 使用；表/规则指针在实例生命期内须保持有效。 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float max_out;           /* 输出限幅（> 0 生效；0 表示不限幅） */
    float deadband;          /* 误差死区半宽（> 0 生效；0 表示关闭死区） */
    float d_limit;           /* D 项限幅（> 0 生效） */
    float d_lpf_rc_s;        /* 微分低通时间常数 [s]（> 0 生效） */
    float out_lpf_rc_s;      /* 输出低通时间常数 [s]（> 0 生效） */
    float error_period;      /* 0=线性；角度环绕填 2*pi 或 360（非零时仅支持 b=1 结构） */
    float max_dt_s;          /* 最大允许采样周期 [s]（0 表示不限） */
    pid_form_t form;
    pid_struct_t structure;
    float b;                 /* 仅 PID_STRUCT_TWO_DOF 使用，范围 [0, 1] */
    float c;                 /* 仅 PID_STRUCT_TWO_DOF 使用，范围 [0, 1] */
    pid_integral_cfg_t integral;
    pid_antiwindup_cfg_t antiwindup;
    pid_gain_cfg_t gain;
} pid_cfg_t;

enum
{
    PID_IN_ERROR           = 1u << 0, /* 显式覆盖误差（仅允许 PID / PI_D） */
    PID_IN_MEASURE_RATE    = 1u << 1, /* 注入外部测量变化率（如陀螺仪角速度） */
    PID_IN_REF_RATE        = 1u << 2, /* 注入目标变化率 */
    PID_IN_FREEZE_INTEGRAL = 1u << 3  /* 外部串级饱和时冻结本级积分 */
};

typedef struct
{
    float measure;
    float ref;
    float dt_s;
    float error;
    float measure_rate;
    float ref_rate;
    float feedforward;
    float schedule;
    uint32_t flags;
} pid_input_t;

typedef struct
{
    pid_gains_t gains;
    float raw;
    float filtered;
    float command;
    float applied;
    float feedforward;
    float error_rate;
    float integral_scale;
    bool separation_active;
    bool integral_frozen;
    bool output_limited;
    bool external_limited;
} pid_diag_t;

typedef struct
{
    float measure;
    float ref;
    float err;
    float last_err;
    float last_measure;
    float p_out;
    float i_out;
    float d_out;
    float i_term;
    float out;
    float last_out;
    float last_d_out;
    float dt_s;
    bool history_valid;
    bool saturated;
    pid_status_t status;

    /* 高级引擎内部跟踪与诊断状态 */
    float last_ref;
    float last_p;
    float last_d;
    float last_active_i;
    float accumulator;
    float filter_output;
    float fuzzy_rate;
    float tracking_base;
    float tracking_alpha;
    bool track_open;
    bool external_received;
    bool seed_pending;
    bool filter_seed;
    pid_diag_t diag;
} pid_state_t;

typedef struct
{
    pid_cfg_t cfg;
    bool cfg_valid;
    pid_state_t state;
} pid_t;

/* 校验配置合法性（含 2-DOF 权重、单调增益表与模糊规则有限性）。 */
bool pid_cfg_valid(const pid_cfg_t *cfg);

/* 初始化实例并清空历史状态（允许传入 &pid->cfg 重新初始化）；配置非法返回 false。 */
bool pid_init(pid_t *pid, const pid_cfg_t *cfg);

/* 在线热调参：仅更新并重验配置，保留现有积分与微分历史。 */
bool pid_set_config(pid_t *pid, const pid_cfg_t *cfg);

/* 清空历史与积分、保留配置；以 measure 预置参考测量值抑制首拍差分冲击。 */
void pid_reset(pid_t *pid, float measure);

/* 全功能统一计算入口；异常时清空状态返回 0 并写入 state.status。 */
float pid_step(pid_t *pid, const pid_input_t *in);

/* 常用快捷入口（内部统一转发至 pid_step）。 */
float pid_update(pid_t *pid, float ref, float measure, float dt_s);
float pid_update_ff(pid_t *pid, float ref, float measure, float feedforward, float dt_s);
float pid_update_ext(pid_t *pid, float measure, float error, float measure_rate, float dt_s);

/* 在本拍计算后、下一拍前提交下游实际执行量（如限功后输出），替代内部反算避免重复扣减。 */
bool pid_track_applied(pid_t *pid, float applied);

/* 无扰切换：按新配置与当前状态反解积分初值以保持 target_output，边界不可达时返回 false。 */
bool pid_reconfigure_tracked(pid_t *pid, const pid_cfg_t *cfg,
                             const pid_input_t *in, float target_output);


#ifdef __cplusplus
}
#endif

#endif
