/**
 * @file motor_zero.h
 * @brief DM / DJI 电机零点观测与标定状态机（面向 EmberProbe Live Watch 交互）。
 *
 * 支持 DM 硬件设零（0xFD -> 0xFE -> 跳过单帧毛刺重同步校验）、DM/DJI 软零点静止均值采集、
 * 机械限位参考角 ref_angle_rad 映射、轮腿左右成对对称度实时比对以及可选 ParamStore 掉电落盘。
 */

#ifndef MOTOR_ZERO_H
#define MOTOR_ZERO_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "param_store.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MOTOR_ZERO_MAX_MOTORS
#define MOTOR_ZERO_MAX_MOTORS 8u
#endif

#ifndef MOTOR_ZERO_MAX_PAIRS
#define MOTOR_ZERO_MAX_PAIRS 4u
#endif

/* 写入 panel.arm_magic 等于此口令时解锁标定并周期发送 DM 失能保活帧；其余值仅只读观测。 */
#define MOTOR_ZERO_ARM_MAGIC 0x5A45u

/* ParamStore 持久化载荷结构体大小，供调用方配置 param_store_cfg_t.payload_size。 */
typedef struct
{
    uint32_t valid_mask;
    uint8_t motor_count;
    uint8_t reserved[3];
    float dm_zero_offset_rad[MOTOR_ZERO_MAX_MOTORS];
    uint16_t dji_zero_ecd[MOTOR_ZERO_MAX_MOTORS];
} motor_zero_store_blob_t;

typedef enum
{
    MOTOR_ZERO_DEV_DM = 0u,
    MOTOR_ZERO_DEV_DJI = 1u
} motor_zero_dev_type_t;

/* 写入 panel.cmd 触发单次动作，固件接收后自动清零防重复写 Flash。 */
typedef enum
{
    MOTOR_ZERO_CMD_NONE = 0u,
    MOTOR_ZERO_CMD_HW_ZERO = 1u,        /* 仅 DM：发送 0xFE 设硬件零点并按 ref_angle_rad 设偏置 */
    MOTOR_ZERO_CMD_SOFT_ZERO = 2u,      /* DM / DJI：静止采样求均值并写入软零点即时生效 */
    MOTOR_ZERO_CMD_SAVE_STORE = 3u,     /* 将全部已注册电机软零点写入 ParamStore */
    MOTOR_ZERO_CMD_RESET_PAIR_MAX = 4u  /* 清零全部对称对的行程峰值角差 */
} motor_zero_cmd_t;

typedef enum
{
    MOTOR_ZERO_PHASE_IDLE = 0u,
    MOTOR_ZERO_PHASE_SETTLE = 1u,
    MOTOR_ZERO_PHASE_HW_DISABLE = 2u,
    MOTOR_ZERO_PHASE_HW_SAVE = 3u,
    MOTOR_ZERO_PHASE_HW_VERIFY = 4u
} motor_zero_phase_t;

typedef enum
{
    MOTOR_ZERO_RES_IDLE = 0u,
    MOTOR_ZERO_RES_BUSY = 1u,
    MOTOR_ZERO_RES_OK = 2u,
    MOTOR_ZERO_RES_NOT_ARMED = 3u,
    MOTOR_ZERO_RES_INVALID_TARGET = 4u,
    MOTOR_ZERO_RES_UNSUPPORTED = 5u,
    MOTOR_ZERO_RES_OFFLINE = 6u,
    MOTOR_ZERO_RES_MOVING = 7u,
    MOTOR_ZERO_RES_TX_FAIL = 8u,
    MOTOR_ZERO_RES_VERIFY_FAIL = 9u,
    MOTOR_ZERO_RES_NO_STORE = 10u,
    MOTOR_ZERO_RES_STORE_FAIL = 11u
} motor_zero_result_t;

typedef struct
{
    const char *name;
    motor_zero_dev_type_t type;
    union
    {
        dm_motor_t *dm;
        dji_motor_t *dji;
    } dev;
    float ref_angle_rad; /* 标定姿态对应的理论机械角 [rad]（贴限位标定时填限位理论角，默认 0） */
} motor_zero_entry_cfg_t;

typedef struct
{
    uint8_t left_idx;
    uint8_t right_idx;
    bool mirror;          /* false: 期望 left == right；true: 期望 left + right == mirror_sum_rad */
    float mirror_sum_rad; /* 仅 mirror == true 时生效 [rad] */
} motor_zero_pair_cfg_t;

/* 标定参数配置；时序与门限字段传 0 时自动采用内置安全默认值。 */
typedef struct
{
    const motor_zero_entry_cfg_t *motors;
    uint8_t motor_count;
    const motor_zero_pair_cfg_t *pairs;
    uint8_t pair_count;
    param_store_t *store;        /* 可选掉电存储实例，NULL 表示纯 RAM 观测模式 */
    uint32_t settle_ms;          /* 静止采样窗口 [ms]（默认 200 ms） */
    uint32_t dm_poll_period_ms;  /* 解锁态 DM 失能保活轮询周期 [ms]（默认 20 ms） */
    uint32_t hw_disable_wait_ms; /* 发 0xFD 后等待失能生效时长 [ms]（默认 20 ms） */
    uint32_t hw_save_wait_ms;    /* 发 0xFE 后等待电机写 Flash 时长 [ms]（默认 120 ms） */
    uint32_t hw_verify_timeout_ms; /* 设零后回读校验超时 [ms]（默认 400 ms） */
    float max_vel_rad_s;         /* 静止判定角速度上限 [rad/s]（默认 0.05 rad/s） */
    float max_jitter_rad;        /* 静止采样期间最大角抖动 [rad]（默认 0.015 rad） */
    float hw_verify_tol_rad;     /* DM 硬件设零后允许的原始角残差 [rad]（默认 0.03 rad） */
} motor_zero_cfg_t;

/* EmberProbe 单电机实时观测项。 */
typedef struct
{
    uint8_t type;           /* motor_zero_dev_type_t */
    uint8_t online;
    uint8_t err_state;      /* DM 故障码，DJI 固定 0 */
    uint8_t calibrated;     /* 本次上电已完成标定或已从 ParamStore 加载 */
    uint16_t raw_ecd;       /* DJI 原始编码器 [0..8191]，DM 固定 0 */
    uint16_t zero_ecd;      /* DJI 当前软零点 [0..8191] */
    float raw_pos_rad;      /* DM 原始有向角或 DJI 单圈角 [rad] */
    float zero_offset_rad;  /* DM 当前软零点偏置 [rad] */
    float mech_angle_deg;   /* 归零并计入方向与参考角后的机械角 [deg] */
    float vel_rad_s;        /* 当前角速度 [rad/s] */
} motor_zero_motor_view_t;

/* EmberProbe 对称对实时比对项。 */
typedef struct
{
    uint8_t left_idx;
    uint8_t right_idx;
    uint8_t valid;
    uint8_t reserved;
    float diff_deg;         /* 当前左右对称角差 [deg] */
    float max_abs_diff_deg; /* 行程观测峰值不对称角差 [deg] */
} motor_zero_pair_view_t;

/* 暴露给 EmberProbe Live Watch 的统一读写面板（调用方以 volatile 全局变量持有）。 */
typedef struct
{
    /* 控制区（由 EmberProbe 写入） */
    uint16_t arm_magic;     /* 写入 MOTOR_ZERO_ARM_MAGIC 解锁标定 */
    uint16_t cmd;           /* 写入 motor_zero_cmd_t 触发，固件接收后自动清 0 */
    uint32_t target_mask;   /* 目标电机位掩码（bit i 对应 motors[i]） */

    /* 状态区（由固件刷新） */
    uint8_t armed;
    uint8_t phase;          /* motor_zero_phase_t */
    uint8_t result;         /* motor_zero_result_t */
    uint8_t fail_idx;       /* 失败定位电机下标（无失败时 0xFF） */
    uint8_t motor_count;
    uint8_t pair_count;
    uint8_t store_loaded;
    uint8_t reserved;
    uint32_t cmd_seq;       /* 每次命令结束递增，便于确认重复执行的完成 */

    motor_zero_motor_view_t motors[MOTOR_ZERO_MAX_MOTORS];
    motor_zero_pair_view_t pairs[MOTOR_ZERO_MAX_PAIRS];
} motor_zero_panel_t;

typedef struct
{
    float dm_sum_rad;
    float dm_min_rad;
    float dm_max_rad;
    float dji_sum_cos;
    float dji_sum_sin;
    float dji_first_rad;
    float dji_max_dev_rad;
    uint32_t samples;
    uint32_t verify_base_rx;
    bool verify_ok;
} motor_zero_slot_work_t;

typedef struct
{
    motor_zero_entry_cfg_t motors[MOTOR_ZERO_MAX_MOTORS];
    motor_zero_pair_cfg_t pairs[MOTOR_ZERO_MAX_PAIRS];
    uint8_t motor_count;
    uint8_t pair_count;
    param_store_t *store;
    volatile motor_zero_panel_t *panel;

    uint32_t settle_ms;
    uint32_t dm_poll_period_ms;
    uint32_t hw_disable_wait_ms;
    uint32_t hw_save_wait_ms;
    uint32_t hw_verify_timeout_ms;
    float max_vel_rad_s;
    float max_jitter_rad;
    float hw_verify_tol_rad;

    motor_zero_phase_t phase;
    motor_zero_cmd_t active_cmd;
    uint32_t active_mask;
    uint32_t calibrated_mask;
    uint32_t phase_start_ms;
    uint32_t last_dm_poll_ms;
    bool has_dm_polled;
    float pair_max_diff_deg[MOTOR_ZERO_MAX_PAIRS];
    motor_zero_slot_work_t work[MOTOR_ZERO_MAX_MOTORS];
    bool initialized;
} motor_zero_t;

/* 初始化零点标定实例并绑定 EmberProbe 面板。 */
bsp_status_t motor_zero_init(motor_zero_t *mz, const motor_zero_cfg_t *cfg,
                             volatile motor_zero_panel_t *panel);

/* 从 ParamStore 加载已保存软零点并立即应用到对应 DM/DJI 电机实例。 */
bsp_status_t motor_zero_load_store(motor_zero_t *mz);

/* 将当前全部已注册电机软零点保存到 ParamStore。 */
bsp_status_t motor_zero_save_store(motor_zero_t *mz);

/* 查询当前是否处于解锁标定态（业务控制任务据此旁路正常力矩输出）。 */
bool motor_zero_is_armed(const motor_zero_t *mz);

/* 固定周期轮询（建议 50~200 Hz，在非中断任务上下文调用）：刷新面板并推进标定状态机。 */
void motor_zero_poll(motor_zero_t *mz, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
