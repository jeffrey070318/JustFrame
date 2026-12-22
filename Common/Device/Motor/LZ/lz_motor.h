/**
 * @file lz_motor.h
 * @brief 灵足时代（RobStride RS00~RS06）一体化关节电机 CAN 驱动（零 HAL 依赖）。
 *
 * 同时支持灵足私有协议（29 位扩展帧）与标准 MIT 协议（11 位标准帧），覆盖运控、
 * PP/CSP 位置、速度、电流、机械设零、单参数读写、掉电保存、改 ID/波特率/协议切换与 Daemon 离线监控。
 * 输出与输入物理量统一采用 SI 单位：角度 [rad]、角速度 [rad/s]、力矩 [N·m]、电流 [A]、电压 [V]、温度 [℃]。
 */

#ifndef LZ_MOTOR_H
#define LZ_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 灵足私有协议 29 位扩展帧通信类型码（位于 ExtId[28:24]）。 */
#define LZ_TYPE_GET_ID         0x00u
#define LZ_TYPE_MOTION_CTRL    0x01u
#define LZ_TYPE_FEEDBACK       0x02u
#define LZ_TYPE_ENABLE         0x03u
#define LZ_TYPE_STOP           0x04u
#define LZ_TYPE_SET_ZERO       0x06u
#define LZ_TYPE_SET_CAN_ID     0x07u
#define LZ_TYPE_GET_PARAM      0x11u
#define LZ_TYPE_SET_PARAM      0x12u
#define LZ_TYPE_ERROR_FEEDBACK 0x15u
#define LZ_TYPE_DATA_SAVE      0x16u
#define LZ_TYPE_SET_BAUDRATE   0x17u
#define LZ_TYPE_ACTIVE_REPORT  0x18u
#define LZ_TYPE_SET_PROTOCOL   0x19u

/* 灵足私有协议常用单参数索引地址（读写经 Type 0x11 / 0x12）。 */
#define LZ_PARAM_RUN_MODE      0x7005u /* uint8: 运行模式 */
#define LZ_PARAM_IQ_REF        0x7006u /* float: 电流模式 Iq 指令 [A] */
#define LZ_PARAM_SPD_REF       0x700Au /* float: 速度模式转速指令 [rad/s] */
#define LZ_PARAM_LIMIT_TORQUE  0x700Bu /* float: 转矩限制 [N·m] */
#define LZ_PARAM_CUR_KP        0x7010u /* float: 电流环 Kp */
#define LZ_PARAM_CUR_KI        0x7011u /* float: 电流环 Ki */
#define LZ_PARAM_CUR_FILT_GAIN 0x7014u /* float: 电流滤波系数 [0..1] */
#define LZ_PARAM_LOC_REF       0x7016u /* float: 位置模式目标角度 [rad] */
#define LZ_PARAM_LIMIT_SPD     0x7017u /* float: CSP 位置模式限速 [rad/s] */
#define LZ_PARAM_LIMIT_CUR     0x7018u /* float: 速度/位置模式限流 [A] */
#define LZ_PARAM_MECH_POS      0x7019u /* float(只读): 负载端机械角度 [rad] */
#define LZ_PARAM_IQF           0x701Au /* float(只读): Iq 滤波电流 [A] */
#define LZ_PARAM_MECH_VEL      0x701Bu /* float(只读): 负载端转速 [rad/s] */
#define LZ_PARAM_VBUS          0x701Cu /* float(只读): 母线电压 [V] */
#define LZ_PARAM_ROTATION      0x701Du /* int16(只读): 圈数 */
#define LZ_PARAM_SPD_ACC       0x7022u /* float: 速度模式加速度 [rad/s^2] */
#define LZ_PARAM_PP_VEL_MAX    0x7024u /* float: PP 位置模式最大速度 [rad/s] */
#define LZ_PARAM_PP_ACC_SET    0x7025u /* float: PP 位置模式加速度 [rad/s^2] */

/* 统一 6 位故障掩码（MIT 16 位故障码也会自动映射至此格式）。 */
#define LZ_FAULT_UNDERVOLT     (1u << 0)
#define LZ_FAULT_DRIVER        (1u << 1)
#define LZ_FAULT_OVERTEMP      (1u << 2)
#define LZ_FAULT_ENCODER       (1u << 3)
#define LZ_FAULT_OVERLOAD      (1u << 4)
#define LZ_FAULT_UNCALIBRATED  (1u << 5)

typedef enum
{
    LZ_MODEL_RS00 = 0u, /* 峰值 14 N·m, ±33 rad/s */
    LZ_MODEL_RS01,      /* 峰值 17 N·m, ±44 rad/s（对齐官方 RS01 例程） */
    LZ_MODEL_RS02,      /* 峰值 17 N·m, ±44 rad/s */
    LZ_MODEL_RS03,      /* 峰值 60 N·m, ±20 rad/s, Kp<=5000, Kd<=100 */
    LZ_MODEL_RS04,      /* 峰值 120 N·m, ±15 rad/s, Kp<=5000, Kd<=100 */
    LZ_MODEL_RS05,      /* 峰值 5.5 N·m, ±50 rad/s */
    LZ_MODEL_RS06,      /* 峰值 36 N·m, ±50 rad/s, Kp<=5000, Kd<=100 */
    LZ_MODEL_CUSTOM
} lz_motor_model_t;

typedef enum
{
    LZ_PROTO_PRIVATE = 0u, /* 灵足私有协议（29 位 CAN 扩展帧） */
    LZ_PROTO_CANOPEN = 1u, /* 仅用于协议切换命令码 */
    LZ_PROTO_MIT = 2u      /* 标准 MIT 协议（11 位 CAN 标准帧，motor_id <= 0x7F） */
} lz_motor_proto_t;

typedef enum
{
    LZ_MODE_MOTION = 0u, /* 运控模式（MIT 混合控制） */
    LZ_MODE_PP = 1u,     /* PP 插补位置模式 */
    LZ_MODE_SPEED = 2u,  /* 速度模式 */
    LZ_MODE_CURRENT = 3u,/* 电流模式 */
    LZ_MODE_ZERO = 4u,   /* 回机械零点模式 */
    LZ_MODE_CSP = 5u     /* CSP 位置模式 */
} lz_motor_run_mode_t;

typedef enum
{
    LZ_MIT_TYPE_MOTION = 0u,
    LZ_MIT_TYPE_POSITION = 1u,
    LZ_MIT_TYPE_SPEED = 2u
} lz_motor_mit_type_t;

typedef enum
{
    LZ_BAUD_1M = 1u,
    LZ_BAUD_500K = 2u,
    LZ_BAUD_250K = 3u,
    LZ_BAUD_125K = 4u
} lz_motor_baud_t;

/* 协议量化映射范围（全对称 ±p_max / ±v_max / ±t_max 及 [0, kp_max] / [0, kd_max]）。 */
typedef struct
{
    float p_max;
    float v_max;
    float t_max;
    float kp_max;
    float kd_max;
} lz_motor_limits_t;

/* 单参数读取（Type 0x11）应答缓存。 */
typedef struct
{
    uint8_t run_mode;
    float iq_ref;
    float spd_ref;
    float limit_torque;
    float cur_kp;
    float cur_ki;
    float cur_filt_gain;
    float loc_ref;
    float limit_spd;
    float limit_cur;
    float mech_pos;
    float iqf;
    float mech_vel;
    float vbus;
    int16_t rotation;
    uint16_t last_index;
    uint32_t param_rx_count;
} lz_motor_params_t;

typedef struct
{
    float pos_rad;         /* 机械位置（已应用零偏与极性） [rad] */
    float vel_rad_s;       /* 机械角速度 [rad/s] */
    float torque_nm;       /* 实测输出转矩 [N·m] */
    float temp_c;          /* 驱动温度 [℃] */
    uint8_t pattern;       /* 电机运行态：0=复位, 1=标定, 2=运行 */
    uint8_t fault_bits;    /* 统一 6 位故障掩码（LZ_FAULT_*） */
    uint64_t unique_id;    /* 64 位 MCU 唯一标识符（Type 0x00 返回） */
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool online;
} lz_motor_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t motor_id;          /* 电机 CAN ID（出厂默认 0x7F；MIT 模式须 <= 0x7F） */
    uint8_t master_id;         /* 主机 CAN ID（0 时默认 0xFD） */
    lz_motor_model_t model;
    lz_motor_proto_t proto;   /* LZ_PROTO_PRIVATE 或 LZ_PROTO_MIT */
    lz_motor_limits_t limits; /* 可选自定义量程：p_max > 0 时覆盖 model 预设 */
    float zero_offset_rad;     /* 机械零偏 [rad] */
    bool reverse;              /* true 时翻转输出与反馈正方向 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} lz_motor_cfg_t;

typedef struct
{
    lz_motor_cfg_t cfg;
    lz_motor_limits_t limits;
    bsp_can_dev_t *can_rx_dev;
    daemon_dev_t *daemon;
    lz_motor_state_t state;
    lz_motor_params_t params;
    bool initialized;
} lz_motor_t;

/* 查询指定型号的官方默认量化映射范围。 */
lz_motor_limits_t lz_motor_default_limits(lz_motor_model_t model);

/* 构造灵足私有协议 29 位扩展帧 ID。 */
uint32_t lz_motor_make_ext_id(uint8_t comm_type, uint16_t data2, uint8_t target_id);

/* 将 MIT 16 位故障码映射为统一 6 位故障掩码。 */
uint8_t lz_motor_map_mit_faults(uint16_t fault16);

bsp_status_t lz_motor_init(lz_motor_t *m, const lz_motor_cfg_t *cfg);

/* 通用基础控制（自动按 cfg.proto 发送私有扩展帧或 MIT 标准帧）。 */
bsp_status_t lz_motor_enable(lz_motor_t *m);
bsp_status_t lz_motor_disable(lz_motor_t *m, bool clear_error);
bsp_status_t lz_motor_set_zero(lz_motor_t *m);
bsp_status_t lz_motor_send_motion(lz_motor_t *m, float torque_nm, float pos_rad,
                                   float vel_rad_s, float kp, float kd);

/* 位置 / 速度 / 电流模式控制（CSP 与速度控制自动兼容 MIT 协议标准帧）。 */
bsp_status_t lz_motor_set_run_mode(lz_motor_t *m, lz_motor_run_mode_t mode);
bsp_status_t lz_motor_send_pos_pp(lz_motor_t *m, float pos_rad,
                                   float max_vel_rad_s, float acc_rad_s2);
bsp_status_t lz_motor_send_pos_csp(lz_motor_t *m, float pos_rad, float limit_vel_rad_s);
bsp_status_t lz_motor_send_speed(lz_motor_t *m, float vel_rad_s, float limit_cur_a);
bsp_status_t lz_motor_send_current(lz_motor_t *m, float iq_a);

/* 单参数读写（私有协议 Type 0x11 / 0x12）。 */
bsp_status_t lz_motor_read_param(lz_motor_t *m, uint16_t index);
bsp_status_t lz_motor_write_param_f32(lz_motor_t *m, uint16_t index, float value);
bsp_status_t lz_motor_write_param_u8(lz_motor_t *m, uint16_t index, uint8_t value);

/* 系统配置指令（部分需固件 >= 0.13.0，改波特率/协议需重新上电生效）。 */
bsp_status_t lz_motor_get_device_id(lz_motor_t *m);
bsp_status_t lz_motor_set_can_id(lz_motor_t *m, uint8_t new_id);
bsp_status_t lz_motor_save_params(lz_motor_t *m);
bsp_status_t lz_motor_set_baudrate(lz_motor_t *m, lz_motor_baud_t baud);
bsp_status_t lz_motor_set_active_report(lz_motor_t *m, bool enable);
bsp_status_t lz_motor_set_protocol(lz_motor_t *m, lz_motor_proto_t target_proto);

/* MIT 协议专用扩展指令（清/查错、设置 MIT 子模式）。 */
bsp_status_t lz_motor_mit_clear_or_check_error(lz_motor_t *m, uint8_t cmd);
bsp_status_t lz_motor_mit_set_type(lz_motor_t *m, lz_motor_mit_type_t type);

/* 纯帧解析入口（供中断回调或主机单测调用）。 */
bool lz_motor_parse_frame(lz_motor_t *m, uint32_t can_id, bool is_ext,
                           const uint8_t data[8], uint32_t now_ms);

/* 原子读取最新一致状态与单参数快照。 */
void lz_motor_get_state(const lz_motor_t *m, lz_motor_state_t *out);
void lz_motor_get_params(const lz_motor_t *m, lz_motor_params_t *out);


#ifdef __cplusplus
}
#endif

#endif
