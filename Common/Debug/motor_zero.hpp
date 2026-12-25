/**
 * @file motor_zero.hpp
 * @brief DM / DJI 电机零点观测与标定状态机（面向 EmberProbe Live Watch 交互）。
 *
 * 支持 DM 硬件设零（0xFD -> 0xFE -> 跳过单帧毛刺重同步校验）、DM/DJI 软零点静止均值采集、
 * 机械限位参考角 ref_angle_rad 映射、左右成对对称度实时比对以及可选 ParamStore 掉电落盘。
 */

#pragma once

#include <cstdint>
#include "bsp_status.h"
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "param_store.hpp"

namespace jf {

#ifndef MOTOR_ZERO_MAX_MOTORS
#define MOTOR_ZERO_MAX_MOTORS 8u
#endif

#ifndef MOTOR_ZERO_MAX_PAIRS
#define MOTOR_ZERO_MAX_PAIRS 4u
#endif

inline constexpr uint8_t kMotorZeroMaxMotors = static_cast<uint8_t>(MOTOR_ZERO_MAX_MOTORS);
inline constexpr uint8_t kMotorZeroMaxPairs = static_cast<uint8_t>(MOTOR_ZERO_MAX_PAIRS);

/* 写入 panel.arm_magic 等于此口令时解锁标定并周期发送 DM 失能保活帧；其余值仅只读观测。 */
inline constexpr uint16_t kMotorZeroArmMagic = 0x5A45u;

/* ParamStore 持久化载荷，供调用方配置 ParamStoreConfig::payload_size。 */
struct MotorZeroStoreBlob {
    uint32_t valid_mask{0u};
    uint8_t motor_count{0u};
    uint8_t reserved[3]{};
    float dm_zero_offset_rad[kMotorZeroMaxMotors]{};
    uint16_t dji_zero_ecd[kMotorZeroMaxMotors]{};
};

enum class MotorZeroDevType : uint8_t {
    Dm = 0u,
    Dji = 1u
};

/* 写入 panel.cmd 触发单次动作，固件接收后自动清零防重复写 Flash。 */
enum class MotorZeroCmd : uint16_t {
    None = 0u,
    HwZero = 1u,        /* 仅 DM：发送 0xFE 设硬件零点并按 ref_angle_rad 设偏置 */
    SoftZero = 2u,      /* DM / DJI：静止采样求均值并写入软零点即时生效 */
    SaveStore = 3u,     /* 将全部已注册电机软零点写入 ParamStore */
    ResetPairMax = 4u   /* 清零全部对称对的行程峰值角差 */
};

enum class MotorZeroPhase : uint8_t {
    Idle = 0u,
    Settle = 1u,
    HwDisable = 2u,
    HwSave = 3u,
    HwVerify = 4u
};

enum class MotorZeroResult : uint8_t {
    Idle = 0u,
    Busy = 1u,
    Ok = 2u,
    NotArmed = 3u,
    InvalidTarget = 4u,
    Unsupported = 5u,
    Offline = 6u,
    Moving = 7u,
    TxFail = 8u,
    VerifyFail = 9u,
    NoStore = 10u,
    StoreFail = 11u
};

struct MotorZeroEntryConfig {
    const char *name{nullptr};
    MotorZeroDevType type{MotorZeroDevType::Dm};
    DmMotor *dm{nullptr};
    DjiMotor *dji{nullptr};
    float ref_angle_rad{0.0f}; /* 标定姿态对应的理论机械角 [rad]（贴限位标定时填限位理论角，默认 0） */

    static constexpr MotorZeroEntryConfig ForDm(const char *label, DmMotor *motor,
                                                float ref_rad = 0.0f) noexcept {
        return {label, MotorZeroDevType::Dm, motor, nullptr, ref_rad};
    }

    static constexpr MotorZeroEntryConfig ForDji(const char *label, DjiMotor *motor,
                                                 float ref_rad = 0.0f) noexcept {
        return {label, MotorZeroDevType::Dji, nullptr, motor, ref_rad};
    }
};

struct MotorZeroPairConfig {
    uint8_t left_idx{0u};
    uint8_t right_idx{0u};
    bool mirror{false};          /* false: 期望 left == right；true: 期望 left + right == mirror_sum_rad */
    float mirror_sum_rad{0.0f};  /* 仅 mirror == true 时生效 [rad] */
};

/* 标定参数配置；时序与门限字段为 0 时自动采用内置安全默认值。 */
struct MotorZeroConfig {
    const MotorZeroEntryConfig *motors{nullptr};
    uint8_t motor_count{0u};
    const MotorZeroPairConfig *pairs{nullptr};
    uint8_t pair_count{0u};
    ParamStore *store{nullptr};      /* 可选掉电存储实例，nullptr 表示纯 RAM 观测模式 */
    uint32_t settle_ms{0u};          /* 静止采样窗口 [ms]（默认 200 ms） */
    uint32_t dm_poll_period_ms{0u};  /* 解锁态 DM 失能保活轮询周期 [ms]（默认 20 ms） */
    uint32_t hw_disable_wait_ms{0u}; /* 发 0xFD 后等待失能生效时长 [ms]（默认 20 ms） */
    uint32_t hw_save_wait_ms{0u};    /* 发 0xFE 后等待电机写 Flash 时长 [ms]（默认 120 ms） */
    uint32_t hw_verify_timeout_ms{0u}; /* 设零后回读校验超时 [ms]（默认 400 ms） */
    float max_vel_rad_s{0.0f};       /* 静止判定角速度上限 [rad/s]（默认 0.05 rad/s） */
    float max_jitter_rad{0.0f};      /* 静止采样期间最大角抖动 [rad]（默认 0.015 rad） */
    float hw_verify_tol_rad{0.0f};   /* DM 硬件设零后允许的原始角残差 [rad]（默认 0.03 rad） */
};

/* EmberProbe 单电机实时观测项。 */
struct MotorZeroMotorView {
    uint8_t type;           /* MotorZeroDevType */
    uint8_t online;
    uint8_t err_state;      /* DM 故障码，DJI 固定 0 */
    uint8_t calibrated;     /* 本次上电已完成标定或已从 ParamStore 加载 */
    uint16_t raw_ecd;       /* DJI 原始编码器 [0..8191]，DM 固定 0 */
    uint16_t zero_ecd;      /* DJI 当前软零点 [0..8191] */
    float raw_pos_rad;      /* DM 原始有向角或 DJI 单圈角 [rad] */
    float zero_offset_rad;  /* DM 当前软零点偏置 [rad] */
    float mech_angle_deg;   /* 归零并计入方向与参考角后的机械角 [deg] */
    float vel_rad_s;        /* 当前角速度 [rad/s] */
};

/* EmberProbe 对称对实时比对项。 */
struct MotorZeroPairView {
    uint8_t left_idx;
    uint8_t right_idx;
    uint8_t valid;
    uint8_t reserved;
    float diff_deg;         /* 当前左右对称角差 [deg] */
    float max_abs_diff_deg; /* 行程观测峰值不对称角差 [deg] */
};

/* 暴露给 EmberProbe Live Watch 的统一读写面板（调用方以 volatile 全局变量持有）。 */
struct MotorZeroPanel {
    /* 控制区（由 EmberProbe 写入） */
    uint16_t arm_magic;     /* 写入 kMotorZeroArmMagic 解锁标定 */
    uint16_t cmd;           /* 写入 MotorZeroCmd 触发，固件接收后自动清 0 */
    uint32_t target_mask;   /* 目标电机位掩码（bit i 对应 motors[i]） */

    /* 状态区（由固件刷新） */
    uint8_t armed;
    uint8_t phase;          /* MotorZeroPhase */
    uint8_t result;         /* MotorZeroResult */
    uint8_t fail_idx;       /* 失败定位电机下标（无失败时 0xFF） */
    uint8_t motor_count;
    uint8_t pair_count;
    uint8_t store_loaded;
    uint8_t reserved;
    uint32_t cmd_seq;       /* 每次命令结束递增，便于确认重复执行的完成 */

    MotorZeroMotorView motors[kMotorZeroMaxMotors];
    MotorZeroPairView pairs[kMotorZeroMaxPairs];
};

class MotorZero {
public:
    MotorZero() noexcept = default;
    MotorZero(const MotorZero &) = delete;
    MotorZero &operator=(const MotorZero &) = delete;

    /* 初始化零点标定实例并绑定 EmberProbe 面板。 */
    bsp_status_t Init(const MotorZeroConfig &cfg, volatile MotorZeroPanel *panel) noexcept;

    /* 从 ParamStore 加载已保存软零点并立即应用到对应 DM/DJI 电机实例。 */
    bsp_status_t LoadStore() noexcept;

    /* 将当前全部已注册电机软零点保存到 ParamStore。 */
    bsp_status_t SaveStore() noexcept;

    /* 查询当前是否处于解锁标定态（业务控制任务据此旁路正常力矩输出）。 */
    bool IsArmed() const noexcept;

    /* 固定周期轮询（建议 50~200 Hz，在非中断任务上下文调用）：刷新面板并推进标定状态机。 */
    void Poll(uint32_t now_ms) noexcept;

    MotorZeroPhase Phase() const noexcept { return phase_; }
    uint32_t CalibratedMask() const noexcept { return calibrated_mask_; }
    bool IsInitialized() const noexcept { return initialized_; }

private:
    struct Snapshot {
        bool online{false};
        uint8_t err_state{0u};
        uint16_t raw_ecd{0u};
        uint16_t zero_ecd{0u};
        float raw_pos_rad{0.0f};
        float zero_offset_rad{0.0f};
        float mech_rad{0.0f};
        float vel_rad_s{0.0f};
        uint32_t rx_count{0u};
    };

    struct SlotWork {
        float dm_sum_rad{0.0f};
        float dm_min_rad{0.0f};
        float dm_max_rad{0.0f};
        float dji_sum_cos{0.0f};
        float dji_sum_sin{0.0f};
        float dji_first_rad{0.0f};
        float dji_max_dev_rad{0.0f};
        uint32_t samples{0u};
        uint32_t verify_base_rx{0u};
        bool verify_ok{false};
    };

    static void ClearPanel(volatile MotorZeroPanel *panel) noexcept;
    static uint16_t ComputeDjiZeroEcd(const DjiMotor &dji, float mean_raw_rad,
                                      float ref_angle_rad) noexcept;

    void ResetPairPeaks() noexcept;
    void Finish(MotorZeroResult result, uint8_t fail_idx) noexcept;
    void CaptureSnapshots(Snapshot snaps[kMotorZeroMaxMotors]) const noexcept;
    void SyncPanel(const Snapshot snaps[kMotorZeroMaxMotors], bool armed) noexcept;
    void PollDmKeepalive(uint32_t mask, uint32_t now_ms) noexcept;
    void BeginSettle(MotorZeroCmd cmd, uint32_t mask, uint32_t now_ms) noexcept;
    void HandleCmd(bool armed, uint32_t now_ms) noexcept;
    bool StepSettle(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept;
    void StepHwDisable(uint32_t now_ms) noexcept;
    void StepHwSave(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept;
    bool StepHwVerify(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept;

    MotorZeroEntryConfig motors_[kMotorZeroMaxMotors]{};
    MotorZeroPairConfig pairs_[kMotorZeroMaxPairs]{};
    uint8_t motor_count_{0u};
    uint8_t pair_count_{0u};
    ParamStore *store_{nullptr};
    volatile MotorZeroPanel *panel_{nullptr};

    uint32_t settle_ms_{0u};
    uint32_t dm_poll_period_ms_{0u};
    uint32_t hw_disable_wait_ms_{0u};
    uint32_t hw_save_wait_ms_{0u};
    uint32_t hw_verify_timeout_ms_{0u};
    float max_vel_rad_s_{0.0f};
    float max_jitter_rad_{0.0f};
    float hw_verify_tol_rad_{0.0f};

    MotorZeroPhase phase_{MotorZeroPhase::Idle};
    MotorZeroCmd active_cmd_{MotorZeroCmd::None};
    uint32_t active_mask_{0u};
    uint32_t calibrated_mask_{0u};
    uint32_t phase_start_ms_{0u};
    uint32_t last_dm_poll_ms_{0u};
    bool has_dm_polled_{false};
    float pair_max_diff_deg_[kMotorZeroMaxPairs]{};
    SlotWork work_[kMotorZeroMaxMotors]{};
    bool initialized_{false};
};

} // namespace jf
