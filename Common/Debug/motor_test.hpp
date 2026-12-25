/**
 * @file motor_test.hpp
 * @brief 通用单电机台架安全自检状态机（过温/失联/堵转/超时保护 + 速度斜坡 PI 测试）。
 */

#pragma once

#include <cstdint>

namespace jf {

inline constexpr uint32_t kMotorTestErrNone = 0u;
inline constexpr uint32_t kMotorTestErrOffline = (1u << 0);
inline constexpr uint32_t kMotorTestErrOvertemp = (1u << 1);
inline constexpr uint32_t kMotorTestErrStall = (1u << 2);
inline constexpr uint32_t kMotorTestErrDtOverrun = (1u << 3);
inline constexpr uint32_t kMotorTestErrTxFail = (1u << 4);

enum class MotorTestState : uint8_t {
    Idle = 0u,
    Running,
    Fault
};

struct MotorTestConfig {
    float target_vel_rad_s{0.0f};  /* 目标测试转速 [rad/s] */
    float ramp_acc_rad_s2{0.0f};   /* 目标转速斜坡加速度 [rad/s^2] */
    float kp{0.0f};                /* 速度环比例增益 */
    float ki{0.0f};                /* 速度环积分增益 */
    float max_output{0.0f};        /* 输出限幅（电流/力矩，须 > 0） */
    float max_temp_c{70.0f};       /* 过温保护阈值 [℃]（<= 0 时默认 70 ℃） */
    float stall_vel_rad_s{0.0f};   /* 堵转判定低速阈值 [rad/s] */
    float stall_out_ratio{0.8f};   /* 堵转判定高输出占比 (0, 1] */
    uint32_t stall_time_ms{0u};    /* 堵转持续判定时长 [ms]（0 关闭堵转检测） */
    uint32_t offline_ms{0u};       /* 反馈失联超时 [ms] */
    float max_dt_s{0.0f};          /* 最大允许控制周期 [s]（<= 0 不检查） */
};

struct MotorTestFeedback {
    float vel_rad_s{0.0f};
    float temp_c{0.0f};
    uint32_t last_rx_ms{0u};
    bool online{false};
    bool tx_ok{true};
};

class MotorTest {
public:
    MotorTest() noexcept = default;

    bool Init(const MotorTestConfig &cfg) noexcept;
    void Start() noexcept;
    void Stop() noexcept;
    void ClearFault() noexcept;

    /* 周期更新：输入最新反馈与当前时间戳，返回本拍安全输出（非 Running 或故障时强制输出 0）。 */
    float Step(const MotorTestFeedback &fb, float dt_s, uint32_t now_ms) noexcept;

    MotorTestState State() const noexcept { return state_; }
    uint32_t FaultMask() const noexcept { return fault_mask_; }
    float VelRef() const noexcept { return vel_ref_rad_s_; }
    float Output() const noexcept { return output_; }
    const MotorTestConfig &Config() const noexcept { return cfg_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    void Trip(uint32_t err_bit) noexcept;

    MotorTestConfig cfg_{};
    MotorTestState state_{MotorTestState::Idle};
    uint32_t fault_mask_{kMotorTestErrNone};
    float vel_ref_rad_s_{0.0f};
    float integral_{0.0f};
    float output_{0.0f};
    uint32_t stall_ms_{0u};
    bool initialized_{false};
};

} // namespace jf
