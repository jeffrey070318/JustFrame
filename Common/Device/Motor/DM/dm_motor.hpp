/**
 * @file dm_motor.hpp
 * @brief 达妙 DM 系列 CAN 电机纯驱动（DM8009 / DM4310 等），按实例独立配置量程与安全限幅。
 *
 * 所有物理量采用 SI 国际单位（rad、rad/s、N·m、℃）；内置单帧非物理位置毛刺拦截
 * 与过温自动失能保护，支持 MIT、位置速度与纯速度控制模式。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

/* 控制模式对应的 CAN ID 偏移（发送 ID = tx_id + mode）。 */
enum class DmMotorMode : uint16_t {
    Mit = 0x000u,
    PosVel = 0x100u,
    Vel = 0x200u,
    ForcePos = 0x300u
};

/* 达妙反馈帧高 4 位状态与故障码。 */
enum class DmMotorStateCode : uint8_t {
    Disabled = 0x0u,
    Enabled = 0x1u,
    Overvoltage = 0x8u,
    Undervoltage = 0x9u,
    Overcurrent = 0xAu,
    MosOvertemp = 0xBu,
    CoilOvertemp = 0xCu,
    CommLoss = 0xDu,
    Overload = 0xEu,
    Unknown = 0xFFu
};

/* 协议量程，须与上位机烧录到电机内部的 PMAX / VMAX / TMAX 一致。 */
struct DmMotorLimits {
    float pos_max_rad{12.5f};
    float vel_max_rad_s{30.0f};
    float torque_max_nm{10.0f};
    float kp_max{500.0f};
    float kd_max{5.0f};
};

inline constexpr DmMotorLimits kDmLimits8009{6.283f, 30.0f, 30.0f, 500.0f, 5.0f};
inline constexpr DmMotorLimits kDmLimits4310{12.5f, 30.0f, 10.0f, 500.0f, 5.0f};

/* zero_offset_rad 为软零点偏置 [rad]（pos_rad = raw_pos_rad - zero_offset_rad）；
 * overtemp_mos_c / overtemp_rotor_c <= 0 时关闭对应过温自动失能。 */
struct DmMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint16_t tx_id{0u};
    uint16_t rx_id{0u};
    DmMotorMode mode{DmMotorMode::Mit};
    DmMotorLimits limits{kDmLimits4310};
    float torque_limit_nm{0.0f};
    float zero_offset_rad{0.0f};
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
    float overtemp_mos_c{85.0f};
    float overtemp_rotor_c{90.0f};
};

struct DmMotorState {
    uint8_t motor_id{0u};
    DmMotorStateCode err_state{DmMotorStateCode::Unknown};
    float raw_pos_rad{0.0f};
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float mos_temp_c{0.0f};
    float rotor_temp_c{0.0f};
    uint32_t rx_count{0u};
    uint32_t glitch_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

class DmMotor final : public IMotor {
public:
    DmMotor() noexcept = default;
    DmMotor(const DmMotor &) = delete;
    DmMotor &operator=(const DmMotor &) = delete;

    static bool CfgValid(const DmMotorConfig &cfg) noexcept;
    static bool PackMit(const DmMotorLimits &limits, float pos_rad, float vel_rad_s, float kp,
                        float kd, float torque_nm, uint8_t out_data[8]) noexcept;

    bsp_status_t Init(const DmMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override;
    bsp_status_t ClearError() noexcept override;
    bsp_status_t SaveZero() noexcept override;
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    bsp_status_t SetZeroOffset(float zero_offset_rad) noexcept;
    bsp_status_t SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                         float torque_nm) noexcept;
    bsp_status_t SendTorque(float torque_nm) noexcept;
    bsp_status_t SendPosVel(float pos_rad, float vel_rad_s) noexcept;
    bsp_status_t SendVel(float vel_rad_s) noexcept;

    bool ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept;
    DmMotorState GetState() const noexcept;
    const DmMotorConfig &Config() const noexcept { return cfg_; }
    bool IsInitialized() const noexcept { return initialized_; }

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    uint16_t CtrlCanId() const noexcept;
    bsp_status_t SendSpecialCmd(uint8_t cmd_byte) noexcept;

    DmMotorConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    DmMotorState state_{};
    bool glitch_pending_{false};
    bool initialized_{false};
};

} // namespace jf
