/**
 * @file xiaomi_motor.hpp
 * @brief 小米 CyberGear 微电机 CAN 29 位扩展帧驱动（使能/失能/设零/运控 MIT 与反馈解析）。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

struct XiaomiMotorState {
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float temp_c{0.0f};
    uint8_t mode{0u};
    uint8_t fault_bits{0u};
    uint32_t rx_count{0u};
    bool online{false};
};

struct XiaomiMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint8_t motor_id{0x7Fu};
    uint8_t master_id{0xFDu};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class XiaomiMotor final : public IMotor {
public:
    XiaomiMotor() noexcept = default;
    XiaomiMotor(const XiaomiMotor &) = delete;
    XiaomiMotor &operator=(const XiaomiMotor &) = delete;

    /* 构造小米 29 位扩展帧 ID：type(5b) | data2(16b) | target_id(8b)。 */
    static constexpr uint32_t MakeExtId(uint8_t comm_type, uint16_t data2,
                                        uint8_t target_id) noexcept {
        return (static_cast<uint32_t>(comm_type & 0x1Fu) << 24) |
               (static_cast<uint32_t>(data2) << 8) | static_cast<uint32_t>(target_id);
    }

    static void PackMit(uint8_t motor_id, float pos_rad, float vel_rad_s, float kp, float kd,
                        float torque_nm, uint32_t *ext_id_out, uint8_t data_out[8]) noexcept;

    bsp_status_t Init(const XiaomiMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override { return Disable(false); }
    bsp_status_t ClearError() noexcept override { return Disable(true); }
    bsp_status_t SaveZero() noexcept override { return SetZero(); }
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    bsp_status_t Disable(bool clear_fault) noexcept;
    bsp_status_t SetZero() noexcept;
    bsp_status_t SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                         float torque_nm) noexcept;
    bool ParseFrame(uint32_t ext_id, const uint8_t data[8]) noexcept;
    XiaomiMotorState GetState() const noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;

    XiaomiMotorConfig cfg_{};
    bsp_can_dev_t *can_enable_dev_{nullptr};
    bsp_can_dev_t *can_disable_dev_{nullptr};
    bsp_can_dev_t *can_zero_dev_{nullptr};
    Daemon daemon_{};
    XiaomiMotorState state_{};
    bool initialized_{false};
};

} // namespace jf
