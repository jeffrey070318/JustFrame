/**
 * @file ht04_motor.hpp
 * @brief 海泰机电 HT04 关节电机 CAN MIT 协议驱动（0xFC 使能 / 0xFD 失能 / 0xFE 标零）。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

struct Ht04State {
    uint8_t motor_id{0u};
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    uint32_t rx_count{0u};
    bool online{false};
};

struct Ht04Config {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint32_t tx_id{0u};
    uint32_t rx_id{0u};
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Ht04Motor final : public IMotor {
public:
    Ht04Motor() noexcept = default;
    Ht04Motor(const Ht04Motor &) = delete;
    Ht04Motor &operator=(const Ht04Motor &) = delete;

    bsp_status_t Init(const Ht04Config &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override;
    bsp_status_t SaveZero() noexcept override;
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    bsp_status_t SetZero() noexcept { return SaveZero(); }
    bsp_status_t SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                         float torque_nm) noexcept;
    bool ParseFrame(const uint8_t data[6]) noexcept;
    Ht04State GetState() const noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    bsp_status_t SendCmdByte(uint8_t tail) noexcept;

    Ht04Config cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    Ht04State state_{};
    bool initialized_{false};
};

} // namespace jf
