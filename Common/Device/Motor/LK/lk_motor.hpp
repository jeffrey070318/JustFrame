/**
 * @file lk_motor.hpp
 * @brief 瓴控科技（LK / MF9025 / MG 系列）CAN 电机驱动：单机 0x140+ID 与多机 0x280 转矩控制。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

struct LkMotorState {
    int8_t temp_c{0};
    int16_t iq_raw{0};
    float current_a{0.0f};
    float vel_rad_s{0.0f};
    uint16_t ecd_raw{0u};
    float angle_rad{0.0f};
    float total_angle_rad{0.0f};
    int32_t rounds{0};
    uint32_t rx_count{0u};
    bool online{false};
};

/* motor_id 范围 1..32（对应 CAN ID 0x140 + motor_id）；
 * iq_scale_a 为满量程 2048 对应电流 [A]（<= 0 时默认 33.0 A 适配 MF9025）；
 * encoder_counts 为单圈分辨率（<= 0 时默认 65536）。 */
struct LkMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint8_t motor_id{1u};
    float iq_scale_a{33.0f};
    float encoder_counts{65536.0f};
    float kt_nm_per_a{0.32f};
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class LkMotor final : public IMotor {
public:
    LkMotor() noexcept = default;
    LkMotor(const LkMotor &) = delete;
    LkMotor &operator=(const LkMotor &) = delete;

    /* 一对四广播转矩控制帧（CAN ID 0x280，顺序对应 ID 1..4）。 */
    static bsp_status_t SendMulti4(bsp_can_bus_t bus, const int16_t iq_ctrl[4]) noexcept;

    bsp_status_t Init(const LkMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override;
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    bsp_status_t SetTorqueRaw(int16_t iq_ctrl) noexcept;
    bsp_status_t SetCurrentA(float current_a) noexcept;
    bool ParseFrame(const uint8_t data[8]) noexcept;
    LkMotorState GetState() const noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;

    LkMotorConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    LkMotorState state_{};
    uint16_t last_ecd_{0u};
    bool has_ecd_{false};
    bool initialized_{false};
};

} // namespace jf
