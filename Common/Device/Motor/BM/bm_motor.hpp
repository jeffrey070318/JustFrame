/**
 * @file bm_motor.hpp
 * @brief 本末科技直驱轮毂电机（M1502D / P1010B）CAN 驱动（0x32/0x33 多机合帧控制与 0x96+ID 反馈）。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

enum class BmMotorMode : uint8_t {
    Voltage = 0x00u,
    Current = 0x01u,
    Velocity = 0x02u,
    Position = 0x03u,
    Disable = 0x09u,
    Enable = 0x0Au
};

struct BmMotorState {
    float vel_rad_s{0.0f};
    float current_a{0.0f};
    float angle_rad{0.0f};
    float total_angle_rad{0.0f};
    int32_t rounds{0};
    uint8_t fault_code{0u};
    uint8_t mode{0u};
    uint32_t rx_count{0u};
    bool online{false};
};

/* motor_id 范围 1..8，对应反馈 CAN ID 为 0x96 + motor_id。 */
struct BmMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint8_t motor_id{1u};
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class BmMotor {
public:
    BmMotor() noexcept = default;
    BmMotor(const BmMotor &) = delete;
    BmMotor &operator=(const BmMotor &) = delete;

    bsp_status_t Init(const BmMotorConfig &cfg) noexcept;

    /* 批量配置 8 台电机模式（CAN ID 0x105）。 */
    static bsp_status_t SetModes(bsp_can_bus_t bus, const uint8_t modes[8]) noexcept;

    /* 一对四控制发送：group=0 发 0x32（ID 1..4），group=1 发 0x33（ID 5..8）。 */
    static bsp_status_t SendGroup(bsp_can_bus_t bus, uint8_t group, const int16_t cmds[4]) noexcept;

    bool ParseFrame(const uint8_t data[8]) noexcept;
    BmMotorState GetState() const noexcept;
    MotorFeedback GetFeedback() const noexcept;
    bool IsOnline() const noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;

    BmMotorConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    BmMotorState state_{};
    uint16_t last_ecd_{0u};
    bool has_ecd_{false};
    bool initialized_{false};
};

} // namespace jf
