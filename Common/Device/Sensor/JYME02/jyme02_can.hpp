/**
 * @file jyme02_can.hpp
 * @brief 维特智能 JY-ME02-CAN 绝对值磁编码器驱动（CAN 帧头 0x55 0x55，单圈角度/角速度/多圈）。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint32_t kJyme02DefaultRxId = 0x50u;

struct Jyme02State {
    float angle_rad{0.0f};
    float vel_rad_s{0.0f};
    int16_t turns{0};
    float total_angle_rad{0.0f};
    uint32_t rx_count{0u};
    bool online{false};
};

struct Jyme02Config {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint32_t rx_id{kJyme02DefaultRxId}; /* 0 时默认 0x50 */
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Jyme02Can {
public:
    Jyme02Can() noexcept = default;
    Jyme02Can(const Jyme02Can &) = delete;
    Jyme02Can &operator=(const Jyme02Can &) = delete;

    bsp_status_t Init(const Jyme02Config &cfg) noexcept;
    bool ParseFrame(const uint8_t data[8]) noexcept;

    Jyme02State State() const noexcept;
    bool IsOnline() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnCanRx(const bsp_can_frame_t &frame) noexcept;

    Jyme02Config cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    Jyme02State state_{};
    bool initialized_{false};
};

} // namespace jf
