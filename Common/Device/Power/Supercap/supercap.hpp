/**
 * @file supercap.hpp
 * @brief RM2025 功控板超级电容 CAN 收发驱动（默认主控发 0x061，超电回 0x051）。
 */

#pragma once

#include <cstdint>

#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint16_t kSupercapDefaultTxId = 0x061u;
inline constexpr uint16_t kSupercapDefaultRxId = 0x051u;
inline constexpr float kSupercapEnergyFullRaw = 250.0f;

enum class SupercapErrLevel : uint8_t {
    None = 0u,
    RecoverAuto = 1u,
    RecoverManual = 2u,
    Unrecoverable = 3u,
};

enum class SupercapLimitFactor : uint8_t {
    RefereePower = 0u,
    CapVoltMax = 1u,
    CapVoltNormal = 2u,
    Current = 3u,
};

#pragma pack(push, 1)

/* 超电 -> 主控（8 字节小端）。 */
struct SupercapRxFrame {
    uint8_t status_code{0u};
    float chassis_power_w{0.0f};
    uint16_t chassis_power_limit_w{0u};
    uint8_t cap_energy_raw{0u};
};

/* 主控 -> 超电（8 字节小端）。 */
struct SupercapTxFrame {
    uint8_t enable_dcdc : 1;
    uint8_t system_restart : 1;
    uint8_t resv0 : 3;
    uint8_t clear_error : 1;
    uint8_t enable_active_charge_limit : 1;
    uint8_t use_new_feedback : 1;
    uint16_t referee_power_limit_w;
    uint16_t referee_energy_buffer_j;
    uint8_t active_charge_limit_ratio;
    int16_t resv2;
};

#pragma pack(pop)

static_assert(sizeof(SupercapRxFrame) == 8u, "SupercapRxFrame 必须为 8 字节");
static_assert(sizeof(SupercapTxFrame) == 8u, "SupercapTxFrame 必须为 8 字节");

struct SupercapState {
    bool output_enabled{false};
    bool new_format{false};
    uint8_t wpt_status{0u};
    SupercapLimitFactor limit_factor{SupercapLimitFactor::RefereePower};
    SupercapErrLevel err_level{SupercapErrLevel::None};
    float chassis_power_w{0.0f};
    uint16_t chassis_power_limit_w{0u};
    uint8_t cap_energy_raw{0u};
    float energy_ratio{0.0f}; /* cap_energy_raw / 250.0，满电约 1.0 */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

struct SupercapConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint16_t tx_id{0u};
    uint16_t rx_id{0u};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

/* XRobot 超电 CAN 协议变体状态（ID 0x051，偏移功率编码为 (raw - 16384) / 64）。 */
struct SupercapXrobotState {
    uint8_t power_limit_w{0u};
    float chassis_power_w{0.0f};
    float referee_power_w{0.0f};
    float output_max_w{0.0f};
    float cap_ratio{0.0f}; /* [0.0 .. 1.0] */
};

class Supercap {
public:
    bsp_status_t Init(const SupercapConfig &cfg) noexcept;
    SupercapState State() const noexcept;
    bsp_status_t SendCtrl(const SupercapTxFrame &ctrl) noexcept;
    bool IsOnline() const noexcept { return State().online; }

    static bool ParseFrame(SupercapState &out, const uint8_t data[8], uint32_t now_ms) noexcept;
    static bool ParseXrobotFrame(const uint8_t data[8], SupercapXrobotState &out) noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnCanRx(const bsp_can_frame_t *frame) noexcept;

    SupercapConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    DaemonDev *daemon_{nullptr};
    SupercapState state_{};
    bool initialized_{false};
};

} // namespace jf
