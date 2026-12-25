/**
 * @file tfmini_plus.hpp
 * @brief 北醒 TFmini Plus I2C 单点激光测距驱动（9 字节标准 mm 帧，基于 bsp_i2c，仅任务上下文调用）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.hpp"

namespace jf {

/* TFmini Plus 默认 7 位 I2C 地址、超时（ms）与标准 9 字节 mm 帧常量 */
inline constexpr uint8_t kTfminiPlusDefaultAddr = 0x10u;
inline constexpr uint32_t kTfminiPlusDefaultTimeoutMs = 20u;
inline constexpr std::size_t kTfminiPlusFrameLen = 9u;
inline constexpr uint8_t kTfminiPlusFrameHeader = 0x59u;
inline constexpr uint16_t kTfminiPlusMinStrength = 100u;
inline constexpr uint16_t kTfminiPlusOverexposure = 65535u;

struct TfminiPlusState {
    uint16_t dist_mm{0u};    /* 测距结果，单位 mm，仅 valid 为 true 时可信 */
    uint16_t strength{0u};   /* 信号强度原始值，低于 100 或等于 65535 不可信 */
    float temp_c{0.0f};      /* 芯片内部温度，单位摄氏度 */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u}; /* 最近一次帧校验通过时刻，单位 ms */
    bool valid{false};       /* 帧校验通过且信号强度与距离均有效 */
    bool online{false};      /* 启用 daemon 时由心跳决定，否则等同于 valid */
};

struct TfminiPlusConfig {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{kTfminiPlusDefaultAddr};      /* 0 表示默认 0x10，有效范围 0x08..0x77 */
    uint32_t timeout_ms{kTfminiPlusDefaultTimeoutMs};   /* 0 表示默认 20 ms */
    uint32_t daemon_timeout_ms{0u};                     /* 0 表示不启用 daemon 监控 */
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class TfminiPlus {
public:
    TfminiPlus() noexcept = default;

    /* 纯协议解码：校验 0x59 0x59 帧头与前 8 字节累加和低 8 位，合法时写入输出并返回 true。 */
    static bool ParseFrame(const uint8_t raw[kTfminiPlusFrameLen], uint16_t *dist_mm,
                           uint16_t *strength, float *temp_c) noexcept;

    /* 打开阻塞式 I2C 并按需注册 daemon 心跳实例。 */
    bsp_status_t Init(const TfminiPlusConfig &cfg) noexcept;

    /* 阻塞读取一帧测距数据并更新状态；禁止在中断或高频平衡环调用，共享总线须外部互斥。 */
    bsp_status_t Poll() noexcept;

    TfminiPlusState State() const noexcept;

    /* 返回最近有效测距值（单位 mm）；未初始化或无效时返回 -1.0f。 */
    float DistanceMm() const noexcept;

    bool IsOnline() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

private:
    TfminiPlusConfig cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    Daemon daemon_{};
    TfminiPlusState state_{};
    uint8_t rx_buf_[kTfminiPlusFrameLen]{};
    bool initialized_{false};
};

} // namespace jf
