/**
 * @file camera_sync.hpp
 * @brief MCU 侧 IMU-相机硬件触发脉冲与微秒时间戳同步状态机（取模零漂移推进、回退重基准与幂等命令回执）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_gpio.h"

namespace jf {

inline constexpr std::size_t kCameraSyncCmdLen = 8u;
inline constexpr std::size_t kCameraSyncEventLen = 12u;

enum class CameraSyncCmdType : uint8_t {
    Stop = 0u,
    Start = 1u,
};

enum class CameraSyncEvtType : uint8_t {
    Stopped = 0u,
    Started = 1u,
    Trigger = 2u,
};

struct CameraSyncEvent {
    CameraSyncEvtType type{CameraSyncEvtType::Stopped};
    uint8_t reserved{0u};
    uint16_t seq{0u};
    uint64_t timestamp_us{0u};
};

struct CameraSyncConfig {
    bsp_gpio_pin_t trig_pin{BSP_GPIO_PIN_NONE};
    bool active_high{true};
    uint32_t period_us{10000u};      /* 触发周期 [us]（如 10000 对应 100 Hz） */
    uint32_t pulse_width_us{200u};   /* 触发脉宽 [us]（如 200 us） */
};

class CameraSync {
public:
    bool Init(const CameraSyncConfig &cfg) noexcept;
    void Start(uint64_t now_us, CameraSyncEvent *evt_out = nullptr) noexcept;
    void Stop(uint64_t now_us, CameraSyncEvent *evt_out = nullptr) noexcept;

    /* 带命令序号的幂等启停处理（重复 (cmd, cmd_seq) 直接复用上次 ACK，不会重复重置相位）；支持动态改周期。 */
    bool HandleCmd(CameraSyncCmdType cmd, uint8_t cmd_seq, uint32_t period_us,
                   uint64_t now_us, CameraSyncEvent *ack_out = nullptr) noexcept;

    /* 在高频 IMU 采样循环调用；采用取模零累积漂移推进并自动处理时间戳回退重基准。 */
    bool Step(uint64_t now_us, CameraSyncEvent *evt_out = nullptr) noexcept;

    bool IsRunning() const noexcept { return running_; }
    uint16_t FrameSeq() const noexcept { return frame_seq_; }
    const CameraSyncConfig &Config() const noexcept { return cfg_; }

    /* 8B 控制帧解析（raw[6] 复用为可选 cmd_seq，兼容旧版填 0）与 12B 事件帧打包（小端 + XOR 校验）。 */
    static bool ParseCmd(const uint8_t raw[kCameraSyncCmdLen],
                         CameraSyncCmdType *cmd_out, uint32_t *period_us_out,
                         uint8_t *cmd_seq_out = nullptr) noexcept;
    static void PackEvent(const CameraSyncEvent &evt, uint8_t out[kCameraSyncEventLen]) noexcept;

private:
    void SetTrigPin(bool active) const noexcept;

    CameraSyncConfig cfg_{};
    bool running_{false};
    bool pulse_active_{false};
    uint64_t last_now_us_{0u};
    uint64_t next_trig_us_{0u};
    uint64_t pulse_end_us_{0u};
    uint16_t frame_seq_{0u};
    /* 最近一次控制命令幂等回执缓存（按 cmd + cmd_seq 去重）。 */
    bool has_last_ack_{false};
    CameraSyncCmdType last_cmd_{CameraSyncCmdType::Stop};
    uint8_t last_cmd_seq_{0u};
    CameraSyncEvent last_ack_{};
    bool initialized_{false};
};

} // namespace jf
