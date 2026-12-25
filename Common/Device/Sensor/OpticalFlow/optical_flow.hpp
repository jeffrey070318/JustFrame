/**
 * @file optical_flow.hpp
 * @brief 优象光流（UPixels，0xFE 0x0A ... XOR 0x55）全功能驱动：
 *        支持带/不带 ToF 双模式、陀螺旋转伪光流扣除、ToF 倾角投影、亚毫米死区、坏帧外推与世界系里程计积分。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr std::size_t kOpticalFlowFrameLen = 14u;
inline constexpr uint32_t kOpticalFlowDefaultBaudrate = 19200u;

struct OpticalFlowConfig {
    bsp_uart_port_t port{static_cast<bsp_uart_port_t>(0)}; /* 0 时仅作纯字节流解包使用 */
    uint32_t baudrate{kOpticalFlowDefaultBaudrate};        /* 0 时默认 19200 */
    bool use_tof_height{false};                            /* true 使用帧内 ToF 测高，false 使用 fixed_height_m */
    float fixed_height_m{0.0f};                            /* 无 ToF 模式下的固定离地高度 [m] */
    float scale_x{1e-4f};                                  /* X 轴像素角位移标定系数（0 默认 1e-4 rad/count） */
    float scale_y{1e-4f};                                  /* Y 轴像素角位移标定系数（0 默认 1e-4 rad/count） */
    float deadband_m{1e-4f};                               /* 静止防漂移亚毫米死区 [m]（0 默认 1e-4 m） */
    uint8_t min_quality{10u};                              /* 最低光流有效质量阈值（0 默认 10） */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

struct OpticalFlowState {
    int16_t raw_flow_x{0};
    int16_t raw_flow_y{0};
    uint16_t integration_us{0u};
    uint16_t raw_tof_mm{0u};
    uint8_t quality{0u};
    uint8_t tof_valid{0u};
    float height_m{0.0f};    /* 倾角投影修正后的真实离地高度 [m] */
    float vx_body_m_s{0.0f}; /* 机体系 X 线速度 [m/s] */
    float vy_body_m_s{0.0f}; /* 机体系 Y 线速度 [m/s] */
    float pos_x_m{0.0f};     /* 世界系里程计累计 X [m] */
    float pos_y_m{0.0f};     /* 世界系里程计累计 Y [m] */
    uint32_t ok_frames{0u};
    uint32_t bad_frames{0u};
    bool online{false};
};

class OpticalFlow {
public:
    OpticalFlow() noexcept = default;
    OpticalFlow(const OpticalFlow &) = delete;
    OpticalFlow &operator=(const OpticalFlow &) = delete;

    bsp_status_t Init(const OpticalFlowConfig &cfg) noexcept;
    void ResetOdom(float x_m = 0.0f, float y_m = 0.0f) noexcept;

    /* 注入最新 IMU 姿态与 X/Y 角速度（用于消除机身俯仰/横滚引起的伪光流与斜距误差）。 */
    void SetImu(float roll_rad, float pitch_rad, float yaw_rad, float gx_rad_s,
                float gy_rad_s) noexcept;

    uint16_t FeedBytes(const uint8_t *data, std::size_t len) noexcept;

    OpticalFlowState State() const noexcept;
    bool IsOnline() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    void ProcessFrame(const uint8_t f[kOpticalFlowFrameLen]) noexcept;

    OpticalFlowConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    OpticalFlowState state_{};
    float imu_roll_rad_{0.0f};
    float imu_pitch_rad_{0.0f};
    float imu_yaw_rad_{0.0f};
    float imu_gx_rad_s_{0.0f};
    float imu_gy_rad_s_{0.0f};
    uint8_t rx_buf_[kOpticalFlowFrameLen]{};
    uint8_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
