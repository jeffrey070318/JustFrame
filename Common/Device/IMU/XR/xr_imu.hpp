/**
 * @file xr_imu.hpp
 * @brief XRobot IMU 经典 CAN 驱动（每帧 8 字节承载三路 21 bit 小端无符号线性编码）。
 *
 * 输出全部统一为传感器自身坐标系下的 SI 国际单位：
 * euler_rad[3] = {roll, pitch, yaw} [rad]，gyro_rad_s[3] = {gx, gy, gz} [rad/s]。
 */

#pragma once

#include <cstdint>

#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "imu_sample.hpp"

namespace jf {

/* 默认标准 CAN ID 映射（基址 0x30）：加速度与四元数偏移预留，当前解析角速度与欧拉角。 */
inline constexpr uint16_t kXrImuDefaultBaseId = 0x30u;
inline constexpr uint16_t kXrImuDefaultAccelId = kXrImuDefaultBaseId + 0u;
inline constexpr uint16_t kXrImuDefaultGyroId = kXrImuDefaultBaseId + 1u;
inline constexpr uint16_t kXrImuDefaultEulerId = kXrImuDefaultBaseId + 3u;
inline constexpr uint16_t kXrImuDefaultQuatId = kXrImuDefaultBaseId + 4u;

/* 角速度满量程 ±2000 deg/s，欧拉角满量程 ±pi rad。 */
inline constexpr float kXrImuGyroMaxDegS = 2000.0f;

enum class XrImuFrame : uint8_t {
    None = 0u,
    Gyro = 1u,
    Euler = 2u
};

struct XrImuState {
    float euler_rad[3]{0.0f, 0.0f, 0.0f};  /* {roll, pitch, yaw} [rad] */
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f}; /* {gx, gy, gz} [rad/s] */
    uint32_t gyro_rx_count{0u};
    uint32_t euler_rx_count{0u};
    uint32_t rx_count{0u};
    uint32_t gyro_rx_ms{0u};  /* 最近一次角速度帧接收时间 [ms] */
    uint32_t euler_rx_ms{0u}; /* 最近一次欧拉角帧接收时间 [ms] */
    uint32_t last_rx_ms{0u};  /* 最近一次有效配对样本时间（取两帧较早者）[ms] */
    bool gyro_valid{false};
    bool euler_valid{false};
    bool valid{false}; /* 角速度与欧拉角均有效且满足 max_skew_ms 配对约束 */
    bool online{false};
};

struct XrImuConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint16_t gyro_id{0u};     /* 0 表示默认 kXrImuDefaultGyroId（0x31） */
    uint16_t euler_id{0u};    /* 0 表示默认 kXrImuDefaultEulerId（0x33） */
    uint32_t max_skew_ms{0u}; /* 角速度与欧拉角帧允许的最大时间差 [ms]，0 表示不限制 */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class XrImu final : public IImu {
public:
    XrImu() noexcept = default;

    /* 将三路浮点按 21 bit 无符号线性编码打包为 8 字节小端 CAN 载荷，越界值截断至端点。 */
    static void EncodeFrame3(const float value[3], float min_val, float max_val,
                             uint8_t out_data[8]) noexcept;

    /* 初始化 XR_IMU 实例并为角速度/欧拉角各注册一路精确标准帧 CAN 接收过滤。 */
    bsp_status_t Init(const XrImuConfig &cfg) noexcept;

    /* 按 CAN ID 解析 8 字节经典帧并更新实例状态，返回识别到的帧类型；非目标 ID 返回 None。 */
    XrImuFrame ParseFrame(uint32_t can_id, const uint8_t data[8], uint32_t now_ms) noexcept;

    /* 临界区原子读取最新一致状态快照。 */
    void GetState(XrImuState &out) const noexcept;
    XrImuState State() const noexcept;

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    static void CanRxCb(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnCanRx(const bsp_can_frame_t &frame) noexcept;
    void UpdatePair() noexcept;

    XrImuConfig cfg_{};
    bsp_can_dev_t *gyro_can_{nullptr};
    bsp_can_dev_t *euler_can_{nullptr};
    Daemon daemon_{};
    XrImuState state_{};
    bool initialized_{false};
};

} // namespace jf
