/**
 * @file dm_imu.hpp
 * @brief 达妙 DM-IMU-L1 CAN 主动模式驱动（协议见手册 V1.2 附录二、附录三）。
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

/* 主动模式数据帧类型（data[0]）；四种帧共用模块 MST_ID，当前解析角速度与欧拉角。 */
inline constexpr uint8_t kDmImuTypeAccel = 1u;
inline constexpr uint8_t kDmImuTypeGyro = 2u;
inline constexpr uint8_t kDmImuTypeEuler = 3u;
inline constexpr uint8_t kDmImuTypeQuat = 4u;

/* 线性映射量程（手册附录二）：角速度单位 rad/s，欧拉角线上传输单位 deg。 */
inline constexpr float kDmImuGyroMaxRadS = 34.88f;
inline constexpr float kDmImuPitchMaxDeg = 90.0f;
inline constexpr float kDmImuRollMaxDeg = 180.0f;
inline constexpr float kDmImuYawMaxDeg = 180.0f;

enum class DmImuFrame : uint8_t {
    None = 0u,
    Gyro = 1u,
    Euler = 2u
};

struct DmImuState {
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

struct DmImuConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint16_t tx_id{0u}; /* 命令帧标准 CAN ID，仅主动接收模式可填 0 */
    uint16_t rx_id{0u}; /* 模块反馈标准 CAN ID（MST_ID，范围 0x000~0x7FF） */
    uint32_t max_skew_ms{0u}; /* 角速度与欧拉角帧允许的最大时间差 [ms]，0 表示不限制 */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class DmImu final : public IImu {
public:
    DmImu() noexcept = default;

    /* 16 位无符号线性编码与浮点互转（bits=16）。 */
    static float Uint16ToFloat(uint16_t raw, float min_val, float max_val) noexcept;
    static uint16_t FloatToUint16(float value, float min_val, float max_val) noexcept;

    /* 初始化 DM-IMU 实例并注册精确标准帧 CAN 接收过滤。 */
    bsp_status_t Init(const DmImuConfig &cfg) noexcept;

    /* 解析 8 字节主动数据帧并更新实例状态，返回识别到的帧类型；非角速度/欧拉角帧返回 None。 */
    DmImuFrame ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept;

    /* 临界区原子读取最新一致状态快照。 */
    void GetState(DmImuState &out) const noexcept;
    DmImuState State() const noexcept;

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    static void CanRxCb(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnCanRx(const bsp_can_frame_t &frame) noexcept;
    void UpdatePair() noexcept;

    DmImuConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    DmImuState state_{};
    bool initialized_{false};
};

} // namespace jf
