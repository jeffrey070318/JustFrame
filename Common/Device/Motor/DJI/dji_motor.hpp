/**
 * @file dji_motor.hpp
 * @brief 大疆 DJI 系列 CAN 电机纯驱动（M3508 / M2006 / GM6020），不含控制闭环。
 *
 * 所有物理量采用 SI 国际单位（rad、rad/s、N·m、A、℃）；实例由调用方静态持有，
 * 支持单总线及多总线自动合帧发送（0x200 / 0x1FF / 0x2FF / 0x1FE / 0x2FE）。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

#ifndef DJI_MOTOR_MAX_COUNT
#define DJI_MOTOR_MAX_COUNT 16u
#endif

inline constexpr uint8_t kDjiMotorMaxCount = static_cast<uint8_t>(DJI_MOTOR_MAX_COUNT);

enum class DjiMotorType : uint8_t {
    M3508 = 0u,
    M2006,
    Gm6020Volt,
    Gm6020Curr
};

/* motor_id 为电调拨码 ID（M3508/M2006 为 1..8，GM6020 为 1..7）；
 * gear_ratio <= 0 时按 1.0 处理；zero_ecd 为软零点编码器值 [0..8191]；
 * overtemp_c <= 0 关闭过温归零保护；custom_kt_nm_per_a <= 0 时使用型号默认 Kt。 */
struct DjiMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint8_t motor_id{1u};
    DjiMotorType type{DjiMotorType::M3508};
    float gear_ratio{1.0f};
    bool reverse{false};
    uint16_t zero_ecd{0u};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
    float overtemp_c{75.0f};
    float custom_kt_nm_per_a{0.0f};
};

/* 电机状态快照，已换算为 SI 单位并应用 reverse 方向与 gear_ratio 减速比。 */
struct DjiMotorState {
    uint16_t raw_ecd{0u};
    int16_t raw_rpm{0};
    int16_t raw_current{0};
    int32_t total_rounds{0};
    float angle_rad{0.0f};
    float total_angle_rad{0.0f};
    float vel_rad_s{0.0f};
    float current_a{0.0f};
    uint8_t temp_c{0u};
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

class DjiMotor final : public IMotor {
public:
    DjiMotor() noexcept = default;
    DjiMotor(const DjiMotor &) = delete;
    DjiMotor &operator=(const DjiMotor &) = delete;

    /* 清空内部合帧发送注册表，用于系统启动前或主机单元测试用例隔离。 */
    static void ResetRegistry() noexcept;

    /* 按指定总线与报文 ID 直接合帧发送 4 路控制量。 */
    static bsp_status_t SendGroup(bsp_can_bus_t bus, uint16_t tx_id,
                                  const int16_t cmd[4]) noexcept;

    /* 将全部已注册电机按 (bus, tx_group_id) 合帧发送；失能或离线槽位强制发 0。 */
    static bsp_status_t FlushAll() noexcept;

    /* 默认输出轴转矩常数 [N·m/A]（M3508=0.30/19.2032, M2006=0.18/36, GM6020=0.741，乘以减速比）。 */
    static float DefaultKtNmPerA(DjiMotorType type, float gear_ratio) noexcept;

    /* 初始化电机实例、注册精确 CAN 过滤并加入合帧发送表；上电默认处于失能态。 */
    bsp_status_t Init(const DjiMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override;
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    void SetEnable(bool enable) noexcept;
    bsp_status_t SetRaw(int16_t raw_cmd) noexcept;
    bsp_status_t SetCurrentA(float current_a) noexcept;
    bsp_status_t SetZeroEcd(uint16_t zero_ecd) noexcept;

    bool ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept;
    DjiMotorState GetState() const noexcept;
    const DjiMotorConfig &Config() const noexcept { return cfg_; }
    bool IsInitialized() const noexcept { return initialized_; }

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void UpdateAngles(uint16_t ecd, int32_t rounds) noexcept;

    DjiMotorConfig cfg_{};
    uint16_t rx_id_{0u};
    uint16_t tx_group_id_{0u};
    uint8_t tx_slot_{0u};
    bsp_can_dev_t *can_dev_{nullptr};
    Daemon daemon_{};
    DjiMotorState state_{};
    float kt_nm_per_a_{0.0f};
    float overtemp_c_{75.0f};
    int16_t cmd_raw_{0};
    bool enabled_{false};
    bool zero_calibrated_{false};
    bool initialized_{false};
};

} // namespace jf
