/**
 * @file chassis_params.hpp
 * @brief 轮腿平衡步兵底盘硬件接线、物理参数、气弹簧预设与 6DOF 控制参数集中配置。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_uart.h"
#include "dm_motor.hpp"
#include "five_bar.hpp"
#include "power_limit.hpp"

#ifndef BI_CHASSIS_WITH_GIMBAL
#define BI_CHASSIS_WITH_GIMBAL 0
#endif

#ifndef BI_ENABLE_GAS_SPRING
#define BI_ENABLE_GAS_SPRING 1
#endif

#ifndef BI_SPRING_PRESET
#define BI_SPRING_PRESET 0 /* 0: GAS_200N, 1: COIL_30, 2: COIL_35 */
#endif

#ifndef BI_WHEEL_POWER_MODE
#define BI_WHEEL_POWER_MODE 1 /* 0: 关闭, 1: 监测, 2: 限功率 */
#endif

namespace bi {

/* 硬件总线与 ID 映射（DM_MC02_H723 底盘板）。 */
struct ChassisBoardMap {
    static constexpr bsp_can_bus_t kJointBus = BSP_CAN_BUS_1;
    static constexpr bsp_can_bus_t kWheelBus = BSP_CAN_BUS_2;
    static constexpr bsp_can_bus_t kSupercapBus = BSP_CAN_BUS_2;
    static constexpr bsp_can_bus_t kBoardCommBus = BSP_CAN_BUS_3;
    static constexpr bsp_uart_port_t kBodyImuPort = BSP_UART_10;
    static constexpr bsp_uart_port_t kRefereePort = BSP_UART_7;

    /* 关节顺序：[0]=右Phi1(ID4), [1]=右Phi4(ID3), [2]=左Phi1(ID1), [3]=左Phi4(ID2)。 */
    static constexpr uint16_t kJointTxId[4] = {4u, 3u, 1u, 2u};
    static constexpr uint16_t kJointRxId[4] = {0x14u, 0x13u, 0x11u, 0x12u};
    static constexpr float kJointSign[4] = {1.0f, 1.0f, -1.0f, -1.0f};
    static constexpr float kJointZeroTrimRad[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    /* 轮电机顺序：[0]=右轮(ID2), [1]=左轮(ID1)。 */
    static constexpr uint8_t kWheelId[2] = {2u, 1u};
    static constexpr bool kWheelReverse[2] = {false, true};
    static constexpr float kWheelOutputSign[2] = {-1.0f, 1.0f};
};

/* 实车 DM-J8009-2EC 上位机烧录量程（覆盖 Common 默认的 30/30）。 */
inline constexpr jf::DmMotorLimits kDm8009RealLimits{6.283f, 45.0f, 54.0f, 500.0f, 5.0f};

/* 物理与几何参数（SI 单位）。 */
struct ChassisPhysicalParams {
    static constexpr float kGravity = 9.791f;
    static constexpr float kBodyMassKg = BI_CHASSIS_WITH_GIMBAL ? 12.75f : 10.77f;
    static constexpr float kLegMassKg = 0.85f;
    static constexpr float kWheelMassKg = 0.56f;
    static constexpr float kWheelRadiusM = 0.060f;
    static constexpr float kWheelTrackM = 0.415f;
    static constexpr float kWheelGearRatio = 15.7f;
    static constexpr float kWheelNmToRaw = 3340.0f; /* M3508/C620 LSB/(N·m) */
    static constexpr float kWheelRawMax = 16384.0f;
    static constexpr float kWheelTorqueMaxNm = 4.5f;
    static constexpr float kJointTorqueMaxNm = 35.0f;

    /* 串腿等效五连杆几何（m）。 */
    static constexpr jf::FiveBar::Config kLegConfig{
        0.20000f, 0.23628f, 0.23628f, 0.20000f, 0.0f, 0.145f, 0.320f, 0.003f, 1e-5f, 100.0f};
    static constexpr float kMinLegLenM = 0.145f;
    static constexpr float kMaxLegLenM = 0.320f;
    static constexpr float kNominalLegLenM = 0.210f;
    static constexpr float kWarnRescueLegLenM = 0.180f;

    /* 静态质心前后偏置（m，前为正）。 */
    static constexpr float kComForwardM = BI_CHASSIS_WITH_GIMBAL ? -0.015f : -0.025f;

    /* 气弹簧参考推力与刚度（N, N/m）。 */
    static constexpr bool kGasSpringEnable = (BI_ENABLE_GAS_SPRING != 0);
    static constexpr float kGasSpringRefLenM = 0.210f;
    static constexpr float kGasSpringRefForceN = (BI_SPRING_PRESET == 0) ? 140.0f : 115.0f;
    static constexpr float kGasSpringStiffNPerM =
        (BI_SPRING_PRESET == 0) ? 350.0f : ((BI_SPRING_PRESET == 1) ? 3000.0f : 3500.0f);

    /* 6DOF 轮子二次功率模型参数（双轮共用）。 */
    static constexpr jf::PowerMotorModel kWheelPowerModel{0.30f, 0.12f, 0.00025f, 1.8f};
    static constexpr float kWheelNotchFreqHz = 7.9f;
    static constexpr float kWheelNotchQ = 2.0f;

    /* 异常保护阈值（rad）。 */
    static constexpr float kPitchWarnRad = 0.45f;
    static constexpr float kPitchDangerRad = 0.65f;
    static constexpr float kPitchDeadRad = 0.95f;
    static constexpr float kRollWarnRad = 0.35f;
    static constexpr float kRollDeadRad = 0.70f;
    static constexpr float kMaxForwardVelMps = 2.6f;
    static constexpr float kMaxTurnRateRadS = 6.0f;
};

} // namespace bi
