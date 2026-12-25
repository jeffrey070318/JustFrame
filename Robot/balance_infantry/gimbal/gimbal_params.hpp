/**
 * @file gimbal_params.hpp
 * @brief 云台板（DM_MC02_H723）硬件接线、GM6020 零点/限位、摩擦轮/拨弹标定参数集中配置。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_uart.h"
#include "math_utils.hpp"

#ifndef BI_SHOOT_LOADER_M2006
#define BI_SHOOT_LOADER_M2006 1 /* 1=M2006(CAN1 ID3, 8槽), 0=DM4310(CAN2 ID3, 12槽) */
#endif

namespace bi {

struct GimbalBoardMap {
    static constexpr bsp_can_bus_t kUpperBus = BSP_CAN_BUS_1;    /* Pitch + 左右摩擦轮 + M2006 拨弹 */
    static constexpr bsp_can_bus_t kSlipRingBus = BSP_CAN_BUS_2; /* Yaw + 板间通信 + 预留 DM4310 拨弹 */
    static constexpr bsp_uart_port_t kGimbalImuPort = BSP_UART_10;
    static constexpr bsp_uart_port_t kRemotePort = BSP_UART_5;   /* DT7 / i6x */
    static constexpr bsp_uart_port_t kVt13Port = BSP_UART_1;     /* 比赛图传链路 */

    static constexpr uint8_t kYawMotorId = 1u;
    static constexpr uint8_t kPitchMotorId = 2u;
    static constexpr uint8_t kFricLeftId = 1u;
    static constexpr uint8_t kFricRightId = 2u;
    static constexpr uint8_t kLoaderId = 3u;
};

struct GimbalParams {
    /* 编码器零位（原始 0..8191 -> rad）与方向符号。 */
    static constexpr float kYawZeroRad = (4200.0f / 8192.0f) * jf::kTwoPi;
    static constexpr float kPitchZeroRad = (395.0f / 8192.0f) * jf::kTwoPi;
    static constexpr float kYawSign = -1.0f;
    static constexpr float kPitchSign = -1.0f;

    static constexpr float kPitchMinRad = -0.33f;
    static constexpr float kPitchMaxRad = 0.33f;
    static constexpr float kYawStickRateRadS = 3.0f;
    static constexpr float kPitchStickRateRadS = 1.8f;

    /* GM6020 电流协议 ±16384 对应 ±3 A。 */
    static constexpr float kYawOutLimit = 15500.0f;
    static constexpr float kPitchOutLimit = 14500.0f;
    static constexpr float kYawCoulombFf = 1200.0f;
    static constexpr float kYawCoulombSmooth = 0.50f;
    static constexpr float kPitchGravityFf = 1350.0f;
    static constexpr float kPitchGravityOffsetRad = 0.44f;
    static constexpr float kPitchCoulombFf = 900.0f;
    static constexpr float kPitchCoulombSmooth = 0.50f;

    /* 倒地自起云台纯编码器避让参数。 */
    static constexpr float kAvoidYawKp = 2500.0f;
    static constexpr float kAvoidYawKd = 120.0f;
    static constexpr float kAvoidYawLimit = 4500.0f;
    static constexpr float kAvoidPitchKp = 2000.0f;
    static constexpr float kAvoidPitchKd = 80.0f;
    static constexpr float kAvoidPitchLimit = 3500.0f;
    static constexpr float kAvoidEnterTolRad = 0.14f;
    static constexpr float kAvoidHoldTolRad = 0.21f;
};

struct ShootParams {
    static constexpr float kFricTargetRadS = 200.0f;
    static constexpr float kFricRampRadS2 = 300.0f;
    static constexpr float kFricReadyTolRadS = 25.0f;
    static constexpr float kFricHoldMinRatio = 0.75f;
    static constexpr float kFricOutLimit = 4000.0f;

    static constexpr uint8_t kSlotsPerRev = BI_SHOOT_LOADER_M2006 ? 8u : 12u;
    static constexpr float kSlotStepRad = jf::kTwoPi / static_cast<float>(kSlotsPerRev);
    static constexpr float kFireRateHz = 20.0f;
    static constexpr float kLoaderSpeedRadS = (kFireRateHz / static_cast<float>(kSlotsPerRev)) * jf::kTwoPi;
    static constexpr float kLoaderAngleKp = BI_SHOOT_LOADER_M2006 ? 15.0f : 12.0f;
    static constexpr float kLoaderTorqueLimitNm = BI_SHOOT_LOADER_M2006 ? 1.0f : 1.5f;
    static constexpr float kStallTorqueNm = BI_SHOOT_LOADER_M2006 ? 0.75f : 1.0f;
    static constexpr float kStallVelRadS = 0.5f;
    static constexpr float kM2006NmToRaw = 1000.0f / 0.18f;
};

} // namespace bi
