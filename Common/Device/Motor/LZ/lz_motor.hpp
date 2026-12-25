/**
 * @file lz_motor.hpp
 * @brief 灵足时代（RobStride RS00~RS06）一体化关节电机 CAN 驱动（私有扩展帧与标准 MIT 双协议）。
 *
 * 物理量统一采用 SI 单位：角度 [rad]、角速度 [rad/s]、力矩 [N·m]、电流 [A]、电压 [V]、温度 [℃]。
 */

#pragma once

#include <cstdint>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "motor_interface.hpp"

namespace jf {

/* 灵足私有协议 29 位扩展帧通信类型码（位于 ExtId[28:24]）。 */
inline constexpr uint8_t kLzTypeGetId = 0x00u;
inline constexpr uint8_t kLzTypeMotionCtrl = 0x01u;
inline constexpr uint8_t kLzTypeFeedback = 0x02u;
inline constexpr uint8_t kLzTypeEnable = 0x03u;
inline constexpr uint8_t kLzTypeStop = 0x04u;
inline constexpr uint8_t kLzTypeSetZero = 0x06u;
inline constexpr uint8_t kLzTypeSetCanId = 0x07u;
inline constexpr uint8_t kLzTypeGetParam = 0x11u;
inline constexpr uint8_t kLzTypeSetParam = 0x12u;
inline constexpr uint8_t kLzTypeErrorFeedback = 0x15u;
inline constexpr uint8_t kLzTypeDataSave = 0x16u;
inline constexpr uint8_t kLzTypeSetBaudrate = 0x17u;
inline constexpr uint8_t kLzTypeActiveReport = 0x18u;
inline constexpr uint8_t kLzTypeSetProtocol = 0x19u;

/* 灵足私有协议常用单参数索引地址（通过 Type 0x11 / 0x12 读写）。 */
inline constexpr uint16_t kLzParamRunMode = 0x7005u;
inline constexpr uint16_t kLzParamIqRef = 0x7006u;
inline constexpr uint16_t kLzParamSpdRef = 0x700Au;
inline constexpr uint16_t kLzParamLimitTorque = 0x700Bu;
inline constexpr uint16_t kLzParamCurKp = 0x7010u;
inline constexpr uint16_t kLzParamCurKi = 0x7011u;
inline constexpr uint16_t kLzParamCurFiltGain = 0x7014u;
inline constexpr uint16_t kLzParamLocRef = 0x7016u;
inline constexpr uint16_t kLzParamLimitSpd = 0x7017u;
inline constexpr uint16_t kLzParamLimitCur = 0x7018u;
inline constexpr uint16_t kLzParamMechPos = 0x7019u;
inline constexpr uint16_t kLzParamIqf = 0x701Au;
inline constexpr uint16_t kLzParamMechVel = 0x701Bu;
inline constexpr uint16_t kLzParamVbus = 0x701Cu;
inline constexpr uint16_t kLzParamRotation = 0x701Du;
inline constexpr uint16_t kLzParamSpdAcc = 0x7022u;
inline constexpr uint16_t kLzParamPpVelMax = 0x7024u;
inline constexpr uint16_t kLzParamPpAccSet = 0x7025u;

/* 统一 6 位故障掩码（MIT 16 位故障码自动映射至此格式）。 */
inline constexpr uint8_t kLzFaultUndervolt = 1u << 0;
inline constexpr uint8_t kLzFaultDriver = 1u << 1;
inline constexpr uint8_t kLzFaultOvertemp = 1u << 2;
inline constexpr uint8_t kLzFaultEncoder = 1u << 3;
inline constexpr uint8_t kLzFaultOverload = 1u << 4;
inline constexpr uint8_t kLzFaultUncalibrated = 1u << 5;

enum class LzMotorModel : uint8_t {
    Rs00 = 0u,
    Rs01,
    Rs02,
    Rs03,
    Rs04,
    Rs05,
    Rs06,
    Custom
};

enum class LzMotorProto : uint8_t {
    Private = 0u,
    CanOpen = 1u,
    Mit = 2u
};

enum class LzMotorRunMode : uint8_t {
    Motion = 0u,
    Pp = 1u,
    Speed = 2u,
    Current = 3u,
    Zero = 4u,
    Csp = 5u
};

enum class LzMotorMitType : uint8_t {
    Motion = 0u,
    Position = 1u,
    Speed = 2u
};

enum class LzMotorBaud : uint8_t {
    Baud1M = 1u,
    Baud500K = 2u,
    Baud250K = 3u,
    Baud125K = 4u
};

/* 协议量化映射范围（全对称 ±p_max / ±v_max / ±t_max 及 [0, kp_max] / [0, kd_max]）。 */
struct LzMotorLimits {
    float p_max{0.0f};
    float v_max{0.0f};
    float t_max{0.0f};
    float kp_max{0.0f};
    float kd_max{0.0f};
};

/* 单参数读取（Type 0x11）应答缓存。 */
struct LzMotorParams {
    uint8_t run_mode{0u};
    float iq_ref{0.0f};
    float spd_ref{0.0f};
    float limit_torque{0.0f};
    float cur_kp{0.0f};
    float cur_ki{0.0f};
    float cur_filt_gain{0.0f};
    float loc_ref{0.0f};
    float limit_spd{0.0f};
    float limit_cur{0.0f};
    float mech_pos{0.0f};
    float iqf{0.0f};
    float mech_vel{0.0f};
    float vbus{0.0f};
    int16_t rotation{0};
    uint16_t last_index{0u};
    uint32_t param_rx_count{0u};
};

/* 电机状态快照：pattern 0=复位, 1=标定, 2=运行；fault_bits 见 kLzFault*。 */
struct LzMotorState {
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float temp_c{0.0f};
    uint8_t pattern{0u};
    uint8_t fault_bits{0u};
    uint64_t unique_id{0u};
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool online{false};
};

/* motor_id 出厂默认 0x7F（MIT 模式须 <= 0x7F）；master_id 为 0 时默认 0xFD；
 * limits 中全部字段 > 0 时覆盖 model 默认量程。 */
struct LzMotorConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint8_t motor_id{0x7Fu};
    uint8_t master_id{0xFDu};
    LzMotorModel model{LzMotorModel::Rs01};
    LzMotorProto proto{LzMotorProto::Private};
    LzMotorLimits limits{};
    float zero_offset_rad{0.0f};
    bool reverse{false};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class LzMotor final : public IMotor {
public:
    LzMotor() noexcept = default;
    LzMotor(const LzMotor &) = delete;
    LzMotor &operator=(const LzMotor &) = delete;

    static constexpr LzMotorLimits DefaultLimits(LzMotorModel model) noexcept {
        switch (model) {
        case LzMotorModel::Rs00:
            return LzMotorLimits{12.57f, 33.0f, 14.0f, 500.0f, 5.0f};
        case LzMotorModel::Rs01:
            return LzMotorLimits{12.5f, 44.0f, 17.0f, 500.0f, 5.0f};
        case LzMotorModel::Rs02:
            return LzMotorLimits{12.57f, 44.0f, 17.0f, 500.0f, 5.0f};
        case LzMotorModel::Rs03:
            return LzMotorLimits{12.57f, 20.0f, 60.0f, 5000.0f, 100.0f};
        case LzMotorModel::Rs04:
            return LzMotorLimits{12.57f, 15.0f, 120.0f, 5000.0f, 100.0f};
        case LzMotorModel::Rs05:
            return LzMotorLimits{12.57f, 50.0f, 5.5f, 500.0f, 5.0f};
        case LzMotorModel::Rs06:
            return LzMotorLimits{12.57f, 50.0f, 36.0f, 5000.0f, 100.0f};
        case LzMotorModel::Custom:
            break;
        }
        return LzMotorLimits{12.5f, 44.0f, 17.0f, 500.0f, 5.0f};
    }

    static constexpr uint32_t MakeExtId(uint8_t comm_type, uint16_t data2,
                                        uint8_t target_id) noexcept {
        return (static_cast<uint32_t>(comm_type & 0x1Fu) << 24) |
               (static_cast<uint32_t>(data2) << 8) | static_cast<uint32_t>(target_id);
    }

    static constexpr uint8_t MapMitFaults(uint16_t fault16) noexcept {
        uint8_t f8 = 0u;
        if ((fault16 & (1u << 14)) != 0u) {
            f8 |= kLzFaultOverload;
        }
        if ((fault16 & (1u << 7)) != 0u) {
            f8 |= kLzFaultUncalibrated;
        }
        if ((fault16 & (1u << 3)) != 0u) {
            f8 |= kLzFaultEncoder;
        }
        if ((fault16 & (1u << 2)) != 0u) {
            f8 |= kLzFaultUndervolt;
        }
        if ((fault16 & (1u << 1)) != 0u) {
            f8 |= kLzFaultDriver;
        }
        if ((fault16 & (1u << 0)) != 0u) {
            f8 |= kLzFaultOvertemp;
        }
        return f8;
    }

    bsp_status_t Init(const LzMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override { return Disable(false); }
    bsp_status_t ClearError() noexcept override { return Disable(true); }
    bsp_status_t SaveZero() noexcept override { return SetZero(); }
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override;

    bsp_status_t Disable(bool clear_error) noexcept;
    bsp_status_t SetZero() noexcept;
    bsp_status_t SendMotion(float torque_nm, float pos_rad, float vel_rad_s, float kp,
                            float kd) noexcept;

    bsp_status_t SetRunMode(LzMotorRunMode mode) noexcept;
    bsp_status_t SendPosPp(float pos_rad, float max_vel_rad_s, float acc_rad_s2) noexcept;
    bsp_status_t SendPosCsp(float pos_rad, float limit_vel_rad_s) noexcept;
    bsp_status_t SendSpeed(float vel_rad_s, float limit_cur_a) noexcept;
    bsp_status_t SendCurrent(float iq_a) noexcept;

    bsp_status_t ReadParam(uint16_t index) noexcept;
    bsp_status_t WriteParamF32(uint16_t index, float value) noexcept;
    bsp_status_t WriteParamU8(uint16_t index, uint8_t value) noexcept;

    bsp_status_t GetDeviceId() noexcept;
    bsp_status_t SetCanId(uint8_t new_id) noexcept;
    bsp_status_t SaveParams() noexcept;
    bsp_status_t SetBaudrate(LzMotorBaud baud) noexcept;
    bsp_status_t SetActiveReport(bool enable) noexcept;
    bsp_status_t SetProtocol(LzMotorProto target_proto) noexcept;

    bsp_status_t MitClearOrCheckError(uint8_t cmd) noexcept;
    bsp_status_t MitSetType(LzMotorMitType type) noexcept;

    bool ParseFrame(uint32_t can_id, bool is_ext, const uint8_t data[8], uint32_t now_ms) noexcept;
    LzMotorState GetState() const noexcept;
    LzMotorParams GetParams() const noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    bsp_status_t SendPrivate(uint8_t comm_type, uint16_t data2,
                             const uint8_t data[8]) const noexcept;
    void ApplyParamResp(const uint8_t data[8]) noexcept;

    LzMotorConfig cfg_{};
    LzMotorLimits limits_{};
    bsp_can_dev_t *can_rx_dev_{nullptr};
    Daemon daemon_{};
    LzMotorState state_{};
    LzMotorParams params_{};
    bool initialized_{false};
};

} // namespace jf
