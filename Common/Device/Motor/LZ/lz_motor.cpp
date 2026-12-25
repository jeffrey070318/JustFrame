/**
 * @file lz_motor.cpp
 * @brief 灵足时代（RobStride RS00~RS06）一体化关节电机双协议 CAN 驱动实现。
 */

#include "lz_motor.hpp"
#include <cmath>
#include <cstring>
#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define LZ_LOCK()   taskENTER_CRITICAL()
#define LZ_UNLOCK() taskEXIT_CRITICAL()
#else
#define LZ_LOCK()   ((void)0)
#define LZ_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

uint16_t FloatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept {
    const float clamped = Clamp(x, x_min, x_max);
    const uint32_t span = (1u << bits) - 1u;
    return static_cast<uint16_t>(
        std::lrintf(((clamped - x_min) / (x_max - x_min)) * static_cast<float>(span)));
}

float UintToFloat(uint16_t x, float x_min, float x_max, uint8_t bits) noexcept {
    const uint32_t span = (1u << bits) - 1u;
    return x_min + (static_cast<float>(x & span) / static_cast<float>(span)) * (x_max - x_min);
}

bool LimitsValid(const LzMotorLimits &l) noexcept {
    return (l.p_max > 0.0f) && (l.v_max > 0.0f) && (l.t_max > 0.0f) && (l.kp_max > 0.0f) &&
           (l.kd_max > 0.0f);
}

} // namespace

bsp_status_t LzMotor::SendPrivate(uint8_t comm_type, uint16_t data2,
                                  const uint8_t data[8]) const noexcept {
    const uint32_t ext_id = MakeExtId(comm_type, data2, cfg_.motor_id);
    return bsp_can_send_ext_raw(cfg_.bus, ext_id, data, 8u);
}

void LzMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<LzMotor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 8u || frame->data == nullptr) {
        return;
    }
    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (self->ParseFrame(frame->id, frame->is_ext, frame->data, now_ms) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bsp_status_t LzMotor::Init(const LzMotorConfig &cfg) noexcept {
    if (cfg.proto != LzMotorProto::Private && cfg.proto != LzMotorProto::Mit) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg.proto == LzMotorProto::Mit && cfg.motor_id > 0x7Fu) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    if (cfg_.master_id == 0u) {
        cfg_.master_id = 0xFDu;
    }
    limits_ = LimitsValid(cfg.limits) ? cfg.limits : DefaultLimits(cfg.model);
    if (!LimitsValid(limits_)) {
        return BSP_ERR_INVALID_ARG;
    }

    can_rx_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = LzMotorState{};
    params_ = LzMotorParams{};
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    const bool is_private = (cfg_.proto == LzMotorProto::Private);
    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg_.bus;
    ccfg.tx_id = is_private ? MakeExtId(kLzTypeEnable, cfg_.master_id, cfg_.motor_id)
                            : static_cast<uint32_t>(cfg_.motor_id);
    ccfg.rx_id = is_private ? (static_cast<uint32_t>(cfg_.motor_id) << 8)
                            : static_cast<uint32_t>(cfg_.master_id);
    ccfg.rx_mask = is_private ? 0x0000FF00u : 0x00FFu;
    ccfg.is_ext = is_private;
    ccfg.rx_cb = CanRxThunk;
    ccfg.ctx = this;

    can_rx_dev_ = bsp_can_register(&ccfg);
    if (can_rx_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t LzMotor::Enable() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto == LzMotorProto::Mit) {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFCu};
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }
    const uint8_t tx[8]{};
    return SendPrivate(kLzTypeEnable, cfg_.master_id, tx);
}

bsp_status_t LzMotor::Disable(bool clear_error) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto == LzMotorProto::Mit) {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFDu};
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }
    const uint8_t tx[8] = {clear_error ? uint8_t{1u} : uint8_t{0u}, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return SendPrivate(kLzTypeStop, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetZero() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto == LzMotorProto::Mit) {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFEu};
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }
    const uint8_t tx[8] = {1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return SendPrivate(kLzTypeSetZero, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SendMotion(float torque_nm, float pos_rad, float vel_rad_s, float kp,
                                 float kd) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float raw_pos = sign * pos_rad + cfg_.zero_offset_rad;
    const float raw_vel = sign * vel_rad_s;
    const float raw_tau = sign * torque_nm;

    if (cfg_.proto == LzMotorProto::Mit) {
        const uint16_t p_u = FloatToUint(raw_pos, -limits_.p_max, limits_.p_max, 16u);
        const uint16_t v_u = FloatToUint(raw_vel, -limits_.v_max, limits_.v_max, 12u);
        const uint16_t kp_u = FloatToUint(kp, 0.0f, limits_.kp_max, 12u);
        const uint16_t kd_u = FloatToUint(kd, 0.0f, limits_.kd_max, 12u);
        const uint16_t t_u = FloatToUint(raw_tau, -limits_.t_max, limits_.t_max, 12u);

        const uint8_t tx[8] = {
            static_cast<uint8_t>(p_u >> 8),
            static_cast<uint8_t>(p_u & 0xFFu),
            static_cast<uint8_t>(v_u >> 4),
            static_cast<uint8_t>(((v_u & 0x0Fu) << 4) | (kp_u >> 8)),
            static_cast<uint8_t>(kp_u & 0xFFu),
            static_cast<uint8_t>(kd_u >> 4),
            static_cast<uint8_t>(((kd_u & 0x0Fu) << 4) | (t_u >> 8)),
            static_cast<uint8_t>(t_u & 0xFFu),
        };
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }

    const uint16_t t_u = FloatToUint(raw_tau, -limits_.t_max, limits_.t_max, 16u);
    const uint16_t p_u = FloatToUint(raw_pos, -limits_.p_max, limits_.p_max, 16u);
    const uint16_t v_u = FloatToUint(raw_vel, -limits_.v_max, limits_.v_max, 16u);
    const uint16_t kp_u = FloatToUint(kp, 0.0f, limits_.kp_max, 16u);
    const uint16_t kd_u = FloatToUint(kd, 0.0f, limits_.kd_max, 16u);

    const uint8_t tx[8] = {
        static_cast<uint8_t>(p_u >> 8),  static_cast<uint8_t>(p_u & 0xFFu),
        static_cast<uint8_t>(v_u >> 8),  static_cast<uint8_t>(v_u & 0xFFu),
        static_cast<uint8_t>(kp_u >> 8), static_cast<uint8_t>(kp_u & 0xFFu),
        static_cast<uint8_t>(kd_u >> 8), static_cast<uint8_t>(kd_u & 0xFFu),
    };
    return SendPrivate(kLzTypeMotionCtrl, t_u, tx);
}

bsp_status_t LzMotor::WriteParamU8(uint16_t index, uint8_t value) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {
        static_cast<uint8_t>(index & 0xFFu), static_cast<uint8_t>(index >> 8), 0u, 0u,
        value, 0u, 0u, 0u,
    };
    return SendPrivate(kLzTypeSetParam, cfg_.master_id, tx);
}

bsp_status_t LzMotor::WriteParamF32(uint16_t index, float value) noexcept {
    if (!initialized_ || !std::isfinite(value)) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    uint8_t tx[8] = {
        static_cast<uint8_t>(index & 0xFFu), static_cast<uint8_t>(index >> 8), 0u, 0u,
        0u, 0u, 0u, 0u,
    };
    std::memcpy(&tx[4], &value, 4u);
    return SendPrivate(kLzTypeSetParam, cfg_.master_id, tx);
}

bsp_status_t LzMotor::ReadParam(uint16_t index) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {
        static_cast<uint8_t>(index & 0xFFu), static_cast<uint8_t>(index >> 8), 0u, 0u,
        0u, 0u, 0u, 0u,
    };
    return SendPrivate(kLzTypeGetParam, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetRunMode(LzMotorRunMode mode) noexcept {
    return WriteParamU8(kLzParamRunMode, static_cast<uint8_t>(mode));
}

bsp_status_t LzMotor::SendPosPp(float pos_rad, float max_vel_rad_s, float acc_rad_s2) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    if (max_vel_rad_s > 0.0f) {
        const bsp_status_t st = WriteParamF32(kLzParamPpVelMax, max_vel_rad_s);
        if (st != BSP_OK) {
            return st;
        }
    }
    if (acc_rad_s2 > 0.0f) {
        const bsp_status_t st = WriteParamF32(kLzParamPpAccSet, acc_rad_s2);
        if (st != BSP_OK) {
            return st;
        }
    }
    return WriteParamF32(kLzParamLocRef, sign * pos_rad + cfg_.zero_offset_rad);
}

bsp_status_t LzMotor::SendPosCsp(float pos_rad, float limit_vel_rad_s) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float raw_pos = sign * pos_rad + cfg_.zero_offset_rad;
    const float lim_v = std::fabs(limit_vel_rad_s);

    if (cfg_.proto == LzMotorProto::Mit) {
        uint8_t tx[8]{};
        std::memcpy(&tx[0], &raw_pos, 4u);
        std::memcpy(&tx[4], &lim_v, 4u);
        return bsp_can_send_raw(cfg_.bus, (1u << 8) | cfg_.motor_id, tx, 8u);
    }

    if (lim_v > 0.0f) {
        const bsp_status_t st = WriteParamF32(kLzParamLimitSpd, lim_v);
        if (st != BSP_OK) {
            return st;
        }
    }
    return WriteParamF32(kLzParamLocRef, raw_pos);
}

bsp_status_t LzMotor::SendSpeed(float vel_rad_s, float limit_cur_a) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float raw_vel = sign * vel_rad_s;
    const float lim_c = std::fabs(limit_cur_a);

    if (cfg_.proto == LzMotorProto::Mit) {
        uint8_t tx[8]{};
        std::memcpy(&tx[0], &raw_vel, 4u);
        std::memcpy(&tx[4], &lim_c, 4u);
        return bsp_can_send_raw(cfg_.bus, (2u << 8) | cfg_.motor_id, tx, 8u);
    }

    if (lim_c > 0.0f) {
        const bsp_status_t st = WriteParamF32(kLzParamLimitCur, lim_c);
        if (st != BSP_OK) {
            return st;
        }
    }
    return WriteParamF32(kLzParamSpdRef, raw_vel);
}

bsp_status_t LzMotor::SendCurrent(float iq_a) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    return WriteParamF32(kLzParamIqRef, sign * iq_a);
}

bsp_status_t LzMotor::GetDeviceId() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8]{};
    return SendPrivate(kLzTypeGetId, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetCanId(uint8_t new_id) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto == LzMotorProto::Mit) {
        if (new_id > 0x7Fu) {
            return BSP_ERR_INVALID_ARG;
        }
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, new_id, 0x01u};
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }
    const uint8_t tx[8]{};
    const auto data2 = static_cast<uint16_t>((static_cast<uint16_t>(new_id) << 8) | cfg_.master_id);
    return SendPrivate(kLzTypeSetCanId, data2, tx);
}

bsp_status_t LzMotor::SaveParams() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u};
    return SendPrivate(kLzTypeDataSave, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetBaudrate(LzMotorBaud baud) noexcept {
    const auto raw = static_cast<uint8_t>(baud);
    if (!initialized_ || raw < static_cast<uint8_t>(LzMotorBaud::Baud1M) ||
        raw > static_cast<uint8_t>(LzMotorBaud::Baud125K)) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, raw, 0x08u};
    return SendPrivate(kLzTypeSetBaudrate, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetActiveReport(bool enable) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Private) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u,
                           enable ? uint8_t{1u} : uint8_t{0u}, 0x08u};
    return SendPrivate(kLzTypeActiveReport, cfg_.master_id, tx);
}

bsp_status_t LzMotor::SetProtocol(LzMotorProto target_proto) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const auto raw = static_cast<uint8_t>(target_proto);
    if (cfg_.proto == LzMotorProto::Mit) {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, raw, 0xFDu};
        return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
    }
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, raw, 0x08u};
    return SendPrivate(kLzTypeSetProtocol, cfg_.master_id, tx);
}

bsp_status_t LzMotor::MitClearOrCheckError(uint8_t cmd) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Mit) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd, 0xFBu};
    return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
}

bsp_status_t LzMotor::MitSetType(LzMotorMitType type) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.proto != LzMotorProto::Mit) {
        return BSP_ERR_UNSUPPORTED;
    }
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu,
                           static_cast<uint8_t>(type), 0xFCu};
    return bsp_can_send_raw(cfg_.bus, cfg_.motor_id, tx, 8u);
}

bsp_status_t LzMotor::Control(const MotorCmd &cmd) noexcept {
    switch (cmd.mode) {
    case MotorCmd::Mode::RELAX:
        return SendMotion(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    case MotorCmd::Mode::TORQUE:
        return SendMotion(cmd.torque_nm, 0.0f, 0.0f, 0.0f, 0.0f);
    case MotorCmd::Mode::CURRENT:
        return SendCurrent(cmd.current_a);
    case MotorCmd::Mode::VELOCITY:
        return SendSpeed(cmd.vel_rad_s, 0.0f);
    case MotorCmd::Mode::POS_VEL:
        return SendPosCsp(cmd.pos_rad, cmd.vel_rad_s);
    case MotorCmd::Mode::MIT:
        return SendMotion(cmd.torque_nm, cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd);
    }
    return BSP_ERR_UNSUPPORTED;
}

void LzMotor::ApplyParamResp(const uint8_t data[8]) noexcept {
    const auto idx =
        static_cast<uint16_t>(static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8));
    float fval = 0.0f;
    std::memcpy(&fval, &data[4], 4u);

    params_.last_index = idx;
    params_.param_rx_count += 1u;

    switch (idx) {
    case kLzParamRunMode:      params_.run_mode = data[4]; break;
    case kLzParamIqRef:        params_.iq_ref = fval; break;
    case kLzParamSpdRef:       params_.spd_ref = fval; break;
    case kLzParamLimitTorque:  params_.limit_torque = fval; break;
    case kLzParamCurKp:        params_.cur_kp = fval; break;
    case kLzParamCurKi:        params_.cur_ki = fval; break;
    case kLzParamCurFiltGain:  params_.cur_filt_gain = fval; break;
    case kLzParamLocRef:       params_.loc_ref = fval; break;
    case kLzParamLimitSpd:     params_.limit_spd = fval; break;
    case kLzParamLimitCur:     params_.limit_cur = fval; break;
    case kLzParamMechPos:      params_.mech_pos = fval; break;
    case kLzParamIqf:          params_.iqf = fval; break;
    case kLzParamMechVel:      params_.mech_vel = fval; break;
    case kLzParamVbus:         params_.vbus = fval; break;
    case kLzParamRotation:
        params_.rotation = static_cast<int16_t>(static_cast<uint16_t>(data[4]) |
                                                (static_cast<uint16_t>(data[5]) << 8));
        break;
    default:
        break;
    }
}

bool LzMotor::ParseFrame(uint32_t can_id, bool is_ext, const uint8_t data[8],
                         uint32_t now_ms) noexcept {
    if (data == nullptr) {
        return false;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;

    if (cfg_.proto == LzMotorProto::Mit) {
        if (is_ext || (can_id & 0xFFu) != cfg_.master_id || data[0] != cfg_.motor_id) {
            return false;
        }

        LZ_LOCK();
        /* data[3..7] 全 0 为 MIT 故障应答帧，data[1..2] 为 16 位小端故障码。 */
        if (data[3] == 0u && data[4] == 0u && data[5] == 0u && data[6] == 0u && data[7] == 0u) {
            const auto fault16 = static_cast<uint16_t>(static_cast<uint16_t>(data[1]) |
                                                       (static_cast<uint16_t>(data[2]) << 8));
            state_.fault_bits = MapMitFaults(fault16);
        } else {
            const auto p_u =
                static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[2]);
            const auto v_u =
                static_cast<uint16_t>((static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4));
            const auto t_u = static_cast<uint16_t>(
                ((static_cast<uint16_t>(data[4]) & 0x0Fu) << 8) | data[5]);
            const auto tp_u =
                static_cast<uint16_t>((static_cast<uint16_t>(data[6]) << 8) | data[7]);

            state_.pos_rad =
                sign * (UintToFloat(p_u, -limits_.p_max, limits_.p_max, 16u) - cfg_.zero_offset_rad);
            state_.vel_rad_s = sign * UintToFloat(v_u, -limits_.v_max, limits_.v_max, 12u);
            state_.torque_nm = sign * UintToFloat(t_u, -limits_.t_max, limits_.t_max, 12u);
            state_.temp_c = static_cast<float>(tp_u) * 0.1f;
        }
        state_.rx_count += 1u;
        state_.last_rx_ms = now_ms;
        LZ_UNLOCK();
        return true;
    }

    if (!is_ext || static_cast<uint8_t>((can_id >> 8) & 0xFFu) != cfg_.motor_id) {
        return false;
    }

    const auto comm_type = static_cast<uint8_t>((can_id >> 24) & 0x1Fu);

    LZ_LOCK();
    if (comm_type == kLzTypeFeedback) {
        const auto p_u = static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
        const auto v_u = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
        const auto t_u = static_cast<uint16_t>((static_cast<uint16_t>(data[4]) << 8) | data[5]);
        const auto tp_u = static_cast<uint16_t>((static_cast<uint16_t>(data[6]) << 8) | data[7]);

        state_.pos_rad =
            sign * (UintToFloat(p_u, -limits_.p_max, limits_.p_max, 16u) - cfg_.zero_offset_rad);
        state_.vel_rad_s = sign * UintToFloat(v_u, -limits_.v_max, limits_.v_max, 16u);
        state_.torque_nm = sign * UintToFloat(t_u, -limits_.t_max, limits_.t_max, 16u);
        state_.temp_c = static_cast<float>(tp_u) * 0.1f;
        state_.fault_bits = static_cast<uint8_t>((can_id >> 16) & 0x3Fu);
        state_.pattern = static_cast<uint8_t>((can_id >> 22) & 0x03u);
    } else if (comm_type == kLzTypeGetParam) {
        ApplyParamResp(data);
    } else if (comm_type == kLzTypeErrorFeedback) {
        state_.fault_bits = static_cast<uint8_t>(data[0] & 0x3Fu);
    } else if (comm_type == kLzTypeGetId && (can_id & 0xFFu) == 0xFEu) {
        std::memcpy(&state_.unique_id, data, 8u);
    } else {
        LZ_UNLOCK();
        return false;
    }

    state_.rx_count += 1u;
    state_.last_rx_ms = now_ms;
    LZ_UNLOCK();
    return true;
}

LzMotorState LzMotor::GetState() const noexcept {
    LzMotorState out{};
    LZ_LOCK();
    out = state_;
    LZ_UNLOCK();
    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
    return out;
}

LzMotorParams LzMotor::GetParams() const noexcept {
    LzMotorParams out{};
    LZ_LOCK();
    out = params_;
    LZ_UNLOCK();
    return out;
}

MotorFeedback LzMotor::GetFeedback() const noexcept {
    const LzMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.pos_rad);
    fb.total_angle_rad = st.pos_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.torque_nm = st.torque_nm;
    fb.temp_c = st.temp_c;
    fb.valid = (st.rx_count > 0u);
    fb.online = st.online;
    fb.overtemp = (st.fault_bits & kLzFaultOvertemp) != 0u;
    return fb;
}

bool LzMotor::IsOnline() const noexcept {
    return GetState().online;
}

} // namespace jf
