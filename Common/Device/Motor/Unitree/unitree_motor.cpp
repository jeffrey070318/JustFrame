/**
 * @file unitree_motor.cpp
 * @brief 宇树 GO-M8010-6 关节电机 RS485 协议实现。
 */

#include "unitree_motor.hpp"
#include <cmath>
#include "crc.hpp"
#include "math_utils.hpp"

namespace jf {

namespace {

inline void PutLe16(uint8_t *p, uint16_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>(v >> 8);
}

inline void PutLe32(uint8_t *p, uint32_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint16_t GetLe16(const uint8_t *p) noexcept {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t GetLe32(const uint8_t *p) noexcept {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

} // namespace

bool UnitreeMotor::PackCmd(const UnitreeGoCmd &cmd, uint8_t out_frame[kUnitreeGoTxLen]) noexcept {
    if (out_frame == nullptr || cmd.motor_id > 15u) {
        return false;
    }

    out_frame[0] = 0xFEu;
    out_frame[1] = 0xEEu;
    out_frame[2] =
        static_cast<uint8_t>((cmd.motor_id & 0x0Fu) | ((cmd.mode & 0x07u) << 4));

    const auto tau_q =
        static_cast<int16_t>(std::lrintf(Clamp(cmd.torque_nm * 256.0f, -32768.0f, 32767.0f)));
    const auto vel_q = static_cast<int16_t>(
        std::lrintf(Clamp((cmd.vel_rad_s / kTwoPi) * 256.0f, -32768.0f, 32767.0f)));
    const auto pos_q = static_cast<int32_t>(std::lrintf((cmd.pos_rad / kTwoPi) * 32768.0f));
    const auto kp_q =
        static_cast<uint16_t>(std::lrintf(Clamp(cmd.kp * 1280.0f, 0.0f, 32767.0f)));
    const auto kd_q =
        static_cast<uint16_t>(std::lrintf(Clamp(cmd.kd * 1280.0f, 0.0f, 32767.0f)));

    PutLe16(&out_frame[3], static_cast<uint16_t>(tau_q));
    PutLe16(&out_frame[5], static_cast<uint16_t>(vel_q));
    PutLe32(&out_frame[7], static_cast<uint32_t>(pos_q));
    PutLe16(&out_frame[11], kp_q);
    PutLe16(&out_frame[13], kd_q);

    const uint16_t crc = Crc16CcittZero(out_frame, 15u);
    PutLe16(&out_frame[15], crc);
    return true;
}

bool UnitreeMotor::ParseResp(const uint8_t frame[kUnitreeGoRxLen], UnitreeGoState &out) noexcept {
    if (frame == nullptr) {
        return false;
    }
    if (frame[0] != 0xFDu || frame[1] != 0xEEu) {
        return false;
    }

    const uint16_t rx_crc = GetLe16(&frame[14]);
    if (Crc16CcittZero(frame, 14u) != rx_crc) {
        return false;
    }

    out = UnitreeGoState{};
    out.motor_id = static_cast<uint8_t>(frame[2] & 0x0Fu);
    out.mode = static_cast<uint8_t>((frame[2] >> 4) & 0x07u);
    out.torque_nm = static_cast<float>(static_cast<int16_t>(GetLe16(&frame[3]))) / 256.0f;
    out.vel_rad_s =
        (static_cast<float>(static_cast<int16_t>(GetLe16(&frame[5]))) / 256.0f) * kTwoPi;
    out.pos_rad =
        (static_cast<float>(static_cast<int32_t>(GetLe32(&frame[7]))) / 32768.0f) * kTwoPi;
    out.temp_c = static_cast<int8_t>(frame[11]);
    out.error_code = static_cast<uint8_t>(frame[12] & 0x07u);
    out.foot_force = static_cast<uint16_t>(static_cast<uint16_t>(frame[12] >> 3) |
                                           (static_cast<uint16_t>(frame[13] & 0x7Fu) << 5));
    out.valid = true;
    return true;
}

bsp_status_t UnitreeMotor::Send(bsp_rs485_t *rs485, const UnitreeGoCmd &cmd) noexcept {
    uint8_t frame[kUnitreeGoTxLen]{};
    if (!PackCmd(cmd, frame)) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_rs485_send(rs485, frame, static_cast<uint16_t>(kUnitreeGoTxLen));
}

bsp_status_t UnitreeMotor::Init(bsp_rs485_t *rs485, uint8_t motor_id) noexcept {
    if (rs485 == nullptr || motor_id > 15u) {
        return BSP_ERR_INVALID_ARG;
    }
    rs485_ = rs485;
    motor_id_ = motor_id;
    state_ = UnitreeGoState{};
    initialized_ = true;
    return BSP_OK;
}

bsp_status_t UnitreeMotor::SendCmd(const UnitreeGoCmd &cmd) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    UnitreeGoCmd c = cmd;
    c.motor_id = motor_id_;
    return Send(rs485_, c);
}

bool UnitreeMotor::ParseFrame(const uint8_t frame[kUnitreeGoRxLen]) noexcept {
    UnitreeGoState parsed{};
    if (!ParseResp(frame, parsed)) {
        return false;
    }
    if (initialized_ && motor_id_ != 15u && parsed.motor_id != motor_id_) {
        return false;
    }
    state_ = parsed;
    return true;
}

} // namespace jf
