/**
 * @file xiaomi_motor.cpp
 * @brief 小米 CyberGear 微电机 CAN 扩展帧驱动实现。
 */

#include "xiaomi_motor.hpp"
#include <cmath>
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr float kXiaomiPMin = -12.5f;
inline constexpr float kXiaomiPMax = 12.5f;
inline constexpr float kXiaomiVMin = -30.0f;
inline constexpr float kXiaomiVMax = 30.0f;
inline constexpr float kXiaomiKpMin = 0.0f;
inline constexpr float kXiaomiKpMax = 500.0f;
inline constexpr float kXiaomiKdMin = 0.0f;
inline constexpr float kXiaomiKdMax = 5.0f;
inline constexpr float kXiaomiTMin = -12.0f;
inline constexpr float kXiaomiTMax = 12.0f;

uint16_t FloatToU16(float x, float x_min, float x_max) noexcept {
    const float clamped = Clamp(x, x_min, x_max);
    return static_cast<uint16_t>(std::lrintf(((clamped - x_min) / (x_max - x_min)) * 65535.0f));
}

float U16ToFloat(uint16_t u, float x_min, float x_max) noexcept {
    return x_min + (static_cast<float>(u) / 65535.0f) * (x_max - x_min);
}

} // namespace

void XiaomiMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<XiaomiMotor *>(ctx);
    if (self == nullptr || frame == nullptr || !frame->is_ext || frame->len < 8u ||
        frame->data == nullptr) {
        return;
    }
    if (self->ParseFrame(frame->id, frame->data) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bsp_status_t XiaomiMotor::Init(const XiaomiMotorConfig &cfg) noexcept {
    cfg_ = cfg;
    can_enable_dev_ = nullptr;
    can_disable_dev_ = nullptr;
    can_zero_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = XiaomiMotorState{};
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    /* 反馈帧 type=2，bit[15:8]=motor_id，bit[7:0]=master_id。 */
    const uint32_t rx_id = (static_cast<uint32_t>(0x02u) << 24) |
                           (static_cast<uint32_t>(cfg.motor_id) << 8) |
                           static_cast<uint32_t>(cfg.master_id);

    bsp_can_dev_cfg_t en_cfg{};
    en_cfg.bus = cfg.bus;
    en_cfg.tx_id = MakeExtId(3u, cfg.master_id, cfg.motor_id);
    en_cfg.rx_id = rx_id;
    en_cfg.rx_mask = 0x1F00FFFFu;
    en_cfg.is_ext = true;
    en_cfg.rx_cb = CanRxThunk;
    en_cfg.ctx = this;

    bsp_can_dev_cfg_t dis_cfg{};
    dis_cfg.bus = cfg.bus;
    dis_cfg.tx_id = MakeExtId(4u, cfg.master_id, cfg.motor_id);
    dis_cfg.is_ext = true;

    bsp_can_dev_cfg_t zero_cfg{};
    zero_cfg.bus = cfg.bus;
    zero_cfg.tx_id = MakeExtId(6u, cfg.master_id, cfg.motor_id);
    zero_cfg.is_ext = true;

    can_enable_dev_ = bsp_can_register(&en_cfg);
    can_disable_dev_ = bsp_can_register(&dis_cfg);
    can_zero_dev_ = bsp_can_register(&zero_cfg);
    if (can_enable_dev_ == nullptr || can_disable_dev_ == nullptr || can_zero_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t XiaomiMotor::Enable() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8]{};
    return bsp_can_send(can_enable_dev_, tx, 8u, 0u);
}

bsp_status_t XiaomiMotor::Disable(bool clear_fault) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8] = {clear_fault ? uint8_t{1u} : uint8_t{0u}, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(can_disable_dev_, tx, 8u, 0u);
}

bsp_status_t XiaomiMotor::SetZero() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8] = {1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(can_zero_dev_, tx, 8u, 0u);
}

void XiaomiMotor::PackMit(uint8_t motor_id, float pos_rad, float vel_rad_s, float kp, float kd,
                          float torque_nm, uint32_t *ext_id_out, uint8_t data_out[8]) noexcept {
    const uint16_t t_u16 = FloatToU16(torque_nm, kXiaomiTMin, kXiaomiTMax);
    const uint16_t p_u16 = FloatToU16(pos_rad, kXiaomiPMin, kXiaomiPMax);
    const uint16_t v_u16 = FloatToU16(vel_rad_s, kXiaomiVMin, kXiaomiVMax);
    const uint16_t kp_u16 = FloatToU16(kp, kXiaomiKpMin, kXiaomiKpMax);
    const uint16_t kd_u16 = FloatToU16(kd, kXiaomiKdMin, kXiaomiKdMax);

    if (ext_id_out != nullptr) {
        *ext_id_out = MakeExtId(1u, t_u16, motor_id);
    }
    if (data_out != nullptr) {
        data_out[0] = static_cast<uint8_t>(p_u16 >> 8);
        data_out[1] = static_cast<uint8_t>(p_u16 & 0xFFu);
        data_out[2] = static_cast<uint8_t>(v_u16 >> 8);
        data_out[3] = static_cast<uint8_t>(v_u16 & 0xFFu);
        data_out[4] = static_cast<uint8_t>(kp_u16 >> 8);
        data_out[5] = static_cast<uint8_t>(kp_u16 & 0xFFu);
        data_out[6] = static_cast<uint8_t>(kd_u16 >> 8);
        data_out[7] = static_cast<uint8_t>(kd_u16 & 0xFFu);
    }
}

bsp_status_t XiaomiMotor::SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                                  float torque_nm) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    uint32_t ext_id = 0u;
    uint8_t tx[8]{};
    PackMit(cfg_.motor_id, pos_rad, vel_rad_s, kp, kd, torque_nm, &ext_id, tx);
    return bsp_can_send_ext_raw(cfg_.bus, ext_id, tx, 8u);
}

bsp_status_t XiaomiMotor::Control(const MotorCmd &cmd) noexcept {
    switch (cmd.mode) {
    case MotorCmd::Mode::RELAX:
        return SendMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    case MotorCmd::Mode::TORQUE:
        return SendMit(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque_nm);
    case MotorCmd::Mode::MIT:
        return SendMit(cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd, cmd.torque_nm);
    default:
        return BSP_ERR_UNSUPPORTED;
    }
}

bool XiaomiMotor::ParseFrame(uint32_t ext_id, const uint8_t data[8]) noexcept {
    if (data == nullptr) {
        return false;
    }
    const auto type = static_cast<uint8_t>((ext_id >> 24) & 0x1Fu);
    if (type != 2u) {
        return false;
    }

    const auto p_raw = static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
    const auto v_raw = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    const auto t_raw = static_cast<uint16_t>((static_cast<uint16_t>(data[4]) << 8) | data[5]);
    const auto temp_raw = static_cast<uint16_t>((static_cast<uint16_t>(data[6]) << 8) | data[7]);

    state_.pos_rad = U16ToFloat(p_raw, kXiaomiPMin, kXiaomiPMax);
    state_.vel_rad_s = U16ToFloat(v_raw, kXiaomiVMin, kXiaomiVMax);
    state_.torque_nm = U16ToFloat(t_raw, kXiaomiTMin, kXiaomiTMax);
    state_.temp_c = static_cast<float>(temp_raw) * 0.1f;
    state_.fault_bits = static_cast<uint8_t>((ext_id >> 16) & 0x3Fu);
    state_.mode = static_cast<uint8_t>((ext_id >> 22) & 0x03u);
    state_.rx_count += 1u;
    return true;
}

XiaomiMotorState XiaomiMotor::GetState() const noexcept {
    XiaomiMotorState out = state_;
    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
    return out;
}

MotorFeedback XiaomiMotor::GetFeedback() const noexcept {
    const XiaomiMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.pos_rad);
    fb.total_angle_rad = st.pos_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.torque_nm = st.torque_nm;
    fb.temp_c = st.temp_c;
    fb.valid = (st.rx_count > 0u);
    fb.online = st.online;
    return fb;
}

bool XiaomiMotor::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
