/**
 * @file dji_motor.cpp
 * @brief 大疆 DJI 系列 CAN 电机纯驱动实现（反馈解算、多圈累计、单位换算与多总线合帧发送）。
 */

#include "dji_motor.hpp"
#include <cmath>
#include <cstring>
#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DJI_LOCK()   taskENTER_CRITICAL()
#define DJI_UNLOCK() taskEXIT_CRITICAL()
#else
#define DJI_LOCK()   ((void)0)
#define DJI_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr uint16_t kDjiEcdCounts = 8192u;
inline constexpr int32_t kDjiEcdHalfCounts = 4096;
inline constexpr float kDjiRpmToRadS = kTwoPi / 60.0f;

inline constexpr float kM3508RawMax = 16384.0f;
inline constexpr float kM3508AmpMax = 20.0f;
inline constexpr float kM2006RawMax = 10000.0f;
inline constexpr float kM2006AmpMax = 10.0f;
inline constexpr float kGm6020VoltMax = 25000.0f;
inline constexpr float kGm6020CurrMax = 16384.0f;
inline constexpr float kGm6020AmpMax = 3.0f;

inline constexpr uint8_t kGroupsPerBus = 5u;
inline constexpr uint16_t kGroupTxIds[kGroupsPerBus] = {
    0x200u, 0x1FFu, 0x2FFu, 0x1FEu, 0x2FEu
};

DjiMotor *s_registry[kDjiMotorMaxCount]{};
uint8_t s_registry_count = 0u;

bool ResolveIds(DjiMotorType type, uint8_t motor_id, uint16_t &rx_id, uint16_t &tx_group_id,
                uint8_t &tx_slot) noexcept {
    if (motor_id < 1u) {
        return false;
    }

    const auto idx = static_cast<uint8_t>(motor_id - 1u);
    tx_slot = static_cast<uint8_t>(idx % 4u);

    switch (type) {
    case DjiMotorType::M3508:
    case DjiMotorType::M2006:
        if (motor_id > 8u) {
            return false;
        }
        rx_id = static_cast<uint16_t>(0x201u + idx);
        tx_group_id = (idx < 4u) ? 0x200u : 0x1FFu;
        return true;

    case DjiMotorType::Gm6020Volt:
        if (motor_id > 7u) {
            return false;
        }
        rx_id = static_cast<uint16_t>(0x205u + idx);
        tx_group_id = (idx < 4u) ? 0x1FFu : 0x2FFu;
        return true;

    case DjiMotorType::Gm6020Curr:
        if (motor_id > 7u) {
            return false;
        }
        rx_id = static_cast<uint16_t>(0x205u + idx);
        tx_group_id = (idx < 4u) ? 0x1FEu : 0x2FEu;
        return true;
    }
    return false;
}

float RawToAmp(DjiMotorType type, int16_t raw_current) noexcept {
    switch (type) {
    case DjiMotorType::M3508:
        return static_cast<float>(raw_current) * (kM3508AmpMax / kM3508RawMax);
    case DjiMotorType::M2006:
        return static_cast<float>(raw_current) * (kM2006AmpMax / kM2006RawMax);
    case DjiMotorType::Gm6020Volt:
    case DjiMotorType::Gm6020Curr:
        return static_cast<float>(raw_current) * (kGm6020AmpMax / kGm6020CurrMax);
    }
    return 0.0f;
}

int16_t ClampRaw(DjiMotorType type, float value) noexcept {
    float limit = 0.0f;
    switch (type) {
    case DjiMotorType::M3508:
        limit = kM3508RawMax;
        break;
    case DjiMotorType::M2006:
        limit = kM2006RawMax;
        break;
    case DjiMotorType::Gm6020Volt:
        limit = kGm6020VoltMax;
        break;
    case DjiMotorType::Gm6020Curr:
        limit = kGm6020CurrMax;
        break;
    }

    if (!std::isfinite(value)) {
        return 0;
    }
    return static_cast<int16_t>(std::lroundf(Clamp(value, -limit, limit)));
}

int GroupIndex(uint16_t tx_id) noexcept {
    for (int i = 0; i < static_cast<int>(kGroupsPerBus); ++i) {
        if (kGroupTxIds[i] == tx_id) {
            return i;
        }
    }
    return -1;
}

int32_t InitialRounds(uint16_t ecd, uint16_t zero_ecd, bool zero_calibrated) noexcept {
    if (!zero_calibrated) {
        return 0;
    }
    const int32_t diff = static_cast<int32_t>(ecd) - static_cast<int32_t>(zero_ecd);
    if (diff > kDjiEcdHalfCounts) {
        return -1;
    }
    if (diff < -kDjiEcdHalfCounts) {
        return 1;
    }
    return 0;
}

} // namespace

float DjiMotor::DefaultKtNmPerA(DjiMotorType type, float gear_ratio) noexcept {
    const float gr = (gear_ratio > 0.0f) ? gear_ratio : 1.0f;
    switch (type) {
    case DjiMotorType::M3508:
        return (0.30f / 19.2032f) * gr;
    case DjiMotorType::M2006:
        return (0.18f / 36.0f) * gr;
    case DjiMotorType::Gm6020Curr:
    case DjiMotorType::Gm6020Volt:
        return 0.741f * gr;
    }
    return 0.0f;
}

void DjiMotor::UpdateAngles(uint16_t ecd, int32_t rounds) noexcept {
    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float inv_gear = 1.0f / ((cfg_.gear_ratio > 0.0f) ? cfg_.gear_ratio : 1.0f);
    const auto rel_ecd =
        static_cast<uint16_t>((ecd + kDjiEcdCounts - cfg_.zero_ecd) % kDjiEcdCounts);
    const float rel_rad =
        (static_cast<float>(rel_ecd) * kTwoPi) / static_cast<float>(kDjiEcdCounts);
    const float rotor_total_rad =
        (static_cast<float>(rounds) * kTwoPi) +
        ((static_cast<float>(static_cast<int32_t>(ecd) - static_cast<int32_t>(cfg_.zero_ecd)) *
          kTwoPi) /
         static_cast<float>(kDjiEcdCounts));

    state_.total_rounds = rounds;
    state_.angle_rad =
        cfg_.reverse ? ((rel_ecd == 0u) ? 0.0f : (kTwoPi - rel_rad)) : rel_rad;
    state_.total_angle_rad = sign * rotor_total_rad * inv_gear;
}

void DjiMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<DjiMotor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 8u || frame->data == nullptr) {
        return;
    }
    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (self->ParseFrame(frame->data, now_ms) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

void DjiMotor::ResetRegistry() noexcept {
    DJI_LOCK();
    std::memset(s_registry, 0, sizeof(s_registry));
    s_registry_count = 0u;
    DJI_UNLOCK();
}

bsp_status_t DjiMotor::Init(const DjiMotorConfig &cfg) noexcept {
    if (cfg.bus >= BSP_CAN_BUS_MAX || cfg.zero_ecd >= kDjiEcdCounts) {
        return BSP_ERR_INVALID_ARG;
    }

    uint16_t rx_id = 0u;
    uint16_t tx_group_id = 0u;
    uint8_t tx_slot = 0u;
    if (!ResolveIds(cfg.type, cfg.motor_id, rx_id, tx_group_id, tx_slot)) {
        return BSP_ERR_INVALID_ARG;
    }

    DJI_LOCK();
    if (s_registry_count >= kDjiMotorMaxCount) {
        DJI_UNLOCK();
        return BSP_ERR_NO_MEM;
    }
    for (uint8_t i = 0u; i < s_registry_count; ++i) {
        const DjiMotor *other = s_registry[i];
        if (other->cfg_.bus == cfg.bus &&
            (other->rx_id_ == rx_id ||
             (other->tx_group_id_ == tx_group_id && other->tx_slot_ == tx_slot))) {
            DJI_UNLOCK();
            return BSP_ERR_INVALID_ARG;
        }
    }
    DJI_UNLOCK();

    cfg_ = cfg;
    if (!std::isfinite(cfg_.gear_ratio) || cfg_.gear_ratio <= 0.0f) {
        cfg_.gear_ratio = 1.0f;
    }
    rx_id_ = rx_id;
    tx_group_id_ = tx_group_id;
    tx_slot_ = tx_slot;
    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = DjiMotorState{};
    overtemp_c_ = cfg_.overtemp_c;
    kt_nm_per_a_ = (cfg_.custom_kt_nm_per_a > 0.0f)
                       ? cfg_.custom_kt_nm_per_a
                       : DefaultKtNmPerA(cfg_.type, cfg_.gear_ratio);
    cmd_raw_ = 0;
    enabled_ = false;
    zero_calibrated_ = (cfg_.zero_ecd != 0u);
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t can_cfg{};
    can_cfg.bus = cfg_.bus;
    can_cfg.tx_id = tx_group_id_;
    can_cfg.rx_id = rx_id_;
    can_cfg.rx_mask = 0x7FFu;
    can_cfg.rx_cb = CanRxThunk;
    can_cfg.ctx = this;

    can_dev_ = bsp_can_register(&can_cfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    DJI_LOCK();
    initialized_ = true;
    s_registry[s_registry_count++] = this;
    DJI_UNLOCK();
    return BSP_OK;
}

bool DjiMotor::ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept {
    if (data == nullptr) {
        return false;
    }

    const auto ecd = static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
    if (ecd >= kDjiEcdCounts) {
        return false;
    }

    const auto raw_rpm = static_cast<int16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    const auto raw_curr = static_cast<int16_t>((static_cast<uint16_t>(data[4]) << 8) | data[5]);
    const uint8_t temp_c = data[6];

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float inv_gear = 1.0f / ((cfg_.gear_ratio > 0.0f) ? cfg_.gear_ratio : 1.0f);

    int32_t rounds = state_.total_rounds;
    if (state_.valid) {
        const int32_t delta = static_cast<int32_t>(ecd) - static_cast<int32_t>(state_.raw_ecd);
        if (delta > kDjiEcdHalfCounts) {
            rounds--;
        } else if (delta < -kDjiEcdHalfCounts) {
            rounds++;
        }
    } else {
        rounds = InitialRounds(ecd, cfg_.zero_ecd, zero_calibrated_);
    }

    state_.raw_ecd = ecd;
    state_.raw_rpm = raw_rpm;
    state_.raw_current = raw_curr;
    UpdateAngles(ecd, rounds);
    state_.vel_rad_s = sign * static_cast<float>(raw_rpm) * kDjiRpmToRadS * inv_gear;
    state_.current_a = sign * RawToAmp(cfg_.type, raw_curr);
    state_.temp_c = temp_c;
    state_.rx_count++;
    state_.last_rx_ms = now_ms;
    state_.valid = true;
    return true;
}

DjiMotorState DjiMotor::GetState() const noexcept {
    DjiMotorState out{};
    DJI_LOCK();
    out = state_;
    DJI_UNLOCK();
    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
    return out;
}

bsp_status_t DjiMotor::SetZeroEcd(uint16_t zero_ecd) noexcept {
    if (!initialized_ || zero_ecd >= kDjiEcdCounts) {
        return BSP_ERR_INVALID_ARG;
    }

    DJI_LOCK();
    cfg_.zero_ecd = zero_ecd;
    zero_calibrated_ = true;
    if (state_.valid) {
        const int32_t rounds = InitialRounds(state_.raw_ecd, zero_ecd, true);
        UpdateAngles(state_.raw_ecd, rounds);
    }
    DJI_UNLOCK();
    return BSP_OK;
}

void DjiMotor::SetEnable(bool enable) noexcept {
    DJI_LOCK();
    enabled_ = enable;
    if (!enable) {
        cmd_raw_ = 0;
    }
    DJI_UNLOCK();
}

bsp_status_t DjiMotor::Enable() noexcept {
    SetEnable(true);
    return BSP_OK;
}

bsp_status_t DjiMotor::Disable() noexcept {
    SetEnable(false);
    return BSP_OK;
}

bsp_status_t DjiMotor::SetRaw(int16_t raw_cmd) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const float signed_cmd =
        cfg_.reverse ? -static_cast<float>(raw_cmd) : static_cast<float>(raw_cmd);
    const int16_t clamped = ClampRaw(cfg_.type, signed_cmd);

    DJI_LOCK();
    cmd_raw_ = enabled_ ? clamped : 0;
    DJI_UNLOCK();
    return BSP_OK;
}

bsp_status_t DjiMotor::SetCurrentA(float current_a) noexcept {
    if (!initialized_ || !std::isfinite(current_a)) {
        return BSP_ERR_INVALID_ARG;
    }

    float scale = 0.0f;
    switch (cfg_.type) {
    case DjiMotorType::M3508:
        scale = kM3508RawMax / kM3508AmpMax;
        break;
    case DjiMotorType::M2006:
        scale = kM2006RawMax / kM2006AmpMax;
        break;
    case DjiMotorType::Gm6020Curr:
        scale = kGm6020CurrMax / kGm6020AmpMax;
        break;
    case DjiMotorType::Gm6020Volt:
        return BSP_ERR_UNSUPPORTED;
    }

    const float signed_raw = (cfg_.reverse ? -current_a : current_a) * scale;
    const int16_t clamped = ClampRaw(cfg_.type, signed_raw);

    DJI_LOCK();
    cmd_raw_ = enabled_ ? clamped : 0;
    DJI_UNLOCK();
    return BSP_OK;
}

bsp_status_t DjiMotor::Control(const MotorCmd &cmd) noexcept {
    const DjiMotorState st = GetState();
    if (overtemp_c_ > 0.0f && static_cast<float>(st.temp_c) >= overtemp_c_) {
        (void)SetRaw(0);
        return BSP_ERR_BUSY;
    }

    if (cmd.mode == MotorCmd::Mode::RELAX) {
        return SetRaw(0);
    }
    if (cmd.mode == MotorCmd::Mode::CURRENT) {
        return SetCurrentA(cmd.current_a);
    }
    if (cmd.mode == MotorCmd::Mode::TORQUE) {
        if (kt_nm_per_a_ <= 1e-6f) {
            return BSP_ERR_UNSUPPORTED;
        }
        return SetCurrentA(cmd.torque_nm / kt_nm_per_a_);
    }
    return BSP_ERR_UNSUPPORTED;
}

MotorFeedback DjiMotor::GetFeedback() const noexcept {
    const DjiMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.angle_rad);
    fb.total_angle_rad = st.total_angle_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.current_a = st.current_a;
    fb.torque_nm = st.current_a * kt_nm_per_a_;
    fb.temp_c = static_cast<float>(st.temp_c);
    fb.valid = st.valid;
    fb.online = st.online;
    fb.overtemp = (overtemp_c_ > 0.0f) && (fb.temp_c >= overtemp_c_);
    return fb;
}

bool DjiMotor::IsOnline() const noexcept {
    return GetState().online;
}

bsp_status_t DjiMotor::SendGroup(bsp_can_bus_t bus, uint16_t tx_id,
                                 const int16_t cmd[4]) noexcept {
    if (bus >= BSP_CAN_BUS_MAX || cmd == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t frame[8]{};
    for (uint8_t i = 0u; i < 4u; ++i) {
        const auto raw = static_cast<uint16_t>(cmd[i]);
        frame[2u * i] = static_cast<uint8_t>(raw >> 8);
        frame[2u * i + 1u] = static_cast<uint8_t>(raw & 0xFFu);
    }
    return bsp_can_send_raw(bus, tx_id, frame, 8u);
}

bsp_status_t DjiMotor::FlushAll() noexcept {
    int16_t buf[BSP_CAN_BUS_MAX][kGroupsPerBus][4]{};
    bool active[BSP_CAN_BUS_MAX][kGroupsPerBus]{};

    DJI_LOCK();
    for (uint8_t i = 0u; i < s_registry_count; ++i) {
        const DjiMotor *dev = s_registry[i];
        const int g = GroupIndex(dev->tx_group_id_);
        if (g < 0 || dev->cfg_.bus >= BSP_CAN_BUS_MAX || dev->tx_slot_ >= 4u) {
            continue;
        }
        active[dev->cfg_.bus][g] = true;
        const bool online = !dev->daemon_.Valid() || dev->daemon_.IsOnline();
        buf[dev->cfg_.bus][g][dev->tx_slot_] = (dev->enabled_ && online) ? dev->cmd_raw_ : 0;
    }
    DJI_UNLOCK();

    bsp_status_t result = BSP_OK;
    for (uint8_t bus = 0u; bus < static_cast<uint8_t>(BSP_CAN_BUS_MAX); ++bus) {
        for (uint8_t g = 0u; g < kGroupsPerBus; ++g) {
            if (!active[bus][g]) {
                continue;
            }
            const bsp_status_t st =
                SendGroup(static_cast<bsp_can_bus_t>(bus), kGroupTxIds[g], buf[bus][g]);
            if (st != BSP_OK && result == BSP_OK) {
                result = st;
            }
        }
    }
    return result;
}

} // namespace jf
