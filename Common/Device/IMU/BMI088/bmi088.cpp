/**
 * @file bmi088.cpp
 * @brief BMI088 SPI 寄存器配置、18B 突发读、安装旋转矩阵、零偏标定、EXTI DRDY 打点与恒温 PI 实现。
 */

#include "bmi088.hpp"

#include <cmath>
#include <cstddef>
#include <cstring>

#include "bsp_dwt.h"

namespace jf {

namespace {

inline constexpr uint8_t kAccChipIdReg = 0x00u;
inline constexpr uint8_t kAccChipIdVal = 0x1Eu;
inline constexpr uint8_t kAccXLsbReg = 0x12u;
inline constexpr uint8_t kAccConfReg = 0x40u;
inline constexpr uint8_t kAccRangeReg = 0x41u;
inline constexpr uint8_t kAccPwrConfReg = 0x7Cu;
inline constexpr uint8_t kAccPwrCtrlReg = 0x7Du;
inline constexpr uint8_t kAccSoftresetReg = 0x7Eu;

inline constexpr uint8_t kGyroChipIdReg = 0x00u;
inline constexpr uint8_t kGyroChipIdVal = 0x0Fu;
inline constexpr uint8_t kGyroXLsbReg = 0x02u;
inline constexpr uint8_t kGyroRangeReg = 0x0Fu;
inline constexpr uint8_t kGyroBandwidthReg = 0x10u;
inline constexpr uint8_t kGyroLpm1Reg = 0x11u;
inline constexpr uint8_t kGyroSoftresetReg = 0x14u;
inline constexpr uint8_t kGyroIntCtrlReg = 0x15u;
inline constexpr uint8_t kGyroInt3IoConf = 0x16u;
inline constexpr uint8_t kGyroInt3IoMap = 0x18u;

void SetIdentityRot(float m[9]) noexcept {
    std::memset(m, 0, sizeof(float) * 9u);
    m[0] = 1.0f;
    m[4] = 1.0f;
    m[8] = 1.0f;
}

bool MatIsZero(const float m[9]) noexcept {
    for (uint8_t i = 0u; i < 9u; ++i) {
        if (m[i] != 0.0f) {
            return false;
        }
    }
    return true;
}

void ApplyRot(const float m[9], const float in[3], float out[3]) noexcept {
    out[0] = m[0] * in[0] + m[1] * in[1] + m[2] * in[2];
    out[1] = m[3] * in[0] + m[4] * in[1] + m[5] * in[2];
    out[2] = m[6] * in[0] + m[7] * in[1] + m[8] * in[2];
}

bsp_status_t WriteReg(bsp_spi_dev_t *spi, uint8_t reg, uint8_t val) noexcept {
    const uint8_t tx[2] = {static_cast<uint8_t>(reg & 0x7Fu), val};
    return bsp_spi_transmit(spi, tx, 2u);
}

bsp_status_t AccReadRegs(bsp_spi_dev_t *spi, uint8_t reg, uint8_t *buf, uint8_t len) noexcept {
    /* BMI088 加计 SPI 读协议在地址字节后存在 1 字节 dummy。 */
    if (len == 0u || len > 20u) {
        return BSP_ERR_INVALID_ARG;
    }
    uint8_t tx[22]{};
    uint8_t rx[22]{};
    tx[0] = static_cast<uint8_t>(reg | 0x80u);
    const bsp_status_t st =
        bsp_spi_transceive(spi, tx, rx, static_cast<uint16_t>(len + 2u));
    if (st != BSP_OK) {
        return st;
    }
    std::memcpy(buf, rx + 2u, len);
    return BSP_OK;
}

bsp_status_t GyroReadRegs(bsp_spi_dev_t *spi, uint8_t reg, uint8_t *buf, uint8_t len) noexcept {
    if (len == 0u || len > 8u) {
        return BSP_ERR_INVALID_ARG;
    }
    uint8_t tx[9]{};
    uint8_t rx[9]{};
    tx[0] = static_cast<uint8_t>(reg | 0x80u);
    const bsp_status_t st =
        bsp_spi_transceive(spi, tx, rx, static_cast<uint16_t>(len + 1u));
    if (st != BSP_OK) {
        return st;
    }
    std::memcpy(buf, rx + 1u, len);
    return BSP_OK;
}

} // namespace

bool Bmi088TempCtrl::Init(float target_temp_c, float kp, float ki, float max_duty) noexcept {
    if (max_duty <= 0.0f || max_duty > 1.0f) {
        return false;
    }
    target_temp_c_ = (target_temp_c > 0.0f) ? target_temp_c : 40.0f;
    kp_ = (kp >= 0.0f) ? kp : 0.15f;
    ki_ = (ki >= 0.0f) ? ki : 0.02f;
    max_duty_ = max_duty;
    integral_ = 0.0f;
    heater_pwm_ = nullptr;
    initialized_ = true;
    return true;
}

bsp_status_t Bmi088TempCtrl::BindPwm(const bsp_pwm_cfg_t &pwm_cfg) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    heater_pwm_ = bsp_pwm_open(&pwm_cfg);
    if (heater_pwm_ == nullptr) {
        return BSP_ERR_IO;
    }
    return bsp_pwm_set_duty(heater_pwm_, 0.0f);
}

float Bmi088TempCtrl::Step(float temp_c, float dt_s) noexcept {
    if (!initialized_ || dt_s <= 0.0f) {
        return 0.0f;
    }

    const float err = target_temp_c_ - temp_c;
    const float p = kp_ * err;
    const float unsat = p + integral_;
    if (!((unsat >= max_duty_ && err > 0.0f) || (unsat <= 0.0f && err < 0.0f))) {
        integral_ += ki_ * err * dt_s;
        if (integral_ < 0.0f) {
            integral_ = 0.0f;
        }
        if (integral_ > max_duty_) {
            integral_ = max_duty_;
        }
    }

    float out = p + integral_;
    if (out < 0.0f) {
        out = 0.0f;
    }
    if (out > max_duty_) {
        out = max_duty_;
    }

    if (heater_pwm_ != nullptr) {
        (void)bsp_pwm_set_duty(heater_pwm_, out);
    }
    return out;
}

void Bmi088::DrdyExtiCb(bsp_gpio_pin_t pin, void *ctx) noexcept {
    (void)pin;
    if (ctx == nullptr) {
        return;
    }
    static_cast<Bmi088 *>(ctx)->OnDrdyExti();
}

/* EXTI 中断上下文执行，禁止阻塞与延时。 */
void Bmi088::OnDrdyExti() noexcept {
    const uint64_t now_us = bsp_dwt_now_us();
    const uint64_t prev_us = drdy_timestamp_us_;
    if (prev_us != 0u && now_us >= prev_us) {
        drdy_dt_us_ = static_cast<uint32_t>(now_us - prev_us);
    }
    drdy_timestamp_us_ = now_us;
    drdy_count_++;
    __atomic_store_n(&drdy_flag_, static_cast<uint8_t>(1u), __ATOMIC_RELEASE);
}

void Bmi088::SetRotation(const float rot_mat[9]) noexcept {
    if (rot_mat == nullptr || MatIsZero(rot_mat)) {
        SetIdentityRot(rot_mat_);
        return;
    }
    std::memcpy(rot_mat_, rot_mat, sizeof(rot_mat_));
}

void Bmi088::SetRotation(const Mat3f &rot) noexcept {
    SetRotation(rot.m.data());
}

void Bmi088::SetGyroBias(const float bias_rad_s[3]) noexcept {
    if (bias_rad_s == nullptr) {
        std::memset(gyro_bias_rad_s_, 0, sizeof(gyro_bias_rad_s_));
        return;
    }
    std::memcpy(gyro_bias_rad_s_, bias_rad_s, sizeof(gyro_bias_rad_s_));
}

void Bmi088::SetGyroBias(const Vec3f &bias) noexcept {
    const auto a = bias.ToArray();
    SetGyroBias(a.data());
}

bool Bmi088::LoadBiasFrom(ParamKey<BiasParam> &key) noexcept {
    if (!key.Load()) {
        return false;
    }
    SetGyroBias(key.Value().gyro_bias);
    return true;
}

bool Bmi088::ConsumeDrdy(uint64_t *out_ts_us, uint32_t *out_dt_us) noexcept {
    if (__atomic_exchange_n(&drdy_flag_, static_cast<uint8_t>(0u), __ATOMIC_ACQ_REL) == 0u) {
        return false;
    }
    if (out_ts_us != nullptr) {
        *out_ts_us = drdy_timestamp_us_;
    }
    if (out_dt_us != nullptr) {
        *out_dt_us = drdy_dt_us_;
    }
    return true;
}

bsp_status_t Bmi088::Init(const Bmi088Config &cfg) noexcept {
    acc_spi_ = nullptr;
    gyro_spi_ = nullptr;
    gyro_int_pin_ = cfg.gyro_int_pin;
    drdy_timestamp_us_ = 0u;
    drdy_dt_us_ = 0u;
    drdy_count_ = 0u;
    drdy_flag_ = 0u;
    initialized_ = false;
    SetRotation(cfg.rot_mat);
    SetGyroBias(cfg.gyro_bias_rad_s);

    bsp_spi_cfg_t acc_cfg{};
    acc_cfg.bus = cfg.spi_bus;
    acc_cfg.cs_pin = cfg.acc_cs_pin;
    acc_cfg.cs_active_low = true;
    acc_cfg.mode = BSP_SPI_MODE_BLOCKING;
    acc_cfg.timeout_ms = 10u;

    bsp_spi_cfg_t gyro_cfg{};
    gyro_cfg.bus = cfg.spi_bus;
    gyro_cfg.cs_pin = cfg.gyro_cs_pin;
    gyro_cfg.cs_active_low = true;
    gyro_cfg.mode = BSP_SPI_MODE_BLOCKING;
    gyro_cfg.timeout_ms = 10u;

    acc_spi_ = bsp_spi_open(&acc_cfg);
    gyro_spi_ = bsp_spi_open(&gyro_cfg);
    if (acc_spi_ == nullptr || gyro_spi_ == nullptr) {
        return BSP_ERR_IO;
    }

    /* 软复位加计与陀螺仪并等待上电稳定。 */
    (void)WriteReg(acc_spi_, kAccSoftresetReg, 0xB6u);
    (void)WriteReg(gyro_spi_, kGyroSoftresetReg, 0xB6u);
    bsp_dwt_delay_us(50000u);

    /* 加计首次读芯片 ID 以切入 SPI 模式，再校验 ID。 */
    uint8_t id = 0u;
    (void)AccReadRegs(acc_spi_, kAccChipIdReg, &id, 1u);
    bsp_dwt_delay_us(1000u);
    if (AccReadRegs(acc_spi_, kAccChipIdReg, &id, 1u) != BSP_OK || id != kAccChipIdVal) {
        return BSP_ERR_IO;
    }

    if (GyroReadRegs(gyro_spi_, kGyroChipIdReg, &id, 1u) != BSP_OK || id != kGyroChipIdVal) {
        return BSP_ERR_IO;
    }

    /* 配置加计：正常模式、±6g (0x01)、800Hz ODR (0xAB)。 */
    if (WriteReg(acc_spi_, kAccPwrConfReg, 0x00u) != BSP_OK ||
        WriteReg(acc_spi_, kAccPwrCtrlReg, 0x04u) != BSP_OK ||
        WriteReg(acc_spi_, kAccRangeReg, 0x01u) != BSP_OK ||
        WriteReg(acc_spi_, kAccConfReg, 0xABu) != BSP_OK) {
        return BSP_ERR_IO;
    }

    /* 配置陀螺仪：正常模式、±2000dps (0x00)、1000Hz ODR / 116Hz BW (0x02)。 */
    if (WriteReg(gyro_spi_, kGyroLpm1Reg, 0x00u) != BSP_OK ||
        WriteReg(gyro_spi_, kGyroRangeReg, 0x00u) != BSP_OK ||
        WriteReg(gyro_spi_, kGyroBandwidthReg, 0x02u) != BSP_OK) {
        return BSP_ERR_IO;
    }

    /* 可选开启陀螺仪 INT3 数据就绪中断（推挽低有效，映射到 INT3），在 EXTI 中打精确微秒时间戳。 */
    if (cfg.gyro_int_pin != BSP_GPIO_PIN_NONE) {
        if (WriteReg(gyro_spi_, kGyroIntCtrlReg, 0x80u) != BSP_OK ||
            WriteReg(gyro_spi_, kGyroInt3IoConf, 0x00u) != BSP_OK ||
            WriteReg(gyro_spi_, kGyroInt3IoMap, 0x01u) != BSP_OK) {
            return BSP_ERR_IO;
        }
        (void)bsp_gpio_register_exti(cfg.gyro_int_pin, DrdyExtiCb, this);
    }

    acc_scale_ = (6.0f * kBmi088Gravity) / 32768.0f;
    gyro_scale_ = (2000.0f * kDegToRad) / 32768.0f;
    initialized_ = true;
    return BSP_OK;
}

void Bmi088::DecodeBurst(const uint8_t acc_burst[18], const uint8_t gyro_raw[6],
                         uint64_t timestamp_us, Bmi088State &out) const noexcept {
    if (acc_burst == nullptr || gyro_raw == nullptr) {
        return;
    }

    float acc_s[3];
    float gyro_s[3];
    for (uint8_t i = 0u; i < 3u; ++i) {
        const auto a = static_cast<int16_t>(
            static_cast<uint16_t>(acc_burst[2u * i]) |
            (static_cast<uint16_t>(acc_burst[2u * i + 1u]) << 8));
        const auto g = static_cast<int16_t>(
            static_cast<uint16_t>(gyro_raw[2u * i]) |
            (static_cast<uint16_t>(gyro_raw[2u * i + 1u]) << 8));
        acc_s[i] = static_cast<float>(a) * acc_scale_;
        gyro_s[i] = static_cast<float>(g) * gyro_scale_ - gyro_bias_rad_s_[i];
    }

    ApplyRot(rot_mat_, acc_s, out.accel_m_s2);
    ApplyRot(rot_mat_, gyro_s, out.gyro_rad_s);

    /* 温度寄存器 0x22(MSB)/0x23(LSB) 位于 0x12 起始突发块的第 16~17 字节。 */
    auto temp_u11 = static_cast<int16_t>((static_cast<uint16_t>(acc_burst[16]) << 3) |
                                         (static_cast<uint16_t>(acc_burst[17]) >> 5));
    if (temp_u11 > 1023) {
        temp_u11 = static_cast<int16_t>(temp_u11 - 2048);
    }
    out.temp_c = static_cast<float>(temp_u11) * 0.125f + 23.0f;
    out.timestamp_us = timestamp_us;
    out.valid = true;
}

bsp_status_t Bmi088::Read(Bmi088State &out) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t acc_burst[kBmi088AccBurstLen];
    uint8_t gyro_raw[6];

    /* 合并读取加计 0x12..0x23（含温度寄存器）与陀螺 0x02..0x07，减少一次片选与 SPI 往返。 */
    if (AccReadRegs(acc_spi_, kAccXLsbReg, acc_burst, kBmi088AccBurstLen) != BSP_OK ||
        GyroReadRegs(gyro_spi_, kGyroXLsbReg, gyro_raw, 6u) != BSP_OK) {
        return BSP_ERR_IO;
    }

    const uint64_t ts_us =
        (gyro_int_pin_ != BSP_GPIO_PIN_NONE && drdy_timestamp_us_ != 0u)
            ? drdy_timestamp_us_
            : bsp_dwt_now_us();
    DecodeBurst(acc_burst, gyro_raw, ts_us, out);
    return BSP_OK;
}

bsp_status_t Bmi088::CalibrateGyro(uint32_t sample_count, uint32_t interval_us,
                                   float max_motion_rad_s, Bmi088CalibResult *res_out,
                                   ParamKey<BiasParam> *save_key) noexcept {
    if (!initialized_ || sample_count == 0u) {
        return BSP_ERR_INVALID_ARG;
    }

    const float motion_th = (max_motion_rad_s > 0.0f) ? max_motion_rad_s : 0.15f;
    double sum[3] = {0.0, 0.0, 0.0};
    float min_v[3] = {1e9f, 1e9f, 1e9f};
    float max_v[3] = {-1e9f, -1e9f, -1e9f};

    for (uint32_t k = 0u; k < sample_count; ++k) {
        uint8_t gyro_raw[6];
        if (GyroReadRegs(gyro_spi_, kGyroXLsbReg, gyro_raw, 6u) != BSP_OK) {
            return BSP_ERR_IO;
        }

        for (uint8_t i = 0u; i < 3u; ++i) {
            const auto g = static_cast<int16_t>(
                static_cast<uint16_t>(gyro_raw[2u * i]) |
                (static_cast<uint16_t>(gyro_raw[2u * i + 1u]) << 8));
            const float v = static_cast<float>(g) * gyro_scale_;
            sum[i] += static_cast<double>(v);
            if (v < min_v[i]) {
                min_v[i] = v;
            }
            if (v > max_v[i]) {
                max_v[i] = v;
            }
        }
        if (interval_us > 0u) {
            bsp_dwt_delay_us(interval_us);
        }
    }

    float max_span = 0.0f;
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float span = std::fabs(max_v[i] - min_v[i]);
        if (span > max_span) {
            max_span = span;
        }
    }
    if (max_span > motion_th) {
        return BSP_ERR_IO;
    }

    for (uint8_t i = 0u; i < 3u; ++i) {
        gyro_bias_rad_s_[i] = static_cast<float>(sum[i] / static_cast<double>(sample_count));
    }

    if (res_out != nullptr) {
        std::memcpy(res_out->gyro_bias_rad_s, gyro_bias_rad_s_, sizeof(res_out->gyro_bias_rad_s));
        res_out->max_residual_rad_s = max_span;
        res_out->sample_count = sample_count;
    }
    if (save_key != nullptr) {
        BiasParam p{};
        std::memcpy(p.gyro_bias, gyro_bias_rad_s_, sizeof(p.gyro_bias));
        return save_key->Save(p);
    }
    return BSP_OK;
}

void Bmi088::ToImuSample(const Bmi088State &st, uint64_t timestamp_us, ImuSample &out) noexcept {
    out = {};
    std::memcpy(out.accel_m_s2, st.accel_m_s2, sizeof(out.accel_m_s2));
    std::memcpy(out.gyro_rad_s, st.gyro_rad_s, sizeof(out.gyro_rad_s));
    out.temp_c = st.temp_c;
    out.timestamp_us = (timestamp_us != 0u) ? timestamp_us : st.timestamp_us;
    out.has_attitude = false;
    out.valid = st.valid;
}

bool Bmi088::InitTempCtrl(float target_c, float kp, float ki, float max_duty,
                          const bsp_pwm_cfg_t *pwm_cfg) noexcept {
    if (!temp_ctrl_.Init(target_c, kp, ki, max_duty)) {
        return false;
    }
    if (pwm_cfg != nullptr && temp_ctrl_.BindPwm(*pwm_cfg) != BSP_OK) {
        return false;
    }
    return true;
}

float Bmi088::StepTempCtrl(float temp_c, float dt_s) noexcept {
    return temp_ctrl_.Step(temp_c, dt_s);
}

bool Bmi088::ReadSample(ImuSample &out) noexcept {
    Bmi088State st{};
    if (Read(st) != BSP_OK) {
        return false;
    }
    ToImuSample(st, st.timestamp_us, out);
    return out.valid;
}

} // namespace jf
