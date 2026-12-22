/**
 * @file imu.hpp
 * @brief 统一零堆 C++17 IMU 抽象（借鉴 XRobot BMI088：安装矩阵、恒温闭环、DRDY 打点与 ParamKey 零偏持久化）。
 */

#pragma once

#include <array>
#include <cstdint>
#include "bmi088.h"
#include "bsp_status.h"
#include "dm_imu.h"
#include "hipnuc.h"
#include "imu_sample.h"
#include "lpms.h"
#include "param_kv.hpp"
#include "transform.hpp"
#include "wit_imu.h"
#include "xr_imu.h"

namespace jf {

class IImu {
public:
    virtual bool ReadSample(imu_sample_t &out) noexcept = 0;
    virtual bool IsOnline() const noexcept = 0;

protected:
    ~IImu() = default;
};

class Bmi088 final : public IImu {
public:
    struct BiasParam {
        float gyro_bias[3]{0.0f, 0.0f, 0.0f};
    };

    Bmi088() noexcept = default;

    bsp_status_t Init(const bmi088_cfg_t &cfg) noexcept { return bmi088_init(&dev_, &cfg); }

    void SetRotation(const Mat3f &rot) noexcept { bmi088_set_rotation(&dev_, rot.m.data()); }
    void SetGyroBias(const Vec3f &bias) noexcept {
        const auto a = bias.ToArray();
        bmi088_set_gyro_bias(&dev_, a.data());
    }

    /* 从 ParamKey 加载已持久化陀螺零偏（无数据时保持零偏不变）。 */
    bool LoadBiasFrom(ParamKey<BiasParam> &key) noexcept {
        if (!key.Load()) {
            return false;
        }
        bmi088_set_gyro_bias(&dev_, key.Value().gyro_bias);
        return true;
    }

    /* 静置标定陀螺零偏并可选直接落盘至 ParamKey。 */
    bsp_status_t CalibrateGyro(uint32_t sample_count, uint32_t interval_us, float max_motion_rad_s,
                               bmi088_calib_result_t *res_out = nullptr,
                               ParamKey<BiasParam> *save_key = nullptr) noexcept {
        bmi088_calib_result_t res{};
        const bsp_status_t st =
            bmi088_calibrate_gyro(&dev_, sample_count, interval_us, max_motion_rad_s, &res);
        if (st != BSP_OK) {
            return st;
        }
        if (res_out != nullptr) {
            *res_out = res;
        }
        if (save_key != nullptr) {
            BiasParam p{};
            for (std::size_t i = 0u; i < 3u; ++i) {
                p.gyro_bias[i] = res.gyro_bias_rad_s[i];
            }
            return save_key->Save(p);
        }
        return BSP_OK;
    }

    bool ConsumeDrdy(uint64_t *ts_us = nullptr, uint32_t *dt_us = nullptr) noexcept {
        return bmi088_consume_drdy(&dev_, ts_us, dt_us);
    }

    bsp_status_t Read(bmi088_state_t &out) noexcept { return bmi088_read(&dev_, &out); }

    bool ReadSample(imu_sample_t &out) noexcept override {
        bmi088_state_t st{};
        if (bmi088_read(&dev_, &st) != BSP_OK) {
            return false;
        }
        bmi088_to_imu_sample(&st, st.timestamp_us, &out);
        return out.valid;
    }

    bool IsOnline() const noexcept override { return dev_.initialized; }

    /* 内置恒温加热 PI 控制（按需初始化）。 */
    bool InitTempCtrl(float target_c, float kp, float ki, float max_duty,
                      const bsp_pwm_cfg_t *pwm_cfg = nullptr) noexcept {
        if (!bmi088_temp_ctrl_init(&temp_ctrl_, target_c, kp, ki, max_duty)) {
            return false;
        }
        if (pwm_cfg != nullptr && bmi088_temp_ctrl_bind_pwm(&temp_ctrl_, pwm_cfg) != BSP_OK) {
            return false;
        }
        return true;
    }

    float StepTempCtrl(float temp_c, float dt_s) noexcept {
        return bmi088_temp_ctrl_step(&temp_ctrl_, temp_c, dt_s);
    }

    bmi088_t &Raw() noexcept { return dev_; }

private:
    bmi088_t dev_{};
    bmi088_temp_ctrl_t temp_ctrl_{};
};

class XrImu final : public IImu {
public:
    bsp_status_t Init(const xr_imu_cfg_t &cfg) noexcept { return xr_imu_init(&dev_, &cfg); }

    bool ReadSample(imu_sample_t &out) noexcept override {
        xr_imu_state_t st{};
        xr_imu_get_state(&dev_, &st);
        out = {};
        for (std::size_t i = 0u; i < 3u; ++i) {
            out.gyro_rad_s[i] = st.gyro_rad_s[i];
            out.euler_rad[i] = st.euler_rad[i];
        }
        out.timestamp_us = static_cast<uint64_t>(st.last_rx_ms) * 1000u;
        out.has_attitude = st.euler_valid;
        out.valid = st.valid;
        return st.valid;
    }

    bool IsOnline() const noexcept override {
        xr_imu_state_t st{};
        xr_imu_get_state(&dev_, &st);
        return st.online;
    }

    xr_imu_t &Raw() noexcept { return dev_; }

private:
    xr_imu_t dev_{};
};

class DmImu final : public IImu {
public:
    bsp_status_t Init(const dm_imu_cfg_t &cfg) noexcept { return dm_imu_init(&dev_, &cfg); }

    bool ReadSample(imu_sample_t &out) noexcept override {
        dm_imu_state_t st{};
        dm_imu_get_state(&dev_, &st);
        out = {};
        for (std::size_t i = 0u; i < 3u; ++i) {
            out.gyro_rad_s[i] = st.gyro_rad_s[i];
            out.euler_rad[i] = st.euler_rad[i];
        }
        out.timestamp_us = static_cast<uint64_t>(st.last_rx_ms) * 1000u;
        out.has_attitude = st.euler_valid;
        out.valid = st.valid;
        return st.valid;
    }

    bool IsOnline() const noexcept override {
        dm_imu_state_t st{};
        dm_imu_get_state(&dev_, &st);
        return st.online;
    }

    dm_imu_t &Raw() noexcept { return dev_; }

private:
    dm_imu_t dev_{};
};

} // namespace jf
