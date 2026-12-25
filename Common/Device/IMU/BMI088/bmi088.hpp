/**
 * @file bmi088.hpp
 * @brief Bosch BMI088 板载六轴 SPI IMU 驱动（18B 突发读、安装旋转矩阵、DRDY 打点、零偏标定与恒温 PI 控制）。
 */

#pragma once

#include <cstdint>

#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_status.h"
#include "imu_sample.hpp"
#include "math_utils.hpp"
#include "param_store.hpp"
#include "transform.hpp"

namespace jf {

inline constexpr float kBmi088Gravity = 9.80665f;
inline constexpr uint8_t kBmi088AccBurstLen = 18u;

struct Bmi088Config {
    bsp_spi_bus_t spi_bus{BSP_SPI_1};
    bsp_gpio_pin_t acc_cs_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t gyro_cs_pin{BSP_GPIO_PIN_NONE};
    /* 可选陀螺仪 DRDY EXTI 引脚（BSP_GPIO_PIN_NONE 表示禁用，仅用轮询采样）。 */
    bsp_gpio_pin_t gyro_int_pin{BSP_GPIO_PIN_NONE};
    /* 可选安装旋转矩阵（行主序 3x3，sensor -> body）；全零时默认单位矩阵。 */
    float rot_mat[9]{};
    /* 可选陀螺仪零偏 [rad/s]（sensor 坐标系下扣减）。 */
    float gyro_bias_rad_s[3]{0.0f, 0.0f, 0.0f};
};

struct Bmi088State {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f}; /* {ax, ay, az} [m/s^2]，已应用安装旋转矩阵 */
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f}; /* {gx, gy, gz} [rad/s]，已扣零偏并应用安装旋转矩阵 */
    float temp_c{0.0f};                    /* 芯片温度 [℃] */
    uint64_t timestamp_us{0u};             /* 采样微秒时间戳（优先取 DRDY EXTI 中断打点） */
    bool valid{false};
};

struct Bmi088CalibResult {
    float gyro_bias_rad_s[3]{0.0f, 0.0f, 0.0f};
    float max_residual_rad_s{0.0f};
    uint32_t sample_count{0u};
};

/* 恒温加热 PI 闭环控制器（通常目标 40.0 ℃，可选绑定加热电阻 PWM 通道自动下发占空比）。 */
class Bmi088TempCtrl {
public:
    Bmi088TempCtrl() noexcept = default;

    bool Init(float target_temp_c, float kp, float ki, float max_duty) noexcept;
    bsp_status_t BindPwm(const bsp_pwm_cfg_t &pwm_cfg) noexcept;
    float Step(float temp_c, float dt_s) noexcept;
    void Reset() noexcept { integral_ = 0.0f; }

    bool Initialized() const noexcept { return initialized_; }

private:
    float target_temp_c_{40.0f};
    float kp_{0.15f};
    float ki_{0.02f};
    float max_duty_{0.0f};
    float integral_{0.0f};
    bsp_pwm_dev_t *heater_pwm_{nullptr};
    bool initialized_{false};
};

class Bmi088 final : public IImu {
public:
    struct BiasParam {
        float gyro_bias[3]{0.0f, 0.0f, 0.0f};
    };

    Bmi088() noexcept = default;

    /* 初始化并自检 BMI088（加计 ±6g / 800Hz，陀螺仪 ±2000dps / 1000Hz，可选使能 INT3 DRDY 下降沿中断）。 */
    bsp_status_t Init(const Bmi088Config &cfg) noexcept;

    /* 单次读取六轴加速度、角速度与芯片温度（加计 0x12..0x23 合并 18B 突发读）。 */
    bsp_status_t Read(Bmi088State &out) noexcept;

    /* 纯解码接口：按原始 18B 加计突发块（0x12..0x23）与 6B 陀螺块解码并应用零偏和安装旋转，便于主机单测。 */
    void DecodeBurst(const uint8_t acc_burst[18], const uint8_t gyro_raw[6], uint64_t timestamp_us,
                     Bmi088State &out) const noexcept;

    /* 运行期设置安装旋转矩阵（3x3 行主序）与陀螺仪零偏 [rad/s]。 */
    void SetRotation(const float rot_mat[9]) noexcept;
    void SetRotation(const Mat3f &rot) noexcept;
    void SetGyroBias(const float bias_rad_s[3]) noexcept;
    void SetGyroBias(const Vec3f &bias) noexcept;

    /* 从 ParamKey 加载已持久化陀螺零偏（无数据时保持零偏不变）。 */
    bool LoadBiasFrom(ParamKey<BiasParam> &key) noexcept;

    /* 查询并清除 EXTI DRDY 就绪标志；若就绪则通过 out_ts_us / out_dt_us 返回中断打点与间隔。 */
    bool ConsumeDrdy(uint64_t *out_ts_us = nullptr, uint32_t *out_dt_us = nullptr) noexcept;

    /* 静置陀螺仪零偏标定（阻塞采样 sample_count 次，校验静止峰峰值后写入设备零偏，可选落盘至 ParamKey）。 */
    bsp_status_t CalibrateGyro(uint32_t sample_count, uint32_t interval_us, float max_motion_rad_s,
                               Bmi088CalibResult *res_out = nullptr,
                               ParamKey<BiasParam> *save_key = nullptr) noexcept;

    static void ToImuSample(const Bmi088State &st, uint64_t timestamp_us,
                            ImuSample &out) noexcept;

    /* 内置恒温加热 PI 控制（按需初始化）。 */
    bool InitTempCtrl(float target_c, float kp, float ki, float max_duty,
                      const bsp_pwm_cfg_t *pwm_cfg = nullptr) noexcept;
    float StepTempCtrl(float temp_c, float dt_s) noexcept;
    Bmi088TempCtrl &TempCtrl() noexcept { return temp_ctrl_; }
    const Bmi088TempCtrl &TempCtrl() const noexcept { return temp_ctrl_; }

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override { return initialized_; }

    uint32_t DrdyCount() const noexcept { return drdy_count_; }

private:
    static void DrdyExtiCb(bsp_gpio_pin_t pin, void *ctx) noexcept;
    void OnDrdyExti() noexcept;

    bsp_spi_dev_t *acc_spi_{nullptr};
    bsp_spi_dev_t *gyro_spi_{nullptr};
    bsp_gpio_pin_t gyro_int_pin_{BSP_GPIO_PIN_NONE};
    float acc_scale_{(6.0f * kBmi088Gravity) / 32768.0f};
    float gyro_scale_{(2000.0f * kDegToRad) / 32768.0f};
    float rot_mat_[9]{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    float gyro_bias_rad_s_[3]{0.0f, 0.0f, 0.0f};
    volatile uint64_t drdy_timestamp_us_{0u};
    volatile uint32_t drdy_dt_us_{0u};
    volatile uint32_t drdy_count_{0u};
    volatile uint8_t drdy_flag_{0u};
    bool initialized_{false};
    Bmi088TempCtrl temp_ctrl_{};
};

} // namespace jf
