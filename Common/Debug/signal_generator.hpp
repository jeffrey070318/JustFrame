/**
 * @file signal_generator.hpp
 * @brief 控制系统台架测试激励发生器（正弦、阶跃、方波、斜坡、锯齿、脉冲波）。
 */

#pragma once

#include <cstdint>

namespace jf {

enum class SigGenWave : uint8_t {
    Step = 0u,
    Sine,
    Square,
    Ramp,
    Sawtooth,
    Pulse
};

struct SigGenConfig {
    SigGenWave wave{SigGenWave::Step};
    float amplitude{0.0f};    /* 幅值 */
    float offset{0.0f};       /* 直流偏置 */
    float freq_hz{0.0f};      /* 周期波频率 [Hz]（阶跃/斜坡可为 0） */
    float duty_ratio{0.5f};   /* 方波/脉冲占空比 (0, 1)，越界时默认 0.5 */
    float phase_rad{0.0f};    /* 初相位 [rad] */
    float ramp_rate{0.0f};    /* 斜坡模式变化速率 [unit/s] */
    float start_time_s{0.0f}; /* 阶跃/斜坡起跳延时 [s] */
};

class SignalGenerator {
public:
    SignalGenerator() noexcept = default;

    bool Init(const SigGenConfig &cfg) noexcept;
    void Reset() noexcept;

    /* 推进时间步 dt_s [s] 并返回当前激励值。 */
    float Step(float dt_s) noexcept;

    /* 直接计算给定时刻 t_s [s] 的波形值（无状态）。 */
    static float Eval(const SigGenConfig &cfg, float t_s) noexcept;

    float Elapsed() const noexcept { return elapsed_s_; }
    const SigGenConfig &Config() const noexcept { return cfg_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    SigGenConfig cfg_{};
    float elapsed_s_{0.0f};
    bool initialized_{false};
};

} // namespace jf
