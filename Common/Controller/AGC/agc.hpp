/**
 * @file agc.hpp
 * @brief 自动增益稳幅（AGC）闭环控制器：由采样峰峰值闭环步进调节增益或 DAC 输出。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf {

struct AgcConfig {
    float target_vpp{0.0f}; /* 目标峰峰值（V 或 LSB） */
    float deadband{0.0f};   /* 允许误差死区半宽 */
    float step_gain{0.0f};  /* 步进比例系数（须 > 0） */
    float min_out{0.0f};    /* 控制量下限 */
    float max_out{0.0f};    /* 控制量上限 */
    bool invert_dir{false}; /* true 表示提高输出会降低信号幅值（衰减型 VGA） */
};

class Agc {
public:
    Agc() noexcept = default;
    Agc(const AgcConfig &cfg, float init_out) noexcept { (void)Init(cfg, init_out); }

    bool Init(const AgcConfig &cfg, float init_out) noexcept;
    float Step(float measured_vpp) noexcept;

    /* 由 uint16_t 采样缓冲区计算峰峰值（scale_per_lsb 为每 LSB 对应物理量）。 */
    static float CalcVppU16(const uint16_t *samples, std::size_t count,
                            float scale_per_lsb) noexcept;

    const AgcConfig &Config() const noexcept { return cfg_; }
    float Output() const noexcept { return out_; }
    float LastVpp() const noexcept { return last_vpp_; }
    bool Locked() const noexcept { return locked_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    AgcConfig cfg_{};
    float out_{0.0f};
    float last_vpp_{0.0f};
    bool locked_{false};
    bool initialized_{false};
};

} // namespace jf
