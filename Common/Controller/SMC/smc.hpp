/**
 * @file smc.hpp
 * @brief 二阶系统滑模控制器（ddx = gx * u，带饱和边界层、死区与数值安全保护）。
 */

#pragma once

namespace jf {

struct SmcConfig {
    float c{0.0f};         /* 滑模面斜率 C（须 > 0） */
    float k{0.0f};         /* 趋近律切换增益 K（>= 0） */
    float epsilon{0.0f};   /* 指数趋近增益（>= 0） */
    float phi{1.0f};       /* 边界层厚度（> 0，传入 0 时自动归一为 1.0） */
    float error_eps{0.0f}; /* 误差死区（>= 0） */
    float u_max{0.0f};     /* 控制输出限幅（>= 0） */
    float gx{0.0f};        /* 控制输入增益（|gx| >= 1e-6） */
};

class Smc {
public:
    Smc() noexcept = default;
    explicit Smc(const SmcConfig &cfg) noexcept { (void)Init(cfg); }

    static bool ConfigValid(const SmcConfig &cfg) noexcept;

    bool Init(const SmcConfig &cfg) noexcept;
    void Reset(float ref = 0.0f, float dref = 0.0f) noexcept;
    float Update(float x, float dx, float ref, float dt_s) noexcept;

    const SmcConfig &Config() const noexcept { return cfg_; }
    float Error() const noexcept { return error_; }
    float LastError() const noexcept { return error_last_; }
    float RefRate() const noexcept { return dref_; }
    float RefAccel() const noexcept { return ddref_; }
    float Surface() const noexcept { return s_; }
    float Output() const noexcept { return u_; }
    bool Valid() const noexcept { return valid_; }

private:
    float Fail() noexcept;

    SmcConfig cfg_{};
    float error_{0.0f};
    float error_last_{0.0f};
    float dref_{0.0f};
    float ddref_{0.0f};
    float ref_last_{0.0f};
    float s_{0.0f};
    float u_{0.0f};
    bool ref_ready_{false};
    bool valid_{false};
};

} // namespace jf
