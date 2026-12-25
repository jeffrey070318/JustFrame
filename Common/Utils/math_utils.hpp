/**
 * @file math_utils.hpp
 * @brief 零硬件依赖的通用数学工具、角度环绕、一阶低通滤波与斜坡限速器。
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace jf {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kHalfPi = 1.57079632679489661923f;
inline constexpr float kDegToRad = 0.01745329251994329577f;
inline constexpr float kRadToDeg = 57.2957795130823208768f;

inline float Clamp(float x, float lo, float hi) noexcept {
    if (!std::isfinite(x)) {
        return 0.0f;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

inline float AbsClamp(float x, float max_abs) noexcept {
    return Clamp(x, -max_abs, max_abs);
}

inline float Deadband(float x, float half_width) noexcept {
    if (!std::isfinite(x) || std::fabs(x) < half_width) {
        return 0.0f;
    }
    return x;
}

inline constexpr float Sign(float x) noexcept {
    if (x > 0.0f) {
        return 1.0f;
    }
    if (x < 0.0f) {
        return -1.0f;
    }
    return 0.0f;
}

inline constexpr float Lerp(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

/* 将任意弧度角归一化至 [-pi, pi)。 */
inline float WrapRad(float rad) noexcept {
    if (!std::isfinite(rad)) {
        return 0.0f;
    }
    float r = std::fmod(rad + kPi, kTwoPi);
    if (r < 0.0f) {
        r += kTwoPi;
    }
    return r - kPi;
}

/* 将任意弧度角归一化至 [0, 2*pi)。 */
inline float Wrap2Pi(float rad) noexcept {
    if (!std::isfinite(rad)) {
        return 0.0f;
    }
    float r = std::fmod(rad, kTwoPi);
    if (r < 0.0f) {
        r += kTwoPi;
    }
    return r;
}

/* 计算 target - current 的最短有向角差（rad），范围 [-pi, pi)。 */
inline float AngleDiffRad(float target_rad, float current_rad) noexcept {
    return WrapRad(target_rad - current_rad);
}

/* 二维向量逆时针旋转（angle_rad 单位 rad；云台相对底盘逆时针偏角 theta 时，v_c = Rz(theta) * v_g）。 */
inline bool Rotate2D(float x, float y, float angle_rad, float &x_out, float &y_out) noexcept {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(angle_rad)) {
        return false;
    }
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    x_out = x * c - y * s;
    y_out = x * s + y * c;
    return true;
}

/* 三次 Hermite 平滑插值，输入 t 自动限幅至 [0, 1]，输出 [0, 1]。 */
inline float Smoothstep(float t) noexcept {
    const float u = Clamp(t, 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

/* 一阶低通滤波器（RC 时间常数 tau_s，单位 s）。 */
class LowPassFilter {
public:
    LowPassFilter() noexcept = default;
    explicit LowPassFilter(float tau_s, float init_val = 0.0f) noexcept {
        InitTau(tau_s, init_val);
    }

    void InitTau(float tau_s, float init_val = 0.0f) noexcept {
        tau_s_ = (std::isfinite(tau_s) && tau_s > 0.0f) ? tau_s : 0.0f;
        out_ = std::isfinite(init_val) ? init_val : 0.0f;
        initialized_ = true;
    }

    void InitCutoff(float cutoff_hz, float init_val = 0.0f) noexcept {
        const float tau = (std::isfinite(cutoff_hz) && cutoff_hz > 0.0f)
                              ? (1.0f / (kTwoPi * cutoff_hz))
                              : 0.0f;
        InitTau(tau, init_val);
    }

    float Update(float input, float dt_s) noexcept {
        if (!std::isfinite(input)) {
            return out_;
        }
        if (!initialized_ || tau_s_ <= 0.0f || !std::isfinite(dt_s) || dt_s <= 0.0f) {
            out_ = input;
            initialized_ = true;
            return out_;
        }
        const float alpha = dt_s / (tau_s_ + dt_s);
        out_ += alpha * (input - out_);
        return out_;
    }

    void Reset(float val = 0.0f) noexcept {
        out_ = std::isfinite(val) ? val : 0.0f;
        initialized_ = true;
    }

    float Value() const noexcept { return out_; }
    float Tau() const noexcept { return tau_s_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float tau_s_{0.0f};
    float out_{0.0f};
    bool initialized_{false};
};

/* 对称斜坡限速器（限制输出每秒最大变化速率 max_rate_per_s）。 */
class RampLimiter {
public:
    RampLimiter() noexcept = default;
    explicit RampLimiter(float max_rate_per_s, float init_val = 0.0f) noexcept {
        Init(max_rate_per_s, init_val);
    }

    void Init(float max_rate_per_s, float init_val = 0.0f) noexcept {
        max_rate_per_s_ =
            (std::isfinite(max_rate_per_s) && max_rate_per_s > 0.0f) ? max_rate_per_s : 0.0f;
        min_val_ = 0.0f;
        max_val_ = 0.0f;
        out_ = std::isfinite(init_val) ? init_val : 0.0f;
        has_limits_ = false;
    }

    void SetLimits(float min_val, float max_val) noexcept {
        min_val_ = min_val;
        max_val_ = max_val;
        has_limits_ = (min_val <= max_val);
        if (has_limits_) {
            out_ = Clamp(out_, min_val, max_val);
        }
    }

    float Update(float target, float dt_s) noexcept {
        if (!std::isfinite(target) || !std::isfinite(dt_s) || dt_s <= 0.0f) {
            return out_;
        }
        if (has_limits_) {
            target = Clamp(target, min_val_, max_val_);
        }
        if (max_rate_per_s_ <= 0.0f) {
            out_ = target;
            return out_;
        }
        const float max_step = max_rate_per_s_ * dt_s;
        const float diff = target - out_;
        if (diff > max_step) {
            out_ += max_step;
            return out_;
        }
        if (diff < -max_step) {
            out_ -= max_step;
            return out_;
        }
        out_ = target;
        return out_;
    }

    void Reset(float val = 0.0f) noexcept {
        out_ = std::isfinite(val) ? val : 0.0f;
        if (has_limits_) {
            out_ = Clamp(out_, min_val_, max_val_);
        }
    }

    float Value() const noexcept { return out_; }

private:
    float max_rate_per_s_{0.0f};
    float min_val_{0.0f};
    float max_val_{0.0f};
    float out_{0.0f};
    bool has_limits_{false};
};

/* 非对称加减速斜坡限速器：分别配置扩张加速速率与收缩/换向减速速率（均 >= 0，单位/s）。 */
class AsymRamp {
public:
    AsymRamp() noexcept = default;
    AsymRamp(float accel_rate, float decel_rate, float init_val = 0.0f) noexcept {
        Init(accel_rate, decel_rate, init_val);
    }

    void Init(float accel_rate, float decel_rate, float init_val = 0.0f) noexcept {
        accel_rate_ = (std::isfinite(accel_rate) && accel_rate > 0.0f) ? accel_rate : 0.0f;
        decel_rate_ = (std::isfinite(decel_rate) && decel_rate > 0.0f) ? decel_rate : 0.0f;
        out_ = std::isfinite(init_val) ? init_val : 0.0f;
    }

    float Update(float target, float dt_s) noexcept {
        if (!std::isfinite(target) || !std::isfinite(dt_s) || dt_s <= 0.0f) {
            return out_;
        }
        const float diff = target - out_;
        const bool expanding = (std::fabs(target) > std::fabs(out_)) && ((target * out_) >= 0.0f);
        const float rate = expanding ? accel_rate_ : decel_rate_;
        if (rate <= 0.0f) {
            out_ = target;
            return out_;
        }
        const float max_step = rate * dt_s;
        if (diff > max_step) {
            out_ += max_step;
            return out_;
        }
        if (diff < -max_step) {
            out_ -= max_step;
            return out_;
        }
        out_ = target;
        return out_;
    }

    void Reset(float val = 0.0f) noexcept {
        out_ = std::isfinite(val) ? val : 0.0f;
    }

    float Value() const noexcept { return out_; }

private:
    float accel_rate_{0.0f};
    float decel_rate_{0.0f};
    float out_{0.0f};
};

/* 三维数组向量与四元数基础运算。 */
inline constexpr float Vec3Dot(const float a[3], const float b[3]) noexcept {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline void Vec3Cross(const float a[3], const float b[3], float out[3]) noexcept {
    const float x = a[1] * b[2] - a[2] * b[1];
    const float y = a[2] * b[0] - a[0] * b[2];
    const float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

inline float Vec3Norm(const float v[3]) noexcept {
    return std::sqrt(Vec3Dot(v, v));
}

inline bool Vec3Normalize(const float v[3], float out[3]) noexcept {
    const float n = Vec3Norm(v);
    if (!std::isfinite(n) || n < 1e-12f) {
        return false;
    }
    const float inv = 1.0f / n;
    out[0] = v[0] * inv;
    out[1] = v[1] * inv;
    out[2] = v[2] * inv;
    return true;
}

/* 单位四元数 q={w,x,y,z} 旋转三维向量：v_out = q * v * q^-1（机体系到世界系）。 */
inline void QuatRotateVec3(const float q[4], const float v[3], float out[3]) noexcept {
    const float w = q[0];
    const float qv[3] = {q[1], q[2], q[3]};
    float t[3];
    float c[3];
    Vec3Cross(qv, v, t);
    t[0] *= 2.0f;
    t[1] *= 2.0f;
    t[2] *= 2.0f;
    Vec3Cross(qv, t, c);
    out[0] = v[0] + w * t[0] + c[0];
    out[1] = v[1] + w * t[1] + c[1];
    out[2] = v[2] + w * t[2] + c[2];
}

/* 单位四元数逆旋转三维向量：v_out = q^-1 * v * q（世界系到机体系）。 */
inline void QuatInvRotateVec3(const float q[4], const float v[3], float out[3]) noexcept {
    const float q_conj[4] = {q[0], -q[1], -q[2], -q[3]};
    QuatRotateVec3(q_conj, v, out);
}

/* IEEE-754 半精度 float16 与单精度 float 互转（常用于 CAN 紧凑打包与硬件四元数解析）。 */
inline float Float16ToFloat(uint16_t h) noexcept {
    const uint32_t sign = (static_cast<uint32_t>(h & 0x8000u)) << 16;
    const uint32_t exp = static_cast<uint32_t>((h >> 10) & 0x1Fu);
    const uint32_t mant = static_cast<uint32_t>(h & 0x03FFu);
    uint32_t bits = 0u;

    if (exp == 0u) {
        if (mant == 0u) {
            bits = sign;
        } else {
            uint32_t m = mant;
            uint32_t e = 127u - 14u;
            while ((m & 0x0400u) == 0u) {
                m <<= 1;
                e -= 1u;
            }
            m &= 0x03FFu;
            bits = sign | (e << 23) | (m << 13);
        }
    } else if (exp == 31u) {
        bits = sign | 0x7F800000u | (mant << 13);
    } else {
        bits = sign | ((exp + (127u - 15u)) << 23) | (mant << 13);
    }

    float f = 0.0f;
    std::memcpy(&f, &bits, sizeof(f));
    return f;
}

inline uint16_t FloatToFloat16(float x) noexcept {
    uint32_t u = 0u;
    std::memcpy(&u, &x, sizeof(u));

    const uint16_t sign = static_cast<uint16_t>((u >> 16) & 0x8000u);
    const int32_t exp = static_cast<int32_t>((u >> 23) & 0xFFu) - 127;
    const uint32_t mant = u & 0x007FFFFFu;

    if (exp == 128) {
        return static_cast<uint16_t>(sign | 0x7C00u | ((mant != 0u) ? 0x0200u : 0u));
    }
    if (exp > 15) {
        return static_cast<uint16_t>(sign | 0x7C00u);
    }
    if (exp < -14) {
        return sign;
    }
    return static_cast<uint16_t>(sign | (static_cast<uint16_t>(exp + 15) << 10) |
                                 static_cast<uint16_t>(mant >> 13));
}

} // namespace jf
