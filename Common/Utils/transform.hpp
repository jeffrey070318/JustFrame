/**
 * @file transform.hpp
 * @brief 零堆、零 Eigen 依赖的轻量化 3D 刚体数学库（借鉴 LibXR transform.hpp：Vec3 / Mat3 / EulerAngle / Quaternion）。
 *
 * 坐标系约定：右手系，四元数顺序 {w, x, y, z}（机体系到世界系），ZYX 欧拉角 {roll, pitch, yaw} [rad]。
 */

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

namespace jf {

template <typename Scalar = float>
struct Vec3 {
    static_assert(std::is_floating_point_v<Scalar>, "Vec3 仅支持浮点类型");
    Scalar x{0};
    Scalar y{0};
    Scalar z{0};

    constexpr Vec3() noexcept = default;
    constexpr Vec3(Scalar vx, Scalar vy, Scalar vz) noexcept : x(vx), y(vy), z(vz) {}
    constexpr explicit Vec3(const std::array<Scalar, 3> &a) noexcept : x(a[0]), y(a[1]), z(a[2]) {}

    std::array<Scalar, 3> ToArray() const noexcept { return {x, y, z}; }

    constexpr Vec3 operator+(const Vec3 &rhs) const noexcept { return {x + rhs.x, y + rhs.y, z + rhs.z}; }
    constexpr Vec3 operator-(const Vec3 &rhs) const noexcept { return {x - rhs.x, y - rhs.y, z - rhs.z}; }
    constexpr Vec3 operator-() const noexcept { return {-x, -y, -z}; }
    constexpr Vec3 operator*(Scalar s) const noexcept { return {x * s, y * s, z * s}; }

    constexpr Scalar Dot(const Vec3 &rhs) const noexcept { return x * rhs.x + y * rhs.y + z * rhs.z; }
    constexpr Vec3 Cross(const Vec3 &rhs) const noexcept {
        return {y * rhs.z - z * rhs.y, z * rhs.x - x * rhs.z, x * rhs.y - y * rhs.x};
    }

    Scalar NormSq() const noexcept { return Dot(*this); }
    Scalar Norm() const noexcept { return std::sqrt(NormSq()); }

    Vec3 Normalized() const noexcept {
        const Scalar n = Norm();
        if (!std::isfinite(n) || n < static_cast<Scalar>(1e-12)) {
            return {};
        }
        const Scalar inv = static_cast<Scalar>(1) / n;
        return {x * inv, y * inv, z * inv};
    }
};

template <typename Scalar = float>
struct Mat3 {
    static_assert(std::is_floating_point_v<Scalar>, "Mat3 仅支持浮点类型");
    /* 行主序 3x3 矩阵。 */
    std::array<Scalar, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};

    static constexpr Mat3 Identity() noexcept { return Mat3{}; }

    static Mat3 FromRotZ(Scalar rad) noexcept {
        const Scalar c = std::cos(rad);
        const Scalar s = std::sin(rad);
        Mat3 r;
        r.m = {c, -s, 0, s, c, 0, 0, 0, 1};
        return r;
    }

    static Mat3 FromRotY(Scalar rad) noexcept {
        const Scalar c = std::cos(rad);
        const Scalar s = std::sin(rad);
        Mat3 r;
        r.m = {c, 0, s, 0, 1, 0, -s, 0, c};
        return r;
    }

    static Mat3 FromRotX(Scalar rad) noexcept {
        const Scalar c = std::cos(rad);
        const Scalar s = std::sin(rad);
        Mat3 r;
        r.m = {1, 0, 0, 0, c, -s, 0, s, c};
        return r;
    }

    constexpr Scalar &operator()(std::size_t r, std::size_t c) noexcept { return m[r * 3u + c]; }
    constexpr Scalar operator()(std::size_t r, std::size_t c) const noexcept { return m[r * 3u + c]; }

    constexpr Vec3<Scalar> operator*(const Vec3<Scalar> &v) const noexcept {
        return {m[0] * v.x + m[1] * v.y + m[2] * v.z,
                m[3] * v.x + m[4] * v.y + m[5] * v.z,
                m[6] * v.x + m[7] * v.y + m[8] * v.z};
    }

    constexpr Mat3 operator*(const Mat3 &b) const noexcept {
        Mat3 out;
        for (std::size_t r = 0u; r < 3u; ++r) {
            for (std::size_t c = 0u; c < 3u; ++c) {
                out(r, c) = (*this)(r, 0u) * b(0u, c) + (*this)(r, 1u) * b(1u, c) +
                            (*this)(r, 2u) * b(2u, c);
            }
        }
        return out;
    }

    constexpr Mat3 Transpose() const noexcept {
        Mat3 t;
        t.m = {m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]};
        return t;
    }
};

template <typename Scalar = float>
struct EulerAngle {
    Scalar roll{0};
    Scalar pitch{0};
    Scalar yaw{0};
};

template <typename Scalar = float>
struct Quaternion {
    static_assert(std::is_floating_point_v<Scalar>, "Quaternion 仅支持浮点类型");
    Scalar w{1};
    Scalar x{0};
    Scalar y{0};
    Scalar z{0};

    constexpr Quaternion() noexcept = default;
    constexpr Quaternion(Scalar qw, Scalar qx, Scalar qy, Scalar qz) noexcept
        : w(qw), x(qx), y(qy), z(qz) {}

    static Quaternion FromAxisAngle(const Vec3<Scalar> &axis, Scalar rad) noexcept {
        const Vec3<Scalar> u = axis.Normalized();
        const Scalar half = static_cast<Scalar>(0.5) * rad;
        const Scalar s = std::sin(half);
        return {std::cos(half), u.x * s, u.y * s, u.z * s};
    }

    static Quaternion FromEulerZYX(Scalar roll, Scalar pitch, Scalar yaw) noexcept {
        const Scalar cr = std::cos(static_cast<Scalar>(0.5) * roll);
        const Scalar sr = std::sin(static_cast<Scalar>(0.5) * roll);
        const Scalar cp = std::cos(static_cast<Scalar>(0.5) * pitch);
        const Scalar sp = std::sin(static_cast<Scalar>(0.5) * pitch);
        const Scalar cy = std::cos(static_cast<Scalar>(0.5) * yaw);
        const Scalar sy = std::sin(static_cast<Scalar>(0.5) * yaw);
        return {cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy};
    }

    Quaternion Normalized() const noexcept {
        const Scalar n = std::sqrt(w * w + x * x + y * y + z * z);
        if (!std::isfinite(n) || n < static_cast<Scalar>(1e-12)) {
            return {};
        }
        const Scalar inv = static_cast<Scalar>(1) / n;
        return {w * inv, x * inv, y * inv, z * inv};
    }

    constexpr Quaternion Conjugate() const noexcept { return {w, -x, -y, -z}; }

    constexpr Quaternion operator*(const Quaternion &r) const noexcept {
        return {w * r.w - x * r.x - y * r.y - z * r.z,
                w * r.x + x * r.w + y * r.z - z * r.y,
                w * r.y - x * r.z + y * r.w + z * r.x,
                w * r.z + x * r.y - y * r.x + z * r.w};
    }

    Vec3<Scalar> Rotate(const Vec3<Scalar> &v) const noexcept {
        const Vec3<Scalar> qv{x, y, z};
        const Vec3<Scalar> t = qv.Cross(v) * static_cast<Scalar>(2);
        return v + t * w + qv.Cross(t);
    }

    Vec3<Scalar> InvRotate(const Vec3<Scalar> &v) const noexcept { return Conjugate().Rotate(v); }

    Mat3<Scalar> ToRotationMatrix() const noexcept {
        const Scalar xx = x * x, yy = y * y, zz = z * z;
        const Scalar xy = x * y, xz = x * z, yz = y * z;
        const Scalar wx = w * x, wy = w * y, wz = w * z;
        Mat3<Scalar> r;
        r.m = {1 - 2 * (yy + zz), 2 * (xy - wz),     2 * (xz + wy),
               2 * (xy + wz),     1 - 2 * (xx + zz), 2 * (yz - wx),
               2 * (xz - wy),     2 * (yz + wx),     1 - 2 * (xx + yy)};
        return r;
    }

    EulerAngle<Scalar> ToEulerZYX() const noexcept {
        const Scalar sinr_cosp = static_cast<Scalar>(2) * (w * x + y * z);
        const Scalar cosr_cosp = static_cast<Scalar>(1) - static_cast<Scalar>(2) * (x * x + y * y);
        const Scalar sinp = static_cast<Scalar>(2) * (w * y - z * x);
        const Scalar siny_cosp = static_cast<Scalar>(2) * (w * z + x * y);
        const Scalar cosy_cosp = static_cast<Scalar>(1) - static_cast<Scalar>(2) * (y * y + z * z);

        EulerAngle<Scalar> e;
        e.roll = std::atan2(sinr_cosp, cosr_cosp);
        if (sinp >= static_cast<Scalar>(1)) {
            e.pitch = static_cast<Scalar>(1.5707963267948966);
        } else if (sinp <= static_cast<Scalar>(-1)) {
            e.pitch = static_cast<Scalar>(-1.5707963267948966);
        } else {
            e.pitch = std::asin(sinp);
        }
        e.yaw = std::atan2(siny_cosp, cosy_cosp);
        return e;
    }
};

using Vec3f = Vec3<float>;
using Mat3f = Mat3<float>;
using Eulerf = EulerAngle<float>;
using Quatf = Quaternion<float>;

} // namespace jf
