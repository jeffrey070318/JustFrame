/**
 * @file kalman.cpp
 * @brief 静态维度离散线性卡尔曼滤波器实现（列主元高斯-约当求逆）。
 */

#include "kalman.hpp"

#include <cmath>

namespace jf
{
namespace
{

/* 小维度（<= 6x6）列主元高斯-约当矩阵求逆，奇异矩阵返回 false。 */
bool MatInvert(const KalmanFilter::Mat& in, KalmanFilter::Mat& out, uint8_t n) noexcept
{
    KalmanFilter::Mat aug{};
    for (uint8_t i = 0u; i < n; ++i)
    {
        for (uint8_t j = 0u; j < n; ++j)
        {
            aug[i][j] = in[i][j];
            out[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }

    for (uint8_t col = 0u; col < n; ++col)
    {
        uint8_t pivot_row = col;
        float max_val = std::fabs(aug[col][col]);
        for (uint8_t r = static_cast<uint8_t>(col + 1u); r < n; ++r)
        {
            const float v = std::fabs(aug[r][col]);
            if (v > max_val)
            {
                max_val = v;
                pivot_row = r;
            }
        }
        if (!std::isfinite(max_val) || max_val < 1e-9f)
            return false;

        if (pivot_row != col)
        {
            for (uint8_t c = 0u; c < n; ++c)
            {
                const float tmp_a = aug[col][c];
                aug[col][c] = aug[pivot_row][c];
                aug[pivot_row][c] = tmp_a;

                const float tmp_o = out[col][c];
                out[col][c] = out[pivot_row][c];
                out[pivot_row][c] = tmp_o;
            }
        }

        const float inv_pivot = 1.0f / aug[col][col];
        for (uint8_t c = 0u; c < n; ++c)
        {
            aug[col][c] *= inv_pivot;
            out[col][c] *= inv_pivot;
        }

        for (uint8_t r = 0u; r < n; ++r)
        {
            if (r == col)
                continue;
            const float factor = aug[r][col];
            if (factor == 0.0f)
                continue;
            for (uint8_t c = 0u; c < n; ++c)
            {
                aug[r][c] -= factor * aug[col][c];
                out[r][c] -= factor * out[col][c];
            }
        }
    }
    return true;
}

void ZeroMat(KalmanFilter::Mat& m) noexcept
{
    for (auto& row : m)
        row.fill(0.0f);
}

} /* namespace */

bool KalmanFilter::Init(uint8_t nx, uint8_t nz, uint8_t nu) noexcept
{
    if (nx == 0u || nx > kKalmanMaxDim || nz == 0u || nz > kKalmanMaxDim || nu > kKalmanMaxDim)
        return false;

    nx_ = nx;
    nz_ = nz;
    nu_ = nu;
    x_.fill(0.0f);
    ZeroMat(p_);
    ZeroMat(f_);
    ZeroMat(b_);
    ZeroMat(h_);
    ZeroMat(q_);
    ZeroMat(r_);

    for (uint8_t i = 0u; i < nx_; ++i)
    {
        f_[i][i] = 1.0f;
        p_[i][i] = 1.0f;
    }
    for (uint8_t i = 0u; i < nz_ && i < nx_; ++i)
        h_[i][i] = 1.0f;

    initialized_ = true;
    return true;
}

bool KalmanFilter::Predict(const float* u) noexcept
{
    if (!initialized_ || (nu_ > 0u && u == nullptr))
        return false;

    Vec x_next{};
    Mat fp{};
    Mat p_next{};

    for (uint8_t i = 0u; i < nx_; ++i)
    {
        float sum = 0.0f;
        for (uint8_t j = 0u; j < nx_; ++j)
            sum += f_[i][j] * x_[j];
        for (uint8_t j = 0u; j < nu_; ++j)
            sum += b_[i][j] * u[j];
        if (!std::isfinite(sum))
            return false;
        x_next[i] = sum;
    }

    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nx_; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < nx_; ++k)
                sum += f_[i][k] * p_[k][j];
            fp[i][j] = sum;
        }
    }

    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nx_; ++j)
        {
            float sum = q_[i][j];
            for (uint8_t k = 0u; k < nx_; ++k)
                sum += fp[i][k] * f_[j][k];
            if (!std::isfinite(sum))
                return false;
            p_next[i][j] = sum;
        }
    }

    for (uint8_t i = 0u; i < nx_; ++i)
        x_[i] = x_next[i];
    p_ = p_next;
    return true;
}

bool KalmanFilter::Correct(const float* z) noexcept
{
    if (!initialized_ || z == nullptr)
        return false;

    Vec y{};
    for (uint8_t i = 0u; i < nz_; ++i)
    {
        if (!std::isfinite(z[i]))
            return false;
        float hx = 0.0f;
        for (uint8_t j = 0u; j < nx_; ++j)
            hx += h_[i][j] * x_[j];
        y[i] = z[i] - hx;
    }

    /* P * H^T (nx x nz) */
    Mat pht{};
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nz_; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < nx_; ++k)
                sum += p_[i][k] * h_[j][k];
            pht[i][j] = sum;
        }
    }

    /* S = H * P * H^T + R (nz x nz) */
    Mat s{};
    for (uint8_t i = 0u; i < nz_; ++i)
    {
        for (uint8_t j = 0u; j < nz_; ++j)
        {
            float sum = r_[i][j];
            for (uint8_t k = 0u; k < nx_; ++k)
                sum += h_[i][k] * pht[k][j];
            s[i][j] = sum;
        }
    }

    Mat s_inv{};
    if (!MatInvert(s, s_inv, nz_))
        return false;

    /* K = P * H^T * S^-1 (nx x nz) */
    Mat k_gain{};
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nz_; ++j)
        {
            float sum = 0.0f;
            for (uint8_t m = 0u; m < nz_; ++m)
                sum += pht[i][m] * s_inv[m][j];
            k_gain[i][j] = sum;
        }
    }

    Vec x_next{};
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        float sum = x_[i];
        for (uint8_t j = 0u; j < nz_; ++j)
            sum += k_gain[i][j] * y[j];
        if (!std::isfinite(sum))
            return false;
        x_next[i] = sum;
    }

    /* P = (I - K * H) * P */
    Mat i_kh{};
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nx_; ++j)
        {
            float kh = 0.0f;
            for (uint8_t m = 0u; m < nz_; ++m)
                kh += k_gain[i][m] * h_[m][j];
            i_kh[i][j] = ((i == j) ? 1.0f : 0.0f) - kh;
        }
    }

    Mat p_next{};
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = 0u; j < nx_; ++j)
        {
            float sum = 0.0f;
            for (uint8_t m = 0u; m < nx_; ++m)
                sum += i_kh[i][m] * p_[m][j];
            if (!std::isfinite(sum))
                return false;
            p_next[i][j] = sum;
        }
    }

    /* 保持协方差矩阵对称，抑制浮点舍入漂移。 */
    for (uint8_t i = 0u; i < nx_; ++i)
    {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < nx_; ++j)
        {
            const float avg = 0.5f * (p_next[i][j] + p_next[j][i]);
            p_next[i][j] = avg;
            p_next[j][i] = avg;
        }
    }

    for (uint8_t i = 0u; i < nx_; ++i)
        x_[i] = x_next[i];
    p_ = p_next;
    return true;
}

} /* namespace jf */
