/**
 * @file power_limit.cpp
 * @brief 多电机二次功率模型估算与解析二次方程限功求解实现。
 */

#include "power_limit.hpp"
#include <cmath>
#include <cstring>

namespace jf {

bool PowerLimit::ModelValid(const PowerMotorModel *models, uint8_t count) noexcept {
    if (models == nullptr || count == 0u || count > kPowerLimitMaxMotors) {
        return false;
    }

    for (uint8_t i = 0u; i < count; ++i) {
        if (!std::isfinite(models[i].k_t) || models[i].k_t < 0.0f ||
            !std::isfinite(models[i].k_i) || models[i].k_i < 0.0f ||
            !std::isfinite(models[i].k_w) || models[i].k_w < 0.0f ||
            !std::isfinite(models[i].p0) || models[i].p0 < 0.0f) {
            return false;
        }
    }
    return true;
}

bool PowerLimit::Estimate(const PowerMotorModel *models, const float *current_a,
                          const float *speed_rad_s, uint8_t count,
                          float &power_w_out, bool no_regen) noexcept {
    if (!ModelValid(models, count) || current_a == nullptr || speed_rad_s == nullptr) {
        return false;
    }

    double total = 0.0;
    for (uint8_t i = 0u; i < count; ++i) {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!std::isfinite(cur) || !std::isfinite(spd)) {
            return false;
        }
        double mech = static_cast<double>(models[i].k_t) * cur * spd;
        if (no_regen && mech < 0.0) {
            mech = 0.0;
        }
        total += mech +
                 static_cast<double>(models[i].k_i) * cur * cur +
                 static_cast<double>(models[i].k_w) * spd * spd +
                 static_cast<double>(models[i].p0);
    }

    if (!std::isfinite(total)) {
        return false;
    }
    power_w_out = static_cast<float>(total);
    return true;
}

PowerLimitResult PowerLimit::Solve(const PowerMotorModel *models, const float *current_a,
                                   const float *speed_rad_s, uint8_t count,
                                   float budget_w, bool no_regen) noexcept {
    PowerLimitResult res{};
    if (!ModelValid(models, count) || current_a == nullptr || speed_rad_s == nullptr ||
        !std::isfinite(budget_w) || budget_w < 0.0f) {
        return res;
    }

    /* 构造关于缩放系数 s 的二次多项式：P(s) = a * s^2 + b * s + c <= budget_w。 */
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    for (uint8_t i = 0u; i < count; ++i) {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!std::isfinite(cur) || !std::isfinite(spd)) {
            return res;
        }
        a += static_cast<double>(models[i].k_i) * cur * cur;
        double mech = static_cast<double>(models[i].k_t) * cur * spd;
        if (no_regen && mech < 0.0) {
            mech = 0.0;
        }
        b += mech;
        c += static_cast<double>(models[i].k_w) * spd * spd + static_cast<double>(models[i].p0);
    }

    const double req_w = a + b + c;
    if (!std::isfinite(req_w)) {
        return res;
    }

    res.request_w = static_cast<float>(req_w);
    res.idle_w = static_cast<float>(c);

    if (req_w <= static_cast<double>(budget_w)) {
        res.state = PowerLimitState::Ok;
        res.scale = 1.0f;
        res.output_w = static_cast<float>(req_w);
        std::memcpy(res.scaled_current_a, current_a, static_cast<std::size_t>(count) * sizeof(float));
        return res;
    }

    const double rhs = static_cast<double>(budget_w) - c;
    if (rhs <= 0.0) {
        /* 仅静态与转速损耗已超出预算，无法通过同向缩放电流满足，退化为发 0 电流。 */
        res.state = PowerLimitState::Infeasible;
        res.scale = 0.0f;
        res.output_w = static_cast<float>(c);
        return res;
    }

    double s = 0.0;
    if (a > 1e-12) {
        const double disc = b * b + 4.0 * a * rhs;
        if (disc < 0.0) {
            res.state = PowerLimitState::Infeasible;
            res.scale = 0.0f;
            res.output_w = static_cast<float>(c);
            return res;
        }
        s = (-b + std::sqrt(disc)) / (2.0 * a);
    } else if (b > 1e-12) {
        s = rhs / b;
    }

    if (s < 0.0) {
        s = 0.0;
    }
    if (s > 1.0) {
        s = 1.0;
    }

    auto sf = static_cast<float>(s);
    if (no_regen) {
        /* 最多回退 4 个 ULP，消除 float 舍入导致预测功率微幅越过 budget_w。 */
        for (uint8_t step = 0u; step < 4u && sf > 0.0f; ++step) {
            float test_cur[kPowerLimitMaxMotors]{};
            for (uint8_t i = 0u; i < count; ++i) {
                test_cur[i] = current_a[i] * sf;
            }
            float est_w = 0.0f;
            if (Estimate(models, test_cur, speed_rad_s, count, est_w, true) &&
                est_w <= budget_w) {
                break;
            }
            sf = std::nextafter(sf, 0.0f);
        }
    }

    res.state = PowerLimitState::Scaled;
    res.scale = sf;
    for (uint8_t i = 0u; i < count; ++i) {
        res.scaled_current_a[i] = current_a[i] * sf;
    }
    float out_w = 0.0f;
    (void)Estimate(models, res.scaled_current_a, speed_rad_s, count, out_w, no_regen);
    res.output_w = out_w;
    return res;
}

PowerLimitResult PowerLimit::SolveWeighted(const PowerMotorModel *models,
                                           const float *current_a,
                                           const float *speed_rad_s,
                                           const float *err_abs,
                                           uint8_t count,
                                           float budget_w,
                                           float conf_low,
                                           float conf_high) noexcept {
    PowerLimitResult res{};
    if (!ModelValid(models, count) || current_a == nullptr || speed_rad_s == nullptr ||
        !std::isfinite(budget_w) || budget_w < 0.0f) {
        return res;
    }

    float req_each[kPowerLimitMaxMotors]{};
    float total_req = 0.0f;
    float idle_w = 0.0f;
    float pos_req_sum = 0.0f;
    float err_sum = 0.0f;
    float avail_pos_budget = budget_w;

    for (uint8_t i = 0u; i < count; ++i) {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!std::isfinite(cur) || !std::isfinite(spd)) {
            return res;
        }
        const float pi = models[i].k_t * cur * spd + models[i].k_i * cur * cur +
                         models[i].k_w * spd * spd + models[i].p0;
        req_each[i] = pi;
        total_req += pi;
        idle_w += models[i].k_w * spd * spd + models[i].p0;
        if (pi > 0.0f) {
            pos_req_sum += pi;
            if (err_abs != nullptr && std::isfinite(err_abs[i]) && err_abs[i] > 0.0f) {
                err_sum += err_abs[i];
            }
        } else {
            /* 再生制动（负功率）全额保留并将回收功率叠加进正功电机可用池。 */
            avail_pos_budget -= pi;
        }
    }

    res.request_w = total_req;
    res.idle_w = idle_w;

    if (total_req <= budget_w) {
        res.state = PowerLimitState::Ok;
        res.scale = 1.0f;
        res.output_w = total_req;
        std::memcpy(res.scaled_current_a, current_a, static_cast<std::size_t>(count) * sizeof(float));
        return res;
    }

    if (pos_req_sum <= 1e-6f || avail_pos_budget <= 0.0f) {
        res.state = PowerLimitState::Infeasible;
        res.scale = 0.0f;
        res.output_w = idle_w;
        return res;
    }

    const float lo = (conf_low > 0.0f) ? conf_low : 15.0f;
    const float hi = (conf_high > lo) ? conf_high : (lo + 5.0f);
    float err_conf = 0.0f;
    if (err_abs != nullptr && err_sum > 1e-6f) {
        if (err_sum >= hi) {
            err_conf = 1.0f;
        } else if (err_sum > lo) {
            err_conf = (err_sum - lo) / (hi - lo);
        }
    }

    float out_w = 0.0f;
    for (uint8_t i = 0u; i < count; ++i) {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (req_each[i] <= 0.0f) {
            res.scaled_current_a[i] = cur;
            out_w += req_each[i];
            continue;
        }

        const float w_req = req_each[i] / pos_req_sum;
        const float w_err = (err_abs != nullptr && err_sum > 1e-6f && err_abs[i] > 0.0f)
                                ? (err_abs[i] / err_sum)
                                : w_req;
        const float weight = err_conf * w_err + (1.0f - err_conf) * w_req;
        const float p_alloc = avail_pos_budget * weight;

        /* 对单电机解 k_i * I^2 + (k_t * spd) * I + (k_w * spd^2 + p0 - p_alloc) = 0，保留原电流方向。 */
        const float a_i = models[i].k_i;
        const float b_i = models[i].k_t * spd;
        const float c_i = models[i].k_w * spd * spd + models[i].p0 - p_alloc;
        float i_new = 0.0f;

        if (a_i > 1e-9f) {
            const float disc = b_i * b_i - 4.0f * a_i * c_i;
            if (disc >= 0.0f) {
                const float r = std::sqrt(disc);
                i_new = (cur >= 0.0f) ? ((-b_i + r) / (2.0f * a_i)) : ((-b_i - r) / (2.0f * a_i));
            } else {
                i_new = -b_i / (2.0f * a_i);
            }
        } else if (std::fabs(b_i) > 1e-9f) {
            i_new = -c_i / b_i;
        }

        /* 限功只能缩减不得反向或放大超原请求电流。 */
        if (cur >= 0.0f) {
            if (i_new < 0.0f) {
                i_new = 0.0f;
            }
            if (i_new > cur) {
                i_new = cur;
            }
        } else {
            if (i_new > 0.0f) {
                i_new = 0.0f;
            }
            if (i_new < cur) {
                i_new = cur;
            }
        }

        res.scaled_current_a[i] = i_new;
        out_w += models[i].k_t * i_new * spd + models[i].k_i * i_new * i_new +
                 models[i].k_w * spd * spd + models[i].p0;
    }

    res.state = PowerLimitState::Scaled;
    res.scale = (total_req > 1e-6f) ? (out_w / total_req) : 0.0f;
    if (res.scale < 0.0f) {
        res.scale = 0.0f;
    }
    if (res.scale > 1.0f) {
        res.scale = 1.0f;
    }
    res.output_w = out_w;
    return res;
}

} // namespace jf
