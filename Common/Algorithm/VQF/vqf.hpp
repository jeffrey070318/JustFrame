/**
 * @file vqf.hpp
 * @brief 六轴 VQF（Versatile Quaternion-based Filter）姿态解算与陀螺零偏估计。
 *
 * 坐标系：右手系，四元数顺序 {w, x, y, z}（机体系到世界系）；
 * 输入角速度单位 rad/s，加速度单位 m/s^2；
 * 输出 ZYX 欧拉角 {roll, pitch, yaw} [rad] 及连续偏航 yaw_total_rad [rad]。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

/* VQF 可调参数；时间常数单位 s，角速度阈值单位 deg/s，加速度阈值单位 m/s^2。 */
struct VqfParams {
    float tau_acc_s{3.0f};
    bool motion_bias_est_enabled{true};
    bool rest_bias_est_enabled{true};
    float bias_sigma_init_dps{0.5f};
    float bias_forgetting_time_s{100.0f};
    float bias_clip_dps{2.0f};
    float bias_sigma_motion_dps{0.1f};
    float bias_vertical_forgetting_factor{0.0001f};
    float bias_sigma_rest_dps{0.03f};
    float rest_min_time_s{1.5f};
    float rest_filter_tau_s{0.5f};
    float rest_th_gyr_dps{2.0f};
    float rest_th_acc_mps2{0.5f};
};

class Vqf {
public:
    Vqf() noexcept = default;

    bool Init(float dt_s) noexcept { return Init(dt_s, VqfParams{}); }
    bool Init(float dt_s, const VqfParams &params) noexcept;
    void Reset() noexcept;

    /* 仅推进一拍六轴融合，不刷新欧拉角与旋转矩阵输出（高频更新时可与 Output 配合）。 */
    void UpdateFilter(const float gyro_rad_s[3], const float accel_m_s2[3]) noexcept;

    /* 计算融合四元数、旋转矩阵、ZYX 欧拉角 [rad] 及连续偏航角 [rad]。 */
    void Output() noexcept;

    /* 推进一拍六轴融合并立即刷新输出状态。 */
    void Update(const float gyro_rad_s[3], const float accel_m_s2[3]) noexcept {
        UpdateFilter(gyro_rad_s, accel_m_s2);
        Output();
    }
    void Update(const std::array<float, 3> &gyro_rad_s,
                const std::array<float, 3> &accel_m_s2) noexcept {
        Update(gyro_rad_s.data(), accel_m_s2.data());
    }

    const VqfParams &Params() const noexcept { return params_; }
    const std::array<float, 4> &Quat() const noexcept { return q_; }
    const std::array<float, 3> &EulerRad() const noexcept { return euler_rad_; }
    const std::array<float, 3> &BiasRadS() const noexcept { return bias_rad_s_; }
    float YawTotalRad() const noexcept { return yaw_total_rad_; }
    int32_t YawLaps() const noexcept { return yaw_laps_; }
    bool RestDetected() const noexcept { return rest_detected_; }
    bool Initialized() const noexcept { return initialized_; }
    const std::array<std::array<float, 3>, 3> &RotationMatrix() const noexcept { return r_mat_; }

private:
    VqfParams params_{};

    float gyr_ts_s_{0.0f};
    float acc_ts_s_{0.0f};
    double acc_lp_b_[3]{};
    double acc_lp_a_[2]{};
    float bias_p0_{0.0f};
    float bias_v_{0.0f};
    float bias_motion_w_{0.0f};
    float bias_vertical_w_{0.0f};
    float bias_rest_w_{0.0f};
    double rest_gyr_lp_b_[3]{};
    double rest_gyr_lp_a_[2]{};
    double rest_acc_lp_b_[3]{};
    double rest_acc_lp_a_[2]{};

    float gyr_quat_[4]{1.0f, 0.0f, 0.0f, 0.0f};
    float acc_quat_[4]{1.0f, 0.0f, 0.0f, 0.0f};
    bool initialized_{false};
    bool rest_detected_{false};
    bool yaw_initialized_{false};
    float last_acc_lp_[3]{};
    double acc_lp_state_[6]{};
    std::array<float, 3> bias_rad_s_{};
    float bias_p_[9]{};
    double motion_r_lp_state_[18]{};
    double motion_bias_lp_state_[4]{};
    float rest_last_sq_dev_[2]{};
    float rest_time_s_{0.0f};
    float rest_last_gyr_lp_[3]{};
    double rest_gyr_lp_state_[6]{};
    float rest_last_acc_lp_[3]{};
    double rest_acc_lp_state_[6]{};

    std::array<float, 4> q_{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> euler_rad_{};
    int32_t yaw_laps_{0};
    float last_yaw_rad_{0.0f};
    float yaw_total_rad_{0.0f};
    std::array<std::array<float, 3>, 3> r_mat_{};
};

} // namespace jf
