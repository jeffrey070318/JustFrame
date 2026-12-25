/**
 * @file pid.hpp
 * @brief 全功能统一 PID 控制器：显式周期、按实例配置、零 HAL/RTOS 依赖。
 *
 * 支持位置/增量式、四结构与二自由度（2-DOF）设定值加权、矩形/梯形/变速/分离积分、
 * 条件冻结与反算抗饱和（含下游外部限幅跟踪）、无扰热切换、查表与 5x5 模糊在线调参、
 * 外部误差/速度注入以及完整运行诊断。
 */

#pragma once

#include <cstdint>

namespace jf {

enum class PidForm : uint8_t {
    kPosition = 0u,
    kIncremental
};

/* 设定值加权结构：kPid(b=1,c=1)、kPiD(b=1,c=0 微分先行)、kIPd(b=0,c=0)、kTwoDof(自定义 b,c)。 */
enum class PidStruct : uint8_t {
    kPid = 0u,
    kPiD,
    kIPd,
    kTwoDof
};

enum class PidAntiwindup : uint8_t {
    kNone = 0u,
    kConditional,
    kBackCalc
};

/* 积分分离策略：kHold 冻结并保留输出，kMute 输出屏蔽但保留历史，kReset 清零历史。 */
enum class PidSeparation : uint8_t {
    kOff = 0u,
    kHold,
    kMute,
    kReset
};

enum class PidIntMethod : uint8_t {
    kRectangular = 0u,
    kTrapezoidal
};

enum class PidGainSource : uint8_t {
    kFixed = 0u,
    kTable,
    kFuzzy
};

enum class PidStatus : uint8_t {
    kOk = 0u,
    kBadConfig,
    kBadInput,
    kNumeric,
    kTrackUnreachable
};

/* 输入覆盖与控制标志位。 */
inline constexpr uint32_t kPidInError = 1u << 0;          /* 显式覆盖误差（仅允许 kPid / kPiD） */
inline constexpr uint32_t kPidInMeasureRate = 1u << 1;    /* 注入外部测量变化率（如陀螺仪角速度） */
inline constexpr uint32_t kPidInRefRate = 1u << 2;        /* 注入目标变化率 */
inline constexpr uint32_t kPidInFreezeIntegral = 1u << 3; /* 外部串级饱和时冻结本级积分 */

struct PidGains {
    float kp{0.0f};
    float ki{0.0f};
    float kd{0.0f};
};

struct PidGainEntry {
    float point{0.0f};
    PidGains gains{};
};

/* NB/NS/ZO/PS/PB，行=e，列=de/dt；三个 5x5 矩阵依次给出 Kp/Ki/Kd 修正量。 */
struct PidFuzzyRules {
    float delta[3][5][5]{};
};

struct PidFuzzyConfig {
    float error_scale{0.0f};
    float rate_scale{0.0f};
    float rate_rc_s{0.0f};
    PidGains delta_scale{};
    PidGains min_gains{};
    PidGains max_gains{};
    const PidFuzzyRules *rules{nullptr};
};

struct PidGainConfig {
    PidGainSource source{PidGainSource::kFixed};
    const PidGainEntry *table{nullptr};
    uint16_t count{0u};
    bool smooth_interp{false}; /* true 时查表使用三次 Hermite S 曲线插值，false 保持线性插值 */
    PidFuzzyConfig fuzzy{};
};

struct PidIntegralConfig {
    PidSeparation separation{PidSeparation::kOff};
    float sep_threshold{0.0f};
    PidIntMethod method{PidIntMethod::kRectangular};
    float limit{0.0f};         /* 积分硬限幅（单位同输出；0 表示不额外限幅） */
    bool changing_rate{false}; /* 启用变速积分（仅同向加剧积分时衰减） */
    float coef_a{0.0f};        /* 变速积分线性衰减区宽 A */
    float coef_b{0.0f};        /* 变速积分全速作用区 B */
};

struct PidAntiwindupConfig {
    PidAntiwindup mode{PidAntiwindup::kNone};
    float tracking_time_s{0.0f};        /* 反算时间常数 Tt（s）；离散系数 1 - exp(-dt / Tt) */
    bool allow_zero_ki_tracking{false}; /* Ki=0 时显式允许 I 作为跟踪偏置 */
};

/* 默认构造即为标准固定增益位置式 PID；表/规则指针在实例生命期内须保持有效。 */
struct PidConfig {
    float kp{0.0f};
    float ki{0.0f};
    float kd{0.0f};
    float max_out{0.0f};      /* 输出限幅（> 0 生效；0 表示不限幅） */
    float deadband{0.0f};     /* 误差死区半宽（> 0 生效；0 表示关闭死区） */
    float d_limit{0.0f};      /* D 项限幅（> 0 生效） */
    float d_lpf_rc_s{0.0f};   /* 微分低通时间常数（s，> 0 生效） */
    float out_lpf_rc_s{0.0f}; /* 输出低通时间常数（s，> 0 生效） */
    float error_period{0.0f}; /* 0=线性；角度环绕填 2*pi 或 360（非零时仅支持 b=1 结构） */
    float max_dt_s{0.0f};     /* 最大允许采样周期（s，0 表示不限） */
    PidForm form{PidForm::kPosition};
    PidStruct structure{PidStruct::kPid};
    float b{0.0f}; /* 仅 PidStruct::kTwoDof 使用，范围 [0, 1] */
    float c{0.0f}; /* 仅 PidStruct::kTwoDof 使用，范围 [0, 1] */
    PidIntegralConfig integral{};
    PidAntiwindupConfig antiwindup{};
    PidGainConfig gain{};
};

struct PidInput {
    float measure{0.0f};
    float ref{0.0f};
    float dt_s{0.0f};
    float error{0.0f};
    float measure_rate{0.0f};
    float ref_rate{0.0f};
    float feedforward{0.0f};
    float schedule{0.0f};
    uint32_t flags{0u};
};

struct PidDiag {
    PidGains gains{};
    float raw{0.0f};
    float filtered{0.0f};
    float command{0.0f};
    float applied{0.0f};
    float feedforward{0.0f};
    float error_rate{0.0f};
    float integral_scale{0.0f};
    bool separation_active{false};
    bool integral_frozen{false};
    bool output_limited{false};
    bool external_limited{false};
};

struct PidState {
    float measure{0.0f};
    float ref{0.0f};
    float err{0.0f};
    float last_err{0.0f};
    float last_measure{0.0f};
    float p_out{0.0f};
    float i_out{0.0f};
    float d_out{0.0f};
    float i_term{0.0f};
    float out{0.0f};
    float last_out{0.0f};
    float last_d_out{0.0f};
    float dt_s{0.0f};
    bool history_valid{false};
    bool saturated{false};
    PidStatus status{PidStatus::kOk};

    /* 内部跟踪与诊断状态 */
    float last_ref{0.0f};
    float last_p{0.0f};
    float last_d{0.0f};
    float last_active_i{0.0f};
    float accumulator{0.0f};
    float filter_output{0.0f};
    float fuzzy_rate{0.0f};
    float tracking_base{0.0f};
    float tracking_alpha{0.0f};
    bool track_open{false};
    bool external_received{false};
    bool seed_pending{false};
    bool filter_seed{false};
    PidDiag diag{};
};

class Pid {
public:
    Pid() noexcept = default;
    explicit Pid(const PidConfig &cfg) noexcept { (void)Init(cfg); }

    /* 校验配置合法性（含 2-DOF 权重、单调增益表与模糊规则有限性）。 */
    static bool ConfigValid(const PidConfig &cfg) noexcept;

    /* 初始化实例并清空历史状态（允许传入自身 Config() 重新初始化）；配置非法返回 false。 */
    bool Init(const PidConfig &cfg) noexcept;

    /* 在线热调参：仅更新并重验配置，保留现有积分与微分历史。 */
    bool SetConfig(const PidConfig &cfg) noexcept;

    /* 清空历史与积分、保留配置；以 measure 预置参考测量值抑制首拍差分冲击。 */
    void Reset(float measure = 0.0f) noexcept;

    /* 全功能统一计算入口；异常时清空状态返回 0 并写入 state_.status。 */
    float Step(const PidInput &in) noexcept;

    /* 常用快捷入口（内部统一转发至 Step）。 */
    float Update(float ref, float measure, float dt_s) noexcept;
    float UpdateFF(float ref, float measure, float feedforward, float dt_s) noexcept;
    float UpdateExt(float measure, float error, float measure_rate, float dt_s) noexcept;

    /* 在本拍计算后、下一拍前提交下游实际执行量（如限功后输出），替代内部反算避免重复扣减。 */
    bool TrackApplied(float applied) noexcept;

    /* 无扰切换：按新配置与当前状态反解积分初值以保持 target_output，边界不可达时返回 false。 */
    bool ReconfigureTracked(const PidConfig &cfg, const PidInput &in,
                            float target_output) noexcept;

    const PidConfig &Config() const noexcept { return cfg_; }
    bool ConfigIsValid() const noexcept { return cfg_valid_; }
    const PidState &State() const noexcept { return state_; }
    const PidDiag &Diag() const noexcept { return state_.diag; }

private:
    float Fail(float measure, PidStatus status) noexcept;

    PidConfig cfg_{};
    bool cfg_valid_{false};
    PidState state_{};
};

} // namespace jf
