/**
 * @file app_main.cpp
 * @brief DM_MC02_H723 纯空板板载硬件冒烟测试节点（C++17）。
 *
 * 覆盖链路：DWT + FreeRTOS 多任务、TopicBus/Daemon/EventBus、PWM Buzzer、
 * SPI6/BDMA + D-Cache WS2812、SPI2 + BMI088 + VQF 500 Hz 姿态解算。
 */

#include <cstdint>
#include <cstring>

extern "C" {
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_gpio.h"
#include "cmsis_os.h"
}

#include "bmi088.hpp"
#include "buzzer.hpp"
#include "buzzer_tunes.hpp"
#include "daemon.hpp"
#include "event_bus.hpp"
#include "math_utils.hpp"
#include "topic_bus.hpp"
#include "vqf.hpp"
#include "ws2812.hpp"

namespace {

constexpr jf::TopicId kBenchTopicImu = 0u;
constexpr jf::EventId kBenchEventLedPhase = 0u;
constexpr jf::DaemonGroup kBenchGroupOnboard = 1u;

/* 供 Live Watch / EmberProbe / Ozone 观测的精简诊断快照。 */
struct BenchDiag {
    uint32_t uptime_ms;
    uint32_t imu_rx_count;
    uint32_t imu_err_count;
    uint32_t topic_rx_count;
    uint32_t event_count;
    uint32_t led_flush_count;
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float yaw_total_deg;
    float temp_c;
    float imu_cost_us;
    float imu_max_cost_us;
    uint8_t buzzer_ok;
    uint8_t ws2812_ok;
    uint8_t bmi088_ok;
    uint8_t imu_online;
    uint8_t led_phase;
};

struct BenchImuMsg {
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float euler_rad[3];
    float yaw_total_rad;
    float temp_c;
};

/* SPI6 绑定 BDMA，发送缓冲必须位于 D3 SRAM（由链接脚本 .ws2812_dma 段提供）。 */
uint8_t g_ws2812_buf[jf::Ws2812BufSize(1u)]
    __attribute__((section(".ws2812_dma"), aligned(32)));

jf::Buzzer g_buzzer;
jf::Ws2812 g_led;
jf::Bmi088 g_bmi088;
jf::Vqf g_vqf;
jf::Daemon g_imu_daemon;
jf::TopicPub<BenchImuMsg> g_imu_pub;
jf::TopicSub<BenchImuMsg> g_imu_sub;
bsp_dwt_profiler_t g_imu_prof{};

uint32_t BenchClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

volatile BenchDiag g_bench{};

namespace {

void BenchOnLedEvent(jf::EventId, const void *payload, void *) noexcept {
    if (payload != nullptr) {
        g_bench.led_phase = *static_cast<const uint8_t *>(payload);
    }
    g_bench.event_count = g_bench.event_count + 1u;
}

void BenchImuTask(void const *) {
    uint32_t prev_wake = osKernelSysTick();

    for (;;) {
        osDelayUntil(&prev_wake, 2u); /* 500 Hz */

        if (g_bench.bmi088_ok == 0u) {
            continue;
        }

        bsp_dwt_profile_begin(&g_imu_prof);
        jf::Bmi088State raw{};
        if (g_bmi088.Read(raw) == BSP_OK && raw.valid) {
            g_vqf.Update(raw.gyro_rad_s, raw.accel_m_s2);
            g_imu_daemon.Feed();

            BenchImuMsg msg{};
            std::memcpy(msg.accel_m_s2, raw.accel_m_s2, sizeof(msg.accel_m_s2));
            std::memcpy(msg.gyro_rad_s, raw.gyro_rad_s, sizeof(msg.gyro_rad_s));
            const auto &euler = g_vqf.EulerRad();
            msg.euler_rad[0] = euler[0];
            msg.euler_rad[1] = euler[1];
            msg.euler_rad[2] = euler[2];
            msg.yaw_total_rad = g_vqf.YawTotalRad();
            msg.temp_c = raw.temp_c;
            (void)g_imu_pub.Publish(msg);

            g_bench.imu_rx_count = g_bench.imu_rx_count + 1u;
        } else {
            g_bench.imu_err_count = g_bench.imu_err_count + 1u;
        }
        bsp_dwt_profile_end(&g_imu_prof);

        g_bench.imu_cost_us = g_imu_prof.last_us;
        g_bench.imu_max_cost_us = g_imu_prof.max_us;
    }
}

void BenchAuxTask(void const *) {
    uint32_t prev_wake = osKernelSysTick();
    uint32_t last_led_ms = BenchClockMs();
    uint8_t phase = 0u;

    for (;;) {
        osDelayUntil(&prev_wake, 10u); /* 100 Hz */

        const uint32_t now_ms = BenchClockMs();
        g_bench.uptime_ms = now_ms;

        jf::Daemon::Poll();
        if (g_bench.buzzer_ok != 0u) {
            g_buzzer.Poll();
        }

        g_bench.imu_online = jf::Daemon::IsGroupOnline(kBenchGroupOnboard) ? 1u : 0u;

        BenchImuMsg msg{};
        if (g_imu_sub.ReadLatest(msg)) {
            g_bench.accel_m_s2[0] = msg.accel_m_s2[0];
            g_bench.accel_m_s2[1] = msg.accel_m_s2[1];
            g_bench.accel_m_s2[2] = msg.accel_m_s2[2];
            g_bench.gyro_rad_s[0] = msg.gyro_rad_s[0];
            g_bench.gyro_rad_s[1] = msg.gyro_rad_s[1];
            g_bench.gyro_rad_s[2] = msg.gyro_rad_s[2];
            g_bench.roll_deg = msg.euler_rad[0] * jf::kRadToDeg;
            g_bench.pitch_deg = msg.euler_rad[1] * jf::kRadToDeg;
            g_bench.yaw_deg = msg.euler_rad[2] * jf::kRadToDeg;
            g_bench.yaw_total_deg = msg.yaw_total_rad * jf::kRadToDeg;
            g_bench.temp_c = msg.temp_c;
            g_bench.topic_rx_count = g_bench.topic_rx_count + 1u;
        }

        /* 每 500 ms 切换一次板载 WS2812 颜色：IMU 在线绿/蓝/青轮换，异常红灯闪烁。 */
        if (g_bench.ws2812_ok != 0u && static_cast<uint32_t>(now_ms - last_led_ms) >= 500u) {
            last_led_ms = now_ms;
            phase = static_cast<uint8_t>((phase + 1u) % 3u);
            (void)jf::EventBus::Publish(kBenchEventLedPhase, phase);

            if (g_bench.bmi088_ok != 0u && g_bench.imu_online != 0u) {
                static constexpr uint8_t kOkRgb[3][3] = {
                    {0u, 32u, 0u},
                    {0u, 0u, 32u},
                    {0u, 24u, 24u},
                };
                (void)g_led.SetPixel(0u, kOkRgb[phase][0], kOkRgb[phase][1], kOkRgb[phase][2]);
            } else {
                const uint8_t r = ((phase & 1u) == 0u) ? 40u : 0u;
                (void)g_led.SetPixel(0u, r, 0u, 0u);
            }

            if (g_led.Flush() == BSP_OK) {
                g_bench.led_flush_count = g_bench.led_flush_count + 1u;
            }
        }
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    std::memset(const_cast<BenchDiag *>(&g_bench), 0, sizeof(g_bench));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(BenchClockMs);

    (void)bsp_gpio_write(BOARD_PIN_LED_5V, true);
    (void)jf::EventBus::Subscribe(kBenchEventLedPhase, BenchOnLedEvent, nullptr);

    (void)g_imu_pub.Register(kBenchTopicImu);
    (void)g_imu_sub.Register(kBenchTopicImu);

    jf::DaemonConfig imu_dcfg{};
    imu_dcfg.timeout_ms = 50u;
    imu_dcfg.group = kBenchGroupOnboard;
    (void)g_imu_daemon.Register(imu_dcfg);

    /* 板载蜂鸣器：开机播一遍 DJI 三连升调后自动静音。 */
    jf::BuzzerConfig bcfg{};
    bcfg.timer_id = BOARD_PWM_BUZZER_TIMER;
    bcfg.channel = BOARD_PWM_BUZZER_CHANNEL;
    bcfg.clock_ms_fn = BenchClockMs;
    bcfg.default_loudness = 0.25f;
    if (g_buzzer.Init(bcfg) == BSP_OK) {
        (void)g_buzzer.Channel(jf::BuzzerLevel::Low).PlayScore(jf::tunes::kDjiBoot, 1u);
        g_bench.buzzer_ok = 1u;
    }

    /* 板载 WS2812 彩灯（SPI6 + BDMA）。 */
    jf::Ws2812Config lcfg{};
    lcfg.spi_bus = BSP_SPI_6;
    lcfg.spi_mode = BSP_SPI_MODE_DMA;
    lcfg.led_count = 1u;
    lcfg.tx_buf = g_ws2812_buf;
    lcfg.tx_buf_size = sizeof(g_ws2812_buf);
    if (g_led.Init(lcfg) == BSP_OK) {
        g_bench.ws2812_ok = 1u;
    }

    /* 板载 BMI088 六轴 IMU + VQF（500 Hz）。 */
    jf::Bmi088Config icfg{};
    icfg.spi_bus = BSP_SPI_2;
    icfg.acc_cs_pin = BOARD_PIN_IMU_ACC_CS;
    icfg.gyro_cs_pin = BOARD_PIN_IMU_GYRO_CS;
    if (g_bmi088.Init(icfg) == BSP_OK && g_vqf.Init(0.002f)) {
        g_bench.bmi088_ok = 1u;
    }

    static char kImuTaskName[] = "bench_imu";
    static char kAuxTaskName[] = "bench_aux";
    const osThreadDef_t imu_def = {kImuTaskName, BenchImuTask, osPriorityAboveNormal, 0, 512};
    (void)osThreadCreate(&imu_def, nullptr);

    const osThreadDef_t aux_def = {kAuxTaskName, BenchAuxTask, osPriorityNormal, 0, 384};
    (void)osThreadCreate(&aux_def, nullptr);
}
