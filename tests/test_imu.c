/**
 * @file test_imu.c
 * @brief 测试 Hipnuc HI91 与 LPMS 串口惯导流式同步、校验与 SI 物理量解码。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "hipnuc.h"
#include "lpms.h"
#include "mock_bsp.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void put_f32_le(uint8_t *p, float v)
{
    memcpy(p, &v, sizeof(v));
}

static void test_hipnuc_streaming(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    hipnuc_t imu;
    const hipnuc_cfg_t cfg = {
        .port = BSP_UART_10,
        .baudrate = 921600u,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(hipnuc_init(&imu, &cfg) == BSP_OK);

    uint8_t payload[HIPNUC_HI91_LEN] = {0};
    payload[0] = HIPNUC_TAG_HI91;
    payload[3] = 35u; /* temp = 35 C */
    put_f32_le(payload + 20u, 1.0f);   /* az = 1 g -> 9.80665 m/s^2 */
    put_f32_le(payload + 32u, 180.0f); /* gz = 180 deg/s -> pi rad/s */
    put_f32_le(payload + 48u, 90.0f);  /* roll = 90 deg -> pi/2 rad */

    uint8_t frame[HIPNUC_HEADER_LEN + HIPNUC_HI91_LEN];
    frame[0] = HIPNUC_SYNC_0;
    frame[1] = HIPNUC_SYNC_1;
    frame[2] = (uint8_t)(HIPNUC_HI91_LEN & 0xFFu);
    frame[3] = (uint8_t)(HIPNUC_HI91_LEN >> 8);
    const uint16_t crc = hipnuc_crc16(frame, payload, HIPNUC_HI91_LEN);
    frame[4] = (uint8_t)(crc & 0xFFu);
    frame[5] = (uint8_t)(crc >> 8);
    memcpy(frame + HIPNUC_HEADER_LEN, payload, HIPNUC_HI91_LEN);

    /* 带前置噪声分片注入。 */
    uint8_t noise[2] = {0x5Au, 0x00u};
    mock_bsp_uart_inject(BSP_UART_10, noise, 2u);
    mock_bsp_uart_inject(BSP_UART_10, frame, 30u);
    mock_bsp_uart_inject(BSP_UART_10, frame + 30u, (uint16_t)(sizeof(frame) - 30u));

    hipnuc_state_t st;
    hipnuc_get_state(&imu, &st);
    assert(st.valid && st.online && st.rx_count == 1u);
    assert(fabsf(st.temp_c - 35.0f) < 1e-3f);
    assert(fabsf(st.accel_m_s2[2] - 9.80665f) < 1e-3f);
    assert(fabsf(st.gyro_rad_s[2] - 3.1415926f) < 1e-3f);
    assert(fabsf(st.euler_rad[0] - 1.5707963f) < 1e-3f);

    /* 破坏 CRC 后不得更新计数。 */
    frame[4] ^= 0xFFu;
    assert(hipnuc_feed_bytes(&imu, frame, sizeof(frame), 10u) == 0u);
    assert(imu.state.rx_count == 1u);
}

static void test_lpms_streaming(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    lpms_t imu;
    const lpms_cfg_t cfg = {
        .port = BSP_UART_2,
        .baudrate = 921600u,
        .device_id = 1u,
        .angles_in_rad = false,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(lpms_init(&imu, &cfg) == BSP_OK);

    uint8_t payload[40] = {0};
    const uint32_t ts = 1234u;
    memcpy(payload, &ts, 4u);
    put_f32_le(payload + 12u, 1.0f);   /* az = 1g */
    put_f32_le(payload + 36u, -90.0f); /* yaw = -90 deg */

    uint8_t pkt[64];
    const uint16_t pkt_len = lpms_build_packet(1u, LPMS_CMD_GET_DATA, payload, 40u, pkt, sizeof(pkt));
    assert(pkt_len == 51u);

    mock_bsp_uart_inject(BSP_UART_2, pkt, pkt_len);

    lpms_state_t st;
    lpms_get_state(&imu, &st);
    assert(st.valid && st.online && st.imu_time_ms == 1234u);
    assert(fabsf(st.accel_m_s2[2] - 9.80665f) < 1e-3f);
    assert(fabsf(st.euler_rad[2] + 1.5707963f) < 1e-3f);

    /* 破坏校验和不得接收。 */
    pkt[pkt_len - 3u] ^= 0x01u;
    assert(lpms_feed_bytes(&imu, pkt, pkt_len, 20u) == 0u);
    assert(imu.state.rx_count == 1u);
}

int main(void)
{
    test_hipnuc_streaming();
    test_lpms_streaming();
    return 0;
}
