/**
 * @file mock_bsp.c
 * @brief Common/Bsp 接口的主机内存桩实现，用于无硬件环境下自动化测试 Common/Device 驱动。
 */

#include "mock_bsp.h"
#include "bsp_dcache.h"
#include "bsp_dwt.h"
#include "bsp_spi.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define MOCK_CAN_DEV_CAP  32u
#define MOCK_UART_DEV_CAP 8u
#define MOCK_PWM_DEV_CAP  8u

struct bsp_can_dev
{
    bsp_can_bus_t bus;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;
    bool is_ext;
    bool is_fd;
    bsp_can_rx_cb_t rx_cb;
    void *ctx;
};

struct bsp_uart_dev
{
    bsp_uart_port_t port;
    bsp_uart_rx_cb_t rx_cb;
    void *ctx;
};

struct bsp_pwm_dev
{
    mock_pwm_state_t state;
};

static uint64_t s_now_us;
static uint32_t s_cpu_mhz = 480u;

static struct bsp_can_dev s_can_devs[MOCK_CAN_DEV_CAP];
static uint8_t s_can_dev_count;
static bool s_can_bus_started[BSP_CAN_BUS_MAX];
static bsp_can_bus_diag_t s_can_diag[BSP_CAN_BUS_MAX];
static mock_can_tx_record_t s_can_tx_log[MOCK_CAN_TX_LOG_CAP];
static uint32_t s_can_tx_count;
static bool s_can_tx_fail;

static struct bsp_uart_dev s_uart_devs[MOCK_UART_DEV_CAP];
static uint8_t s_uart_dev_count;

static struct bsp_pwm_dev s_pwm_devs[MOCK_PWM_DEV_CAP];
static uint8_t s_pwm_dev_count;

static bool s_gpio_levels[BSP_GPIO_PORT_MAX][16];
static uint16_t s_adc_values[BSP_ADC_MAX][20];
struct bsp_adc_dev
{
    bsp_adc_unit_t unit;
    uint8_t channel;
};
static struct bsp_adc_dev s_adc_devs[8];
static uint8_t s_adc_count;

void mock_bsp_reset(void)
{
    s_now_us = 0u;
    s_cpu_mhz = 480u;
    memset(s_can_devs, 0, sizeof(s_can_devs));
    s_can_dev_count = 0u;
    memset(s_can_bus_started, 0, sizeof(s_can_bus_started));
    memset(s_can_diag, 0, sizeof(s_can_diag));
    memset(s_can_tx_log, 0, sizeof(s_can_tx_log));
    s_can_tx_count = 0u;
    s_can_tx_fail = false;

    memset(s_uart_devs, 0, sizeof(s_uart_devs));
    s_uart_dev_count = 0u;

    memset(s_pwm_devs, 0, sizeof(s_pwm_devs));
    s_pwm_dev_count = 0u;

    memset(s_gpio_levels, 0, sizeof(s_gpio_levels));
    memset(s_adc_values, 0, sizeof(s_adc_values));
    memset(s_adc_devs, 0, sizeof(s_adc_devs));
    s_adc_count = 0u;
}

void mock_bsp_dwt_set_us(uint64_t now_us)
{
    s_now_us = now_us;
}

void mock_bsp_dwt_advance_ms(uint32_t delta_ms)
{
    s_now_us += (uint64_t)delta_ms * 1000u;
}

/* D-Cache 桩 */
void bsp_dcache_clean(const void *addr, size_t size) { (void)addr; (void)size; }
void bsp_dcache_invalidate(void *addr, size_t size) { (void)addr; (void)size; }
void bsp_dcache_clean_invalidate(void *addr, size_t size) { (void)addr; (void)size; }

/* DWT 桩 */
void bsp_dwt_init(uint32_t cpu_freq_mhz)
{
    if (cpu_freq_mhz > 0u)
        s_cpu_mhz = cpu_freq_mhz;
}

float bsp_dwt_delta_s(uint32_t *cnt_last)
{
    if (cnt_last == NULL)
        return 0.0f;
    const uint32_t now_ticks = (uint32_t)(s_now_us * (uint64_t)s_cpu_mhz);
    const float dt = (float)(uint32_t)(now_ticks - *cnt_last) / ((float)s_cpu_mhz * 1e6f);
    *cnt_last = now_ticks;
    return dt;
}

double bsp_dwt_delta_s64(uint32_t *cnt_last)
{
    return (double)bsp_dwt_delta_s(cnt_last);
}

uint64_t bsp_dwt_now_us(void) { return s_now_us; }
double bsp_dwt_now_ms(void) { return (double)s_now_us * 1e-3; }
double bsp_dwt_now_s(void) { return (double)s_now_us * 1e-6; }
void bsp_dwt_delay_us(uint32_t us) { s_now_us += (uint64_t)us; }

void bsp_dwt_timeout_start(bsp_dwt_timeout_t *timeout, float duration_ms)
{
    if (timeout == NULL)
        return;
    timeout->start_us = s_now_us;
    timeout->duration_us = (duration_ms > 0.0f) ? (uint64_t)((double)duration_ms * 1000.0) : 0u;
}

bool bsp_dwt_timeout_expired(const bsp_dwt_timeout_t *timeout)
{
    if (timeout == NULL)
        return true;
    return (uint64_t)(s_now_us - timeout->start_us) >= timeout->duration_us;
}

void bsp_dwt_profile_begin(bsp_dwt_profiler_t *profiler)
{
    if (profiler != NULL)
        profiler->start_tick = (uint32_t)s_now_us;
}

void bsp_dwt_profile_end(bsp_dwt_profiler_t *profiler)
{
    if (profiler == NULL)
        return;
    profiler->last_us = (float)(uint32_t)((uint32_t)s_now_us - profiler->start_tick);
    if (profiler->last_us > profiler->max_us)
        profiler->max_us = profiler->last_us;
}

/* CAN 桩 */
bsp_status_t bsp_can_bus_init(bsp_can_bus_t bus, bsp_can_mode_t mode)
{
    (void)mode;
    if (bus >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;
    s_can_bus_started[bus] = true;
    return BSP_OK;
}

bsp_can_dev_t *bsp_can_register(const bsp_can_dev_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX || s_can_dev_count >= MOCK_CAN_DEV_CAP)
        return NULL;
    s_can_bus_started[cfg->bus] = true;
    struct bsp_can_dev *dev = &s_can_devs[s_can_dev_count++];
    dev->bus = cfg->bus;
    dev->tx_id = cfg->tx_id;
    dev->rx_id = cfg->rx_id;
    dev->rx_mask = cfg->rx_mask;
    dev->is_ext = cfg->is_ext;
    dev->is_fd = cfg->is_fd;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    return dev;
}

static bsp_status_t mock_can_record_tx(bsp_can_bus_t bus, uint32_t id, bool is_ext, bool is_fd,
                                       const uint8_t *data, uint8_t len)
{
    if (bus >= BSP_CAN_BUS_MAX || (len > 0u && data == NULL) || (!is_fd && len > 8u) || len > 64u)
        return BSP_ERR_INVALID_ARG;
    if (s_can_tx_fail)
    {
        s_can_diag[bus].tx_drop_count++;
        return BSP_ERR_BUSY;
    }
    if (s_can_tx_count < MOCK_CAN_TX_LOG_CAP)
    {
        mock_can_tx_record_t *rec = &s_can_tx_log[s_can_tx_count];
        rec->bus = bus;
        rec->id = id;
        rec->len = len;
        rec->is_ext = is_ext;
        rec->is_fd = is_fd;
        if (len > 0u)
            memcpy(rec->data, data, len);
    }
    s_can_tx_count++;
    return BSP_OK;
}

bsp_status_t bsp_can_send(bsp_can_dev_t *dev, const uint8_t *data, uint8_t len, uint32_t timeout_us)
{
    (void)timeout_us;
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    return mock_can_record_tx(dev->bus, dev->tx_id, dev->is_ext, dev->is_fd, data, len);
}

bsp_status_t bsp_can_send_raw(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    if (bus >= BSP_CAN_BUS_MAX || id > 0x7FFu || len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;
    return mock_can_record_tx(bus, id, false, false, data, len);
}

uint32_t bsp_can_tx_free_level(bsp_can_bus_t bus)
{
    return (bus < BSP_CAN_BUS_MAX && !s_can_tx_fail) ? 4u : 0u;
}

const bsp_can_bus_diag_t *bsp_can_get_bus_diag(bsp_can_bus_t bus)
{
    return (bus < BSP_CAN_BUS_MAX) ? &s_can_diag[bus] : NULL;
}

void mock_bsp_can_inject(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    if (bus >= BSP_CAN_BUS_MAX || (len > 0u && data == NULL))
        return;
    s_can_diag[bus].rx_count++;
    const bsp_can_frame_t frame = {
        .id = id,
        .len = len,
        .is_ext = false,
        .is_fd = len > 8u,
        .data = data,
    };
    for (uint8_t i = 0u; i < s_can_dev_count; ++i)
    {
        const struct bsp_can_dev *dev = &s_can_devs[i];
        if (dev->bus != bus || dev->rx_cb == NULL || dev->rx_mask == 0u)
            continue;
        if (((frame.id ^ dev->rx_id) & dev->rx_mask) == 0u)
            dev->rx_cb(&frame, dev->ctx);
    }
}

uint32_t mock_bsp_can_tx_count(void) { return s_can_tx_count; }

const mock_can_tx_record_t *mock_bsp_can_tx_at(uint32_t index)
{
    if (index >= s_can_tx_count || index >= MOCK_CAN_TX_LOG_CAP)
        return NULL;
    return &s_can_tx_log[index];
}

void mock_bsp_can_clear_tx(void) { s_can_tx_count = 0u; }
void mock_bsp_can_set_tx_fail(bool should_fail) { s_can_tx_fail = should_fail; }

/* UART 桩 */
bsp_uart_dev_t *bsp_uart_open(const bsp_uart_cfg_t *cfg)
{
    if (cfg == NULL || cfg->port >= BSP_UART_MAX || s_uart_dev_count >= MOCK_UART_DEV_CAP)
        return NULL;
    struct bsp_uart_dev *dev = &s_uart_devs[s_uart_dev_count++];
    dev->port = cfg->port;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    return dev;
}

bsp_status_t bsp_uart_restart_rx(bsp_uart_dev_t *dev)
{
    return dev != NULL ? BSP_OK : BSP_ERR_INVALID_ARG;
}

bsp_status_t bsp_uart_send(bsp_uart_dev_t *dev, const uint8_t *data, uint16_t len,
                           bsp_uart_tx_mode_t mode)
{
    (void)mode;
    return (dev != NULL && data != NULL && len > 0u) ? BSP_OK : BSP_ERR_INVALID_ARG;
}

bool bsp_uart_is_tx_ready(const bsp_uart_dev_t *dev) { return dev != NULL; }

void mock_bsp_uart_inject(bsp_uart_port_t port, const uint8_t *data, uint16_t len)
{
    for (uint8_t i = 0u; i < s_uart_dev_count; ++i)
    {
        if (s_uart_devs[i].port == port && s_uart_devs[i].rx_cb != NULL)
        {
            s_uart_devs[i].rx_cb(data, len, s_uart_devs[i].ctx);
            return;
        }
    }
}

/* PWM 桩 */
bsp_pwm_dev_t *bsp_pwm_open(const bsp_pwm_cfg_t *cfg)
{
    if (cfg == NULL || cfg->channel < 1u || cfg->channel > 4u ||
        s_pwm_dev_count >= MOCK_PWM_DEV_CAP)
        return NULL;

    struct bsp_pwm_dev *dev = &s_pwm_devs[s_pwm_dev_count++];
    memset(dev, 0, sizeof(*dev));
    dev->state.timer_id = cfg->timer_id;
    dev->state.channel = cfg->channel;
    dev->state.running = true;
    dev->state.period_s = (cfg->period_s > 0.0f) ? cfg->period_s : 0.001f;
    dev->state.freq_hz = 1.0f / dev->state.period_s;
    dev->state.duty_ratio = cfg->duty_ratio;
    return dev;
}

bsp_status_t bsp_pwm_start(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    dev->state.running = true;
    return BSP_OK;
}

bsp_status_t bsp_pwm_stop(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    dev->state.running = false;
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_duty(bsp_pwm_dev_t *dev, float duty_ratio)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    if (!isfinite(duty_ratio) || duty_ratio < 0.0f)
        duty_ratio = 0.0f;
    if (duty_ratio > 1.0f)
        duty_ratio = 1.0f;
    dev->state.duty_ratio = duty_ratio;
    dev->state.set_duty_calls++;
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_period_s(bsp_pwm_dev_t *dev, float period_s)
{
    if (dev == NULL || !isfinite(period_s) || period_s <= 0.0f)
        return BSP_ERR_INVALID_ARG;
    dev->state.period_s = period_s;
    dev->state.freq_hz = 1.0f / period_s;
    dev->state.set_period_calls++;
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_freq_hz(bsp_pwm_dev_t *dev, float freq_hz)
{
    if (!isfinite(freq_hz) || freq_hz <= 0.0f)
        return BSP_ERR_INVALID_ARG;
    return bsp_pwm_set_period_s(dev, 1.0f / freq_hz);
}

const mock_pwm_state_t *mock_bsp_pwm_state(const bsp_pwm_dev_t *dev)
{
    return dev != NULL ? &dev->state : NULL;
}

/* SPI 桩 */
struct bsp_spi_dev
{
    bsp_spi_bus_t bus;
    bsp_spi_xfer_mode_t mode;
};

static struct bsp_spi_dev s_spi_devs[8];
static uint8_t s_spi_count;

bsp_spi_dev_t *bsp_spi_open(const bsp_spi_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_SPI_MAX || s_spi_count >= 8u)
        return NULL;
    struct bsp_spi_dev *dev = &s_spi_devs[s_spi_count++];
    dev->bus = cfg->bus;
    dev->mode = cfg->mode;
    return dev;
}

bsp_status_t bsp_spi_set_mode(bsp_spi_dev_t *dev, bsp_spi_xfer_mode_t mode)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    dev->mode = mode;
    return BSP_OK;
}

bsp_status_t bsp_spi_transmit(bsp_spi_dev_t *dev, const uint8_t *tx, uint16_t len)
{
    return (dev != NULL && tx != NULL && len > 0u) ? BSP_OK : BSP_ERR_INVALID_ARG;
}

bsp_status_t bsp_spi_receive(bsp_spi_dev_t *dev, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    memset(rx, 0, len);
    return BSP_OK;
}

bsp_status_t bsp_spi_transceive(bsp_spi_dev_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || tx == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    memset(rx, 0, len);
    return BSP_OK;
}

/* GPIO 桩 */
static bool mock_gpio_valid(bsp_gpio_pin_t pin)
{
    return pin != BSP_GPIO_PIN_NONE &&
           BSP_PIN_PORT(pin) < BSP_GPIO_PORT_MAX &&
           BSP_PIN_NUM(pin) < 16u;
}

bsp_status_t bsp_gpio_write(bsp_gpio_pin_t pin, bool high)
{
    if (!mock_gpio_valid(pin))
        return BSP_ERR_INVALID_ARG;
    s_gpio_levels[BSP_PIN_PORT(pin)][BSP_PIN_NUM(pin)] = high;
    return BSP_OK;
}

bsp_status_t bsp_gpio_toggle(bsp_gpio_pin_t pin)
{
    if (!mock_gpio_valid(pin))
        return BSP_ERR_INVALID_ARG;
    bool *lvl = &s_gpio_levels[BSP_PIN_PORT(pin)][BSP_PIN_NUM(pin)];
    *lvl = !(*lvl);
    return BSP_OK;
}

bool bsp_gpio_read(bsp_gpio_pin_t pin)
{
    if (!mock_gpio_valid(pin))
        return false;
    return s_gpio_levels[BSP_PIN_PORT(pin)][BSP_PIN_NUM(pin)];
}

bsp_status_t bsp_gpio_register_exti(bsp_gpio_pin_t pin, bsp_gpio_exti_cb_t cb, void *ctx)
{
    (void)cb;
    (void)ctx;
    return mock_gpio_valid(pin) ? BSP_OK : BSP_ERR_INVALID_ARG;
}

void mock_bsp_gpio_set_level(bsp_gpio_pin_t pin, bool high)
{
    if (mock_gpio_valid(pin))
        s_gpio_levels[BSP_PIN_PORT(pin)][BSP_PIN_NUM(pin)] = high;
}

bool mock_bsp_gpio_get_level(bsp_gpio_pin_t pin)
{
    return bsp_gpio_read(pin);
}

/* ADC 桩 */
bsp_adc_dev_t *bsp_adc_open(const bsp_adc_cfg_t *cfg)
{
    if (cfg == NULL || cfg->unit == 0u || cfg->unit >= BSP_ADC_MAX ||
        cfg->channel >= 20u || s_adc_count >= 8u)
        return NULL;
    struct bsp_adc_dev *dev = &s_adc_devs[s_adc_count++];
    dev->unit = cfg->unit;
    dev->channel = cfg->channel;
    return dev;
}

bsp_status_t bsp_adc_calibrate(bsp_adc_unit_t unit)
{
    return (unit > 0u && unit < BSP_ADC_MAX) ? BSP_OK : BSP_ERR_INVALID_ARG;
}

bsp_status_t bsp_adc_read(bsp_adc_dev_t *dev, uint16_t *value_out)
{
    if (dev == NULL || value_out == NULL)
        return BSP_ERR_INVALID_ARG;
    *value_out = s_adc_values[dev->unit][dev->channel];
    return BSP_OK;
}

void mock_bsp_adc_set_value(bsp_adc_unit_t unit, uint8_t channel, uint16_t raw_value)
{
    if (unit > 0u && unit < BSP_ADC_MAX && channel < 20u)
        s_adc_values[unit][channel] = raw_value;
}

/* TIM 桩 */
bsp_status_t bsp_tim_start_it(uint8_t timer_id, uint32_t freq_hz, bsp_tim_cb_t cb, void *ctx)
{
    (void)freq_hz;
    (void)ctx;
    return (timer_id > 0u && cb != NULL) ? BSP_OK : BSP_ERR_INVALID_ARG;
}

bsp_status_t bsp_tim_stop_it(uint8_t timer_id)
{
    return (timer_id > 0u) ? BSP_OK : BSP_ERR_INVALID_ARG;
}
