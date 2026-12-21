/**
 * @file bsp_adc_stream.c
 * @brief MSPM0G3507 定时器事件触发 + ADC0/ADC1 + DMA 通道 6 高速等间隔采样流实现。
 *
 * 占用事件通道 1（FPUB_0 -> FSUB_0）与空闲 DMA 通道 6（UART0~2 占用通道 0~5）；
 * 默认使用 TIMG8（trigger_timer_id = 0 或 3），亦可选 TIMG0(1)/TIMA1(2)/TIMG12(4)。
 */

#include "bsp_adc_stream.h"
#include <stddef.h>
#include <string.h>
#include "mspm0_board_internal.h"

#define MSPM0_STREAM_DMA_CH         6u
#define MSPM0_STREAM_EVT_CHAN_ID    1u
#define MSPM0_STREAM_DEFAULT_TIM_ID 3u
#define MSPM0_STREAM_MAX_HZ         1000000u

typedef struct
{
    uint8_t timer_id;
    GPTIMER_Regs *regs;
    bool is_pd1;
    bool is_32bit;
} stream_tim_hw_t;

struct bsp_adc_stream_dev
{
    bsp_adc_unit_t unit;
    ADC12_Regs *adc;
    IRQn_Type adc_irqn;
    uint8_t dma_trig;
    uint32_t chan_sel;
    const stream_tim_hw_t *tim;
    DL_TIMER_CLOCK_DIVIDE tim_div;
    uint8_t tim_psc;
    uint32_t tim_period;
    uint32_t sample_hz;
    uint32_t actual_hz;
    bsp_adc_stream_mode_t mode;
    bsp_adc_stream_cb_t cb;
    void *ctx;
    uint16_t *buf;
    uint16_t buf_len;
    uint8_t active_half;
    bool open;
    volatile bool running;
};

static const stream_tim_hw_t s_tim_hw[] = {
    {.timer_id = 1u, .regs = TIMG0,  .is_pd1 = false, .is_32bit = false},
    {.timer_id = 2u, .regs = TIMA1,  .is_pd1 = true,  .is_32bit = false},
    {.timer_id = 3u, .regs = TIMG8,  .is_pd1 = false, .is_32bit = false},
    {.timer_id = 4u, .regs = TIMG12, .is_pd1 = true,  .is_32bit = true},
};

static const DL_TIMER_CLOCK_DIVIDE s_div_table[8] = {
    DL_TIMER_CLOCK_DIVIDE_1, DL_TIMER_CLOCK_DIVIDE_2,
    DL_TIMER_CLOCK_DIVIDE_3, DL_TIMER_CLOCK_DIVIDE_4,
    DL_TIMER_CLOCK_DIVIDE_5, DL_TIMER_CLOCK_DIVIDE_6,
    DL_TIMER_CLOCK_DIVIDE_7, DL_TIMER_CLOCK_DIVIDE_8,
};

static struct bsp_adc_stream_dev s_stream;

static const stream_tim_hw_t *mspm0_resolve_tim(uint8_t timer_id)
{
    for (size_t i = 0u; i < (sizeof(s_tim_hw) / sizeof(s_tim_hw[0])); ++i)
    {
        if (s_tim_hw[i].timer_id == timer_id)
            return &s_tim_hw[i];
    }
    return NULL;
}

static bool mspm0_resolve_adc_chan(uint8_t channel, uint32_t *chan_sel)
{
    static const uint32_t s_map[16] = {
        DL_ADC12_INPUT_CHAN_0,  DL_ADC12_INPUT_CHAN_1,  DL_ADC12_INPUT_CHAN_2,
        DL_ADC12_INPUT_CHAN_3,  DL_ADC12_INPUT_CHAN_4,  DL_ADC12_INPUT_CHAN_5,
        DL_ADC12_INPUT_CHAN_6,  DL_ADC12_INPUT_CHAN_7,  DL_ADC12_INPUT_CHAN_8,
        DL_ADC12_INPUT_CHAN_9,  DL_ADC12_INPUT_CHAN_10, DL_ADC12_INPUT_CHAN_11,
        DL_ADC12_INPUT_CHAN_12, DL_ADC12_INPUT_CHAN_13, DL_ADC12_INPUT_CHAN_14,
        DL_ADC12_INPUT_CHAN_15,
    };
    if (channel >= 16u)
        return false;
    *chan_sel = s_map[channel];
    return true;
}

static uint32_t mspm0_tim_clk_hz(const stream_tim_hw_t *tim)
{
    if (tim->is_pd1 || CPUCLK_FREQ < 64000000u)
        return CPUCLK_FREQ;
    return CPUCLK_FREQ / 2u;
}

static bool mspm0_calc_tim_div(const stream_tim_hw_t *tim, uint32_t sample_hz,
                               DL_TIMER_CLOCK_DIVIDE *div_out, uint8_t *psc_out,
                               uint32_t *period_out, uint32_t *actual_hz_out)
{
    if (sample_hz == 0u || sample_hz > MSPM0_STREAM_MAX_HZ)
        return false;

    const uint32_t bus_clk = mspm0_tim_clk_hz(tim);
    const uint32_t total_ticks = bus_clk / sample_hz;
    if (total_ticks < 2u)
        return false;

    if (tim->is_32bit)
    {
        *div_out = DL_TIMER_CLOCK_DIVIDE_1;
        *psc_out = 0u;
        *period_out = total_ticks - 1u;
        *actual_hz_out = bus_clk / total_ticks;
        return true;
    }

    const uint32_t min_div = (total_ticks + 65535u) / 65536u;
    uint32_t best_d = 1u;
    uint32_t best_psc = 1u;
    uint32_t best_prod = 0xFFFFFFFFu;
    for (uint32_t d = 1u; d <= 8u; ++d)
    {
        uint32_t psc_div = (min_div + d - 1u) / d;
        if (psc_div == 0u)
            psc_div = 1u;
        if (psc_div > 256u)
            continue;
        const uint32_t prod = d * psc_div;
        if (prod < best_prod)
        {
            best_prod = prod;
            best_d = d;
            best_psc = psc_div;
        }
    }
    if (best_prod == 0xFFFFFFFFu)
        return false;

    const uint32_t period_ticks = total_ticks / best_prod;
    if (period_ticks < 2u || period_ticks > 65536u)
        return false;

    *div_out = s_div_table[best_d - 1u];
    *psc_out = (uint8_t)(best_psc - 1u);
    *period_out = period_ticks - 1u;
    *actual_hz_out = bus_clk / (best_prod * period_ticks);
    return true;
}

static void mspm0_stop_hw(struct bsp_adc_stream_dev *dev)
{
    if (dev->tim != NULL)
    {
        DL_Timer_stopCounter(dev->tim->regs);
        DL_Timer_disableEvent(dev->tim->regs, DL_TIMER_EVENT_ROUTE_1, DL_TIMER_EVENT_ZERO_EVENT);
        DL_Timer_setPublisherChanID(dev->tim->regs, DL_TIMER_PUBLISHER_INDEX_0, 0u);
    }
    if (dev->adc != NULL)
    {
        DL_ADC12_disableConversions(dev->adc);
        DL_ADC12_disableDMA(dev->adc);
        DL_ADC12_disableDMATrigger(dev->adc, DL_ADC12_DMA_MEM0_RESULT_LOADED);
        DL_ADC12_disableInterrupt(dev->adc, DL_ADC12_INTERRUPT_DMA_DONE);
        DL_ADC12_clearInterruptStatus(dev->adc, DL_ADC12_INTERRUPT_DMA_DONE);
        DL_ADC12_setSubscriberChanID(dev->adc, 0u);
        NVIC_DisableIRQ(dev->adc_irqn);
    }
    DL_DMA_disableChannel(DMA, MSPM0_STREAM_DMA_CH);
    dev->running = false;
}

static void mspm0_arm_dma_half(struct bsp_adc_stream_dev *dev, uint16_t *dest, uint16_t count)
{
    DL_DMA_disableChannel(DMA, MSPM0_STREAM_DMA_CH);
    DL_DMA_setSrcAddr(DMA, MSPM0_STREAM_DMA_CH,
                      DL_ADC12_getMemResultAddress(dev->adc, DL_ADC12_MEM_IDX_0));
    DL_DMA_setDestAddr(DMA, MSPM0_STREAM_DMA_CH, (uint32_t)dest);
    DL_DMA_setTransferSize(DMA, MSPM0_STREAM_DMA_CH, count);
    DL_DMA_enableChannel(DMA, MSPM0_STREAM_DMA_CH);
}

bsp_adc_stream_dev_t *bsp_adc_stream_open(const bsp_adc_stream_cfg_t *cfg)
{
    if (cfg == NULL)
        return NULL;

    ADC12_Regs *adc = NULL;
    IRQn_Type irqn = ADC0_INT_IRQn;
    uint8_t dma_trig = DMA_ADC0_EVT_GEN_BD_TRIG;
    if (cfg->unit == BSP_ADC_1)
    {
        adc = ADC0;
        irqn = ADC0_INT_IRQn;
        dma_trig = DMA_ADC0_EVT_GEN_BD_TRIG;
    }
    else if (cfg->unit == BSP_ADC_2)
    {
        adc = ADC1;
        irqn = ADC1_INT_IRQn;
        dma_trig = DMA_ADC1_EVT_GEN_BD_TRIG;
    }
    else
    {
        return NULL;
    }

    uint32_t chan_sel = 0u;
    if (!mspm0_resolve_adc_chan(cfg->channel, &chan_sel))
        return NULL;

    const uint8_t tim_id = (cfg->trigger_timer_id == 0u)
                               ? MSPM0_STREAM_DEFAULT_TIM_ID
                               : cfg->trigger_timer_id;
    const stream_tim_hw_t *tim = mspm0_resolve_tim(tim_id);
    if (tim == NULL)
        return NULL;

    DL_TIMER_CLOCK_DIVIDE tim_div = DL_TIMER_CLOCK_DIVIDE_1;
    uint8_t tim_psc = 0u;
    uint32_t tim_period = 0u;
    uint32_t actual_hz = 0u;
    if (!mspm0_calc_tim_div(tim, cfg->sample_hz, &tim_div, &tim_psc, &tim_period, &actual_hz))
        return NULL;

    if (s_stream.running)
        mspm0_stop_hw(&s_stream);

    memset(&s_stream, 0, sizeof(s_stream));
    s_stream.unit = cfg->unit;
    s_stream.adc = adc;
    s_stream.adc_irqn = irqn;
    s_stream.dma_trig = dma_trig;
    s_stream.chan_sel = chan_sel;
    s_stream.tim = tim;
    s_stream.tim_div = tim_div;
    s_stream.tim_psc = tim_psc;
    s_stream.tim_period = tim_period;
    s_stream.sample_hz = cfg->sample_hz;
    s_stream.actual_hz = actual_hz;
    s_stream.mode = cfg->mode;
    s_stream.cb = cfg->cb;
    s_stream.ctx = cfg->ctx;
    s_stream.open = true;
    return &s_stream;
}

bsp_status_t bsp_adc_stream_start(bsp_adc_stream_dev_t *dev, uint16_t *buf, uint16_t buf_len)
{
    if (dev == NULL || !dev->open || buf == NULL || buf_len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode == BSP_ADC_STREAM_CONTINUOUS && (buf_len < 2u || (buf_len & 1u) != 0u))
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (dev->running)
        mspm0_stop_hw(dev);

    /* 复位并上电 ADC 与触发定时器。 */
    DL_ADC12_reset(dev->adc);
    DL_ADC12_enablePower(dev->adc);
    DL_Timer_reset(dev->tim->regs);
    DL_Timer_enablePower(dev->tim->regs);
    delay_cycles(POWER_STARTUP_DELAY);

    /* 配置 ADC12 为事件重复触发 + DMA 传输（40 MHz ULPCLK / 2 = 20 MHz 采样时钟）。 */
    const DL_ADC12_ClockConfig adc_clk = {
        .clockSel = DL_ADC12_CLOCK_ULPCLK,
        .freqRange = (CPUCLK_FREQ >= 64000000u) ? DL_ADC12_CLOCK_FREQ_RANGE_32_TO_40
                                                : DL_ADC12_CLOCK_FREQ_RANGE_24_TO_32,
        .divideRatio = DL_ADC12_CLOCK_DIVIDE_2,
    };
    DL_ADC12_setClockConfig(dev->adc, &adc_clk);
    DL_ADC12_setPowerDownMode(dev->adc, DL_ADC12_POWER_DOWN_MODE_MANUAL);
    DL_ADC12_initSingleSample(dev->adc, DL_ADC12_REPEAT_MODE_ENABLED,
                              DL_ADC12_SAMPLING_SOURCE_AUTO,
                              DL_ADC12_TRIG_SRC_EVENT,
                              DL_ADC12_SAMP_CONV_RES_12_BIT,
                              DL_ADC12_SAMP_CONV_DATA_FORMAT_UNSIGNED);
    DL_ADC12_configConversionMem(dev->adc, DL_ADC12_MEM_IDX_0, dev->chan_sel,
                                 DL_ADC12_REFERENCE_VOLTAGE_VDDA,
                                 DL_ADC12_SAMPLE_TIMER_SOURCE_SCOMP0,
                                 DL_ADC12_AVERAGING_MODE_DISABLED,
                                 DL_ADC12_BURN_OUT_SOURCE_DISABLED,
                                 DL_ADC12_TRIGGER_MODE_TRIGGER_NEXT,
                                 DL_ADC12_WINDOWS_COMP_MODE_DISABLED);
    DL_ADC12_setSampleTime0(dev->adc, (dev->sample_hz > 200000u) ? 6u : 24u);
    DL_ADC12_setSubscriberChanID(dev->adc, MSPM0_STREAM_EVT_CHAN_ID);
    DL_ADC12_setDMASamplesCnt(dev->adc, 1u);
    DL_ADC12_enableDMATrigger(dev->adc, DL_ADC12_DMA_MEM0_RESULT_LOADED);
    DL_ADC12_enableDMA(dev->adc);

    /* 配置 DMA 通道 6 为外设半字到内存自增传输（Basic 通道通过中断重载实现乒乓）。 */
    const DL_DMA_Config dma_cfg = {
        .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
        .extendedMode = DL_DMA_NORMAL_MODE,
        .destIncrement = DL_DMA_ADDR_INCREMENT,
        .srcIncrement = DL_DMA_ADDR_UNCHANGED,
        .destWidth = DL_DMA_WIDTH_HALF_WORD,
        .srcWidth = DL_DMA_WIDTH_HALF_WORD,
        .trigger = dev->dma_trig,
        .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
    };
    DL_DMA_initChannel(DMA, MSPM0_STREAM_DMA_CH, (DL_DMA_Config *)&dma_cfg);

    dev->buf = buf;
    dev->buf_len = buf_len;
    dev->active_half = 0u;
    const uint16_t first_cnt =
        (dev->mode == BSP_ADC_STREAM_CONTINUOUS) ? (uint16_t)(buf_len / 2u) : buf_len;
    mspm0_arm_dma_half(dev, buf, first_cnt);

    DL_ADC12_clearInterruptStatus(dev->adc, DL_ADC12_INTERRUPT_DMA_DONE);
    DL_ADC12_enableInterrupt(dev->adc, DL_ADC12_INTERRUPT_DMA_DONE);
    NVIC_ClearPendingIRQ(dev->adc_irqn);
    NVIC_SetPriority(dev->adc_irqn, 1u);
    NVIC_EnableIRQ(dev->adc_irqn);
    DL_ADC12_enableConversions(dev->adc);

    /* 配置触发定时器向事件通道 1 发布 ZERO 事件，最后启动计数。 */
    const DL_Timer_ClockConfig tim_clk = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = dev->tim_div,
        .prescale = dev->tim_psc,
    };
    const DL_Timer_TimerConfig tim_cfg = {
        .timerMode = DL_TIMER_TIMER_MODE_PERIODIC,
        .period = dev->tim_period,
        .startTimer = DL_TIMER_STOP,
        .genIntermInt = DL_TIMER_INTERM_INT_DISABLED,
        .counterVal = 0u,
    };
    DL_Timer_setClockConfig(dev->tim->regs, &tim_clk);
    DL_Timer_initTimerMode(dev->tim->regs, &tim_cfg);
    DL_Timer_enableClock(dev->tim->regs);
    DL_Timer_setPublisherChanID(dev->tim->regs, DL_TIMER_PUBLISHER_INDEX_0,
                                MSPM0_STREAM_EVT_CHAN_ID);
    DL_Timer_enableEvent(dev->tim->regs, DL_TIMER_EVENT_ROUTE_1, DL_TIMER_EVENT_ZERO_EVENT);

    dev->running = true;
    DL_Timer_startCounter(dev->tim->regs);
    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_adc_stream_stop(bsp_adc_stream_dev_t *dev)
{
    if (dev == NULL || !dev->open)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    mspm0_stop_hw(dev);
    __set_PRIMASK(primask);
    return BSP_OK;
}

uint32_t bsp_adc_stream_actual_hz(const bsp_adc_stream_dev_t *dev)
{
    if (dev == NULL || !dev->open)
        return 0u;
    return dev->actual_hz;
}

bool bsp_adc_stream_is_running(const bsp_adc_stream_dev_t *dev)
{
    if (dev == NULL || !dev->open)
        return false;
    return dev->running;
}

void jf_mspm0_adc_stream_isr(bsp_adc_unit_t unit)
{
    if (!s_stream.running || s_stream.unit != unit || s_stream.adc == NULL)
        return;

    for (;;)
    {
        const DL_ADC12_IIDX pending = DL_ADC12_getPendingInterrupt(s_stream.adc);
        if (pending == DL_ADC12_IIDX_DMA_DONE)
        {
            if (s_stream.mode == BSP_ADC_STREAM_CONTINUOUS)
            {
                const uint16_t half = (uint16_t)(s_stream.buf_len / 2u);
                const uint16_t *done_ptr =
                    (s_stream.active_half == 0u) ? s_stream.buf : (s_stream.buf + half);
                s_stream.active_half ^= 1u;
                uint16_t *next_ptr =
                    (s_stream.active_half == 0u) ? s_stream.buf : (s_stream.buf + half);
                mspm0_arm_dma_half(&s_stream, next_ptr, half);
                if (s_stream.cb != NULL)
                    s_stream.cb(done_ptr, half, s_stream.ctx);
                continue;
            }

            mspm0_stop_hw(&s_stream);
            if (s_stream.cb != NULL)
                s_stream.cb(s_stream.buf, s_stream.buf_len, s_stream.ctx);
            return;
        }
        return;
    }
}
