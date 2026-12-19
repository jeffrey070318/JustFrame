/**
 * @file bsp_adc.c
 * @brief MSPM0G3507 轮询式 12 位 ADC 驱动（ADC0/ADC1），支持按需上电、切通道丢弃首采与均值滤波。
 */

#include "bsp_adc.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"
#include "ti_msp_dl_config.h"

#define MSPM0_ADC_POOL_SIZE       8u
#define MSPM0_ADC_MAX_CHANNELS    16u
#define MSPM0_ADC_DEFAULT_DUMMY   1u
#define MSPM0_ADC_DEFAULT_AVERAGE 2u
#define MSPM0_ADC_SAMPLE_TICKS    40u
#define MSPM0_ADC_POLL_TIMEOUT_US 2000u

typedef struct
{
    ADC12_Regs *regs;
    bool initialized;
} adc_unit_hw_t;

struct bsp_adc_dev
{
    adc_unit_hw_t *unit_hw;
    uint32_t chan_sel;
    uint8_t dummy_reads;
    uint8_t average_samples;
};

static adc_unit_hw_t s_adc_units[2] = {
    {.regs = ADC0, .initialized = false},
    {.regs = ADC1, .initialized = false},
};

static struct bsp_adc_dev s_adc_pool[MSPM0_ADC_POOL_SIZE];
static uint8_t s_adc_count;

static adc_unit_hw_t *adc_resolve_unit(bsp_adc_unit_t unit)
{
    switch (unit)
    {
    case BSP_ADC_1: return &s_adc_units[0];
    case BSP_ADC_2: return &s_adc_units[1];
    default:        return NULL;
    }
}

static bool adc_resolve_channel(uint8_t channel, uint32_t *chan_sel)
{
    static const uint32_t s_chan_map[MSPM0_ADC_MAX_CHANNELS] = {
        DL_ADC12_INPUT_CHAN_0,  DL_ADC12_INPUT_CHAN_1,  DL_ADC12_INPUT_CHAN_2,
        DL_ADC12_INPUT_CHAN_3,  DL_ADC12_INPUT_CHAN_4,  DL_ADC12_INPUT_CHAN_5,
        DL_ADC12_INPUT_CHAN_6,  DL_ADC12_INPUT_CHAN_7,  DL_ADC12_INPUT_CHAN_8,
        DL_ADC12_INPUT_CHAN_9,  DL_ADC12_INPUT_CHAN_10, DL_ADC12_INPUT_CHAN_11,
        DL_ADC12_INPUT_CHAN_12, DL_ADC12_INPUT_CHAN_13, DL_ADC12_INPUT_CHAN_14,
        DL_ADC12_INPUT_CHAN_15,
    };
    if (channel >= MSPM0_ADC_MAX_CHANNELS)
        return false;
    *chan_sel = s_chan_map[channel];
    return true;
}

static void adc_ensure_init(adc_unit_hw_t *hw)
{
    if (hw->initialized)
        return;

    ADC12_Regs *regs = hw->regs;
    DL_ADC12_reset(regs);
    DL_ADC12_enablePower(regs);
    delay_cycles(POWER_STARTUP_DELAY);

    /* MSPM0G3507 上 ADC0/ADC1 位于 PD0，80 MHz 主频下 ULPCLK 为 40 MHz，8 分频得 5 MHz 采样时钟。 */
    const DL_ADC12_ClockConfig clk_cfg = {
        .clockSel = DL_ADC12_CLOCK_ULPCLK,
        .freqRange = (CPUCLK_FREQ >= 64000000u) ? DL_ADC12_CLOCK_FREQ_RANGE_32_TO_40
                                                : DL_ADC12_CLOCK_FREQ_RANGE_24_TO_32,
        .divideRatio = DL_ADC12_CLOCK_DIVIDE_8,
    };
    DL_ADC12_setClockConfig(regs, &clk_cfg);
    DL_ADC12_setPowerDownMode(regs, DL_ADC12_POWER_DOWN_MODE_MANUAL);
    DL_ADC12_initSingleSample(regs, DL_ADC12_REPEAT_MODE_DISABLED, DL_ADC12_SAMPLING_SOURCE_AUTO,
                              DL_ADC12_TRIG_SRC_SOFTWARE, DL_ADC12_SAMP_CONV_RES_12_BIT,
                              DL_ADC12_SAMP_CONV_DATA_FORMAT_UNSIGNED);
    DL_ADC12_setSampleTime0(regs, MSPM0_ADC_SAMPLE_TICKS);
    hw->initialized = true;
}

static bool adc_sample_once(ADC12_Regs *regs, uint16_t *value_out)
{
    DL_ADC12_clearInterruptStatus(regs, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_enableConversions(regs);
    DL_ADC12_startConversion(regs);

    const uint64_t start_us = bsp_dwt_now_us();
    while (DL_ADC12_getRawInterruptStatus(regs, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED) == 0u)
    {
        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= MSPM0_ADC_POLL_TIMEOUT_US)
        {
            DL_ADC12_disableConversions(regs);
            return false;
        }
    }

    *value_out = DL_ADC12_getMemResult(regs, DL_ADC12_MEM_IDX_0);
    DL_ADC12_clearInterruptStatus(regs, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    return true;
}

bsp_adc_dev_t *bsp_adc_open(const bsp_adc_cfg_t *cfg)
{
    uint32_t chan_sel = 0u;
    if (cfg == NULL || s_adc_count >= MSPM0_ADC_POOL_SIZE ||
        !adc_resolve_channel(cfg->channel, &chan_sel))
        return NULL;

    adc_unit_hw_t *hw = adc_resolve_unit(cfg->unit);
    if (hw == NULL)
        return NULL;

    adc_ensure_init(hw);

    struct bsp_adc_dev *dev = &s_adc_pool[s_adc_count++];
    memset(dev, 0, sizeof(*dev));
    dev->unit_hw = hw;
    dev->chan_sel = chan_sel;
    dev->dummy_reads = (cfg->dummy_reads == 0u) ? MSPM0_ADC_DEFAULT_DUMMY : cfg->dummy_reads;
    dev->average_samples =
        (cfg->average_samples == 0u) ? MSPM0_ADC_DEFAULT_AVERAGE : cfg->average_samples;
    return dev;
}

bsp_status_t bsp_adc_calibrate(bsp_adc_unit_t unit)
{
    adc_unit_hw_t *hw = adc_resolve_unit(unit);
    if (hw == NULL)
        return BSP_ERR_UNSUPPORTED;

    /* MSPM0 ADC12 无阻塞式软件校准流程，确保外设已上电初始化即可。 */
    adc_ensure_init(hw);
    return BSP_OK;
}

bsp_status_t bsp_adc_read(bsp_adc_dev_t *dev, uint16_t *value_out)
{
    if (dev == NULL || dev->unit_hw == NULL || value_out == NULL)
        return BSP_ERR_INVALID_ARG;

    ADC12_Regs *regs = dev->unit_hw->regs;

    /* MSPM0 硬件要求修改 MEMCTL 前必须关闭 ENC 位，切通道后重新使能转换。 */
    DL_ADC12_disableConversions(regs);
    DL_ADC12_configConversionMem(regs, DL_ADC12_MEM_IDX_0, dev->chan_sel,
                                 DL_ADC12_REFERENCE_VOLTAGE_VDDA,
                                 DL_ADC12_SAMPLE_TIMER_SOURCE_SCOMP0,
                                 DL_ADC12_AVERAGING_MODE_DISABLED,
                                 DL_ADC12_BURN_OUT_SOURCE_DISABLED,
                                 DL_ADC12_TRIGGER_MODE_AUTO_NEXT,
                                 DL_ADC12_WINDOWS_COMP_MODE_DISABLED);

    uint16_t sample = 0u;
    for (uint8_t i = 0u; i < dev->dummy_reads; ++i)
    {
        if (!adc_sample_once(regs, &sample))
            return BSP_ERR_TIMEOUT;
    }

    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < dev->average_samples; ++i)
    {
        if (!adc_sample_once(regs, &sample))
            return BSP_ERR_TIMEOUT;
        sum += sample;
    }

    *value_out = (uint16_t)(sum / dev->average_samples);
    return BSP_OK;
}
