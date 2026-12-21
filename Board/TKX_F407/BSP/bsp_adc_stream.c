/**
 * @file bsp_adc_stream.c
 * @brief TKX_F407（STM32F407VGTx）TIM2/TIM3 TRGO 触发 + ADC1 + DMA2_Stream4 高速等间隔采样流实现。
 *
 * 占用 DMA2_Stream4（Channel 0，与现有 SPI1/USART1/USART6 DMA 流无冲突）；
 * 默认使用 TIM3（trigger_timer_id = 0 或 3），亦可选 TIM2（trigger_timer_id = 2）。
 */

#include "bsp_adc_stream.h"
#include <stddef.h>
#include <string.h>
#include "adc.h"
#include "tim.h"

#define TKX_ADC_STREAM_DEFAULT_TIM 3u
#define TKX_ADC_STREAM_MAX_HZ      1000000u

struct bsp_adc_stream_dev
{
    ADC_HandleTypeDef *hadc;
    TIM_HandleTypeDef *htim;
    uint32_t hal_channel;
    uint32_t trig_sel;
    uint32_t sample_hz;
    uint32_t actual_hz;
    uint32_t psc_div;
    uint32_t arr_ticks;
    bsp_adc_stream_mode_t mode;
    bsp_adc_stream_cb_t cb;
    void *ctx;
    uint16_t *buf;
    uint16_t buf_len;
    bool open;
    volatile bool running;
};

static struct bsp_adc_stream_dev s_stream;
static DMA_HandleTypeDef s_hdma_adc1;

static bool tkx_adc_resolve_channel(uint8_t channel, uint32_t *hal_ch)
{
    static const uint32_t s_map[19] = {
        ADC_CHANNEL_0,  ADC_CHANNEL_1,  ADC_CHANNEL_2,  ADC_CHANNEL_3,
        ADC_CHANNEL_4,  ADC_CHANNEL_5,  ADC_CHANNEL_6,  ADC_CHANNEL_7,
        ADC_CHANNEL_8,  ADC_CHANNEL_9,  ADC_CHANNEL_10, ADC_CHANNEL_11,
        ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14, ADC_CHANNEL_15,
        ADC_CHANNEL_16, ADC_CHANNEL_17, ADC_CHANNEL_18,
    };
    if (channel >= 19u)
        return false;
    *hal_ch = s_map[channel];
    return true;
}

static uint32_t tkx_tim_apb1_clk_hz(void)
{
    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    return ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) ? (pclk1 * 2u) : pclk1;
}

static bool tkx_calc_tim_div(TIM_TypeDef *inst, uint32_t sample_hz,
                             uint32_t *psc_div_out, uint32_t *arr_ticks_out,
                             uint32_t *actual_hz_out)
{
    if (sample_hz == 0u || sample_hz > TKX_ADC_STREAM_MAX_HZ)
        return false;

    const uint32_t tclk = tkx_tim_apb1_clk_hz();
    const uint32_t total_ticks = tclk / sample_hz;
    if (total_ticks < 2u)
        return false;

    const uint32_t max_arr = (inst == TIM2) ? 0xFFFFFFFFu : 0xFFFFu;
    uint32_t psc_div = 1u;
    if (total_ticks > max_arr)
        psc_div = (total_ticks + max_arr) / (max_arr + 1u);
    if (psc_div > 65536u)
        return false;

    const uint32_t arr_ticks = total_ticks / psc_div;
    if (arr_ticks < 2u)
        return false;

    *psc_div_out = psc_div;
    *arr_ticks_out = arr_ticks;
    *actual_hz_out = tclk / (psc_div * arr_ticks);
    return true;
}

static uint32_t tkx_pick_sample_time(uint32_t sample_hz)
{
    /* ADC1 时钟 21 MHz，总转换时间 = (采样周期 + 12) / 21 MHz，按目标采样率自动权衡精度与带宽。 */
    if (sample_hz <= 50000u)
        return ADC_SAMPLETIME_84CYCLES;
    if (sample_hz <= 200000u)
        return ADC_SAMPLETIME_28CYCLES;
    if (sample_hz <= 500000u)
        return ADC_SAMPLETIME_15CYCLES;
    return ADC_SAMPLETIME_3CYCLES;
}

static void tkx_stop_hw(struct bsp_adc_stream_dev *dev)
{
    (void)HAL_TIM_Base_Stop(dev->htim);
    (void)HAL_ADC_Stop_DMA(dev->hadc);
    dev->running = false;
}

bsp_adc_stream_dev_t *bsp_adc_stream_open(const bsp_adc_stream_cfg_t *cfg)
{
    if (cfg == NULL || cfg->unit != BSP_ADC_1)
        return NULL;

    uint32_t hal_ch = 0u;
    if (!tkx_adc_resolve_channel(cfg->channel, &hal_ch))
        return NULL;

    const uint8_t tim_id = (cfg->trigger_timer_id == 0u)
                               ? TKX_ADC_STREAM_DEFAULT_TIM
                               : cfg->trigger_timer_id;
    TIM_HandleTypeDef *htim = NULL;
    uint32_t trig_sel = 0u;
    if (tim_id == 2u)
    {
        htim = &htim2;
        trig_sel = ADC_EXTERNALTRIGCONV_T2_TRGO;
    }
    else if (tim_id == 3u)
    {
        htim = &htim3;
        trig_sel = ADC_EXTERNALTRIGCONV_T3_TRGO;
    }
    else
    {
        return NULL;
    }

    uint32_t psc_div = 1u;
    uint32_t arr_ticks = 2u;
    uint32_t actual_hz = 0u;
    if (!tkx_calc_tim_div(htim->Instance, cfg->sample_hz, &psc_div, &arr_ticks, &actual_hz))
        return NULL;

    if (s_stream.running)
        tkx_stop_hw(&s_stream);

    memset(&s_stream, 0, sizeof(s_stream));
    s_stream.hadc = &hadc1;
    s_stream.htim = htim;
    s_stream.hal_channel = hal_ch;
    s_stream.trig_sel = trig_sel;
    s_stream.sample_hz = cfg->sample_hz;
    s_stream.actual_hz = actual_hz;
    s_stream.psc_div = psc_div;
    s_stream.arr_ticks = arr_ticks;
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

    if (dev->running)
        tkx_stop_hw(dev);

    __HAL_RCC_DMA2_CLK_ENABLE();

    s_hdma_adc1.Instance = DMA2_Stream4;
    s_hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    s_hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    s_hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    s_hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    s_hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    s_hdma_adc1.Init.Mode = (dev->mode == BSP_ADC_STREAM_CONTINUOUS) ? DMA_CIRCULAR : DMA_NORMAL;
    s_hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    s_hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    (void)HAL_DMA_DeInit(&s_hdma_adc1);
    if (HAL_DMA_Init(&s_hdma_adc1) != HAL_OK)
        return BSP_ERR_IO;

    __HAL_LINKDMA(dev->hadc, DMA_Handle, s_hdma_adc1);
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);

    dev->hadc->Init.ScanConvMode = DISABLE;
    dev->hadc->Init.ContinuousConvMode = DISABLE;
    dev->hadc->Init.DiscontinuousConvMode = DISABLE;
    dev->hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    dev->hadc->Init.ExternalTrigConv = dev->trig_sel;
    dev->hadc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
    dev->hadc->Init.NbrOfConversion = 1u;
    dev->hadc->Init.DMAContinuousRequests =
        (dev->mode == BSP_ADC_STREAM_CONTINUOUS) ? ENABLE : DISABLE;
    dev->hadc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(dev->hadc) != HAL_OK)
        return BSP_ERR_IO;

    ADC_ChannelConfTypeDef ch = {
        .Channel = dev->hal_channel,
        .Rank = 1u,
        .SamplingTime = tkx_pick_sample_time(dev->sample_hz),
    };
    if (HAL_ADC_ConfigChannel(dev->hadc, &ch) != HAL_OK)
        return BSP_ERR_IO;

    (void)HAL_TIM_Base_Stop_IT(dev->htim);
    __HAL_TIM_SET_PRESCALER(dev->htim, dev->psc_div - 1u);
    __HAL_TIM_SET_AUTORELOAD(dev->htim, dev->arr_ticks - 1u);
    dev->htim->Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(dev->htim, 0u);
    __HAL_TIM_CLEAR_FLAG(dev->htim, TIM_FLAG_UPDATE);

    TIM_MasterConfigTypeDef master = {
        .MasterOutputTrigger = TIM_TRGO_UPDATE,
        .MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE,
    };
    if (HAL_TIMEx_MasterConfigSynchronization(dev->htim, &master) != HAL_OK)
        return BSP_ERR_IO;

    dev->buf = buf;
    dev->buf_len = buf_len;
    dev->running = true;

    if (HAL_ADC_Start_DMA(dev->hadc, (uint32_t *)buf, buf_len) != HAL_OK)
    {
        dev->running = false;
        return BSP_ERR_IO;
    }

    if (HAL_TIM_Base_Start(dev->htim) != HAL_OK)
    {
        tkx_stop_hw(dev);
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

bsp_status_t bsp_adc_stream_stop(bsp_adc_stream_dev_t *dev)
{
    if (dev == NULL || !dev->open)
        return BSP_ERR_INVALID_ARG;

    tkx_stop_hw(dev);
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

void DMA2_Stream4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_adc1);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != s_stream.hadc || !s_stream.running ||
        s_stream.mode != BSP_ADC_STREAM_CONTINUOUS)
        return;

    if (s_stream.cb != NULL)
        s_stream.cb(s_stream.buf, (uint16_t)(s_stream.buf_len / 2u), s_stream.ctx);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != s_stream.hadc || !s_stream.running)
        return;

    if (s_stream.mode == BSP_ADC_STREAM_CONTINUOUS)
    {
        const uint16_t half = (uint16_t)(s_stream.buf_len / 2u);
        if (s_stream.cb != NULL)
            s_stream.cb(s_stream.buf + half, half, s_stream.ctx);
        return;
    }

    tkx_stop_hw(&s_stream);
    if (s_stream.cb != NULL)
        s_stream.cb(s_stream.buf, s_stream.buf_len, s_stream.ctx);
}
