/**
 * @file ad9833.h
 * @brief AD9833 SPI 16 位 DDS 波形发生器驱动（支持正弦/三角/方波、28 位频率字与 12 位相位设置）。
 */

#ifndef AD9833_H
#define AD9833_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    AD9833_WAVE_SINE = 0u,
    AD9833_WAVE_TRIANGLE,
    AD9833_WAVE_SQUARE
} ad9833_wave_t;

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_gpio_pin_t fsync_pin;
    double mclk_hz; /* 主晶振频率 [Hz]（0 时默认 25 MHz） */
} ad9833_cfg_t;

typedef struct
{
    ad9833_cfg_t cfg;
    bsp_spi_dev_t *spi;
    bool initialized;
} ad9833_t;

/* 纯公式换算：计算 28 位频率寄存器字与 12 位相位寄存器字。 */
uint32_t ad9833_calc_freq_word(double freq_hz, double mclk_hz);
uint16_t ad9833_calc_phase_word(float phase_deg);

bsp_status_t ad9833_init(ad9833_t *dev, const ad9833_cfg_t *cfg);
bsp_status_t ad9833_set_output(ad9833_t *dev, ad9833_wave_t wave, double freq_hz, float phase_deg);


#ifdef __cplusplus
}
#endif

#endif
