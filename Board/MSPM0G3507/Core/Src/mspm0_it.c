/**
 * @file mspm0_it.c
 * @brief MSPM0G3507 裸机中断向量统一派发入口。
 */

#include "mspm0_board_internal.h"
#include "bsp_fault.h"

void HardFault_Handler(void);
void NMI_Handler(void);
void SysTick_Handler(void);
void GROUP1_IRQHandler(void);
void TIMG0_IRQHandler(void);
void TIMA1_IRQHandler(void);
void TIMG8_IRQHandler(void);
void TIMG12_IRQHandler(void);
void SPI0_IRQHandler(void);
void SPI1_IRQHandler(void);
void ADC0_IRQHandler(void);
void ADC1_IRQHandler(void);

void HardFault_Handler(void)
{
    __disable_irq();
    bsp_fault_trigger(BSP_FAULT_HARDFAULT, 0u);
    for (;;)
    {
    }
}

void NMI_Handler(void)
{
    __disable_irq();
    for (;;)
    {
    }
}

void SysTick_Handler(void)
{
    jf_mspm0_systick_isr();
}

#ifdef UART1_INST_IRQHandler
void UART1_INST_IRQHandler(void);
void UART1_INST_IRQHandler(void)
{
    jf_mspm0_uart_isr(BSP_UART_1);
}
#endif

#ifdef UART2_INST_IRQHandler
void UART2_INST_IRQHandler(void);
void UART2_INST_IRQHandler(void)
{
    jf_mspm0_uart_isr(BSP_UART_2);
}
#endif

#ifdef UART3_INST_IRQHandler
void UART3_INST_IRQHandler(void);
void UART3_INST_IRQHandler(void)
{
    jf_mspm0_uart_isr(BSP_UART_3);
}
#endif

void GROUP1_IRQHandler(void)
{
    for (;;)
    {
        switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1))
        {
        case DL_INTERRUPT_GROUP1_IIDX_GPIOA:
            jf_mspm0_gpio_port_isr(GPIOA);
            break;
        case DL_INTERRUPT_GROUP1_IIDX_GPIOB:
            jf_mspm0_gpio_port_isr(GPIOB);
            break;
        default:
            return;
        }
    }
}

void TIMG0_IRQHandler(void)  { jf_mspm0_tim_isr(1u); }
void TIMA1_IRQHandler(void)  { jf_mspm0_tim_isr(2u); }
void TIMG8_IRQHandler(void)  { jf_mspm0_tim_isr(3u); }
void TIMG12_IRQHandler(void) { jf_mspm0_tim_isr(4u); }
void SPI0_IRQHandler(void)   { jf_mspm0_spi_isr(BSP_SPI_1); }
void SPI1_IRQHandler(void)   { jf_mspm0_spi_isr(BSP_SPI_2); }
void ADC0_IRQHandler(void)   { jf_mspm0_adc_stream_isr(BSP_ADC_1); }
void ADC1_IRQHandler(void)   { jf_mspm0_adc_stream_isr(BSP_ADC_2); }
