/**
 * @file main.c
 * @brief MSPM0G3507 裸机启动入口：完成时钟与外设初始化后依次调用 jf_app_init 与周期 jf_app_loop。
 */

#include "ti_msp_dl_config.h"

__attribute__((weak)) void jf_app_init(void)
{
}

__attribute__((weak)) void jf_app_loop(void)
{
}

int main(void)
{
    SYSCFG_DL_init();
    DL_SYSCTL_disableSleepOnExit();

    /* GPIOA/GPIOB 共用 GROUP1 中断，提前使能并配置次高优先级以支持编码器等 EXTI 输入。 */
    NVIC_ClearPendingIRQ(GPIOA_INT_IRQn);
    NVIC_ClearPendingIRQ(GPIOB_INT_IRQn);
    NVIC_SetPriority(GPIOA_INT_IRQn, 1u);
    NVIC_SetPriority(GPIOB_INT_IRQn, 1u);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);

    jf_app_init();

    for (;;)
        jf_app_loop();
}
