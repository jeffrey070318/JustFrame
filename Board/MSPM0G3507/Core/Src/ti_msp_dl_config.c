/* 由 tools/board_gen.py 根据 board.json 自动生成，请勿手工修改。 */
#include "ti_msp_dl_config.h"

static void SYSCFG_DL_initPower(void)
{
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_TimerA_reset(TIMA0);
    DL_TimerG_reset(TIMG6);
    DL_TimerG_reset(TIMG7);
    DL_I2C_reset(I2C0);
    DL_I2C_reset(I2C1);
    DL_UART_Main_reset(UART0);
    DL_UART_Main_reset(UART1);
    DL_UART_Main_reset(UART2);
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_TimerA_enablePower(TIMA0);
    DL_TimerG_enablePower(TIMG6);
    DL_TimerG_enablePower(TIMG7);
    DL_I2C_enablePower(I2C0);
    DL_I2C_enablePower(I2C1);
    DL_UART_Main_enablePower(UART0);
    DL_UART_Main_enablePower(UART1);
    DL_UART_Main_enablePower(UART2);
    delay_cycles(POWER_STARTUP_DELAY);
}

static void SYSCFG_DL_GPIO_init(void)
{
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM1, IOMUX_PINCM1_PF_TIMA0_CCP0);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_0);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM2, IOMUX_PINCM2_PF_TIMA0_CCP1);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_1);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM4, IOMUX_PINCM4_PF_TIMG6_CCP0);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_29);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM59, IOMUX_PINCM59_PF_TIMG7_CCP0);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_26);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM3, IOMUX_PINCM3_PF_I2C0_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM6, IOMUX_PINCM6_PF_I2C0_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_enableHiZ(IOMUX_PINCM3);
    DL_GPIO_enableHiZ(IOMUX_PINCM6);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM16, IOMUX_PINCM16_PF_I2C1_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM15, IOMUX_PINCM15_PF_I2C1_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_enableHiZ(IOMUX_PINCM16);
    DL_GPIO_enableHiZ(IOMUX_PINCM15);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM22, IOMUX_PINCM22_PF_UART0_RX);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM19, IOMUX_PINCM19_PF_UART1_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM20, IOMUX_PINCM20_PF_UART1_RX);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM32, IOMUX_PINCM32_PF_UART2_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM47, IOMUX_PINCM47_PF_UART2_RX);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM50);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_22);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_22);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM56);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_25);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_25);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM57);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_26);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_26);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM30);
    DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_13);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_13);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM33, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM36, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM37, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM49, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM39);
    DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_17);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_17);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM38);
    DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_16);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_16);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM17);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_4);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_4);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM13);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_1);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_1);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM34, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM35, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM48, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM51, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM44);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_18);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_18);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM43);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_17);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_17);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM45);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_19);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_19);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM52, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_setLowerPinsPolarity(GPIOA, DL_GPIO_PIN_12_EDGE_RISE_FALL | DL_GPIO_PIN_13_EDGE_RISE_FALL);
    DL_GPIO_setUpperPinsPolarity(GPIOB, DL_GPIO_PIN_20_EDGE_RISE_FALL | DL_GPIO_PIN_23_EDGE_RISE_FALL);
    DL_GPIO_clearInterruptStatus(GPIOA, DL_GPIO_PIN_12 | DL_GPIO_PIN_13);
    DL_GPIO_enableInterrupt(GPIOA, DL_GPIO_PIN_12 | DL_GPIO_PIN_13);
    DL_GPIO_clearInterruptStatus(GPIOB, DL_GPIO_PIN_20 | DL_GPIO_PIN_23);
    DL_GPIO_enableInterrupt(GPIOB, DL_GPIO_PIN_20 | DL_GPIO_PIN_23);
}

static const DL_SYSCTL_SYSPLLConfig g_syspll_cfg = {
    .inputFreq   = DL_SYSCTL_SYSPLL_INPUT_FREQ_32_48_MHZ,
    .rDivClk2x   = 3,
    .rDivClk1    = 0,
    .rDivClk0    = 0,
    .enableCLK2x = DL_SYSCTL_SYSPLL_CLK2X_ENABLE,
    .enableCLK1  = DL_SYSCTL_SYSPLL_CLK1_DISABLE,
    .enableCLK0  = DL_SYSCTL_SYSPLL_CLK0_DISABLE,
    .sysPLLMCLK  = DL_SYSCTL_SYSPLL_MCLK_CLK2X,
    .sysPLLRef   = DL_SYSCTL_SYSPLL_REF_SYSOSC,
    .qDiv        = 4,
    .pDiv        = DL_SYSCTL_SYSPLL_PDIV_1,
};

static bool SysctlVerifyPll(void)
{
    DL_SYSCTL_setFCCPeriods(DL_SYSCTL_FCC_TRIG_CNT_01);
    DL_SYSCTL_configFCC(DL_SYSCTL_FCC_TRIG_TYPE_RISE_RISE,
        DL_SYSCTL_FCC_TRIG_SOURCE_LFCLK, DL_SYSCTL_FCC_CLOCK_SOURCE_SYSPLLCLK2X);
    uint32_t timeout = 0U;
    DL_SYSCTL_startFCC();
    while ((DL_SYSCTL_isFCCDone() == 0U) && (timeout++ < 65U)) {
        delay_cycles(977U);
    }
    uint32_t pll_cnt = DL_SYSCTL_readFCC();

    DL_SYSCTL_configFCC(DL_SYSCTL_FCC_TRIG_TYPE_RISE_RISE,
        DL_SYSCTL_FCC_TRIG_SOURCE_LFCLK, DL_SYSCTL_FCC_CLOCK_SOURCE_SYSOSC);
    timeout = 0U;
    DL_SYSCTL_startFCC();
    while ((DL_SYSCTL_isFCCDone() == 0U) && (timeout++ < 65U)) {
        delay_cycles(977U);
    }
    uint32_t osc_cnt = DL_SYSCTL_readFCC();
    if (osc_cnt == 0U) {
        return false;
    }
    uint32_t ratio = (pll_cnt * FLOAT_TO_INT_SCALE) / osc_cnt;
    return (ratio > FCC_LOWER_BOUND) && (ratio < FCC_UPPER_BOUND);
}

static void SYSCFG_DL_SYSCTL_init(void)
{
    DL_SYSCTL_setBORThreshold(DL_SYSCTL_BOR_THRESHOLD_LEVEL_0);
    DL_SYSCTL_setFlashWaitState(DL_SYSCTL_FLASH_WAIT_STATE_2);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_configSYSPLL((DL_SYSCTL_SYSPLLConfig *) &g_syspll_cfg);

    /* 有界重试防锁死：若 PLL 异常无法锁定，回落 32 MHz SYSOSC 保证 SWD 随时可连。 */
    bool pll_locked = false;
    for (uint8_t attempt = 0U; attempt < 8U; ++attempt) {
        if (SysctlVerifyPll()) {
            pll_locked = true;
            break;
        }
        DL_SYSCTL_disableSYSPLL();
        DL_SYSCTL_enableSYSPLL();
        uint32_t wait = 0U;
        while (((DL_SYSCTL_getClockStatus() & SYSCTL_CLKSTATUS_SYSPLLGOOD_MASK) !=
                DL_SYSCTL_CLK_STATUS_SYSPLL_GOOD) && (wait++ < 100000U)) {
        }
    }
    if (!pll_locked) {
        DL_SYSCTL_disableSYSPLL();
        return;
    }

    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_2);
    DL_SYSCTL_setMCLKSource(SYSOSC, HSCLK, DL_SYSCTL_HSCLK_SOURCE_SYSPLL);
    const uint32_t ready_mask = DL_SYSCTL_CLK_STATUS_SYSPLL_GOOD |
                                DL_SYSCTL_CLK_STATUS_HSCLK_GOOD |
                                DL_SYSCTL_CLK_STATUS_LFOSC_GOOD;
    uint32_t clk_wait = 0U;
    while (((DL_SYSCTL_getClockStatus() & ready_mask) != ready_mask) &&
           (clk_wait++ < 100000U)) {
    }
}

static void SYSCFG_DL_PWM_TIMA0_init(void)
{
    static const DL_TimerA_ClockConfig clk_cfg = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 0U,
    };
    static const DL_TimerA_PWMConfig pwm_cfg = {
        .pwmMode = DL_TIMER_PWM_MODE_EDGE_ALIGN,
        .period = 4000U,
        .isTimerWithFourCC = true,
        .startTimer = DL_TIMER_STOP,
    };
    DL_TimerA_setClockConfig(TIMA0, (DL_TimerA_ClockConfig *) &clk_cfg);
    DL_TimerA_initPWMMode(TIMA0, (DL_TimerA_PWMConfig *) &pwm_cfg);
    DL_TimerA_setCounterControl(TIMA0, DL_TIMER_CZC_CCCTL0_ZCOND, DL_TIMER_CAC_CCCTL0_ACOND, DL_TIMER_CLC_CCCTL0_LCOND);
    DL_TimerA_setCaptureCompareOutCtl(TIMA0, DL_TIMER_CC_OCTL_INIT_VAL_LOW,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED, DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        DL_TIMER_CC_0_INDEX);
    DL_TimerA_setCaptCompUpdateMethod(TIMA0, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_0_INDEX);
    DL_TimerA_setCaptureCompareValue(TIMA0, 4000, DL_TIMER_CC_0_INDEX);
    DL_TimerA_setCaptureCompareOutCtl(TIMA0, DL_TIMER_CC_OCTL_INIT_VAL_LOW,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED, DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        DL_TIMER_CC_1_INDEX);
    DL_TimerA_setCaptCompUpdateMethod(TIMA0, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_1_INDEX);
    DL_TimerA_setCaptureCompareValue(TIMA0, 4000, DL_TIMER_CC_1_INDEX);
    DL_TimerA_enableClock(TIMA0);
    DL_TimerA_setCCPDirection(TIMA0, DL_TIMER_CC0_OUTPUT | DL_TIMER_CC1_OUTPUT);
}
static void SYSCFG_DL_PWM_TIMG6_init(void)
{
    static const DL_TimerG_ClockConfig clk_cfg = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 24U,
    };
    static const DL_TimerG_PWMConfig pwm_cfg = {
        .pwmMode = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP,
        .period = 64000U,
        .isTimerWithFourCC = false,
        .startTimer = DL_TIMER_STOP,
    };
    DL_TimerG_setClockConfig(TIMG6, (DL_TimerG_ClockConfig *) &clk_cfg);
    DL_TimerG_initPWMMode(TIMG6, (DL_TimerG_PWMConfig *) &pwm_cfg);
    DL_TimerG_setCounterControl(TIMG6, DL_TIMER_CZC_CCCTL0_ZCOND, DL_TIMER_CAC_CCCTL0_ACOND, DL_TIMER_CLC_CCCTL0_LCOND);
    DL_TimerG_setCaptureCompareOutCtl(TIMG6, DL_TIMER_CC_OCTL_INIT_VAL_LOW,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED, DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptCompUpdateMethod(TIMG6, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(TIMG6, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_enableClock(TIMG6);
    DL_TimerG_setCCPDirection(TIMG6, DL_TIMER_CC0_OUTPUT);
}
static void SYSCFG_DL_PWM_TIMG7_init(void)
{
    static const DL_TimerG_ClockConfig clk_cfg = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 24U,
    };
    static const DL_TimerG_PWMConfig pwm_cfg = {
        .pwmMode = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP,
        .period = 64000U,
        .isTimerWithFourCC = false,
        .startTimer = DL_TIMER_STOP,
    };
    DL_TimerG_setClockConfig(TIMG7, (DL_TimerG_ClockConfig *) &clk_cfg);
    DL_TimerG_initPWMMode(TIMG7, (DL_TimerG_PWMConfig *) &pwm_cfg);
    DL_TimerG_setCounterControl(TIMG7, DL_TIMER_CZC_CCCTL0_ZCOND, DL_TIMER_CAC_CCCTL0_ACOND, DL_TIMER_CLC_CCCTL0_LCOND);
    DL_TimerG_setCaptureCompareOutCtl(TIMG7, DL_TIMER_CC_OCTL_INIT_VAL_LOW,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED, DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptCompUpdateMethod(TIMG7, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(TIMG7, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_enableClock(TIMG7);
    DL_TimerG_setCCPDirection(TIMG7, DL_TIMER_CC0_OUTPUT);
}
static void SYSCFG_DL_OLED_I2C_init(void)
{
    static const DL_I2C_ClockConfig clk_cfg = {
        .clockSel = DL_I2C_CLOCK_BUSCLK,
        .divideRatio = DL_I2C_CLOCK_DIVIDE_1,
    };
    DL_I2C_setClockConfig(I2C0, (DL_I2C_ClockConfig *) &clk_cfg);
    DL_I2C_setAnalogGlitchFilterPulseWidth(I2C0, DL_I2C_ANALOG_GLITCH_FILTER_WIDTH_50NS);
    DL_I2C_enableAnalogGlitchFilter(I2C0);
    DL_I2C_resetControllerTransfer(I2C0);
    DL_I2C_setTimerPeriod(I2C0, 39U);
    DL_I2C_setControllerTXFIFOThreshold(I2C0, DL_I2C_TX_FIFO_LEVEL_EMPTY);
    DL_I2C_setControllerRXFIFOThreshold(I2C0, DL_I2C_RX_FIFO_LEVEL_BYTES_1);
    DL_I2C_enableControllerClockStretching(I2C0);
    DL_I2C_enableController(I2C0);
}
static void SYSCFG_DL_MPU_I2C_init(void)
{
    static const DL_I2C_ClockConfig clk_cfg = {
        .clockSel = DL_I2C_CLOCK_BUSCLK,
        .divideRatio = DL_I2C_CLOCK_DIVIDE_1,
    };
    DL_I2C_setClockConfig(I2C1, (DL_I2C_ClockConfig *) &clk_cfg);
    DL_I2C_setAnalogGlitchFilterPulseWidth(I2C1, DL_I2C_ANALOG_GLITCH_FILTER_WIDTH_50NS);
    DL_I2C_enableAnalogGlitchFilter(I2C1);
    DL_I2C_resetControllerTransfer(I2C1);
    DL_I2C_setTimerPeriod(I2C1, 9U);
    DL_I2C_setControllerTXFIFOThreshold(I2C1, DL_I2C_TX_FIFO_LEVEL_EMPTY);
    DL_I2C_setControllerRXFIFOThreshold(I2C1, DL_I2C_RX_FIFO_LEVEL_BYTES_1);
    DL_I2C_enableControllerClockStretching(I2C1);
    DL_I2C_enableController(I2C1);
}
static void SYSCFG_DL_UART1_init(void)
{
    static const DL_UART_Main_ClockConfig clk_cfg = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    static const DL_UART_Main_Config uart_cfg = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };
    DL_UART_Main_setClockConfig(UART0, (DL_UART_Main_ClockConfig *) &clk_cfg);
    DL_UART_Main_init(UART0, (DL_UART_Main_Config *) &uart_cfg);
    DL_UART_Main_setOversampling(UART0, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART0, 21U, 45U);
    DL_UART_Main_enableInterrupt(UART0,
        DL_UART_MAIN_INTERRUPT_BREAK_ERROR |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_NOISE_ERROR |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR |
        DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    DL_UART_Main_enableDMAReceiveEvent(UART0, DL_UART_DMA_INTERRUPT_RX);
    DL_UART_Main_enableDMATransmitEvent(UART0);
    DL_UART_Main_enableFIFOs(UART0);
    DL_UART_Main_setRXFIFOThreshold(UART0, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART0, DL_UART_TX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setRXInterruptTimeout(UART0, 15U);
    DL_UART_Main_enable(UART0);
}
static void SYSCFG_DL_UART2_init(void)
{
    static const DL_UART_Main_ClockConfig clk_cfg = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    static const DL_UART_Main_Config uart_cfg = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };
    DL_UART_Main_setClockConfig(UART1, (DL_UART_Main_ClockConfig *) &clk_cfg);
    DL_UART_Main_init(UART1, (DL_UART_Main_Config *) &uart_cfg);
    DL_UART_Main_setOversampling(UART1, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART1, 21U, 45U);
    DL_UART_Main_enableInterrupt(UART1,
        DL_UART_MAIN_INTERRUPT_BREAK_ERROR |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_NOISE_ERROR |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR |
        DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    DL_UART_Main_enableDMAReceiveEvent(UART1, DL_UART_DMA_INTERRUPT_RX);
    DL_UART_Main_enableDMATransmitEvent(UART1);
    DL_UART_Main_enableFIFOs(UART1);
    DL_UART_Main_setRXFIFOThreshold(UART1, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART1, DL_UART_TX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setRXInterruptTimeout(UART1, 15U);
    DL_UART_Main_enable(UART1);
}
static void SYSCFG_DL_UART3_init(void)
{
    static const DL_UART_Main_ClockConfig clk_cfg = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    static const DL_UART_Main_Config uart_cfg = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };
    DL_UART_Main_setClockConfig(UART2, (DL_UART_Main_ClockConfig *) &clk_cfg);
    DL_UART_Main_init(UART2, (DL_UART_Main_Config *) &uart_cfg);
    DL_UART_Main_setOversampling(UART2, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART2, 21U, 45U);
    DL_UART_Main_enableInterrupt(UART2,
        DL_UART_MAIN_INTERRUPT_BREAK_ERROR |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_NOISE_ERROR |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR |
        DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    DL_UART_Main_enableDMAReceiveEvent(UART2, DL_UART_DMA_INTERRUPT_RX);
    DL_UART_Main_enableDMATransmitEvent(UART2);
    DL_UART_Main_enableFIFOs(UART2);
    DL_UART_Main_setRXFIFOThreshold(UART2, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART2, DL_UART_TX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setRXInterruptTimeout(UART2, 15U);
    DL_UART_Main_enable(UART2);
}

static void SYSCFG_DL_DMA_init(void)
{
    {
        static const DL_DMA_Config rx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_INCREMENT,
            .srcIncrement = DL_DMA_ADDR_UNCHANGED,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART0_RX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        static const DL_DMA_Config tx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_UNCHANGED,
            .srcIncrement = DL_DMA_ADDR_INCREMENT,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART0_TX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        DL_DMA_initChannel(DMA, 0U, (DL_DMA_Config *) &rx_cfg);
        DL_DMA_initChannel(DMA, 1U, (DL_DMA_Config *) &tx_cfg);
    }
    {
        static const DL_DMA_Config rx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_INCREMENT,
            .srcIncrement = DL_DMA_ADDR_UNCHANGED,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART1_RX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        static const DL_DMA_Config tx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_UNCHANGED,
            .srcIncrement = DL_DMA_ADDR_INCREMENT,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART1_TX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        DL_DMA_initChannel(DMA, 2U, (DL_DMA_Config *) &rx_cfg);
        DL_DMA_initChannel(DMA, 3U, (DL_DMA_Config *) &tx_cfg);
    }
    {
        static const DL_DMA_Config rx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_INCREMENT,
            .srcIncrement = DL_DMA_ADDR_UNCHANGED,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART2_RX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        static const DL_DMA_Config tx_cfg = {
            .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
            .extendedMode = DL_DMA_NORMAL_MODE,
            .destIncrement = DL_DMA_ADDR_UNCHANGED,
            .srcIncrement = DL_DMA_ADDR_INCREMENT,
            .destWidth = DL_DMA_WIDTH_BYTE,
            .srcWidth = DL_DMA_WIDTH_BYTE,
            .trigger = DMA_UART2_TX_TRIG,
            .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        };
        DL_DMA_initChannel(DMA, 4U, (DL_DMA_Config *) &rx_cfg);
        DL_DMA_initChannel(DMA, 5U, (DL_DMA_Config *) &tx_cfg);
    }
}

SYSCONFIG_WEAK void SYSCFG_DL_init(void)
{
    SYSCFG_DL_initPower();
    SYSCFG_DL_GPIO_init();
    SYSCFG_DL_SYSCTL_init();
    SYSCFG_DL_PWM_TIMA0_init();
    SYSCFG_DL_PWM_TIMG6_init();
    SYSCFG_DL_PWM_TIMG7_init();
    SYSCFG_DL_OLED_I2C_init();
    SYSCFG_DL_MPU_I2C_init();
    SYSCFG_DL_UART1_init();
    SYSCFG_DL_UART2_init();
    SYSCFG_DL_UART3_init();
    SYSCFG_DL_DMA_init();
}
