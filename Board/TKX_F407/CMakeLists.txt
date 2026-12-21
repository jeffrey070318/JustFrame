# TKX_F407（立创·梁山派·天空星，STM32F407VGTx）标准板级构建

add_subdirectory(cmake/stm32cubemx)

# 显式维护本板全部 BSP 实现清单（bxCAN / UART / SPI / I2C / PWM / ADC / TIM / GPIO / DWT / DCache / USB）
set(JF_BOARD_BSP_SOURCES
    BSP/bsp_dcache.c
    BSP/bsp_dwt.c
    BSP/bsp_gpio.c
    BSP/bsp_can.c
    BSP/bsp_uart.c
    BSP/bsp_spi.c
    BSP/bsp_i2c.c
    BSP/bsp_pwm.c
    BSP/bsp_adc.c
    BSP/bsp_adc_stream.c
    BSP/bsp_tim.c
    BSP/bsp_usb.c
    BSP/bsp_flash.c
    BSP/bsp_encoder.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${JF_BOARD_BSP_SOURCES})

add_library(jf_board_iface INTERFACE)
target_compile_definitions(jf_board_iface INTERFACE
    JF_USE_FREERTOS=1
)
target_include_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP"
)
target_link_libraries(jf_board_iface INTERFACE
    jf_bsp_api
    stm32cubemx
    m
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    jf_board_iface
)

# 启用 newlib-nano 浮点格式化支持，方便调试与串口日志输出
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "SHELL:-u _printf_float")
