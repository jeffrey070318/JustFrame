# DM_MC02_H723 标准板级构建：接入 CubeMX 生成规则、板级 BSP 实现并导出 jf_board_iface

add_subdirectory(cmake/stm32cubemx)

# 显式维护板级 BSP 源码清单，禁止使用 GLOB_RECURSE
set(JF_BOARD_BSP_SOURCES
    Bsp/bsp_dcache.c
    Bsp/bsp_dwt.c
    Bsp/bsp_gpio.c
    Bsp/bsp_pwm.c
    Bsp/bsp_can.c
    Bsp/bsp_uart.c
    Bsp/bsp_spi.c
    Bsp/bsp_i2c.c
    Bsp/bsp_usb.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${JF_BOARD_BSP_SOURCES})

# 导出中性板级接口目标（含板载引脚表与芯片数学库），供 Common 与兵种节点统一链接
add_library(jf_board_iface INTERFACE)
target_compile_definitions(jf_board_iface INTERFACE
    JF_USE_FREERTOS=1
)
target_include_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Include"
)
target_link_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC"
)
target_link_libraries(jf_board_iface INTERFACE
    jf_bsp_api
    stm32cubemx
    arm_cortexM7lfdp_math
    m
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    jf_board_iface
)

# 启用 newlib-nano 浮点格式化支持，方便调试与串口日志输出
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "SHELL:-u _printf_float")
