# DM_MC02_H723 标准板级构建：接入 CubeMX 生成规则、板级 BSP 实现并导出 jf_board_iface

add_subdirectory(cmake/stm32cubemx)

# 显式维护板级 BSP 与 USB CDC 源码清单，禁止使用 GLOB_RECURSE
set(JF_BOARD_BSP_SOURCES
    BSP/bsp_dcache.c
    BSP/bsp_dwt.c
    BSP/bsp_gpio.c
    BSP/bsp_pwm.c
    BSP/bsp_can.c
    BSP/bsp_uart.c
    BSP/bsp_spi.c
    BSP/bsp_i2c.c
    BSP/bsp_usb.c
    BSP/bsp_flash.c
    BSP/bsp_encoder.c
    USB_DEVICE/App/usb_device.c
    USB_DEVICE/App/usbd_desc.c
    USB_DEVICE/App/usbd_cdc_if.c
    USB_DEVICE/Target/usbd_conf.c
)

add_library(USB_Device_Library OBJECT
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
)
target_include_directories(USB_Device_Library PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/App"
    "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/Target"
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc"
)
target_link_libraries(USB_Device_Library PUBLIC stm32cubemx)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${JF_BOARD_BSP_SOURCES})

# 导出中性板级接口目标（含板载引脚表与芯片数学库），供 Common 与兵种节点统一链接
add_library(jf_board_iface INTERFACE)
target_compile_definitions(jf_board_iface INTERFACE
    JF_USE_FREERTOS=1
    BOARD_ENABLE_USB_CDC=1
    BOARD_USB_DEVICE_OWNED_BY_APP=1
)
target_include_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP"
    "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/App"
    "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/Target"
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Include"
)
target_link_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC"
)
target_link_libraries(jf_board_iface INTERFACE
    jf_bsp_api
    stm32cubemx
    USB_Device_Library
    arm_cortexM7lfdp_math
    m
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    jf_board_iface
    USB_Device_Library
)

# 启用 newlib-nano 浮点格式化支持，方便调试与串口日志输出
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "SHELL:-u _printf_float")
