# MSPM0G3507（立创天猛星 Cortex-M0+）标准板级构建：自包含 TI DriverLib 子集与板级 BSP

set(JF_MSPM0_DRIVERS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Drivers")
set(JF_MSPM0_DRIVERLIB_A "${JF_MSPM0_DRIVERS_DIR}/ti/driverlib/lib/gcc/m0p/mspm0g1x0x_g3x0x/driverlib.a")

# 显式维护本板实际支持的 Core 与外设 BSP 源码清单
set(JF_BOARD_CORE_SOURCES
    startup_mspm0g350x_gcc.c
    Core/Src/ti_msp_dl_config.c
    Core/Src/main.c
    Core/Src/syscalls.c
    Core/Src/mspm0_it.c
)

set(JF_BOARD_BSP_SOURCES
    BSP/bsp_atomic_shim.c
    BSP/bsp_dcache.c
    BSP/bsp_dwt.c
    BSP/bsp_gpio.c
    BSP/bsp_uart.c
    BSP/bsp_i2c.c
    BSP/bsp_pwm.c
    BSP/bsp_tim.c
    BSP/bsp_adc.c
    BSP/bsp_adc_stream.c
    BSP/bsp_spi.c
    BSP/bsp_can.c
    BSP/bsp_usb.c
    BSP/bsp_flash.c
    BSP/bsp_encoder.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${JF_BOARD_CORE_SOURCES}
    ${JF_BOARD_BSP_SOURCES}
)

# 导出中性板级接口目标：MSPM0G3507 为 32 KB RAM 裸机底座，按小资源芯片收敛系统静态容量
add_library(jf_board_iface INTERFACE)
target_compile_definitions(jf_board_iface INTERFACE
    __MSPM0G3507__
    JF_USE_FREERTOS=0
    JF_TOPIC_BUS_MAX_TOPICS=8u
    JF_TOPIC_BUS_MAX_SUBSCRIBERS=16u
    JF_TOPIC_BUS_MAX_PAYLOAD_SIZE=64u
    JF_DAEMON_MAX_DEVS=16u
)
target_include_directories(jf_board_iface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc"
)
target_include_directories(jf_board_iface SYSTEM INTERFACE
    "${JF_MSPM0_DRIVERS_DIR}"
    "${JF_MSPM0_DRIVERS_DIR}/CMSIS/Core/Include"
)
target_link_libraries(jf_board_iface INTERFACE
    jf_bsp_api
    "${JF_MSPM0_DRIVERLIB_A}"
    m
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    jf_board_iface
)

# 输出链接映射表，并剔除 MSPM0 非主 Flash 特殊段以避免生成超大稀疏 .bin
set(JF_OBJCOPY_EXTRA_FLAGS
    -R .vtable -R .TrimTable -R .BCRConfig -R .BSLConfig -R .DataBank
    PARENT_SCOPE
)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "-Wl,-Map,${CMAKE_BINARY_DIR}/${JF_FIRMWARE_NAME}.map"
)
