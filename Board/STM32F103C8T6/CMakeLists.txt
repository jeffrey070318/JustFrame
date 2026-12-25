# STM32F103C8T6 标准板级构建：接入 CubeMX 生成规则、板级 BSP 实现并导出 jf_board_iface

add_subdirectory(cmake/stm32cubemx)

# 显式维护本板实际支持的外设 BSP 源码清单（未引出的 CAN/UART/SPI/I2C 不编入，误调在链接期即报错）
set(JF_BOARD_BSP_SOURCES
    BSP/bsp_dcache.c
    BSP/bsp_dwt.c
    BSP/bsp_gpio.c
    BSP/bsp_adc.c
    BSP/bsp_tim.c
    BSP/bsp_flash.c
    BSP/bsp_encoder.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${JF_BOARD_BSP_SOURCES})

# 导出中性板级接口目标；F103 仅 20 KB RAM，缩小 TopicBus/Daemon 默认静态容量以贴合小资源芯片
add_library(jf_board_iface INTERFACE)
target_compile_definitions(jf_board_iface INTERFACE
    JF_USE_FREERTOS=1
    JF_TOPIC_BUS_MAX_TOPICS=8u
    JF_TOPIC_BUS_MAX_SUBSCRIBERS=16u
    JF_TOPIC_BUS_MAX_PAYLOAD_SIZE=64u
    JF_DAEMON_MAX_DEVS=16u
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
