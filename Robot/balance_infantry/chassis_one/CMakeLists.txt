# 轮腿平衡步兵单板底盘单调节点（复用 chassis 核心，启用本地 UART5 遥控）

set(BI_CHASSIS_ONE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../chassis/chassis_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol/board_protocol.cpp"
)

target_sources(${JF_FIRMWARE_TARGET} PRIVATE ${BI_CHASSIS_ONE_SOURCES})

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../chassis"
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/../data"
)

target_compile_definitions(${JF_FIRMWARE_TARGET} PRIVATE
    BI_CHASSIS_WITH_GIMBAL=0
)

set_property(SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../chassis/chassis_controller.cpp"
    APPEND PROPERTY COMPILE_OPTIONS -O2 -fno-fast-math -ffp-contract=off
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
