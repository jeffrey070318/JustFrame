# 轮腿平衡步兵双板底盘节点构建配置（显式源码清单 + 热路径数值精度保护）

option(BI_CHASSIS_WITH_GIMBAL "底盘带云台整车负载构型（0=纯底盘, 1=整车带云台）" OFF)
option(BI_ENABLE_REFEREE_UI "启用裁判系统自定义 UI 页面" ON)
set(BI_BALANCE_MODEL "6" CACHE STRING "平衡控制模型：6=6DOF 多项式 LQR, 10=10DOF 稀疏 LQR + 高度横滚 MPC")
set(BI_SPRING_PRESET "0" CACHE STRING "辅助弹簧预设：0=GAS_200N, 1=COIL_30, 2=COIL_35")
set(BI_WHEEL_POWER_MODE "1" CACHE STRING "轮功率控制模式：0=关闭, 1=监测, 2=限功率")

set(BI_CHASSIS_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/chassis_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol/board_protocol.cpp"
)

target_sources(${JF_FIRMWARE_TARGET} PRIVATE ${BI_CHASSIS_SOURCES})

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/../data"
)

target_compile_definitions(${JF_FIRMWARE_TARGET} PRIVATE
    BI_CHASSIS_WITH_GIMBAL=$<BOOL:${BI_CHASSIS_WITH_GIMBAL}>
    BI_ENABLE_REFEREE_UI=$<BOOL:${BI_ENABLE_REFEREE_UI}>
    BI_BALANCE_MODEL=${BI_BALANCE_MODEL}
    BI_SPRING_PRESET=${BI_SPRING_PRESET}
    BI_WHEEL_POWER_MODE=${BI_WHEEL_POWER_MODE}
)

# 6DOF 底盘热路径保持严格 IEEE754 浮点顺序，Debug 下仍启用 -O2 满足 1 kHz 实时预算
set_property(SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/chassis_controller.cpp"
    APPEND PROPERTY COMPILE_OPTIONS -O2 -fno-fast-math -ffp-contract=off
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
