# 轮腿平衡步兵云台节点构建配置

option(BI_SHOOT_LOADER_M2006 "拨盘电机选型（ON=M2006 CAN1 ID3，OFF=DM4310 CAN2 ID3）" ON)
option(BI_ENABLE_VISION_USB "启用 USB HS CDC 上位机视觉通信" ON)
option(BI_ENABLE_GIMBAL_SYSID "启用台架云台三阶段在线系统辨识（禁止用于比赛）" OFF)

set(BI_GIMBAL_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gimbal_node.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol/board_protocol.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol/vision_protocol.cpp"
)

target_sources(${JF_FIRMWARE_TARGET} PRIVATE ${BI_GIMBAL_SOURCES})

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/../protocol"
)

target_compile_definitions(${JF_FIRMWARE_TARGET} PRIVATE
    BI_SHOOT_LOADER_M2006=$<BOOL:${BI_SHOOT_LOADER_M2006}>
    BI_ENABLE_VISION_USB=$<BOOL:${BI_ENABLE_VISION_USB}>
    BI_ENABLE_GIMBAL_SYSID=$<BOOL:${BI_ENABLE_GIMBAL_SYSID}>
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
