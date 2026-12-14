# Common 共享底座：显式维护源码清单，禁止使用 GLOB_RECURSE 静默纳管文件

set(JF_COMMON_SOURCES
    System/TopicBus/topic_bus.c
    System/Daemon/daemon.c
    System/EventBus/event_bus.c
    Device/Motor/dji_motor.c
    Device/Motor/dm_motor.c
    Device/Indicator/buzzer.c
    Device/Indicator/ws2812.c
    Device/Referee/dji_crc.c
    Device/Referee/referee.c
    Device/Remote/dbus.c
    Device/Remote/sbus.c
    Device/Remote/vt13.c
    Device/Power/supercap.c
    Device/HostComm/vofa.c
    Device/Imu/hipnuc.c
    Device/Imu/lpms.c
    Device/Imu/bmi088.c
)

set(JF_COMMON_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Referee"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Power"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/HostComm"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Imu"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/TopicBus"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/Daemon"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/EventBus"
    "${CMAKE_CURRENT_SOURCE_DIR}/Utils"
)

add_library(jf_common STATIC ${JF_COMMON_SOURCES})
target_include_directories(jf_common PUBLIC ${JF_COMMON_INCLUDE_DIRS})
target_link_libraries(jf_common PUBLIC jf_bsp_api)
if(TARGET jf_board_iface)
    target_link_libraries(jf_common PUBLIC jf_board_iface)
endif()
