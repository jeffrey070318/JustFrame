# Common 共享底座：显式维护源码清单，禁止使用 GLOB_RECURSE 静默纳管文件

set(JF_COMMON_SOURCES
    System/TopicBus/topic_bus.c
    System/Daemon/daemon.c
    System/EventBus/event_bus.c
    Debug/vofa.c
    Device/Motor/Dji/dji_motor.c
    Device/Motor/Dm/dm_motor.c
    Device/Indicator/Buzzer/buzzer.c
    Device/Indicator/Ws2812/ws2812.c
    Device/Referee/dji_crc.c
    Device/Referee/referee.c
    Device/Remote/Dbus/dbus.c
    Device/Remote/Sbus/sbus.c
    Device/Remote/Vt13/vt13.c
    Device/Power/Supercap/supercap.c
    Device/Imu/Hipnuc/hipnuc.c
    Device/Imu/Lpms/lpms.c
    Device/Imu/Bmi088/bmi088.c
)

set(JF_COMMON_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/Debug"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/Dji"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/Dm"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator/Buzzer"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator/Ws2812"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Referee"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/Dbus"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/Sbus"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/Vt13"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Power/Supercap"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Imu/Hipnuc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Imu/Lpms"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Imu/Bmi088"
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
