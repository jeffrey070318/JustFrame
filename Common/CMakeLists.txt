# Common 共享底座：显式维护源码清单，禁止使用 GLOB_RECURSE 静默纳管文件

set(JF_COMMON_SOURCES
    System/TopicBus/topic_bus.c
    System/Daemon/daemon.c
    System/EventBus/event_bus.c
    Debug/vofa.c
    Algorithm/Mahony/mahony.c
    Algorithm/Kalman/kalman.c
    Algorithm/VQF/vqf.c
    Algorithm/Kinematics/Mecanum/mecanum.c
    Algorithm/Kinematics/Omni4/omni4.c
    Algorithm/Kinematics/Omni3/omni3.c
    Algorithm/Kinematics/FiveBar/five_bar.c
    Controller/PID/pid.c
    Controller/SMC/smc.c
    Controller/LESO/leso.c
    Controller/Power/power_limit.c
    Device/Motor/DJI/dji_motor.c
    Device/Motor/DM/dm_motor.c
    Device/Motor/DC/dc_motor.c
    Device/Motor/Stepper28BYJ48/stepper_28byj48.c
    Device/Motor/ZDT/zdt_motor.c
    Device/Indicator/Buzzer/buzzer.c
    Device/Indicator/LED/led.c
    Device/Indicator/WS2812/ws2812.c
    Device/Input/Key/key.c
    Device/Display/OLED/oled.c
    Device/Sensor/Grayscale/grayscale.c
    Device/Sensor/TFminiPlus/tfmini_plus.c
    Device/Bluetooth/HC05/hc05.c
    Device/Referee/dji_crc.c
    Device/Referee/referee.c
    Device/Remote/DBUS/dbus.c
    Device/Remote/SBUS/sbus.c
    Device/Remote/VT13/vt13.c
    Device/Power/Supercap/supercap.c
    Device/IMU/Hipnuc/hipnuc.c
    Device/IMU/LPMS/lpms.c
    Device/IMU/BMI088/bmi088.c
    Device/IMU/DM/dm_imu.c
    Device/IMU/XR/xr_imu.c
)

set(JF_COMMON_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Mahony"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Kalman"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/VQF"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Kinematics/Mecanum"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Kinematics/Omni4"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Kinematics/Omni3"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Kinematics/FiveBar"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller/PID"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller/SMC"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller/LESO"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller/Power"
    "${CMAKE_CURRENT_SOURCE_DIR}/Debug"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/DJI"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/DM"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/DC"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/Stepper28BYJ48"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/ZDT"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator/Buzzer"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator/LED"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Indicator/WS2812"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Input/Key"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Display/OLED"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Sensor/Grayscale"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Sensor/TFminiPlus"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Bluetooth/HC05"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Referee"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/DBUS"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/SBUS"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/VT13"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/Power/Supercap"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/Hipnuc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/LPMS"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/BMI088"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/DM"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/XR"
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
