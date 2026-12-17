# 主机单元测试入口（通过 cmake --preset host-tests 调用）

add_subdirectory("${CMAKE_SOURCE_DIR}/Common" "${CMAKE_BINARY_DIR}/common")

# 主机内存 BSP 桩库，供 Device 驱动自动化测试使用
add_library(jf_mock_bsp STATIC
    mock_bsp/mock_bsp.c
)
target_include_directories(jf_mock_bsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/mock_bsp"
)
target_compile_definitions(jf_mock_bsp PRIVATE JF_HOST_TEST=1)
target_compile_options(jf_mock_bsp PRIVATE -Wall -Wextra -Werror)
target_link_libraries(jf_mock_bsp PUBLIC jf_bsp_api)

function(jf_add_host_test test_name source_file)
    add_executable(${test_name} ${source_file})
    target_compile_definitions(${test_name} PRIVATE JF_HOST_TEST=1)
    target_compile_options(${test_name} PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(${test_name} PRIVATE jf_common jf_mock_bsp m)
    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

jf_add_host_test(framework_smoke test_framework_smoke.c)
jf_add_host_test(topic_bus       test_topic_bus.c)
jf_add_host_test(daemon          test_daemon.c)
jf_add_host_test(event_bus       test_event_bus.c)
jf_add_host_test(bitstream       test_bitstream.c)
jf_add_host_test(dji_motor       test_dji_motor.c)
jf_add_host_test(dm_motor        test_dm_motor.c)
jf_add_host_test(buzzer          test_buzzer.c)
jf_add_host_test(remote          test_remote.c)
jf_add_host_test(referee         test_referee.c)
jf_add_host_test(power_and_aux   test_power_and_aux.c)
jf_add_host_test(imu             test_imu.c)
jf_add_host_test(controller      test_controller.c)
jf_add_host_test(algorithm       test_algorithm.c)
jf_add_host_test(f103_devices    test_f103_devices.c)
