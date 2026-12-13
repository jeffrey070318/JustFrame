# 主机单元测试入口（通过 cmake --preset host-tests 调用）

add_subdirectory("${CMAKE_SOURCE_DIR}/Common" "${CMAKE_BINARY_DIR}/common")

function(jf_add_host_test test_name source_file)
    add_executable(${test_name} ${source_file})
    target_compile_definitions(${test_name} PRIVATE JF_HOST_TEST=1)
    target_compile_options(${test_name} PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(${test_name} PRIVATE jf_common)
    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

jf_add_host_test(framework_smoke test_framework_smoke.c)
jf_add_host_test(topic_bus       test_topic_bus.c)
jf_add_host_test(daemon          test_daemon.c)
jf_add_host_test(event_bus       test_event_bus.c)
jf_add_host_test(bitstream       test_bitstream.c)
