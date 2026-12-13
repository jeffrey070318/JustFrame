# 主机单元测试入口（通过 cmake --preset host-tests 调用）

add_subdirectory("${CMAKE_SOURCE_DIR}/Common" "${CMAKE_BINARY_DIR}/common")

add_executable(test_framework_smoke
    test_framework_smoke.c
)

target_compile_definitions(test_framework_smoke PRIVATE
    JF_HOST_TEST=1
)

target_compile_options(test_framework_smoke PRIVATE
    -Wall -Wextra -Werror
)

target_link_libraries(test_framework_smoke PRIVATE
    jf_common
)

add_test(NAME framework_smoke COMMAND test_framework_smoke)
