cmake_minimum_required(VERSION 3.22)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Windows 下多模块头文件目录较多，统一启用响应文件避免命令行超长截断
set(CMAKE_C_USE_RESPONSE_FILE_FOR_INCLUDES ON)
set(CMAKE_CXX_USE_RESPONSE_FILE_FOR_INCLUDES ON)

project(JustFrame LANGUAGES C CXX ASM)

include(cmake/jf_build.cmake)

# 平台无关 BSP 接口契约目标（纯 C 头文件，零 HAL 依赖，板卡实现层与共享层共同依赖）
add_library(jf_bsp_api INTERFACE)
target_include_directories(jf_bsp_api INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/Common/BSP"
)

option(JF_BUILD_HOST_TESTS "仅构建主机单元测试（跳过嵌入式固件目标）" OFF)

if(JF_BUILD_HOST_TESTS)
    jf_sync_clangd_config()
    enable_testing()
    add_subdirectory(tests)
    return()
endif()

# 通过 ACTIVE_ROBOT 与 ACTIVE_NODE 选择目标兵种节点（如 template / minimal）
if(NOT DEFINED ACTIVE_ROBOT OR ACTIVE_ROBOT STREQUAL "" OR
   NOT DEFINED ACTIVE_NODE OR ACTIVE_NODE STREQUAL "")
    message(FATAL_ERROR
        "未指定 ACTIVE_ROBOT 或 ACTIVE_NODE。请使用 CMakePresets.json 中的预设，"
        "或传入 -DACTIVE_ROBOT=<兵种> -DACTIVE_NODE=<节点>。")
endif()

set(JF_NODE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Robot/${ACTIVE_ROBOT}/${ACTIVE_NODE}")
set(JF_NODE_META "${JF_NODE_DIR}/node.cmake")
if(NOT EXISTS "${JF_NODE_META}")
    message(FATAL_ERROR "找不到节点声明文件：${JF_NODE_META}")
endif()

include("${JF_NODE_META}")

if(NOT DEFINED JF_TARGET_BOARD OR JF_TARGET_BOARD STREQUAL "")
    message(FATAL_ERROR "${JF_NODE_META} 必须定义 JF_TARGET_BOARD")
endif()

set(JF_BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Board/${JF_TARGET_BOARD}")
if(NOT EXISTS "${JF_BOARD_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "找不到目标板卡构建文件：${JF_BOARD_DIR}/CMakeLists.txt")
endif()

jf_sync_clangd_config()

if(NOT DEFINED JF_FIRMWARE_NAME OR JF_FIRMWARE_NAME STREQUAL "")
    set(JF_FIRMWARE_NAME "jf_${ACTIVE_ROBOT}_${ACTIVE_NODE}")
endif()

message(STATUS "[JF] Robot    : ${ACTIVE_ROBOT}/${ACTIVE_NODE}")
message(STATUS "[JF] Board    : ${JF_TARGET_BOARD}")
message(STATUS "[JF] Build    : ${CMAKE_BUILD_TYPE}")
message(STATUS "[JF] Firmware : ${JF_FIRMWARE_NAME}")

# 三层装配顺序：顶层创建固件目标 -> 板级底座 -> 共享底座 -> 兵种节点
add_executable(${CMAKE_PROJECT_NAME})
set(JF_FIRMWARE_TARGET ${CMAKE_PROJECT_NAME})

add_subdirectory("${JF_BOARD_DIR}" "${CMAKE_BINARY_DIR}/board")
add_subdirectory(Common)
add_subdirectory("${JF_NODE_DIR}" "${CMAKE_BINARY_DIR}/node")

jf_configure_firmware_outputs(${JF_FIRMWARE_TARGET} "${JF_FIRMWARE_NAME}")
