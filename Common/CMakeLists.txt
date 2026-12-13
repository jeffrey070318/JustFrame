# Common 共享底座：显式维护源码清单，禁止使用 GLOB_RECURSE 静默纳管文件

set(JF_COMMON_SOURCES
    # 随底座模块迁入逐项追加
)

set(JF_COMMON_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/Device"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/TopicBus"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/EventBus"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/Daemon"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/DualBoard"
    "${CMAKE_CURRENT_SOURCE_DIR}/System/State"
    "${CMAKE_CURRENT_SOURCE_DIR}/Utils"
)

if(JF_COMMON_SOURCES)
    add_library(jf_common STATIC ${JF_COMMON_SOURCES})
    target_include_directories(jf_common PUBLIC ${JF_COMMON_INCLUDE_DIRS})
    target_link_libraries(jf_common PUBLIC jf_bsp_api)
    if(TARGET jf_board_iface)
        target_link_libraries(jf_common PUBLIC jf_board_iface)
    endif()
else()
    # 骨架初期无源码时降级为 INTERFACE 目标，保持下游链接契约一致
    add_library(jf_common INTERFACE)
    target_include_directories(jf_common INTERFACE ${JF_COMMON_INCLUDE_DIRS})
    target_link_libraries(jf_common INTERFACE jf_bsp_api)
    if(TARGET jf_board_iface)
        target_link_libraries(jf_common INTERFACE jf_board_iface)
    endif()
endif()
