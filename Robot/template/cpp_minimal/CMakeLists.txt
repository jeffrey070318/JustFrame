# C++17 模板示范节点构建配置：显式声明源码并链接 jf_common

target_sources(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
)

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
