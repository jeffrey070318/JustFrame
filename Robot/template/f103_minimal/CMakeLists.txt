# STM32F103C8T6 最小参考节点构建配置

target_sources(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
)

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
