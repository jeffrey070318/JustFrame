# DJI_A_F427 参考模板节点构建配置

target_sources(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/app_main.cpp"
)

target_include_directories(${JF_FIRMWARE_TARGET} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(${JF_FIRMWARE_TARGET}
    jf_common
)
