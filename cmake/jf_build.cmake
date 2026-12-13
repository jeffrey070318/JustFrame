# JustFrame 公共构建辅助函数

# 统一配置固件产物名称，并在链接后输出体积统计及 .hex/.bin
function(jf_configure_firmware_outputs target_name output_name)
    if(NOT TARGET ${target_name})
        message(FATAL_ERROR "找不到固件目标：${target_name}，请确认板卡 CMakeLists.txt 已定义 JF_FIRMWARE_TARGET")
    endif()

    set_target_properties(${target_name} PROPERTIES
        OUTPUT_NAME "${output_name}"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    )

    if(DEFINED CMAKE_SIZE AND NOT CMAKE_SIZE STREQUAL "")
        set(_jf_size_cmd COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target_name}>)
    else()
        set(_jf_size_cmd)
    endif()

    if(DEFINED CMAKE_OBJCOPY AND NOT CMAKE_OBJCOPY STREQUAL "")
        add_custom_command(TARGET ${target_name} POST_BUILD
            ${_jf_size_cmd}
            COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${target_name}> "${CMAKE_BINARY_DIR}/${output_name}.hex"
            COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${target_name}> "${CMAKE_BINARY_DIR}/${output_name}.bin"
            COMMENT "生成固件产物 ${output_name}.hex / ${output_name}.bin"
            VERBATIM
        )
        set_property(TARGET ${target_name} APPEND PROPERTY ADDITIONAL_CLEAN_FILES
            "${CMAKE_BINARY_DIR}/${output_name}.hex"
            "${CMAKE_BINARY_DIR}/${output_name}.bin"
        )
    endif()
endfunction()
