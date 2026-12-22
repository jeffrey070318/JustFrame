# JustFrame 公共构建辅助函数

# 生成根目录 .clangd：默认指向当前活跃预设的 compile_commands.json（覆盖 Common/ 与当前目标），
# 并为 build/ 下已配置的其他板卡、节点与主机测试目录按 PathMatch 分流，避免跨目录浏览误报。
function(jf_sync_clangd_config)
    if(NOT CMAKE_EXPORT_COMPILE_COMMANDS)
        return()
    endif()

    file(RELATIVE_PATH _jf_active_cdb "${CMAKE_SOURCE_DIR}" "${CMAKE_BINARY_DIR}")
    if(_jf_active_cdb MATCHES "^\\.\\.")
        file(TO_CMAKE_PATH "${CMAKE_BINARY_DIR}" _jf_active_cdb)
    endif()

    # 关闭 include-cleaner 误报：FreeRTOS.h 前置包含、board_cfg.h 宏别名与 CubeMX 聚合头均会触发假阳性
    set(_jf_clangd_content
        "# 由 CMake 配置自动生成，请勿手工提交\nCompileFlags:\n  CompilationDatabase: ${_jf_active_cdb}\nDiagnostics:\n  UnusedIncludes: None\n  ClangTidy:\n    Add:\n      - bugprone-*\n      - clang-analyzer-*\n    Remove:\n      - bugprone-easily-swappable-parameters\n      - bugprone-branch-clone\n      - bugprone-narrowing-conversions\n      - bugprone-implicit-widening-of-multiplication-result\n      - bugprone-reserved-identifier\n"
    )

    file(GLOB _jf_cdb_files LIST_DIRECTORIES FALSE
        "${CMAKE_SOURCE_DIR}/build/*/compile_commands.json"
    )
    list(SORT _jf_cdb_files)

    set(_jf_boards)
    set(_jf_robots)
    set(_jf_nodes)
    set(_jf_host_cdb "")
    set(_jf_host_is_debug FALSE)

    foreach(_jf_cdb_file IN LISTS _jf_cdb_files)
        get_filename_component(_jf_dir "${_jf_cdb_file}" DIRECTORY)
        file(RELATIVE_PATH _jf_rel_dir "${CMAKE_SOURCE_DIR}" "${_jf_dir}")
        if(_jf_rel_dir STREQUAL _jf_active_cdb)
            continue()
        endif()

        set(_jf_cache_file "${_jf_dir}/CMakeCache.txt")
        if(NOT EXISTS "${_jf_cache_file}")
            continue()
        endif()

        set(_jf_is_host FALSE)
        set(_jf_robot "")
        set(_jf_node "")
        set(_jf_build_type "")

        file(STRINGS "${_jf_cache_file}" _jf_cache_lines
            REGEX "^(ACTIVE_ROBOT|ACTIVE_NODE|JF_BUILD_HOST_TESTS|CMAKE_BUILD_TYPE):[^=]*=.+$"
        )
        foreach(_jf_line IN LISTS _jf_cache_lines)
            if(_jf_line MATCHES "^JF_BUILD_HOST_TESTS:[^=]*=(.+)$")
                if(CMAKE_MATCH_1)
                    set(_jf_is_host TRUE)
                endif()
            elseif(_jf_line MATCHES "^ACTIVE_ROBOT:[^=]*=(.+)$")
                set(_jf_robot "${CMAKE_MATCH_1}")
            elseif(_jf_line MATCHES "^ACTIVE_NODE:[^=]*=(.+)$")
                set(_jf_node "${CMAKE_MATCH_1}")
            elseif(_jf_line MATCHES "^CMAKE_BUILD_TYPE:[^=]*=(.+)$")
                set(_jf_build_type "${CMAKE_MATCH_1}")
            endif()
        endforeach()

        set(_jf_is_debug FALSE)
        if(_jf_build_type STREQUAL "Debug")
            set(_jf_is_debug TRUE)
        endif()

        if(_jf_is_host)
            if(NOT JF_BUILD_HOST_TESTS)
                if(_jf_host_cdb STREQUAL "" OR (NOT _jf_host_is_debug AND _jf_is_debug))
                    set(_jf_host_cdb "${_jf_rel_dir}")
                    set(_jf_host_is_debug "${_jf_is_debug}")
                endif()
            endif()
            continue()
        endif()

        if(_jf_robot STREQUAL "" OR _jf_node STREQUAL "")
            continue()
        endif()

        set(_jf_node_meta "${CMAKE_SOURCE_DIR}/Robot/${_jf_robot}/${_jf_node}/node.cmake")
        if(NOT EXISTS "${_jf_node_meta}")
            continue()
        endif()

        set(_jf_board "")
        file(STRINGS "${_jf_node_meta}" _jf_node_lines
            REGEX "^[ \t]*set\\([ \t]*JF_TARGET_BOARD[ \t]+"
        )
        foreach(_jf_nline IN LISTS _jf_node_lines)
            if(_jf_nline MATCHES "set\\([ \t]*JF_TARGET_BOARD[ \t]+\"?([A-Za-z0-9_.-]+)\"?[ \t]*\\)")
                set(_jf_board "${CMAKE_MATCH_1}")
                break()
            endif()
        endforeach()

        if(_jf_board STREQUAL "" OR NOT EXISTS "${CMAKE_SOURCE_DIR}/Board/${_jf_board}")
            continue()
        endif()

        if(JF_BUILD_HOST_TESTS OR NOT _jf_board STREQUAL "${JF_TARGET_BOARD}")
            if(NOT DEFINED _jf_board_cdb_${_jf_board})
                list(APPEND _jf_boards "${_jf_board}")
                set(_jf_board_cdb_${_jf_board} "${_jf_rel_dir}")
                set(_jf_board_dbg_${_jf_board} "${_jf_is_debug}")
            elseif(NOT _jf_board_dbg_${_jf_board} AND _jf_is_debug)
                set(_jf_board_cdb_${_jf_board} "${_jf_rel_dir}")
                set(_jf_board_dbg_${_jf_board} TRUE)
            endif()
        endif()

        if(JF_BUILD_HOST_TESTS OR NOT _jf_robot STREQUAL "${ACTIVE_ROBOT}")
            if(NOT DEFINED _jf_robot_cdb_${_jf_robot})
                list(APPEND _jf_robots "${_jf_robot}")
                set(_jf_robot_cdb_${_jf_robot} "${_jf_rel_dir}")
                set(_jf_robot_dbg_${_jf_robot} "${_jf_is_debug}")
            elseif(NOT _jf_robot_dbg_${_jf_robot} AND _jf_is_debug)
                set(_jf_robot_cdb_${_jf_robot} "${_jf_rel_dir}")
                set(_jf_robot_dbg_${_jf_robot} TRUE)
            endif()
        endif()

        if(JF_BUILD_HOST_TESTS OR
           NOT _jf_robot STREQUAL "${ACTIVE_ROBOT}" OR
           NOT _jf_node STREQUAL "${ACTIVE_NODE}")
            set(_jf_node_key "${_jf_robot}/${_jf_node}")
            if(NOT DEFINED _jf_node_cdb_${_jf_node_key})
                list(APPEND _jf_nodes "${_jf_node_key}")
                set(_jf_node_cdb_${_jf_node_key} "${_jf_rel_dir}")
                set(_jf_node_dbg_${_jf_node_key} "${_jf_is_debug}")
            elseif(NOT _jf_node_dbg_${_jf_node_key} AND _jf_is_debug)
                set(_jf_node_cdb_${_jf_node_key} "${_jf_rel_dir}")
                set(_jf_node_dbg_${_jf_node_key} TRUE)
            endif()
        endif()
    endforeach()

    list(SORT _jf_boards)
    list(SORT _jf_robots)
    list(SORT _jf_nodes)

    foreach(_jf_board IN LISTS _jf_boards)
        string(REGEX REPLACE "([.+])" "\\\\\\1" _jf_pat "Board/${_jf_board}")
        string(APPEND _jf_clangd_content
            "\n---\nIf:\n  PathMatch: '${_jf_pat}/.*'\nCompileFlags:\n  CompilationDatabase: ${_jf_board_cdb_${_jf_board}}\n"
        )
    endforeach()

    # 兵种级规则先于节点级规则，确保 protocol/ 等共享目录命中且具体节点可精确覆写
    foreach(_jf_robot IN LISTS _jf_robots)
        string(REGEX REPLACE "([.+])" "\\\\\\1" _jf_pat "Robot/${_jf_robot}")
        string(APPEND _jf_clangd_content
            "\n---\nIf:\n  PathMatch: '${_jf_pat}/.*'\nCompileFlags:\n  CompilationDatabase: ${_jf_robot_cdb_${_jf_robot}}\n"
        )
    endforeach()

    foreach(_jf_node_key IN LISTS _jf_nodes)
        string(REGEX REPLACE "([.+])" "\\\\\\1" _jf_pat "Robot/${_jf_node_key}")
        string(APPEND _jf_clangd_content
            "\n---\nIf:\n  PathMatch: '${_jf_pat}/.*'\nCompileFlags:\n  CompilationDatabase: ${_jf_node_cdb_${_jf_node_key}}\n"
        )
    endforeach()

    if(NOT _jf_host_cdb STREQUAL "")
        string(APPEND _jf_clangd_content
            "\n---\nIf:\n  PathMatch: 'tests/.*'\nCompileFlags:\n  CompilationDatabase: ${_jf_host_cdb}\n"
        )
    endif()

    set(_jf_clangd_path "${CMAKE_SOURCE_DIR}/.clangd")
    if(EXISTS "${_jf_clangd_path}")
        file(READ "${_jf_clangd_path}" _jf_old_content)
        if(_jf_old_content STREQUAL _jf_clangd_content)
            return()
        endif()
    endif()

    file(WRITE "${_jf_clangd_path}" "${_jf_clangd_content}")
endfunction()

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

    # 裁剪调试与断言中的绝对源码路径前缀，并按分层优化策略在 Debug 下对底层库启用 -O2 保持实时性
    foreach(_jf_opt_target IN ITEMS ${target_name} jf_common STM32_Drivers FreeRTOS USB_Device_Library)
        if(TARGET ${_jf_opt_target})
            target_compile_options(${_jf_opt_target} PRIVATE
                $<$<COMPILE_LANGUAGE:C,CXX>:-fmacro-prefix-map=${CMAKE_SOURCE_DIR}=.>
            )
        endif()
    endforeach()

    if(CMAKE_BUILD_TYPE STREQUAL "Debug")
        foreach(_jf_fast_lib IN ITEMS STM32_Drivers FreeRTOS USB_Device_Library)
            if(TARGET ${_jf_fast_lib})
                target_compile_options(${_jf_fast_lib} PRIVATE
                    $<$<COMPILE_LANGUAGE:C,CXX>:-O2>
                )
            endif()
        endforeach()
    endif()

    if(DEFINED CMAKE_OBJCOPY AND NOT CMAKE_OBJCOPY STREQUAL "")
        set(_jf_objcopy_flags)
        if(DEFINED JF_OBJCOPY_EXTRA_FLAGS)
            set(_jf_objcopy_flags ${JF_OBJCOPY_EXTRA_FLAGS})
        endif()
        add_custom_command(TARGET ${target_name} POST_BUILD
            ${_jf_size_cmd}
            COMMAND ${CMAKE_OBJCOPY} -O ihex ${_jf_objcopy_flags} $<TARGET_FILE:${target_name}> "${CMAKE_BINARY_DIR}/${output_name}.hex"
            COMMAND ${CMAKE_OBJCOPY} -O binary -S ${_jf_objcopy_flags} $<TARGET_FILE:${target_name}> "${CMAKE_BINARY_DIR}/${output_name}.bin"
            COMMENT "生成固件产物 ${output_name}.hex / ${output_name}.bin"
            VERBATIM
        )
        set_property(TARGET ${target_name} APPEND PROPERTY ADDITIONAL_CLEAN_FILES
            "${CMAKE_BINARY_DIR}/${output_name}.hex"
            "${CMAKE_BINARY_DIR}/${output_name}.bin"
        )
    endif()
endfunction()
