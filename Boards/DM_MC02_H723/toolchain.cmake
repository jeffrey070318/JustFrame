# DM_MC02_H723 工具链薄包装：复用 CubeMX 生成的工具链文件，仅修正链接脚本相对路径，
# 保证 CubeMX 重新生成 cmake/gcc-arm-none-eabi.cmake 时不被破坏。

include("${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake")

string(REPLACE
    "${CMAKE_SOURCE_DIR}/stm32h723vgtx_flash.ld"
    "${CMAKE_CURRENT_LIST_DIR}/stm32h723vgtx_flash.ld"
    CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS}"
)
