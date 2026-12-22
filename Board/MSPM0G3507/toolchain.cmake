# MSPM0G3507 工具链配置（ARM Cortex-M0+ / armv6-m / soft float）

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(CMAKE_C_COMPILER arm-none-eabi-gcc REQUIRED)
find_program(CMAKE_CXX_COMPILER arm-none-eabi-g++ REQUIRED)
find_program(CMAKE_ASM_COMPILER arm-none-eabi-gcc REQUIRED)
find_program(CMAKE_OBJCOPY arm-none-eabi-objcopy REQUIRED)
find_program(CMAKE_SIZE arm-none-eabi-size REQUIRED)

set(CMAKE_EXECUTABLE_SUFFIX ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_ASM ".elf")

# CMake 会在首次配置与 try_compile 阶段多次加载工具链文件，使用 *_INIT 避免标志被重复拼接
set(JF_MSPM0_ARCH_FLAGS "-mcpu=cortex-m0plus -march=armv6-m -mthumb -mfloat-abi=soft")

set(CMAKE_C_FLAGS_INIT "${JF_MSPM0_ARCH_FLAGS} -Wall -Wextra -ffunction-sections -fdata-sections -gstrict-dwarf")
set(CMAKE_CXX_FLAGS_INIT "${JF_MSPM0_ARCH_FLAGS} -Wall -Wextra -ffunction-sections -fdata-sections -gstrict-dwarf -fno-rtti -fno-exceptions -fno-threadsafe-statics")
set(CMAKE_ASM_FLAGS_INIT "${JF_MSPM0_ARCH_FLAGS} -x assembler-with-cpp")

set(CMAKE_C_FLAGS_DEBUG_INIT "-Og -g3")
set(CMAKE_C_FLAGS_RELEASE_INIT "-O2 -g")
set(CMAKE_CXX_FLAGS_DEBUG_INIT "-Og -g3")
set(CMAKE_CXX_FLAGS_RELEASE_INIT "-O2 -g")

set(CMAKE_EXE_LINKER_FLAGS_INIT "${JF_MSPM0_ARCH_FLAGS} -nostartfiles -static -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs -T \"${CMAKE_CURRENT_LIST_DIR}/mspm0g3507.lds\"")
