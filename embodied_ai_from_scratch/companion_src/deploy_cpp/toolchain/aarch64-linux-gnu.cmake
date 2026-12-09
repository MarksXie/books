# ==============================================================================
# 《从零构建具身智能》RK3568 (ARM64 Cortex-A55) CMake 交叉编译工具链定义
# 文件路径: companion_src/deploy_cpp/toolchain/aarch64-linux-gnu.cmake
#
# 使用示例 (在 Y7000 Ubuntu 26.04 宿主机执行):
#   cmake -B build_arm64 \
#         -DCMAKE_TOOLCHAIN_FILE=toolchain/aarch64-linux-gnu.cmake \
#         -DCMAKE_BUILD_TYPE=Release
#   cmake --build build_arm64 -j$(nproc)
# ==============================================================================

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(CROSS_TRIPLE "aarch64-linux-gnu" CACHE STRING "GNU cross-compiler target triple")

find_program(AARCH64_GCC   "${CROSS_TRIPLE}-gcc" REQUIRED)
find_program(AARCH64_GXX   "${CROSS_TRIPLE}-g++" REQUIRED)
find_program(AARCH64_STRIP "${CROSS_TRIPLE}-strip")

set(CMAKE_C_COMPILER   "${AARCH64_GCC}")
set(CMAKE_CXX_COMPILER "${AARCH64_GXX}")
if(AARCH64_STRIP)
    set(CMAKE_STRIP "${AARCH64_STRIP}")
endif()

# 针对 KickPi K1 Mini 搭载的 Rockchip RK3568B2 (四核 ARM Cortex-A55, ARMv8.2-A + DotProd NEON) 定向调优
set(RK3568_ARCH_FLAGS "-mcpu=cortex-a55 -O3 -DNDEBUG")
set(CMAKE_C_FLAGS_INIT   "${RK3568_ARCH_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${RK3568_ARCH_FLAGS}")

# 若用户指定了 RK3568 目标根文件系统镜像挂载路径 (RK3568_SYSROOT)，优先在 sysroot 内检索库与头文件
if(DEFINED ENV{RK3568_SYSROOT})
    set(CMAKE_SYSROOT "$ENV{RK3568_SYSROOT}")
    set(CMAKE_FIND_ROOT_PATH "$ENV{RK3568_SYSROOT}")
endif()

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
