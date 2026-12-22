cmake_minimum_required(VERSION 3.16)
project(embodied_deploy_cpp VERSION 1.0.0 LANGUAGES CXX)

# ==============================================================================
# 《从零构建具身智能》C++17 无锁双环硬实时部署引擎 CMake 主构建文件
# 支持平台:
#   1. Ubuntu 26.04 x86_64 宿主机原生编译与单元测试
#   2. Ubuntu 26.04 -> RK3568 (ARM64 Cortex-A55) aarch64 交叉编译
#   3. KickPi K1 Mini (RK3568 Ubuntu 24.04.5) 板端原生编译
#   4. Windows MinGW-w64 g++ 零第三方依赖跨平台自检编译
# ==============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(EMBEDDED_USE_ONNXRUNTIME "Enable ONNX Runtime C++ SDK policy inference" OFF)
option(EMBEDDED_USE_LIBGPIOD    "Enable Linux libgpiod hardware NC E-Stop monitor" OFF)
option(BUILD_TESTING            "Build automated C++17 core engine unit tests" ON)

set(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/onnxruntime"
    CACHE PATH "Path to extracted ONNX Runtime C++ SDK directory")

find_package(Threads REQUIRED)

# 核心 Header-Only 接口库
add_library(embodied_core INTERFACE)
target_include_directories(embodied_core INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(embodied_core INTERFACE Threads::Threads)

if(MSVC)
    target_compile_options(embodied_core INTERFACE /W4 /O2)
else()
    target_compile_options(embodied_core INTERFACE -Wall -Wextra -O2)
endif()

if(WIN32)
    target_link_libraries(embodied_core INTERFACE ws2_32)
endif()

# 可选集成 ONNX Runtime C++ SDK (1.20.x x64 / aarch64)
if(EMBEDDED_USE_ONNXRUNTIME)
    find_path(ORT_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS "${ONNXRUNTIME_ROOT}/include" "/usr/local/include/onnxruntime" "/usr/include/onnxruntime"
        NO_CMAKE_FIND_ROOT_PATH
        REQUIRED
    )
    find_library(ORT_LIBRARY onnxruntime
        HINTS "${ONNXRUNTIME_ROOT}/lib" "/usr/local/lib" "/usr/lib/aarch64-linux-gnu"
        NO_CMAKE_FIND_ROOT_PATH
        REQUIRED
    )
    message(STATUS "[Embodied-CMake] Found ONNX Runtime: ${ORT_LIBRARY}")
    target_compile_definitions(embodied_core INTERFACE EMBEDDED_USE_ONNXRUNTIME)
    target_include_directories(embodied_core INTERFACE "${ORT_INCLUDE_DIR}")
    target_link_libraries(embodied_core INTERFACE "${ORT_LIBRARY}")
endif()

# 可选集成 Linux libgpiod 物理常闭急停监听
if(EMBEDDED_USE_LIBGPIOD)
    find_path(GPIOD_INCLUDE_DIR gpiod.h REQUIRED)
    find_library(GPIOD_LIBRARY gpiod REQUIRED)
    message(STATUS "[Embodied-CMake] Found libgpiod: ${GPIOD_LIBRARY}")
    target_compile_definitions(embodied_core INTERFACE EMBEDDED_USE_LIBGPIOD)
    target_include_directories(embodied_core INTERFACE "${GPIOD_INCLUDE_DIR}")
    target_link_libraries(embodied_core INTERFACE "${GPIOD_LIBRARY}")
endif()

# 1. 模式一主程序: RK3568 端侧独立双环无锁闭环引擎
add_executable(edge_closedloop src/main_edge_closedloop.cpp)
target_link_libraries(edge_closedloop PRIVATE embodied_core)

# 2. 模式二主程序: 大小脑异构协同 RK3568 实时小脑守护进程 (UDP 19095)
add_executable(cerebellum_daemon src/main_cerebellum_daemon.cpp)
target_link_libraries(cerebellum_daemon PRIVATE embodied_core)

# 3. 自动化核心单元测试套件
if(BUILD_TESTING)
    enable_testing()
    add_executable(test_core_engine tests/test_core_engine.cpp)
    target_link_libraries(test_core_engine PRIVATE embodied_core)
    add_test(NAME CoreEngineUnitTests
             COMMAND test_core_engine
             WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

install(TARGETS edge_closedloop cerebellum_daemon
        RUNTIME DESTINATION bin)
install(DIRECTORY include/embodied
        DESTINATION include)
install(FILES config/robot_so100.cfg
        DESTINATION share/embodied_deploy_cpp/config)
