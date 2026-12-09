#!/usr/bin/env bash
# ==============================================================================
# 《从零构建具身智能》C++17 核心引擎零依赖独立编译与自动化冒烟验证脚本
# 文件路径: companion_src/deploy_cpp/build_standalone_tests.sh
#
# 说明:
#   无需预先下载 ONNX Runtime 或安装 ROS 2，直接使用系统 C++17 编译器构建并验证:
#     1. test_core_engine    : 7 大核心模块自动化断言单元测试
#     2. edge_closedloop     : 30Hz + 500Hz 双环无锁闭环 20 周期冒烟测试
#     3. cerebellum_daemon   : UDP 19095 小脑守护进程 10 周期冒烟测试
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

BUILD_DIR="${SCRIPT_DIR}/build_standalone"

if command -v cmake >/dev/null 2>&1; then
    echo "[1/3] 使用 CMake 构建 C++17 部署引擎与测试套件"
    cmake -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
    cmake --build "${BUILD_DIR}" -j"$(nproc 2>/dev/null || echo 2)"
    TEST_BIN="${BUILD_DIR}/test_core_engine"
    EDGE_BIN="${BUILD_DIR}/edge_closedloop"
    DAEMON_BIN="${BUILD_DIR}/cerebellum_daemon"
else
    echo "[1/3] 未检测到 CMake，直接使用 g++ -std=c++17 编译全部目标"
    mkdir -p "${BUILD_DIR}"
    CXX_BIN="${CXX:-g++}"
    "${CXX_BIN}" -std=c++17 -O2 -Wall -Wextra -Iinclude \
        tests/test_core_engine.cpp -lpthread -o "${BUILD_DIR}/test_core_engine"
    "${CXX_BIN}" -std=c++17 -O2 -Wall -Wextra -Iinclude \
        src/main_edge_closedloop.cpp -lpthread -o "${BUILD_DIR}/edge_closedloop"
    "${CXX_BIN}" -std=c++17 -O2 -Wall -Wextra -Iinclude \
        src/main_cerebellum_daemon.cpp -lpthread -o "${BUILD_DIR}/cerebellum_daemon"
    TEST_BIN="${BUILD_DIR}/test_core_engine"
    EDGE_BIN="${BUILD_DIR}/edge_closedloop"
    DAEMON_BIN="${BUILD_DIR}/cerebellum_daemon"
fi

echo "[2/3] 运行 C++17 核心引擎单元测试套件"
"${TEST_BIN}"

echo "[3/3] 运行双环无锁闭环与小脑守护进程冒烟测试"
"${EDGE_BIN}" --config config/robot_so100.cfg --backend loopback --max-ticks 20
"${DAEMON_BIN}" --config config/robot_so100.cfg --backend loopback --max-ticks 10

echo "========================================================================"
echo "  [ALL STANDALONE BUILDS & SMOKE TESTS SUCCEEDED]"
echo "========================================================================"
