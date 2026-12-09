cmake_minimum_required(VERSION 3.16)
project(embodied_ros2_wrapper VERSION 1.0.0 LANGUAGES CXX)

# ==============================================================================
# 《从零构建具身智能》ROS 2 Jazzy Jalisco 旁路可视化与高层桥接节点构建配置
# 构建方法 (在 RK3568 Ubuntu 24.04.5 + ROS 2 Jazzy 环境下执行):
#   source /opt/ros/jazzy/setup.bash
#   colcon build --packages-select embodied_ros2_wrapper --cmake-args -DCMAKE_BUILD_TYPE=Release
# ==============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(embodied_ros2_bridge src/embodied_ros2_bridge.cpp)

target_include_directories(embodied_ros2_bridge PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
)

ament_target_dependencies(embodied_ros2_bridge
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
)

install(TARGETS embodied_ros2_bridge
        DESTINATION lib/${PROJECT_NAME})

ament_package()
