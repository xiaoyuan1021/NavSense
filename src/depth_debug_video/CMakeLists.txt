cmake_minimum_required(VERSION 3.16)
project(depth_debug_video)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(obstacle_perception_interfaces REQUIRED)

# Reuse the standalone sibling without introducing ROS into its headers.
set(DEPTH_DEBUG_WITH_GSTREAMER ON)
set(DEPTH_DEBUG_WITH_HTTP ON)
set(DEPTH_DEBUG_BUILD_TESTING OFF)
set(BUILD_SHARED_LIBS OFF)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../depth_debug_core
                 ${CMAKE_CURRENT_BINARY_DIR}/depth_debug_core)
add_executable(depth_debug_video_node src/depth_debug_video_node.cpp)
target_compile_features(depth_debug_video_node PRIVATE cxx_std_17)
target_compile_options(depth_debug_video_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(depth_debug_video_node depth_debug_worker depth_debug_http)
ament_target_dependencies(depth_debug_video_node rclcpp rcl_interfaces sensor_msgs
                          obstacle_perception_interfaces)
install(TARGETS depth_debug_video_node DESTINATION lib/${PROJECT_NAME})
ament_package()
