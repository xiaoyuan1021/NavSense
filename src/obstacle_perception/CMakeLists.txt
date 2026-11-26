cmake_minimum_required(VERSION 3.8)
project(obstacle_perception)

option(NAVSENSE_CORE_ONLY "Build the perception algorithms and tests without ROS" OFF)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# PCL: 只用 common/filters/search/kdtree/segmentation 这几块
find_package(PCL REQUIRED COMPONENTS common filters search kdtree segmentation)

# ---------- core library（算法与 ROS 解耦；测试直接链接它）----------
add_library(obstacle_perception_core SHARED
  src/pipeline.cpp
  src/pipeline_config.cpp
  src/point_filter.cpp
  src/ground_segmentation.cpp
  src/kdtree_cluster.cpp
  src/obstacle_features.cpp
  src/stats.cpp
)

target_include_directories(obstacle_perception_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(obstacle_perception_core PUBLIC ${PCL_LIBRARIES})
target_compile_definitions(obstacle_perception_core PUBLIC ${PCL_DEFINITIONS})
set_target_properties(obstacle_perception_core PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)

set(NAVSENSE_REVISION "unknown")
set(NAVSENSE_SOURCE_DIRTY "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESULT_VARIABLE revision_status OUTPUT_VARIABLE revision_output
    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(revision_status EQUAL 0)
    set(NAVSENSE_REVISION "${revision_output}")
    execute_process(COMMAND ${GIT_EXECUTABLE} status --porcelain --untracked-files=normal
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      RESULT_VARIABLE dirty_status OUTPUT_VARIABLE dirty_output
      OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(dirty_status EQUAL 0)
      if(dirty_output STREQUAL "")
        set(NAVSENSE_SOURCE_DIRTY "false")
      else()
        set(NAVSENSE_SOURCE_DIRTY "true")
      endif()
    endif()
  endif()
endif()

add_executable(benchmark_core tools/benchmark_core.cpp)
target_link_libraries(benchmark_core PRIVATE obstacle_perception_core)
target_compile_definitions(benchmark_core PRIVATE
  NAVSENSE_COMPILER="${CMAKE_CXX_COMPILER_ID}"
  NAVSENSE_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
  NAVSENSE_BUILD_TYPE="$<CONFIG>"
  NAVSENSE_SYSTEM="${CMAKE_SYSTEM_NAME}"
  NAVSENSE_PROCESSOR="${CMAKE_SYSTEM_PROCESSOR}"
  NAVSENSE_REVISION="${NAVSENSE_REVISION}"
  NAVSENSE_SOURCE_DIRTY="${NAVSENSE_SOURCE_DIRTY}"
)

set(NAVSENSE_CORE_TESTS
  test_ground_segmentation
  test_cluster
  test_pipeline
  test_pipeline_config
  test_features
  test_stats
)

function(navsense_add_benchmark_cli_test)
  find_package(Python3 QUIET COMPONENTS Interpreter)
  if(Python3_FOUND)
    add_test(NAME test_core_benchmark_cli COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/check_core_benchmark.py
      --executable $<TARGET_FILE:benchmark_core>)
  endif()
endfunction()

# Standalone CMake build: no ament, ROS, Python, or generated message package.
# Use an installed GTest; configuration never downloads dependencies.
if(NAVSENSE_CORE_ONLY)
  include(CTest)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    foreach(test_name IN LISTS NAVSENSE_CORE_TESTS)
      add_executable(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name} PRIVATE obstacle_perception_core GTest::Main)
      add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
    navsense_add_benchmark_cli_test()
  endif()
  install(TARGETS obstacle_perception_core benchmark_core
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include
    PATTERN "frame_transform.hpp" EXCLUDE)
  return()
endif()

# ---------- ROS adapter and executable ----------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(obstacle_perception_interfaces REQUIRED)

add_library(obstacle_perception_ros SHARED src/frame_transform.cpp)
target_link_libraries(obstacle_perception_ros obstacle_perception_core)
ament_target_dependencies(obstacle_perception_ros rclcpp tf2 tf2_ros)

# ---------- node executable ----------
add_executable(obstacle_perception_node
  src/obstacle_perception_node.cpp
)
target_link_libraries(obstacle_perception_node obstacle_perception_ros)
ament_target_dependencies(obstacle_perception_node
  rclcpp rcl_interfaces sensor_msgs geometry_msgs std_msgs visualization_msgs
  tf2 tf2_ros tf2_sensor_msgs pcl_conversions obstacle_perception_interfaces)

install(TARGETS
    obstacle_perception_core
    obstacle_perception_ros
    obstacle_perception_node
    benchmark_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config qml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

# 让 `ros2 run obstacle_perception synth_cloud_pub.py` 可用
install(PROGRAMS
  tools/slam_map_store.py
  tools/manual_drive_watchdog.py
  tools/navsense_gui.py
  tools/workbench_diagnostics.py
  tools/synth_cloud_pub.py
  tools/eval_accuracy.py
  tools/export_synthetic_replay.py
  tools/replay_changes.py
  tools/evaluate_changes.py
  tools/compare_baselines.py
  tools/run_review_demo.py
  tools/run_mission_demo.py
  tools/replay_rgbd.py
  tools/run_reference_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

# Shared Python geometry, importable by scripts installed alongside it.
install(FILES tools/synthetic_scene.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/change_detection.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/change_replay_session.py tools/gui_change_replay.py tools/detection_metrics.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES tools/depth_visibility.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/review_task.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/mission_controller.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/observation_buffer.py tools/mission_runtime.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/rgbd_observations.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/rgbd_sync.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/reference_store.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/nav2_navigation.py tools/gui_navigation.py tools/gui_workbench.py tools/runtime_journal.py
  tools/workbench_ros_diagnostics.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES tools/patrol_route.py DESTINATION lib/${PROJECT_NAME})
install(FILES tools/system_coordinator.py tools/ros_observations.py tools/simulation_scene.py
  DESTINATION lib/${PROJECT_NAME})

# 场景配置文件
install(DIRECTORY data/scenes data/observations data/annotations data/rgbd
  DESTINATION share/${PROJECT_NAME}/data
)
install(FILES data/ablation_manifest.json DESTINATION share/${PROJECT_NAME}/data)

# ---------- tests ----------
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  navsense_add_benchmark_cli_test()
  add_test(NAME test_slam_map_store COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_slam_map_store.py -v)
  add_test(NAME test_manual_drive_watchdog COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_manual_drive_watchdog.py -v)
  add_test(NAME test_nav2_navigation COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_nav2_navigation.py -v)
  add_test(NAME test_patrol_route COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_patrol_route.py -v)
  add_test(NAME test_system_coordinator COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_system_coordinator.py -v)
  add_test(NAME test_ros_observations COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_ros_observations.py -v)
  add_test(NAME test_simulation_scene COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_simulation_scene.py -v)
  add_test(NAME test_simulation_perception_probe COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_simulation_perception_probe.py -v)
  add_test(NAME test_system_supervisor COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_system_supervisor.py -v)
  add_test(NAME test_runtime_journal COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_runtime_journal.py -v)
  add_test(NAME test_workbench_ros_diagnostics COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_workbench_ros_diagnostics.py -v)
  add_test(NAME test_workbench_diagnostics COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_workbench_diagnostics.py -v)
  add_test(NAME test_slam_simulation_launch COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_slam_simulation_launch.py -v)
  add_test(NAME test_mapping_session COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_mapping_session.py -v)
  find_package(ament_cmake_gtest REQUIRED)
  add_test(NAME test_synthetic_replay
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_synthetic_replay.py -v)
  add_test(NAME test_change_detection
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_change_detection.py -v)
  add_test(NAME test_change_replay_session
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_change_replay_session.py -v)
  add_test(NAME test_detection_metrics
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_detection_metrics.py -v)
  add_test(NAME test_depth_visibility
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_depth_visibility.py -v)
  add_test(NAME test_evaluate_changes
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_evaluate_changes.py -v)
  add_test(NAME test_compare_baselines
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_compare_baselines.py -v)
  add_test(NAME test_review_task
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_review_task.py -v)
  add_test(NAME test_mission_controller
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_mission_controller.py -v)
  add_test(NAME test_mission_runtime
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_mission_runtime.py -v)
  add_test(NAME test_rgbd_observations
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_rgbd_observations.py -v)
  add_test(NAME test_rgbd_sync
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_rgbd_sync.py -v)
  add_test(NAME test_reference_store
    COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_reference_store.py -v)

  foreach(test_name IN LISTS NAVSENSE_CORE_TESTS)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} obstacle_perception_core)
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(obstacle_perception_core obstacle_perception_ros)
ament_export_dependencies(PCL rclcpp sensor_msgs tf2 tf2_ros pcl_conversions obstacle_perception_interfaces)
ament_package()
