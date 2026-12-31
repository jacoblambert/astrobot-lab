cmake_minimum_required(VERSION 3.16)
project(astrobot_control)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# compile_commands.json for clang-tidy (scripts/check.sh).
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(astrobot_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME}_core SHARED src/command_mux.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(${PROJECT_NAME}_tracker SHARED src/path_tracker.cpp)
target_include_directories(${PROJECT_NAME}_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(command_mux_node SHARED src/command_mux_node.cpp)
target_link_libraries(command_mux_node ${PROJECT_NAME}_core)
ament_target_dependencies(command_mux_node rclcpp rclcpp_components astrobot_interfaces diagnostic_msgs geometry_msgs std_msgs)
rclcpp_components_register_nodes(command_mux_node "astrobot_control::CommandMuxNode")
add_executable(command_mux src/command_mux_main.cpp)
target_link_libraries(command_mux command_mux_node)
ament_target_dependencies(command_mux rclcpp)

add_library(path_tracker_node SHARED src/path_tracker_node.cpp)
target_link_libraries(path_tracker_node ${PROJECT_NAME}_tracker)
ament_target_dependencies(path_tracker_node rclcpp rclcpp_action rclcpp_components
  astrobot_interfaces geometry_msgs nav_msgs)
rclcpp_components_register_nodes(path_tracker_node "astrobot_control::PathTrackerNode")
add_executable(path_tracker src/path_tracker_node_main.cpp)
target_link_libraries(path_tracker path_tracker_node)
ament_target_dependencies(path_tracker rclcpp)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(TARGETS command_mux path_tracker DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_tracker command_mux_node path_tracker_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the dev image mixes two ament_lint
# versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_mux test/test_command_mux.cpp)
  target_link_libraries(test_command_mux ${PROJECT_NAME}_core)
  ament_add_gtest(test_path_tracker test/test_path_tracker.cpp TIMEOUT 120)
  target_link_libraries(test_path_tracker ${PROJECT_NAME}_tracker)
  find_package(astrobot_planning REQUIRED)
  ament_add_gtest(test_navigation_loop test/test_navigation_loop.cpp TIMEOUT 300)
  target_link_libraries(test_navigation_loop ${PROJECT_NAME}_tracker
    astrobot_planning::astrobot_planning)
  find_package(astrobot_testing REQUIRED)
  ament_add_gtest(test_command_mux_node test/test_command_mux_node.cpp)
  target_link_libraries(test_command_mux_node command_mux_node astrobot_testing::astrobot_testing)
  ament_target_dependencies(test_command_mux_node
    rclcpp astrobot_interfaces geometry_msgs std_msgs)
  ament_add_gtest(test_path_tracker_node test/test_path_tracker_node.cpp TIMEOUT 300)
  target_link_libraries(test_path_tracker_node path_tracker_node
    astrobot_testing::astrobot_testing)
  ament_target_dependencies(test_path_tracker_node
    rclcpp rclcpp_action astrobot_interfaces geometry_msgs nav_msgs)
  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
