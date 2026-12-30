cmake_minimum_required(VERSION 3.16)
project(astrobot_planning)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# compile_commands.json for clang-tidy (scripts/check.sh).
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} SHARED src/planner.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# The node: ground map tiles in, the ComputePath service out.
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(astrobot_interfaces REQUIRED)
add_library(planner_node SHARED src/planner_node.cpp)
target_link_libraries(planner_node ${PROJECT_NAME})
ament_target_dependencies(planner_node
  rclcpp rclcpp_action rclcpp_components nav_msgs astrobot_interfaces)
add_executable(planner src/planner_node_main.cpp)
target_link_libraries(planner planner_node)
ament_target_dependencies(planner rclcpp)
install(TARGETS planner DESTINATION lib/${PROJECT_NAME})
install(TARGETS planner_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the 0.1 dev image mixes two
# ament_lint versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_planner test/test_planner.cpp TIMEOUT 120)
  target_link_libraries(test_planner ${PROJECT_NAME})
  find_package(astrobot_testing REQUIRED)
  ament_add_gtest(test_planner_node test/test_planner_node.cpp TIMEOUT 120)
  target_link_libraries(test_planner_node planner_node astrobot_testing::astrobot_testing)
  ament_target_dependencies(test_planner_node rclcpp astrobot_interfaces)
  ament_add_gtest(test_navigate test/test_navigate.cpp TIMEOUT 180)
  target_link_libraries(test_navigate planner_node astrobot_testing::astrobot_testing)
  ament_target_dependencies(test_navigate rclcpp rclcpp_action nav_msgs astrobot_interfaces)
  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
