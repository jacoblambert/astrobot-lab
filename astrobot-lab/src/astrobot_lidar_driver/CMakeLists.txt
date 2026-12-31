cmake_minimum_required(VERSION 3.16)
project(astrobot_lidar_driver)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# compile_commands.json for clang-tidy (scripts/check.sh).
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(${PROJECT_NAME}_core SHARED src/rtx_scan.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(rtx_lidar_driver_node SHARED src/rtx_lidar_driver_node.cpp)
target_link_libraries(rtx_lidar_driver_node ${PROJECT_NAME}_core)
ament_target_dependencies(rtx_lidar_driver_node rclcpp rclcpp_components sensor_msgs)
rclcpp_components_register_nodes(rtx_lidar_driver_node "astrobot_lidar_driver::RtxLidarDriverNode")
add_executable(rtx_lidar_driver src/rtx_lidar_driver_main.cpp)
target_link_libraries(rtx_lidar_driver rtx_lidar_driver_node)
ament_target_dependencies(rtx_lidar_driver rclcpp)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(TARGETS rtx_lidar_driver DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core rtx_lidar_driver_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the 0.1 dev image mixes two
# ament_lint versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rtx_scan test/test_rtx_scan.cpp)
  target_link_libraries(test_rtx_scan ${PROJECT_NAME}_core)

  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
