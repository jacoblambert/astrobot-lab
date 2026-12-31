cmake_minimum_required(VERSION 3.8)
project(astrobot_supervisor)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(astrobot_interfaces REQUIRED)
find_package(astrobot_lio REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)

# The decisions: no ROS.
add_library(${PROJECT_NAME} src/health_supervisor.cpp src/system_monitor.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(supervisor_node_lib src/estimator_host.cpp src/supervisor_node.cpp)
target_include_directories(supervisor_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(supervisor_node_lib PUBLIC ${PROJECT_NAME} astrobot_lio::lio_node_lib)
ament_target_dependencies(supervisor_node_lib PUBLIC
  astrobot_interfaces diagnostic_msgs lifecycle_msgs rclcpp rclcpp_lifecycle std_srvs)
add_executable(localization_supervisor src/supervisor_main.cpp)
target_link_libraries(localization_supervisor supervisor_node_lib)
# The general topic and node supervisor: an observer, nothing acts on it.
add_library(system_monitor_node_lib src/system_monitor_node.cpp)
target_link_libraries(system_monitor_node_lib PUBLIC ${PROJECT_NAME})
ament_target_dependencies(system_monitor_node_lib PUBLIC diagnostic_msgs rclcpp)
set_target_properties(system_monitor_node_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_executable(system_monitor src/system_monitor_main.cpp)
target_link_libraries(system_monitor system_monitor_node_lib)
install(TARGETS localization_supervisor system_monitor DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} supervisor_node_lib system_monitor_node_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the 0.1 dev image mixes two
# ament_lint versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_health_supervisor test/test_health_supervisor.cpp)
  target_link_libraries(test_health_supervisor ${PROJECT_NAME})
  find_package(rosgraph_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  ament_add_gtest(test_system_monitor test/test_system_monitor.cpp TIMEOUT 120)
  target_link_libraries(test_system_monitor system_monitor_node_lib
    ${rosgraph_msgs_TARGETS} ${std_msgs_TARGETS})
  find_package(astrobot_sim_lite REQUIRED)
  find_package(astrobot_testing REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_add_gtest(test_supervisor_node test/test_supervisor_node.cpp TIMEOUT 600)
  target_link_libraries(test_supervisor_node supervisor_node_lib
    astrobot_sim_lite::astrobot_sim_lite astrobot_testing::astrobot_testing
    ${sensor_msgs_TARGETS} ${tf2_msgs_TARGETS})

  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(astrobot_interfaces astrobot_lio diagnostic_msgs lifecycle_msgs rclcpp
  rclcpp_lifecycle std_srvs)
ament_package()
