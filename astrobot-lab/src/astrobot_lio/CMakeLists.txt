cmake_minimum_required(VERSION 3.8)
project(astrobot_lio)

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
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME}
  src/estimator.cpp
  src/imu.cpp
  src/landmarks.cpp
  src/mapper.cpp
  src/odometry.cpp
  src/pose_graph.cpp
  src/registration.cpp
  src/voxel_map.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Replay of a recorded sensor stream through the estimator, for benchmarks. No ROS.
add_executable(lio_replay tools/lio_replay.cpp)
target_link_libraries(lio_replay ${PROJECT_NAME})
install(TARGETS lio_replay DESTINATION lib/${PROJECT_NAME})

# The node: the only part of the package that knows ROS.
find_package(astrobot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
add_library(lio_node_lib src/lio_node.cpp)
target_include_directories(lio_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(lio_node_lib PUBLIC ${PROJECT_NAME})
ament_target_dependencies(lio_node_lib PUBLIC
  astrobot_interfaces geometry_msgs nav_msgs rclcpp rclcpp_lifecycle sensor_msgs tf2_ros)
add_executable(lio_node src/lio_node_main.cpp)
target_link_libraries(lio_node lio_node_lib)
install(TARGETS lio_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} lio_node_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the 0.1 dev image mixes two
# ament_lint versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_so3 test_imu test_voxel_map test_pose_graph)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} ${PROJECT_NAME})
  endforeach()
  # Ladder tests: the estimator against the synthetic world of astrobot_sim_lite.
  find_package(astrobot_sim_lite REQUIRED)
  set(ladder test_dead_reckoning test_odometry_l1 test_registration test_landmarks test_mapper
    test_estimator)
  # The full ladder takes minutes: scripts/check_core.sh full turns it on.
  option(ASTROBOT_LADDER_FULL "Build and run the full SLAM test ladder" OFF)
  if(ASTROBOT_LADDER_FULL)
    list(APPEND ladder test_ladder_l1 test_ladder_l2 test_ladder_l3)
  endif()
  foreach(name ${ladder})
    # The loops of the full ladder take about 30 min before the 2 km soak starts.
    set(limit 1800)
    if(name STREQUAL "test_ladder_l3")
      set(limit 7200)
    endif()
    ament_add_gtest(${name} test/${name}.cpp TIMEOUT ${limit})
    target_link_libraries(${name} ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite)
  endforeach()
  find_package(astrobot_testing REQUIRED)
  ament_add_gtest(test_lio_node test/test_lio_node.cpp TIMEOUT 300)
  target_link_libraries(test_lio_node lio_node_lib astrobot_sim_lite::astrobot_sim_lite
    astrobot_testing::astrobot_testing)

  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 astrobot_interfaces geometry_msgs nav_msgs rclcpp rclcpp_lifecycle
  sensor_msgs tf2_ros)
ament_package()
