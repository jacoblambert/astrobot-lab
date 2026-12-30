cmake_minimum_required(VERSION 3.16)
project(astrobot_groundmap)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# compile_commands.json for clang-tidy (scripts/check.sh).
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME} SHARED src/cost.cpp src/ground_estimate.cpp src/ground_map.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

# Research replay of recorded fixtures (with the SLAM in the loop): built when astrobot_lio is.
find_package(astrobot_lio QUIET)
if(astrobot_lio_FOUND)
  add_executable(groundmap_replay tools/groundmap_replay.cpp)
  target_link_libraries(groundmap_replay ${PROJECT_NAME} astrobot_lio::astrobot_lio)
  install(TARGETS groundmap_replay DESTINATION lib/${PROJECT_NAME})
endif()

# The node: registered sweeps and keyframe corrections in, ground grids out.
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(astrobot_interfaces REQUIRED)
add_library(ground_map_node SHARED src/ground_map_node.cpp)
target_link_libraries(ground_map_node ${PROJECT_NAME})
ament_target_dependencies(ground_map_node rclcpp rclcpp_components geometry_msgs
  astrobot_interfaces)
rclcpp_components_register_nodes(ground_map_node "astrobot_groundmap::GroundMapNode")
add_executable(groundmap src/ground_map_node_main.cpp)
target_link_libraries(groundmap ground_map_node)
ament_target_dependencies(groundmap rclcpp)
install(TARGETS groundmap DESTINATION lib/${PROJECT_NAME})
install(TARGETS ground_map_node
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
  find_package(astrobot_sim_lite REQUIRED)
  ament_add_gtest(test_ground_map test/test_ground_map.cpp)
  target_link_libraries(test_ground_map ${PROJECT_NAME})
  ament_add_gtest(test_accumulation test/test_accumulation.cpp TIMEOUT 600)
  target_link_libraries(test_accumulation ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite)
  ament_add_gtest(test_ground_estimate test/test_ground_estimate.cpp TIMEOUT 300)
  target_link_libraries(test_ground_estimate ${PROJECT_NAME}
    astrobot_sim_lite::astrobot_sim_lite)
  ament_add_gtest(test_cost test/test_cost.cpp TIMEOUT 300)
  target_link_libraries(test_cost ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite)
  ament_add_gtest(test_obstacles test/test_obstacles.cpp TIMEOUT 300)
  target_link_libraries(test_obstacles ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite)
  # The 2 km soak takes minutes: with the full ladder only (scripts/check_core.sh full).
  option(ASTROBOT_LADDER_FULL "Build and run the long tests" OFF)
  if(ASTROBOT_LADDER_FULL)
    ament_add_gtest(test_soak test/test_soak.cpp TIMEOUT 1800)
    target_link_libraries(test_soak ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite)
  endif()
  # With the SLAM in front: corrections and a loop closed by astrobot_lio.
  find_package(astrobot_lio REQUIRED)
  ament_add_gtest(test_corrections test/test_corrections.cpp TIMEOUT 900)
  target_link_libraries(test_corrections ${PROJECT_NAME} astrobot_sim_lite::astrobot_sim_lite
    astrobot_lio::astrobot_lio)

  find_package(astrobot_testing REQUIRED)
  ament_add_gtest(test_ground_map_node test/test_ground_map_node.cpp TIMEOUT 120)
  target_link_libraries(test_ground_map_node ground_map_node
    astrobot_testing::astrobot_testing)
  ament_target_dependencies(test_ground_map_node rclcpp astrobot_interfaces)

  if(ASTROBOT_SPACEROS_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
