cmake_minimum_required(VERSION 3.16)
project(astrobot_localization)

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
find_package(astrobot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

# Simulation tooling since 0.2: what the scorer and the console read from the rover's SLAM.
add_executable(map_to_odom_tf src/map_to_odom_tf_node.cpp)
target_include_directories(map_to_odom_tf PRIVATE include)
target_link_libraries(map_to_odom_tf Eigen3::Eigen)
ament_target_dependencies(map_to_odom_tf rclcpp geometry_msgs nav_msgs tf2_ros astrobot_interfaces)

add_executable(lio_adapter src/lio_adapter_node.cpp)
target_link_libraries(lio_adapter Eigen3::Eigen)
ament_target_dependencies(lio_adapter rclcpp geometry_msgs astrobot_interfaces)

install(TARGETS map_to_odom_tf lio_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_pose_history_se3 test/test_pose_history_se3.cpp)
  target_include_directories(test_pose_history_se3 PRIVATE include)
  target_link_libraries(test_pose_history_se3 Eigen3::Eigen)
  add_test(NAME test_pose_history_se3 COMMAND test_pose_history_se3)
endif()

ament_package()
