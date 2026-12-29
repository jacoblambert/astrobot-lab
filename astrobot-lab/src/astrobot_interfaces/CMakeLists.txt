cmake_minimum_required(VERSION 3.8)
project(astrobot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GroundGrid.msg"
  "msg/GroundMapStatus.msg"
  "msg/KeyframeCorrection.msg"
  "msg/KeyframePose.msg"
  "msg/LandmarkObservation.msg"
  "msg/LioStatus.msg"
  "msg/LocalizationStatus.msg"
  "msg/RegisteredSweep.msg"
  "msg/SlamFramePose.msg"
  "msg/SlamObservation.msg"
  "msg/SlamRevision.msg"
  "srv/ComputePath.srv"
  "srv/GetSlamSnapshot.srv"
  "srv/ResetMap.srv"
  "action/FollowPath.action"
  "action/NavigateTo.action"
  DEPENDENCIES std_msgs builtin_interfaces geometry_msgs sensor_msgs nav_msgs)
ament_export_dependencies(rosidl_default_runtime)

# Space ROS lint suite, run by scripts/check_core.sh in the core image (the script chooses the
# linters through AMENT_LINT_AUTO_EXCLUDE). Off by default: the 0.1 dev image mixes two
# ament_lint versions.
option(ASTROBOT_SPACEROS_LINT "Run the Space ROS ament_lint_auto suite as tests" OFF)
if(BUILD_TESTING AND ASTROBOT_SPACEROS_LINT)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_contract test/test_contract.py)
endif()
ament_package()
