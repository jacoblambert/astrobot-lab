cmake_minimum_required(VERSION 3.16)
project(astrobot_rover)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# One source for each configuration file: they still live in astrobot_bringup, which the 0.1
# launch reads too, and move here when that launch goes.
set(CONFIG ${CMAKE_CURRENT_SOURCE_DIR}/../astrobot_bringup/config)
install(FILES ${CONFIG}/robot.yaml ${CONFIG}/lio.yaml ${CONFIG}/command_mux.yaml
  ${CONFIG}/system_monitor.yaml DESTINATION share/${PROJECT_NAME}/config)
ament_package()
