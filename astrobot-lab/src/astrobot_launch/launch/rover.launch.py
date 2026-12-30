# Copyright 2026 Jacob Lambert
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The rover's own software: nothing here but core packages.

  ros2 launch astrobot_launch rover.launch.py mission:=explore_radius

  estimator + supervisor   astrobot_supervisor/localization_supervisor (hosts astrobot_lio)
  ground map and cost      astrobot_groundmap/groundmap
  planner and navigator    astrobot_planning/planner
  path tracker             astrobot_control/path_tracker
  command mux              astrobot_control/command_mux
  system monitor           astrobot_supervisor/system_monitor (reports only)
  mission                  astrobot_exploration/exploration_manager

Inputs: imu_physics and lidar_selected/points (lidar:=rtx adds the driver that makes them from
raw RTX scans). Output: cmd_vel. The estimator and what reads it start after slam_start_delay,
the mission after mission_start_delay (the simulator publishes clock and sensors first).
Scoring and viewing helpers are not part of the rover: astrobot_sim sim_tooling.launch.py.
Every package also has a launch of its own nodes (launch/ in the package).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def config(package, name):
    return PathJoinSubstitution([FindPackageShare(package), 'config', name])


def generate_launch_description():
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    robot = LaunchConfiguration('robot_config')
    rtx = IfCondition(PythonExpression(["'", LaunchConfiguration('lidar'), "' == 'rtx'"]))
    mission_params = PathJoinSubstitution([
        FindPackageShare('astrobot_exploration'), 'config',
        [LaunchConfiguration('mission'), '.yaml']])
    # The mission reads the core's own topics: cost tiles, odometry and keyframe corrections.
    mission_sources = {
        'map_source': 'ground_tiles', 'pose_source': 'odometry',
        'mosaic_half_extent_m': ParameterValue(
            LaunchConfiguration('mosaic_half_extent_m'), value_type=float)}
    rover = GroupAction([
        PushRosNamespace(LaunchConfiguration('robot_namespace')),
        Node(
            package='astrobot_lidar_driver', executable='rtx_lidar_driver', output='screen',
            condition=rtx, parameters=[sim_time]),
        # No name here: a name would also rename the estimator node this process hosts.
        Node(
            package='astrobot_supervisor', executable='localization_supervisor',
            output='screen', parameters=[LaunchConfiguration('lio_config'), sim_time],
            remappings=[('imu', 'imu_physics'), ('points', 'lidar_selected/points')]),
        Node(
            package='astrobot_groundmap', executable='groundmap', output='screen',
            parameters=[sim_time]),
        Node(
            package='astrobot_planning', executable='planner', output='screen',
            parameters=[sim_time]),
        Node(
            package='astrobot_control', executable='path_tracker', output='screen',
            parameters=[robot, sim_time]),
        Node(
            package='astrobot_control', executable='command_mux', name='command_mux',
            output='screen', parameters=[robot, LaunchConfiguration('mux_config'), sim_time]),
        Node(
            package='astrobot_supervisor', executable='system_monitor', output='screen',
            parameters=[LaunchConfiguration('monitor_config'), sim_time]),
    ])
    mission = GroupAction([
        PushRosNamespace(LaunchConfiguration('robot_namespace')),
        Node(
            package='astrobot_exploration', executable='exploration_manager',
            name='exploration_manager', output='screen',
            condition=IfCondition(LaunchConfiguration('start_mission')),
            parameters=[LaunchConfiguration('mission_params'), sim_time, mission_sources]),
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            'mission', default_value='explore_radius',
            description='explore_radius | sample_return | teleop_click'),
        DeclareLaunchArgument('mission_params', default_value=mission_params),
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'robot_config', default_value=config('astrobot_launch', 'robot.yaml')),
        DeclareLaunchArgument('lio_config', default_value=config('astrobot_lio', 'lio.yaml')),
        DeclareLaunchArgument(
            'mux_config', default_value=config('astrobot_control', 'command_mux.yaml')),
        DeclareLaunchArgument(
            'monitor_config', default_value=config('astrobot_supervisor', 'system_monitor.yaml')),
        DeclareLaunchArgument(
            'lidar', default_value='physx',
            description='physx (the simulator publishes the navigation streams) | rtx (raw '
                        'RTX scans through rtx_lidar_driver)'),
        DeclareLaunchArgument('slam_start_delay', default_value='15.0'),
        DeclareLaunchArgument('mission_start_delay', default_value='35.0'),
        DeclareLaunchArgument('start_mission', default_value='true'),
        DeclareLaunchArgument('mosaic_half_extent_m', default_value='30.0'),
        TimerAction(period=LaunchConfiguration('slam_start_delay'), actions=[rover]),
        TimerAction(period=LaunchConfiguration('mission_start_delay'), actions=[mission]),
    ])
