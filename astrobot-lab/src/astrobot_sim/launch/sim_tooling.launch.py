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
Simulation tooling beside the rover: what the scorer and the console read.

Not part of the rover (astrobot_launch rover.launch.py) and not in its control loop.

  ros2 launch astrobot_sim sim_tooling.launch.py

  gt_diagnostics           progress diagnostics from ground truth
  groundmap_nav2_adapter   terrain/exploration_map and the cost maps as occupancy grids
  lio_adapter              slam/pose_corrected (the IMU in the map)
  map_to_odom_tf           map -> odom on /tf
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    lio_config = PathJoinSubstitution([FindPackageShare('astrobot_lio'), 'config', 'lio.yaml'])
    tooling = GroupAction([
        PushRosNamespace(LaunchConfiguration('robot_namespace')),
        Node(
            package='astrobot_sim', executable='gt_diagnostics', name='diagnostics',
            output='screen',
            parameters=[{
                **sim_time, 'publish_topic': 'diagnostics', 'period_sec': 2.0,
                'path_corridor_radius_m': 0.35, 'goal_radius_m': 0.75,
                'progress_timeout_sec': 35.0}]),
        Node(
            package='astrobot_sim', executable='groundmap_nav2_adapter', output='screen',
            parameters=[{
                **sim_time, 'mosaic_half_extent_m': ParameterValue(
                    LaunchConfiguration('mosaic_half_extent_m'), value_type=float)}]),
        Node(
            package='astrobot_localization', executable='lio_adapter', name='lio_adapter',
            output='screen', parameters=[lio_config, sim_time, {'reset_terrain': False}]),
        Node(
            package='astrobot_localization', executable='map_to_odom_tf',
            name='slam_map_to_odom_tf', output='screen',
            parameters=[{
                **sim_time, 'slam_pose_topic': 'slam/pose_corrected', 'odom_topic': 'odom',
                'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base_link',
                'base_offset_x': 0.264, 'base_offset_y': 0.017,
                'base_yaw_offset': 3.141592653589793, 'publish_rate_hz': 30.0}]),
    ])
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_delay', default_value='15.0'),
        DeclareLaunchArgument('mosaic_half_extent_m', default_value='30.0'),
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[tooling]),
    ])
