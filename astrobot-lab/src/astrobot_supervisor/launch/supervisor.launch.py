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
Localization supervisor (it hosts the astrobot_lio estimator) and system monitor.

  ros2 launch astrobot_supervisor supervisor.launch.py

Reads imu_physics and lidar_selected/points; writes lio/*, localization/status and
system/health.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def config(package, name):
    return PathJoinSubstitution([FindPackageShare(package), 'config', name])


def generate_launch_description():
    namespace = LaunchConfiguration('robot_namespace')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='astrobot_supervisor', executable='localization_supervisor',
            namespace=namespace, output='screen',
            parameters=[config('astrobot_lio', 'lio.yaml'), sim_time],
            remappings=[('imu', 'imu_physics'), ('points', 'lidar_selected/points')]),
        Node(
            package='astrobot_supervisor', executable='system_monitor',
            namespace=namespace, output='screen',
            parameters=[config('astrobot_supervisor', 'system_monitor.yaml'), sim_time]),
    ])
