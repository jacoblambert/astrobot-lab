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
Path tracker and command mux on their own.

  ros2 launch astrobot_control control.launch.py

The tracker serves follow_path and writes cmd_vel_nav; the mux turns cmd_vel_nav and
cmd_vel_teleop into cmd_vel while localization/status allows motion. Rover geometry
and limits are the node defaults here: astrobot_launch passes config/robot.yaml.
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
            package='astrobot_control', executable='path_tracker',
            namespace=namespace, output='screen',
            parameters=[sim_time]),
        Node(
            package='astrobot_control', executable='command_mux', name='command_mux',
            namespace=namespace, output='screen',
            parameters=[config('astrobot_control', 'command_mux.yaml'), sim_time]),
    ])
