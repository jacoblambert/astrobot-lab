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
Planner and navigator on their own.

  ros2 launch astrobot_planning planner.launch.py

Reads groundmap/tiles, lio/odom and lio/keyframe_correction; serves the navigate_to
action and the compute_path service, and calls the path tracker (follow_path).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('robot_namespace')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='astrobot_planning', executable='planner',
            namespace=namespace, output='screen',
            parameters=[sim_time]),
    ])
