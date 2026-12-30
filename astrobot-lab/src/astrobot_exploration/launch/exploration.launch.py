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
The mission manager on its own, reading the core's topics.

  ros2 launch astrobot_exploration exploration.launch.py mission:=explore_radius

mission picks config/<mission>.yaml (explore_radius, sample_return, teleop_click). Reads
groundmap/tiles, lio/odom and lio/keyframe_correction; calls navigate_to; writes
exploration/status, exploration/events and exploration/selected_goal.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission_params = PathJoinSubstitution([
        FindPackageShare('astrobot_exploration'), 'config',
        [LaunchConfiguration('mission'), '.yaml']])
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='explore_radius'),
        DeclareLaunchArgument('mission_params', default_value=mission_params),
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='astrobot_exploration', executable='exploration_manager',
            name='exploration_manager', namespace=LaunchConfiguration('robot_namespace'),
            output='screen',
            parameters=[
                LaunchConfiguration('mission_params'),
                {'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'map_source': 'ground_tiles', 'pose_source': 'odometry'}]),
    ])
