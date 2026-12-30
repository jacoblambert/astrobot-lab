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
The estimator on its own.

  ros2 launch astrobot_lio lio.launch.py

astrobot_lio is a lifecycle node; the rover runs it inside astrobot_supervisor, which drives
its lifecycle.
Here the node is configured and activated by two timed `ros2 lifecycle set` calls. Reads
imu_physics and lidar_selected/points; writes lio/odom, lio/registered_sweep,
lio/keyframe_correction and lio/status.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def lifecycle(delay, transition):
    node = ['/', LaunchConfiguration('robot_namespace'), '/lio']
    return TimerAction(period=delay, actions=[
        ExecuteProcess(cmd=['ros2', 'lifecycle', 'set', node, transition], output='screen')])


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('astrobot_lio'), 'config', 'lio.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='astrobot_0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lio_config', default_value=config),
        Node(
            package='astrobot_lio', executable='lio_node',
            namespace=LaunchConfiguration('robot_namespace'), output='screen',
            parameters=[
                LaunchConfiguration('lio_config'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            remappings=[
                ('imu', 'imu_physics'), ('points', 'lidar_selected/points'),
                ('odom', 'lio/odom'), ('status', 'lio/status'),
                ('registered_sweep', 'lio/registered_sweep'),
                ('keyframe_correction', 'lio/keyframe_correction')]),
        lifecycle(2.0, 'configure'),
        lifecycle(4.0, 'activate'),
    ])
