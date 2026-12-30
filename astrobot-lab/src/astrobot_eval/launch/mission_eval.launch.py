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
Ground-truth scorer for one simulated mission (simulation tooling).

  ros2 launch astrobot_eval mission_eval.launch.py mission:=explore_radius output:=eval.json

The scorer is a plain command-line program (scripts/run_mission.sh --eval runs it the same
way); it ends by itself after `duration` simulation seconds or when the mission reports done.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mission', default_value='explore_radius',
            description='explore_radius | sample_return'),
        DeclareLaunchArgument('duration', default_value='900.0'),
        DeclareLaunchArgument('output', default_value='eval.json'),
        ExecuteProcess(
            cmd=[
                'ros2', 'run', 'astrobot_eval', 'mission_eval',
                '--mission-mode', LaunchConfiguration('mission'),
                '--duration', LaunchConfiguration('duration'),
                '--home-from-gt-start', '--output', LaunchConfiguration('output')],
            output='screen'),
    ])
