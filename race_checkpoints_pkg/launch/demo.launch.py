"""GUI demo with the car standing still: fake checkpoint timetable -> real lap manager -> GUI.

The lap manager's motor output is redirected to /demo/cmd_vel, so this can never move the car.
Camera is optional: if it is running, the GUI shows it; otherwise the camera panel stays empty.
Results go to /tmp/race_demo_results, not the real results folder.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    race_cfg = os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'config', 'race.yaml')
    return LaunchDescription([
        Node(package='race_checkpoints_pkg', executable='lap_manager_node', output='screen',
             parameters=[race_cfg, {'input_cmd_topic': '/demo/cmd_vel_lane',
                                    'output_cmd_topic': '/demo/cmd_vel',
                                    'results_dir': '/tmp/race_demo_results'}]),
        Node(package='race_checkpoints_pkg', executable='race_demo_node', output='screen'),
        Node(package='race_checkpoints_pkg', executable='race_gui_node', output='screen'),
    ])
