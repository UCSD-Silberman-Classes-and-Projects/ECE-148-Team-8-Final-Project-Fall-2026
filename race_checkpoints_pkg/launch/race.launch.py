"""Lane following + checkpoint detection + lap manager.

Run AFTER all_nodes.launch.py with camera_nav: 0 in node_config.yaml (camera + VESC still come
up via all_components). This launch starts the class lane nodes itself, with lane_guidance's
/cmd_vel remapped to /cmd_vel_lane so the lap manager can stop the car after the last lap.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    lane_pkg = 'ucsd_robocar_lane_detection2_pkg'
    lane_cfg = os.path.join(get_package_share_directory(lane_pkg), 'config', 'ros_racer_calibration.yaml')
    race_cfg = os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'config', 'race.yaml')

    return LaunchDescription([
        Node(package=lane_pkg, executable='lane_detection_node', output='screen', parameters=[lane_cfg]),
        Node(package=lane_pkg, executable='lane_guidance_node', output='screen', parameters=[lane_cfg],
             remappings=[('/cmd_vel', '/cmd_vel_lane')]),
        Node(package='race_checkpoints_pkg', executable='checkpoint_detector_node', output='screen',
             parameters=[race_cfg]),
        Node(package='race_checkpoints_pkg', executable='lap_manager_node', output='screen',
             parameters=[race_cfg]),
        Node(package='race_checkpoints_pkg', executable='race_gui_node', output='screen'),
    ])
