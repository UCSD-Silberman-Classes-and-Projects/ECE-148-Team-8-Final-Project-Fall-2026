"""Lane following + checkpoint detection + lap manager + GUI.

Run AFTER all_nodes.launch.py with camera_nav: 0 in node_config.yaml (camera + VESC still come
up via all_components). This launch starts the class lane nodes itself, with lane_guidance's
/cmd_vel remapped to /cmd_vel_lane so the lap manager can hold the car until START and stop it
after the last lap.

  ros2 launch race_checkpoints_pkg race.launch.py            # full race (lap count from the GUI / race.yaml)
  ros2 launch race_checkpoints_pkg race.launch.py laps:=1    # quick test: START then GOAL stops it

  ros2 launch race_checkpoints_pkg race.launch.py lane:=class  # old outdoor track: class yellow-line detector

Default (indoor roundabout): our lane_detection_node follows the blue outer edge in circle mode (fixed
left turn, the edge only fine-tunes it, firmer turn in the entry gaps) and publishes /centroid; the class
lane_guidance_node steers from it (PID overridden in race.yaml: lane_guidance_node, Kp 0.60 / Kd 0.15).
Settings saved in the GUI (http://<car>:8080, Race settings) apply live to the running nodes.
laps:=N beats the lap count saved in the GUI for this run, until the next save in the GUI.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lane_pkg = 'ucsd_robocar_lane_detection2_pkg'
    lane_cfg = os.path.join(get_package_share_directory(lane_pkg), 'config', 'ros_racer_calibration.yaml')
    race_cfg = os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'config', 'race.yaml')
    laps = ParameterValue(LaunchConfiguration('laps'), value_type=int)
    use_class = IfCondition(PythonExpression(["'", LaunchConfiguration('lane'), "' == 'class'"]))
    use_ours = IfCondition(PythonExpression(["'", LaunchConfiguration('lane'), "' != 'class'"]))

    return LaunchDescription([
        DeclareLaunchArgument('laps', default_value='0',
                              description='laps before the car stops for this run (0 = GUI / race.yaml; 1 = quick test)'),
        DeclareLaunchArgument('lane', default_value='circle',
                              description='circle = blue-edge circle following (indoor roundabout), class = class yellow-line detector (old track)'),
        Node(package='race_checkpoints_pkg', executable='lane_detection_node', output='screen',
             parameters=[race_cfg], condition=use_ours),
        Node(package=lane_pkg, executable='lane_detection_node', output='screen', parameters=[lane_cfg],
             condition=use_class),
        # class steering (PID from the class calibration, overridden by race.yaml: lane_guidance_node)
        Node(package=lane_pkg, executable='lane_guidance_node', output='screen', parameters=[lane_cfg, race_cfg],
             remappings=[('/cmd_vel', '/cmd_vel_lane')]),
        Node(package='race_checkpoints_pkg', executable='checkpoint_detector_node', output='screen',
             parameters=[race_cfg]),
        Node(package='race_checkpoints_pkg', executable='lap_manager_node', output='screen',
             parameters=[race_cfg, {'laps_override': laps}]),
        Node(package='race_checkpoints_pkg', executable='race_gui_node', output='screen'),
    ])
