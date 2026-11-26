"""Step 1: OAK-D camera + ArUco identify node. No lane following, no motors."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    cam = os.path.join(get_package_share_directory('ucsd_robocar_sensor2_pkg'), 'launch', 'camera_oakd.launch.py')
    return LaunchDescription([
        # all_nodes.launch.py passes the same topic_name (from pkg_locations_ucsd.yaml)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(cam),
                                 launch_arguments={'topic_name': '/camera/color/image_raw'}.items()),
        Node(package='race_checkpoints_pkg', executable='aruco_identify_node', output='screen',
             emulate_tty=True),
        Node(package='race_checkpoints_pkg', executable='race_gui_node', output='screen', emulate_tty=True),
    ])
