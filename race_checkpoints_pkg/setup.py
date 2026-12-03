import os
from glob import glob

from setuptools import setup

package_name = 'race_checkpoints_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='team@example.com',
    description='Checkpoint order checking and lap timing on top of lane following',
    license='MIT',
    entry_points={
        'console_scripts': [
            'checkpoint_detector_node = race_checkpoints_pkg.checkpoint_detector_node:main',
            'lap_manager_node = race_checkpoints_pkg.lap_manager_node:main',
            'make_markers = race_checkpoints_pkg.make_markers:main',
            'aruco_identify_node = race_checkpoints_pkg.aruco_identify_node:main',
            'race_gui_node = race_checkpoints_pkg.race_gui_node:main',
            'race_demo_node = race_checkpoints_pkg.race_demo_node:main',
            'lane_detection_node = race_checkpoints_pkg.lane_detection_node:main',
            'car_control = race_checkpoints_pkg.car_control:main',
        ],
    },
)
