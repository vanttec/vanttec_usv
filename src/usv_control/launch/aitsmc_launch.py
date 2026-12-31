"""
Launches the AITSMC controller to drive it with the joystick.
Use it with usv_utils/launch/test_aitsmc_joy_launch.py, which publishes /guidance/desired_*.
To follow a path, run los_aitsmc_launch.py instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('usv_control'), 'config')

    aitsmc = Node(
        package='usv_control',
        executable='aitsmc_new_node',
        output='screen',
        remappings=[
            ('setpoint/velocity', '/guidance/desired_velocity'),
            ('setpoint/heading', '/guidance/desired_heading'),
        ],
        parameters=[os.path.join(config_dir, 'aitsmc_new.yaml')],
    )

    return LaunchDescription([aitsmc])