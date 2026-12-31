"""
Launches the LOS guidance and the AITSMC controller.
Do not run it together with another controller: both publish the thrusters.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('usv_control'), 'config')

    los = Node(
        package='usv_control',
        executable='los_steering_node',
        output='screen',
    )

    aitsmc = Node(
        package='usv_control',
        executable='aitsmc_new_node',
        # Without output='screen': AITSMC_NEW prints SIDESLIP 100 times per second.
        parameters=[os.path.join(config_dir, 'aitsmc_new.yaml')],
    )

    return LaunchDescription([los, aitsmc])