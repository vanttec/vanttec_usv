"""
Launches the LOS guidance and the classic PID controller.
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

    pid = Node(
        package='usv_control',
        executable='classic_pid_node',
        output='screen',
        parameters=[os.path.join(config_dir, 'classic_pid.yaml')],
    )

    return LaunchDescription([los, pid])