"""
Launches the whole control chain: A* planner, LOS guidance and one low-level controller.
It does not start localization or the CAN interface.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch_dir = [FindPackageShare('usv_control'), 'launch']

    site = DeclareLaunchArgument(
        'site', default_value='default',
        description='Site file in usv_localization/config/sites/, without .yaml. '
                    'Use the same one as in localization.')

    controller = DeclareLaunchArgument(
        'controller', default_value='aitsmc',
        choices=['aitsmc', 'classic_pid'],
        description='Low-level controller')

    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(launch_dir + ['a_star_planner_launch.py'])),
        launch_arguments={'site': LaunchConfiguration('site')}.items(),
    )

    # los_aitsmc_launch.py or los_classic_pid_launch.py
    los_and_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                launch_dir + [['los_', LaunchConfiguration('controller'), '_launch.py']])),
    )

    return LaunchDescription([site, controller, los_and_controller, planner])
