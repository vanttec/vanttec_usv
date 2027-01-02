"""
Launches the whole boat, one launch file per package.
Each package can be turned off with <package>:=false.

On the Jetson, usv-can.service and localization_ros.service may already be running:
stop them first, or use can:=false localization:=false. Two copies of the same driver conflict.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def package_launch(package, file, enabled_by, arguments=()):
    """Include a launch file of a package, only if the argument enabled_by is true."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', file])),
        launch_arguments={name: LaunchConfiguration(name) for name in arguments}.items(),
        condition=IfCondition(LaunchConfiguration(enabled_by)),
    )


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('site', default_value='default',
                              description='Site file in usv_localization/config/sites/, without .yaml. '
                                          'Used by localization and by the planner.'),
        DeclareLaunchArgument('controller', default_value='aitsmc',
                              choices=['aitsmc', 'classic_pid'],
                              description='Low-level controller'),
        DeclareLaunchArgument('can_interface', default_value='can_vtec',
                              description='SocketCAN interface connected to the STM32 bus'),
        DeclareLaunchArgument('can', default_value='true',
                              description='Start usv_can'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='Start the SBG driver and usv_localization'),
        DeclareLaunchArgument('control', default_value='true',
                              description='Start the planner, the LOS and the controller'),
        DeclareLaunchArgument('missions', default_value='true',
                              description='Start the obstacle register and the mission handler'),
        DeclareLaunchArgument('vision', default_value='false',
                              description='Start visionsystemx (needs CUDA and the ZED SDK)'),
    ]

    system_validation_node = Node(
        package='usv_utils',
        executable='system_validation_node',
        output='screen',
    )

    # The telemetry (usv_comms/sik_boat_node.py) is left out: the node does not start yet.
    return LaunchDescription(arguments + [
        package_launch('usv_can', 'can_launch.py', 'can', ['can_interface']),
        package_launch('usv_localization', 'localization_launch.py', 'localization', ['site']),
        package_launch('usv_missions', 'mission_launch.py', 'missions'),
        package_launch('visionsystemx', 'vision.launch.py', 'vision'),
        package_launch('usv_control', 'usv_control_launch.py', 'control', ['site', 'controller']),
        system_validation_node,
    ])
