from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    ruta_paquete = get_package_share_directory('usv_missions')
    ruta_yaml = os.path.join(ruta_paquete, 'config', 'waypoint_publisher.yaml')

    nodo = Node(
        package='usv_missions',
        executable='waypoint_publisher',
        name='waypoint_publisher',
        parameters=[ruta_yaml],
        output='screen'
    )

    return LaunchDescription([nodo])
