"""Lanza solo el nodo del Falcon (pruebas o calibracion sin el robot)."""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('an5_falcon'), 'config', 'falcon_params.yaml'])
    return LaunchDescription([
        Node(package='an5_falcon', executable='falcon_node', name='falcon_node',
             output='screen', parameters=[params]),
    ])
