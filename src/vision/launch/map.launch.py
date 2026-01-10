from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_vision = get_package_share_directory('vision')
    map_file = os.path.join(pkg_vision, 'maps', 'map.yaml')
    rviz_config = os.path.join(pkg_vision, 'rviz', 'map4.rviz')
    urdf_file_env = os.path.join(pkg_vision, 'urdf', 'env.urdf')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_file}]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server']}
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    spawn_env = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'env',
            '-file', urdf_file_env
        ]
    )

    return LaunchDescription([
        map_server,
        lifecycle_manager,
        rviz,
        #spawn_env
    ])