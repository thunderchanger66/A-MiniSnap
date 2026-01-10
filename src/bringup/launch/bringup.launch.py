from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(
                get_package_share_directory('vision'),
                'launch',
                'map.launch.py'
            )]
        )
    )

    compute = Node(
        package='compute',
        executable='compute',
        name='compute',
        output='screen'
    )

    to_fly = Node(
        package='to_fly',
        executable='to_fly',
        name='to_fly',
        output='screen'
    )

    pos_use = Node(
        package='pos_use',
        executable='pos_use',
        name='pos_use',
        output='screen'
    )

    return LaunchDescription([
        vision,
        compute,
        to_fly,
        pos_use
    ])