from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nmpc_params = PathJoinSubstitution(
        [FindPackageShare('nmpc'), 'config', 'nmpc_params.yaml']
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('nmpc'), 'config', 'rviz', 'nav.rviz']
    )

    return LaunchDescription(
        [
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz',
                arguments=['-d', rviz_config],
                output='screen',
            ),
            Node(
                package='nmpc',
                executable='nmpc_node.py',
                name='nmpc_node',
                output='screen',
                parameters=[nmpc_params],
            ),
        ]
    )
