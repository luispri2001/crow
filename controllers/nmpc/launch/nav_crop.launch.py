from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    wp_gen_launch = PathJoinSubstitution(
        [FindPackageShare('wp_gen'), 'launch', 'wp_gen_test.launch.py']
    )

    return LaunchDescription(
        [
            Node(
                package='nmpc',
                executable='nmpc_node.py',
                name='nmpc_node',
                output='screen',
                parameters=[nmpc_params],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz',
                arguments=['-d', rviz_config],
                output='screen',
            ),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(wp_gen_launch)),
        ]
    )
