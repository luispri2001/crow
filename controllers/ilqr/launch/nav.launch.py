from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ilqr_params = PathJoinSubstitution(
        [FindPackageShare('ilqr'), 'config', 'ilqr_params.yaml']
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('nmpc'), 'config', 'rviz', 'nav.rviz']
    )

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('terrasentia_world'),
                            'launch',
                            'basic_world.launch.py',
                        ]
                    )
                )
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('terrasentia_description'),
                            'launch',
                            'launch_default_ts3.launch.py',
                        ]
                    )
                )
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz',
                arguments=['-d', rviz_config],
                output='screen',
            ),
            Node(
                package='ilqr',
                executable='ilqr_node',
                name='ilqr_node',
                output='screen',
                parameters=[ilqr_params],
            ),
        ]
    )
