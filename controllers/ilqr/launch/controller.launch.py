from launch import LaunchDescription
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
    data_recording_config = PathJoinSubstitution(
        [FindPackageShare('data_recording'), 'config', 'config.yaml']
    )
    recorded_bags = PathJoinSubstitution(
        [FindPackageShare('data_recording'), '..', '..', 'recorded_bags']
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
                package='ilqr',
                executable='ilqr_node',
                name='ilqr_node',
                output='screen',
                parameters=[ilqr_params],
            ),
            Node(
                package='data_recording',
                executable='data_recording.py',
                name='data_recording',
                output='screen',
                parameters=[
                    data_recording_config,
                    {
                        'output_directory': recorded_bags,
                        'rosbag_prefix': 'crow',
                    },
                ],
            ),
        ]
    )
