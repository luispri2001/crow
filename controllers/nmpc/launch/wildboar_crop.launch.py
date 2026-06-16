from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nmpc_params = PathJoinSubstitution(
        [FindPackageShare('nmpc'), 'config', 'nmpc_params.yaml']
    )
    wp_gen_params = PathJoinSubstitution(
        [FindPackageShare('wp_gen'), 'config', 'wp_gen_params.yaml']
    )
    model_path = PathJoinSubstitution([FindPackageShare('inference'), 'models'])

    publish_cmd_vel = LaunchConfiguration('publish_cmd_vel')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'publish_cmd_vel',
                default_value='true',
                description='Publish the controller output to /cmd_vel',
            ),
            Node(
                package='inference',
                executable='RTInference.py',
                name='RTInference',
                output='screen',
                parameters=[
                    {
                        'model_path': model_path,
                        'scan_topic': '/scan',
                        'lidar_plot_topic': '/lidar_plot',
                        'crop_lines_topic': '/crop_lines',
                    }
                ],
            ),
            Node(
                package='wp_gen',
                executable='wp_gen_node.py',
                name='wp_gen',
                output='screen',
                parameters=[wp_gen_params],
            ),
            Node(
                package='nmpc',
                executable='nmpc_node.py',
                name='nmpc_node',
                output='screen',
                parameters=[nmpc_params, {'publish_cmd_vel': publish_cmd_vel}],
            ),
        ]
    )
