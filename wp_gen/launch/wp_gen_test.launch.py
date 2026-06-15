from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    wp_gen_params = PathJoinSubstitution(
        [FindPackageShare('wp_gen'), 'config', 'wp_gen_params.yaml']
    )
    model_path = PathJoinSubstitution([FindPackageShare('inference'), 'models'])

    return LaunchDescription(
        [
            Node(
                package='inference',
                executable='RTInference.py',
                name='RTInference',
                output='screen',
                parameters=[{'model_path': model_path}],
            ),
            Node(
                package='wp_gen',
                executable='wp_gen_node.py',
                name='wp_gen',
                output='screen',
                parameters=[wp_gen_params],
            ),
        ]
    )
