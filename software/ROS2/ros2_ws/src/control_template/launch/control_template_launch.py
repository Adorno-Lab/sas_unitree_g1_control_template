from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'sigterm_timeout',
            default_value='30'
        ),
        Node(
            package='control_template',
            executable='control_template_node',
            name='control_template_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                PathJoinSubstitution([FindPackageShare('control_template'), 'config', 'control_template.yaml']),
            ]
        ),
    ])
