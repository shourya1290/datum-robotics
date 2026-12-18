import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    robot_arg = DeclareLaunchArgument('robot', default_value='hexapod')
    desc_dir = get_package_share_directory('playground_description')
    urdf_path = os.path.join(desc_dir, 'urdf', 'hexapod.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    return LaunchDescription([
        robot_arg,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
        ),
        Node(
            package='playground_gait',
            executable='gait_node',
            output='screen',
        ),
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            parameters=[{'port': 9090}],
        ),
    ])
