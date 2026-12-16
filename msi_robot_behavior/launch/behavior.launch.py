"""Start algorithm_task (GUI command dispatcher) and all behavior nodes."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('msi_robot_behavior'), 'config')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='msi_robot_behavior',
            executable='algorithm_task',
            name='msi_algorithm_task',
            output='screen',
            parameters=[os.path.join(config_dir, 'algorithm_task.yaml'), {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='msi_robot_behavior',
            executable='behavior_move_to_target',
            name='msi_behavior_move_to',
            output='screen',
            parameters=[os.path.join(config_dir, 'move_to.yaml'), {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='msi_robot_behavior',
            executable='behavior_path_follow',
            name='msi_behavior_path_follow',
            output='screen',
            parameters=[os.path.join(config_dir, 'path_follow.yaml'), {'use_sim_time': use_sim_time}],
        ),
    ])
