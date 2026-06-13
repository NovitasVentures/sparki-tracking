from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('sparki_gaze'), 'config', 'params.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file),
        Node(
            package='sparki_gaze',
            executable='capture_node',
            name='capture_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='sparki_gaze',
            executable='iris_node',
            name='iris_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='sparki_gaze',
            executable='servo_node',
            name='servo_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='sparki_gaze',
            executable='intent_node',
            name='intent_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='sparki_gaze',
            executable='planner_node',
            name='planner_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='sparki_gaze',
            executable='sparki_bridge_node',
            name='sparki_bridge_node',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
