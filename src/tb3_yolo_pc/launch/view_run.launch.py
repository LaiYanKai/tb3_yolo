import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

    ld = LaunchDescription()

    # Paths ==========================================================
    pkg_tb3_yolo_pc = FindPackageShare("tb3_yolo_pc")

    # Nodes ==========================================================
    node_viewer = Node(
        package='tb3_yolo_camera',
        executable='tb3_yolo_viewer',
        name='tb3_yolo_viewer',
        parameters=[{'topic': '/yolo/image/compressed', 'window': 'view_yolo'}],
        output='screen',
    )
    ld.add_action(node_viewer)

    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', 
            PathJoinSubstitution([
                pkg_tb3_yolo_pc,
                'rviz',
                'run.rviz'
            ])
        ],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )
    ld.add_action(node_rviz)

    return ld