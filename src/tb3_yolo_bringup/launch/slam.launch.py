import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

    ld = LaunchDescription()

    # Paths ==========================================================
    pkg_tb3_yolo_bringup = FindPackageShare("tb3_yolo_bringup")
    # pkg_turtlebot3_cartographer = FindPackageShare("turtlebot3_cartographer")
    pkg_cartographer_ros = FindPackageShare("cartographer_ros")

    # Launch Arguments / Configs ==========================================================
    # Sim time
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    arg_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')
    ld.add_action(arg_use_sim_time)
    
    # Cartographer config dir
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir',
        default=PathJoinSubstitution([pkg_tb3_yolo_bringup, 'params']))
    arg_cartographer_config_dir = DeclareLaunchArgument(
        'cartographer_config_dir',
        default_value=cartographer_config_dir,
        description='Full path to config file to load')
    ld.add_action(arg_cartographer_config_dir)

    # Cartographer basename
    configuration_basename = LaunchConfiguration('configuration_basename', default='slam.lua')
    arg_configuration_basename = DeclareLaunchArgument(
        'configuration_basename',
        default_value=configuration_basename,
        description='Name of lua file for cartographer')
    ld.add_action(arg_configuration_basename)

    # Resolution
    resolution = LaunchConfiguration('resolution', default='0.02')
    arg_resolution = DeclareLaunchArgument(
            'resolution',
            default_value=resolution,
            description='Resolution of a grid cell in the published occupancy grid')
    ld.add_action(arg_resolution)

    # Period sec for occupancy grid
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    arg_period_sec = DeclareLaunchArgument(
            'publish_period_sec',
            default_value=publish_period_sec,
            description='OccupancyGrid publishing period')
    ld.add_action(arg_period_sec)

    # Use RViz
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    arg_use_rviz = DeclareLaunchArgument(
            'use_rviz',
            default_value=use_rviz,
            description='True to use RViz, False otherwise')
    ld.add_action(arg_use_rviz)

    node_cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', cartographer_config_dir,
                    '-configuration_basename', configuration_basename])
    ld.add_action(node_cartographer)

    node_cartographer_occupancy_grid = Node(
        package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec])
    ld.add_action(node_cartographer_occupancy_grid)

    rviz_path = PathJoinSubstitution([pkg_tb3_yolo_bringup, 'rviz', 'slam.rviz'])
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen')
    ld.add_action(node_rviz)

    return ld