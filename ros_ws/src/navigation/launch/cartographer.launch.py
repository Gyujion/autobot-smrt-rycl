"""Cartographer 2D mapping on the waffle: ros2 launch waffle_navigation cartographer.launch.py [rviz:=true]
Save the map with: ros2 run nav2_map_server map_saver_cli -f <path>"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('waffle_navigation'), 'config'])
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('resolution', default_value='0.02'),
        Node(package='waffle_navigation', executable='cartographer_online', output='screen',
             parameters=[sim, {'configuration_directory': config, 'configuration_basename': 'cartographer.lua'}]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node', output='screen',
             parameters=[sim], arguments=['-resolution', LaunchConfiguration('resolution')]),
        Node(package='rviz2', executable='rviz2', parameters=[sim], output='screen',
             arguments=['-d', PathJoinSubstitution([config, 'cartographer.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
