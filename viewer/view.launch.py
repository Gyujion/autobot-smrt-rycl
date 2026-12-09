"""Mission + Nav2 view: foxglove_bridge (ws://localhost:8765, layout viewer/foxglove/mission_layout.json) and, with
rviz:=true, RViz (viewer/rviz2/mission.rviz: Nav2 default view + recycling candidates/pose + wrist camera).
    ros2 launch viewer/view.launch.py [rviz:=true] [use_sim_time:=true]
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(__file__).resolve().parent


def generate_launch_description():
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
             parameters=[{'port': 8765, 'address': '0.0.0.0'}, sim]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(HERE / 'rviz2' / 'mission.rviz')],
             parameters=[sim], output='screen', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
