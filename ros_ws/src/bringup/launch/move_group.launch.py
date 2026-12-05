"""MoveIt move_group (OMPL, Pilz) for the arm, on the robot_description that robot.launch.py publishes.
Against the Isaac virtual robot (robot.launch.py mode:=virtual) pass use_sim_time:=true."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config_dir = Path(share('waffle_bringup')) / 'config'
    config = (MoveItConfigsBuilder('waffle_rmx52', package_name='waffle_bringup')
              .robot_description(file_path=Path(share('waffle_description')) / 'urdf/waffle.urdf.xacro')
              .robot_description_semantic(file_path=config_dir / 'waffle.srdf')
              .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])  # Pilz PTP: sim_teacher.py
              .pilz_cartesian_limits()
              .to_moveit_configs().to_dict())
    config['publish_robot_description_semantic'] = True
    # MoveIt keeps controller callbacks alive during shutdown: keep their plugin loaded until rclcpp has destroyed them.
    plugin = Path(get_package_prefix('moveit_simple_controller_manager')) / 'lib/libmoveit_simple_controller_manager.so'
    preload = os.pathsep.join(filter(None, (str(plugin), os.environ.get('LD_PRELOAD'))))
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true against mode:=virtual'),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=[config, sim_time],
             additional_env={'LD_PRELOAD': preload}),
        Node(package='rviz2', executable='rviz2', parameters=[config, sim_time], arguments=['-d', str(config_dir / 'moveit.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
