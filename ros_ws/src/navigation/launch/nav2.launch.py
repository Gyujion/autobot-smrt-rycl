"""Nav2 on a saved map: ros2 launch waffle_navigation nav2.launch.py map:=<map.yaml> [rviz:=true] [use_sim_time:=...]
Goes to autobot-smrt-rycl: ros_ws/src/navigation/launch/nav2.launch.py

map_server + AMCL (nav2_bringup localization_launch.py) and the planner, controller, behaviors, velocity smoother and
collision monitor (navigation_launch.py), all with config/nav2_params.yaml. On Lyrical those two only start the nodes
(unconfigured); bringup_launch.py owns the one lifecycle_manager, so this file starts it the same way. The arena is
180 deg symmetric, so AMCL
gets no initial pose: set it with rviz 2D Pose Estimate (or /initialpose) before sending a goal.
use_sim_time follows cartographer.launch.py (false); set it to match how the bringup was started."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# localization_launch.py then navigation_launch.py (Lyrical), activated in this order
LIFECYCLE_NODES = ['map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server', 'route_server',
                   'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower',
                   'docking_server', 'following_server']


def generate_launch_description():
    nav2 = PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch'])
    common = {'use_sim_time': LaunchConfiguration('use_sim_time'), 'params_file': LaunchConfiguration('params'),
              'autostart': 'true'}
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map yaml, e.g. .../maps/arena_clean.yaml'),
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [FindPackageShare('waffle_navigation'), 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, 'localization_launch.py'])),
                                 launch_arguments={**common, 'map': LaunchConfiguration('map')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, 'navigation_launch.py'])),
                                 launch_arguments=common.items()),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav2',
             output='screen', parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'), 'autostart': True,
                                           'node_names': LIFECYCLE_NODES}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             arguments=['-d', PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'rviz', 'nav2_default_view.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
