"""Nav2 on a saved map: ros2 launch waffle_navigation nav2.launch.py map:=<map.yaml> [controller:=rpp|mppi]
[rviz:=true] [use_sim_time:=...]
Goes to autobot-smrt-rycl: ros_ws/src/navigation/launch/nav2.launch.py

Starts only the nodes this robot drives with, all with config/nav2_params.yaml: map_server + AMCL, then the planner,
controller, behaviors (spin/backup/wait), velocity smoother, collision monitor and bt_navigator, under one
lifecycle_manager. nav2_bringup's localization_launch.py / navigation_launch.py are not used: on Lyrical each brings
its own lifecycle_manager, so with ours three managers raced over the same nodes and bringup aborted when
bt_navigator came up before planner_server. They also start route, docking, following, smoother and waypoint servers
that the default NavigateToPose tree never calls (scripts/patrol.py sends one NavigateToPose per leg).
The one manager activates the nodes in LIFECYCLE_NODES order, so bt_navigator comes up after the servers it calls.

Velocity commands: controller_server / behavior_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed ->
collision_monitor -> cmd_vel (the robot), the same remaps as navigation_launch.py.

The arena is 180 deg symmetric, so check the AMCL start pose (nav2_params.yaml amcl initial_pose, or rviz 2D Pose
Estimate) before sending a goal. use_sim_time follows cartographer.launch.py (false); set it to match the bringup.

controller: FollowPath in nav2_params.yaml holds both the RPP and the MPPI parameters; this sets its plugin in a copy
of the file (the yaml itself is left as it is), so RPP and MPPI runs use the same everything else."""
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

# (package, executable, node name, extra remaps), started and activated in this order
NODES = [('nav2_map_server', 'map_server', 'map_server', []),
         ('nav2_amcl', 'amcl', 'amcl', []),
         ('nav2_planner', 'planner_server', 'planner_server', []),
         ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),
         ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', [])]
LIFECYCLE_NODES = [name for _, _, name, _ in NODES]
CONTROLLERS = {'rpp': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
               'mppi': 'nav2_mppi_controller::MPPIController'}


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    controller = arg('controller').lower()
    if controller not in CONTROLLERS:
        raise RuntimeError(f"controller:={controller}: use one of {', '.join(CONTROLLERS)}")
    with open(arg('params')) as f:
        params = yaml.safe_load(f)
    params['controller_server']['ros__parameters']['FollowPath']['plugin'] = CONTROLLERS[controller]
    params['map_server']['ros__parameters']['yaml_filename'] = arg('map')
    params_yaml = tempfile.NamedTemporaryFile('w', prefix=f'nav2_{controller}_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, params_yaml, sort_keys=False)
    params_yaml.close()

    params_file = ParameterFile(params_yaml.name, allow_substs=True)  # bt_search_directories: $(find-pkg-share ...)
    sim = {'use_sim_time': arg('use_sim_time') == 'true'}
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return [Node(package=pkg, executable=exe, name=name, output='screen', parameters=[params_file, sim],
                 remappings=tf + remaps)
            for pkg, exe, name, remaps in NODES] + [
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav2',
             output='screen', parameters=[sim, {'autostart': True, 'node_names': LIFECYCLE_NODES}]),
        Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim],
             arguments=['-d', PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'rviz', 'nav2_default_view.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map yaml, e.g. .../maps/map_4_clean.yaml'),
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [FindPackageShare('waffle_navigation'), 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('controller', default_value='rpp', description='rpp or mppi'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=start),
    ])
