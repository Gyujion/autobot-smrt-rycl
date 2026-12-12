"""Nav2 on a saved map: ros2 launch waffle_navigation nav2.launch.py map:=<map.yaml> [controller:=rpp_shim|mppi|mppi_shim|rpp]
[rviz:=true] [use_sim_time:=...] [ekf:=true]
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

rviz:=true opens nav2_bringup's nav2_default_view.rviz without its Selector and Docking panels (a copy made here):
they ask smoother_server / docking_server, which this file does not start, and retried with "Failed to load plugins"
every 5 s.

controller: FollowPath in nav2_params.yaml holds both the RPP and the MPPI parameters; this sets its plugin in a copy
of the file (the yaml itself is left as it is), so RPP and MPPI runs use the same everything else."""
import copy
import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

# (package, component, node name, extra remaps), started and activated in this order. All of them run as components in
# one container process: Fast DDS sends a robot topic over Wi-Fi once per subscribing process, so with one process per
# node the Pi sent /tf 8 times, /scan 4 times and /odom 3 times, and its Wi-Fi flooded once Nav2 came up (ping
# 13 ms -> 3-7 s, TF lost; 2026-12-04). The isolated container gives each node its own executor thread.
NODES = [('nav2_map_server', 'nav2_map_server::MapServer', 'map_server', []),
         ('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl', []),
         ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', []),
         ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
          [('cmd_vel', 'cmd_vel_nav')]),
         ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor', []),
         ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', [])]
LIFECYCLE_NODES = [name for _, _, name, _ in NODES]
UNUSED_PANELS = {'nav2_rviz_plugins/Selector', 'nav2_rviz_plugins/Docking'}  # their servers are not started here
# mppi: MPPI alone; its PathAngleCritic turns the robot toward the path (nav2_params.yaml). mppi_shim: MPPI inside the
# rotation shim, which turns in place first; in a bin corner (0.18 m from the bin, inside the 0.264 m turning circle)
# the shim and MPPI took the heading in turns and the shim kept asking for a turn it could not make (bag 2026-12-04).
# The shim reads its primary's parameters under FollowPath.primary_controller, copied there from FollowPath here.
SHIM = 'nav2_rotation_shim_controller::RotationShimController'
MPPI = 'nav2_mppi_controller::MPPIController'
RPP = 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
CONTROLLERS = {'rpp': (RPP, None),
               'mppi': (MPPI, None),
               'mppi_shim': (SHIM, MPPI),
               'rpp_shim': (SHIM, RPP)}


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    controller = arg('controller').lower()
    if controller not in CONTROLLERS:
        raise RuntimeError(f"controller:={controller}: use one of {', '.join(CONTROLLERS)}")
    with open(arg('params')) as f:
        params = yaml.safe_load(f)
    follow = params['controller_server']['ros__parameters']['FollowPath']
    plugin, primary = CONTROLLERS[controller]
    if primary:  # the shim reads its primary's parameters under FollowPath.primary_controller (Kilted and later)
        follow['primary_controller'] = {**copy.deepcopy(follow), 'plugin': primary}  # a copy: no yaml aliases
    follow['plugin'] = plugin
    params['map_server']['ros__parameters']['yaml_filename'] = arg('map')
    # components take a plain parameter file, so resolve the yaml's $(find-pkg-share ...) here
    bt = params['bt_navigator']['ros__parameters']
    bt['bt_search_directories'] = [d.replace('$(find-pkg-share nav2_bt_navigator)',
                                             get_package_share_directory('nav2_bt_navigator'))
                                   for d in bt['bt_search_directories']]
    share = get_package_share_directory('waffle_navigation')
    for planner in params['planner_server']['ros__parameters'].values():
        if isinstance(planner, dict) and 'lattice_filepath' in planner:
            planner['lattice_filepath'] = planner['lattice_filepath'].replace('$(find-pkg-share waffle_navigation)', share)
    # NavigateToPose without the Spin recovery (config/navigate_to_pose_no_spin.xml says why)
    bt['default_nav_to_pose_bt_xml'] = str(Path(get_package_share_directory('waffle_navigation')) / 'config'
                                           / 'navigate_to_pose_no_spin.xml')
    params_yaml = tempfile.NamedTemporaryFile('w', prefix=f'nav2_{controller}_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, params_yaml, sort_keys=False)
    params_yaml.close()

    with open(PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'rviz', 'nav2_default_view.rviz']).perform(context)) as f:
        rviz = yaml.safe_load(f)
    rviz['Panels'] = [p for p in rviz['Panels'] if p.get('Class') not in UNUSED_PANELS]
    # mission_fsm: objects it remembers (numbered, coloured by status) and the obstacle grid Nav2 gets from them
    latched = {'Depth': 1, 'Durability Policy': 'Transient Local', 'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable'}
    rviz['Visualization Manager']['Displays'] += [
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Mission object map', 'Enabled': True, 'Alpha': 0.6,
         'Color Scheme': 'costmap', 'Topic': dict(latched, Value='/mission/object_map')},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Mission objects', 'Enabled': True,
         'Topic': dict(latched, Value='/mission/objects')},
        # mission_fsm: which category sits in which bin slot (AprilTag read from home, or the default order)
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Mission bins', 'Enabled': True,
         'Topic': dict(latched, Value='/mission/bins')},
        # mission_fsm: spots seen while moving / cut at the image edge (grey < 3, orange = will visit, blue = visited)
        # and the candidate the drive watch is following (yellow, consecutive hits)
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Mission candidates', 'Enabled': True,
         'Topic': dict(latched, Value='/mission/candidates')},
        # mission_fsm explore: floor the wrist camera has seen (0) and not yet (50)
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Seen floor', 'Enabled': True, 'Alpha': 0.35,
         'Color Scheme': 'map', 'Topic': dict(latched, Value='/mission/seen_floor')},
        # recycling_localizer: this frame's clusters (green = candidate, red = dropped + reason) and remembered boxes
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Localizer clusters', 'Enabled': True,
         'Topic': {'Depth': 10, 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                   'Reliability Policy': 'Reliable', 'Value': '/perception/candidate_markers'}}]
    rviz_file = tempfile.NamedTemporaryFile('w', prefix='nav2_', suffix='.rviz', delete=False)
    yaml.safe_dump(rviz, rviz_file, sort_keys=False)
    rviz_file.close()

    sim = {'use_sim_time': arg('use_sim_time') == 'true'}
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [ComposableNode(package=pkg, plugin=plugin, name=name, parameters=[params_yaml.name, sim],
                            remappings=tf + remaps)
             for pkg, plugin, name, remaps in NODES]
    nodes.append(ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                                name='lifecycle_manager_nav2',
                                parameters=[sim, {'autostart': True, 'node_names': LIFECYCLE_NODES}]))
    return [
        ComposableNodeContainer(name='nav2_container', namespace='', package='rclcpp_components',
                                executable='component_container_isolated', output='screen',
                                # the file goes in twice: per component above (a component does not take the
                                # process-wide file) and process-wide here for the child nodes the servers create
                                # themselves (local_costmap/local_costmap ...), which per-component files never reach
                                arguments=['--ros-args', '--params-file', params_yaml.name],
                                composable_node_descriptions=nodes),
        # ekf:=true: odom -> base_footprint from wheel speed + gyro (config/ekf.yaml); the Pi runs odom_tf:=false. Its own
        # process (robot_localization has no component): one more copy of /odom and /imu over Wi-Fi (~2 x 47 Hz, small)
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('waffle_navigation'), 'config', 'ekf.yaml']), sim],
             condition=IfCondition(LaunchConfiguration('ekf'))),
        Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim],
             arguments=['-d', rviz_file.name],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map yaml, e.g. .../maps/map_4_clean.yaml'),
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [FindPackageShare('waffle_navigation'), 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('controller', default_value='rpp_shim', description='rpp_shim (rotation shim + RPP), mppi, mppi_shim or rpp'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('ekf', default_value='false',
                              description='true: robot_localization EKF publishes odom (start the Pi with odom_tf:=false)'),
        OpaqueFunction(function=start),
    ])
