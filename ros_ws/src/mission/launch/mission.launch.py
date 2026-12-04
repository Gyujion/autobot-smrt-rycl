"""All mission nodes of the flowchart in one launch: perception, manipulation, mission_fsm (or fakes for what is missing).

    ros2 launch waffle_mission mission.launch.py fake:=all                      # no robot, no Nav2: fake world
    ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true    # Isaac/robot + Nav2, fake inspect/pick
    ros2 launch waffle_mission mission.launch.py fake:=none vlm_python:=... vla_python:=... vla_policy:=...

Goes to autobot-smrt-rycl: ros_ws/src/mission/launch/mission.launch.py. The robot (waffle_bringup robot.launch.py) and
Nav2 (waffle_navigation nav2.launch.py) start apart, as before. fake:=
  all   fake_servers.py: Nav2, spin, TF, /odom, /scan, objects, inspect, pick, arm (check_fsm.py's world)
  ai    fake_servers.py --no-nav: only candidates, recycling_pose, /perception/inspect, /manipulation/pick
  none  recycling_localizer.py + vlm_node.py (VLM venv) + vla_node.py (VLA venv and a fine-tuned checkpoint)
Orders: ros2 run waffle_mission chat.py; watch: ros2 run waffle_mission dashboard.py.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {'fake': ('all', 'all | ai | none'),
        'use_sim_time': ('false', 'Isaac Sim clock'),
        'waypoints': ('', 'default: waffle_navigation config/waypoints.yaml'),
        'objects': ('3', 'objects in the arena'),
        'auto_confirm': ('false', 'CONFIRM says yes by itself'),
        'arm_pose': ('observe', '"none": no arm controller'),
        'vlm_python': ('', 'fake:=none: VLM venv python (or $VLM_PYTHON)'),
        'vla_python': ('', 'fake:=none: VLA venv python (or $VLA_PYTHON)'),
        'vla_policy': ('', 'fake:=none: SmolVLA pretrained_model dir (or $VLA_POLICY)')}


def nodes(context):
    arg = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    sim = arg['use_sim_time'] == 'true'
    params = [{'use_sim_time': sim}]
    waypoints = arg['waypoints'] or f"{get_package_share_directory('waffle_navigation')}/config/waypoints.yaml"
    fsm_args = [waypoints, '--objects', arg['objects'], '--arm-pose', arg['arm_pose']]
    fsm_args += ['--auto-confirm'] * (arg['auto_confirm'] == 'true') + ['--use-sim-time'] * sim
    out = [Node(package='waffle_mission', executable='mission_fsm.py', arguments=fsm_args, parameters=params,
                output='screen')]
    if arg['fake'] in ('all', 'ai'):
        out.append(Node(package='waffle_mission', executable='fake_servers.py', parameters=params, output='screen',
                        arguments=['--speed', '1.0'] + ['--no-nav'] * (arg['fake'] == 'ai')))
    else:
        opt = lambda flag, value: [flag, value] if value else []  # noqa: E731, empty: the node reads its env var
        out += [Node(package='recycling_perception', executable='recycling_localizer.py', parameters=params,
                     output='screen'),
                Node(package='recycling_perception', executable='vlm_node.py', parameters=params, output='screen',
                     arguments=opt('--python', arg['vlm_python'])),
                Node(package='recycling_manipulation', executable='vla_node.py', parameters=params, output='screen',
                     arguments=opt('--python', arg['vla_python']) + opt('--policy', arg['vla_policy']))]
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
                             + [OpaqueFunction(function=nodes)])
