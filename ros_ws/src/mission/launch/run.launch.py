"""A whole mission run in one launch: the stack in order, a bag, and the dashboard and chat in their own windows.

    ros2 launch waffle_mission run.launch.py mode:=real            # PC side (Pi first: ros_ws/start.sh odom_tf:=false)
    ros2 launch waffle_mission run.launch.py mode:=sim seed:=1     # Isaac Sim, can · PET · carton at random spots

real: Nav2 (EKF) -> mission (VLM + VLA) -> bag + dashboard + chat, in your shell's ROS domain (9).
sim:  Isaac (GUI) -> bringup -> Nav2 -> mission (fake inspect/pick, auto confirm) -> bag + dashboard + chat, domain 30 on
      this PC only. Each step starts when the one before prints that it is ready (SIM READY, BRINGUP READY, Nav2 active,
      mission waiting for an order). sim/random_objects.py places the objects (same seed, same layout).
This terminal shows the mission (FSM) log; Isaac, bringup and Nav2 write to their files under ~/.ros/log/<this launch>.
Type "clean all" in the chat window to start. Stop: Ctrl+C here (the mission cancels Nav2 and stops the wheels first).
Bag: ~/autobot_data/bags/<time>_{real_nav,sim_mission_seedN} (bagall; sim without the camera topics: camera rendering
slows Isaac down, the fake perception does not use it).
"""
import os
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration

REPO = Path(__file__).resolve().parents[4]  # --symlink-install: install's launch points at src
BAGALL = Path('~/waffle_mpx/handoff_tools/bagall.sh').expanduser()
VLA_PYTHON = REPO / 'vla/.venv/bin/python'
VLA_POLICY = Path('~/autobot_data/train/autobot_v1/checkpoints/last/pretrained_model').expanduser()
NO_CAMERA = ['--exclude-topics', '/camera/wrist/color/camera_info', '/camera/wrist/aligned_depth_to_color/camera_info',
             '/camera/wrist/depth/camera_info']


def after(action, text, then):
    """Start `then` (actions) once `action` prints `text` (stdout or stderr), only the first time."""
    fired = []

    def on_io(event):
        if not fired and text in event.text.decode(errors='ignore'):
            fired.append(True)
            return then
        return None
    return RegisterEventHandler(OnProcessIO(target_action=action, on_stdout=on_io, on_stderr=on_io))


def window(title, cmd):
    """A gnome-terminal window (it gets this launch's environment) for an interactive tool."""
    return ExecuteProcess(cmd=['gnome-terminal', '--wait', f'--title={title}', '--'] + cmd, name=title)


def nodes(context):
    mode, seed = LaunchConfiguration('mode').perform(context), LaunchConfiguration('seed').perform(context)
    if mode not in ('real', 'sim'):
        raise RuntimeError(f'mode:={mode}: use real or sim')
    sim = mode == 'sim'
    maps = REPO / 'ros_ws/src/navigation/maps'
    # children print through pipes: unbuffered, or a ready line can sit in a buffer and the next step never starts
    out = [SetEnvironmentVariable('PYTHONUNBUFFERED', '1'), SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0')]
    if sim:
        isaac_python = os.environ.get('ISAAC_SIM_PYTHON')
        if not isaac_python:
            raise RuntimeError('set ISAAC_SIM_PYTHON to the Isaac Sim python')
        objects = subprocess.run(['python3', str(REPO / 'sim/random_objects.py'), '--seed', seed], check=True,
                                 capture_output=True, text=True).stdout.strip()
        print(f'[run] objects (seed {seed}): {objects}')
        out += [SetEnvironmentVariable('ROS_DOMAIN_ID', '30'),
                SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
                UnsetEnvironmentVariable('ROS_STATIC_PEERS')]
        if os.path.exists('/tmp/vopencr'):
            os.remove('/tmp/vopencr')
        # scene by name: a .usda path is also handed to Kit, which then does not load the scene
        isaac = ExecuteProcess(cmd=[isaac_python, 'sim/run_virtual.py', 'random_objects'], cwd=str(REPO), name='isaac',
                               output='log')
        bringup = ExecuteProcess(cmd=[str(REPO / 'ros_ws/start.sh'), 'mode:=virtual'], name='bringup', output='log')
        nav_args = [f'map:={maps / "arena.yaml"}', 'use_sim_time:=true', 'rviz:=true']
        mission_args = ['fake:=ai', 'use_sim_time:=true', 'objects:=3', 'auto_confirm:=true', f'fake_objects:={objects}']
        bag = [str(BAGALL), f'sim_mission_seed{seed}', '--use-sim-time'] + NO_CAMERA
        dash = ['ros2', 'run', 'waffle_mission', 'dashboard.py', '--ros-args', '-p', 'use_sim_time:=true']
    else:
        out.append(SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', str(REPO / 'ros_ws/fastdds.xml')))
        nav_args = [f'map:={maps / "map_6_arena.yaml"}', 'rviz:=true', 'ekf:=true']
        # 12-12: 평가 회차는 자율(발제: 시작 뒤 사람이 대상을 승인하면 수동 개입) -> CONFIRM 이 묻지 않고 yes
        mission_args = ['fake:=none', f'vla_python:={VLA_PYTHON}', f'vla_policy:={VLA_POLICY}', 'auto_confirm:=true']
        bag = [str(BAGALL), 'real_nav']
        dash = ['ros2', 'run', 'waffle_mission', 'dashboard.py']
    nav2 = ExecuteProcess(cmd=['ros2', 'launch', 'waffle_navigation', 'nav2.launch.py'] + nav_args, name='nav2',
                          output='log')
    mission = ExecuteProcess(cmd=['ros2', 'launch', 'waffle_mission', 'mission.launch.py'] + mission_args,
                             name='mission', output='screen')
    tools = [ExecuteProcess(cmd=bag, name='bag', output='log', additional_env={'BAG_DIR': str(Path('~/autobot_data/bags').expanduser())}),
             window('dashboard', dash),
             window('chat (type: clean all)', ['ros2', 'run', 'waffle_mission', 'chat.py'])]
    out += [after(nav2, 'Managed nodes are active', [mission]), after(mission, 'waiting for an order', tools)]
    if sim:
        out += [after(isaac, 'SIM READY', [bringup]), after(bringup, 'BRINGUP READY', [nav2]), isaac]
    else:
        out.append(nav2)
    return out


def generate_launch_description():
    if not BAGALL.exists():
        raise RuntimeError(f'no {BAGALL} (bag recorder)')
    return LaunchDescription([
        DeclareLaunchArgument('mode', description='real (PC side of the robot) or sim (Isaac)'),
        DeclareLaunchArgument('seed', default_value='1', description='sim: object layout (sim/random_objects.py)'),
        OpaqueFunction(function=nodes)])
