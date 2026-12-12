"""플로우차트의 인지·조작·mission_fsm 노드를 한 번에 실행. 없는 구성은 가짜 서버로 대체 가능.

    ros2 launch waffle_mission mission.launch.py fake:=all                      # 로봇·Nav2 없이 가상 환경
    ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true    # 로봇·Nav2 사용, 판별·집기만 가짜
    ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true fake_objects:=isaac objects:=5  # Isaac 씬
    ros2 launch waffle_mission mission.launch.py fake:=none vlm_python:=... vla_python:=... vla_policy:=...
    ros2 launch waffle_mission mission.launch.py fake:=none vlm_python:=... vlm_adapter:=<LoRA 폴더>  # 미세조정 VLM
    (12-09) fake:=none 의 VLM 기본 = 객관식 질문 + LoRA(~/autobot_data/vlm_train/runs/lora_v2/epoch_3, vla/.venv_vlm):
    실물 INSPECT 12 장에서 can · pet · carton 10/10(종이팩 5/5), 장애물 상자는 모름. vlm_adapter:=none 이면 예전 주관식(동의어)

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/launch/mission.launch.py.
로봇(waffle_bringup robot.launch.py)과 Nav2(waffle_navigation nav2.launch.py)는 기존처럼 별도로 실행한다.
fake 값별 구성:
  all   fake_servers.py: Nav2, spin, TF, /odom, /scan, 물체, 판별, 집기, 팔(check_fsm.py의 가상 환경)
  ai    fake_servers.py --no-nav: 후보, recycling_pose, /perception/inspect, /manipulation/pick만 가짜
  none  recycling_localizer.py + vlm_node.py(VLM 가상환경) + vla_node.py(VLA 가상환경과 미세조정 체크포인트)
명령 입력: ros2 run waffle_mission chat.py. 상태 확인: ros2 run waffle_mission dashboard.py.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# sim/scene.usda의 물체(map = 씬 좌표계): coke_0, coke_5, bottle_01, bottle_nolabel, carton
REPO = Path(__file__).resolve().parents[4]  # --symlink-install: install 의 launch 가 src 를 가리킴
# 12-11: 다중 물체 LoRA(자르지 않은 사진 한 장 -> 물체마다 종류 · 자세 · 픽셀, vlm_node --list). v9(누운 투명 PET 오답 고침) ->
# v8 -> 예전 lora_v2 순으로 있는 것
RUNS = Path('~/autobot_data/vlm_train/runs').expanduser()
DEFAULT_ADAPTER = next((p for p in (RUNS / 'v9_epoch1', RUNS / 'v8_epoch3') if p.is_dir()), RUNS / 'lora_v2/epoch_3')
LIST_ADAPTERS = ('v8', 'v9')  # 폴더 이름에 이것이 있으면 목록 모드(vlm_list auto)
DEFAULT_VLM_PYTHON = REPO / 'vla/.venv_vlm/bin/python'  # peft 가 있는 VLM venv(setup_vlm_env.sh)
ISAAC_OBJECTS = 'can 1.095 1.323, can 1.567 1.156, pet 1.220 0.648, pet 1.326 1.329, carton 1.311 0.879'

ARGS = {'fake': ('all', 'all | ai | none'),
        'use_sim_time': ('false', 'Isaac Sim clock'),
        'waypoints': ('', 'default: waffle_navigation config/waypoints.yaml'),
        'objects': ('3', 'objects in the arena'),
        'fake_objects': ('', 'fake inspect/pick world: "category x y, ..." or isaac (sim/scene.usda); default: fake_servers.py\'s'),
        'auto_confirm': ('false', 'CONFIRM says yes by itself'),
        'arm_pose': ('observe', '"none": no arm controller'),
        'vlm_python': ('', 'fake:=none: VLM venv python (or $VLM_PYTHON)'),
        'vlm_adapter': ('', 'fake:=none: VLM LoRA folder (or $VLM_ADAPTER); empty = v9_epoch1, else v8_epoch3, else lora_v2/epoch_3; none = no LoRA'),
        'vlm_list': ('auto', 'fake:=none: list mode (true | false | auto = adapter folder name has v8 or v9)'),
        'vla_python': ('', 'fake:=none: VLA venv python (or $VLA_PYTHON)'),
        'vla_policy': ('', 'fake:=none: SmolVLA pretrained_model dir (or $VLA_POLICY)'),
        'reorient': ('carton', 'before PICK push a lying carton round to the robot (vla/robot/reorient_auto.py) | none'),
        'stop_before': ('', 'test: mission_fsm halts instead of entering this state, e.g. CONFIRM (INIT..INSPECT)'),
        'explore': ('unseen', 'survey: unseen (home scan + views with the most unseen floor) | waypoints (patrol loop)'),
        'wrist': ('/camera/wrist', 'fake:=none: D435 topic prefix; /camera for a Pi on develop (no /camera/wrist remap)')}


def nodes(context):
    arg = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    sim = arg['use_sim_time'] == 'true'
    params = [{'use_sim_time': sim}]
    waypoints = arg['waypoints'] or f"{get_package_share_directory('waffle_navigation')}/config/waypoints.yaml"
    fsm_args = [waypoints, '--objects', arg['objects'], '--arm-pose', arg['arm_pose']]
    fsm_args += ['--auto-confirm'] * (arg['auto_confirm'] == 'true') + ['--use-sim-time'] * sim
    fsm_args += ['--stop-before', arg['stop_before']] if arg['stop_before'] else []
    fsm_args += ['--explore', arg['explore'], '--reorient', arg['reorient']]
    fsm_args += ['--cmd-vel', '/cmd_vel'] * (arg['fake'] == 'all')  # Nav2(collision_monitor) 없음: 바퀴로 바로
    fsm_args += ['--fake-grasp'] * (arg['fake'] == 'ai')  # 가짜 PICK + Isaac 그리퍼: 허공에서 닫혀 잡기 판정이 늘 실패
    opt = lambda flag, value: [flag, value] if value else []  # noqa: E731, 빈 값이면 노드 기본값 또는 환경 변수 사용
    out = [Node(package='waffle_mission', executable='mission_fsm.py', arguments=fsm_args, parameters=params,
                output='screen')]
    if arg['fake'] in ('all', 'ai'):
        out.append(Node(package='waffle_mission', executable='fake_servers.py', parameters=params, output='screen',
                        arguments=['--speed', '1.0'] + ['--no-nav'] * (arg['fake'] == 'ai')
                        + opt('--objects', ISAAC_OBJECTS if arg['fake_objects'] == 'isaac' else arg['fake_objects'])))
    else:
        adapter = arg['vlm_adapter'] or os.environ.get('VLM_ADAPTER', '') or (str(DEFAULT_ADAPTER) if DEFAULT_ADAPTER.is_dir() else '')
        adapter = '' if adapter == 'none' else adapter
        vlm_python = arg['vlm_python'] or os.environ.get('VLM_PYTHON', '') or (
            str(DEFAULT_VLM_PYTHON) if adapter and DEFAULT_VLM_PYTHON.exists() else '')
        cam = [(f'/camera/wrist/{t}', f"{arg['wrist']}/{t}") for t in (
            'aligned_depth_to_color/image_raw/compressedDepth', 'aligned_depth_to_color/camera_info',
            'color/image_raw/compressed', 'color/camera_info')] if arg['wrist'] != '/camera/wrist' else []
        out += [Node(package='recycling_perception', executable='recycling_localizer.py', parameters=params,
                     output='screen', remappings=cam),
                Node(package='recycling_perception', executable='vlm_node.py', parameters=params, output='screen',
                     arguments=opt('--python', vlm_python) + opt('--adapter', adapter)
                     + ['--list'] * (arg['vlm_list'] == 'true' or (arg['vlm_list'] == 'auto' and any(v in Path(adapter).name for v in LIST_ADAPTERS))),
                     remappings=cam)]
        if arg['vla_policy'] or os.environ.get('VLA_POLICY'):  # 체크포인트가 없으면 PICK 없이(PICK 에서 NO_VLA)
            out.append(Node(package='recycling_manipulation', executable='vla_node.py', parameters=params,
                            output='screen', remappings=cam,
                            arguments=opt('--python', arg['vla_python']) + opt('--policy', arg['vla_policy'])))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
                             + [OpaqueFunction(function=nodes)])
