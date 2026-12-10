#!/usr/bin/env python3
"""mission_fsm(플로우차트): SESSION_HANDOFF 4와 12월 4일 결정 사항을 반영한 재활용품 수거 미션.

    ros2 run waffle_mission mission_fsm.py <waypoints.yaml> [--auto-confirm] [--bin-tags 30:can,31:pet,32:carton]
        [--initial-pose X Y YAW] [--scan-time 5] [--arm-pose observe|none] [--use-sim-time] [--stop-before STATE]

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/mission_fsm.py.
waypoints.yaml(waffle_navigation)의 bin_<category>는 NAV_TO_BIN 준비 위치, 나머지는 PATROL 순찰 경로이다.
로봇 없이 실행할 때는 fake_servers.py가 전체 동작을 위한 가상 환경을 제공한다.

INIT          시작 자세를 AMCL에 한 번 전달하고 정지 상태에서 수렴시킨 뒤(/request_nomotion_update 반복) 명령 대기(chat.py -> /mission/command, 키워드: command.py).
              명령을 받으면 시작 점검(/scan · /odom · /joint_states · 후보 수신, TF, Nav2 · 팔 · inspect 서버),
              실패하면 START_CHECK 오류 후 INIT 에서 다음 명령 대기
(12-09) 두 단계: 1) 탐색 = 순찰 한 바퀴를 끝까지(+y 먼저), 집지 않고 PATROL · SCAN 으로 물체 자리만 모음(본 물체는 Nav2 장애물).
              한 바퀴가 끝나면 찾은 수 N 확정 → CHECK_BINS → 2) 수거 = 기억한 물체를 가까운 것부터 GOTO_OBJECT,
              모두 처리하면(picked · skipped · blacklisted · ignored · place_failed) RETURN_HOME. 두 번째 바퀴는 없음.
              그래서 수거함 갈 때 나머지 물체 자리를 이미 알고 피함(사용자: 다 찾고 나서 집기).
PATROL(k)     정지 상태에서 팔을 observe로 이동(stow는 몸체 영역 밖). 수거 단계에서 기억한 미처리 물체가 있으면 -> GOTO_OBJECT.
              없으면 Nav2로 k번째 웨이포인트까지 이동. 수거 단계에서만 같은 위치의 새 후보가 CONFIRM_HITS번 연속 보이면
              목표 취소 -> GOTO_OBJECT. 도착하면 SCAN
SCAN          바퀴는 멈춘 채 joint1 을 SCAN_J1 각들로 돌려 멈춰 보며 후보 수집(로봇 · 팔이 멈춘 뒤 후보만 셈). 탐색 중이면 탐색 끝인지 보고(아니면 PATROL(k+1)),
              수거 중이면 가장 가까운 미처리 물체 -> GOTO_OBJECT.
              탐색 중엔 PATROL(k+1)(한 바퀴 끝이면 CHECK_BINS), 수거 중 남은 물체가 없으면 RETURN_HOME
CHECK_BINS    탐색이 끝나면 한 번(수거함은 고정): 수거함 준비 위치를 맵 +y 쪽부터 아래로 돌며 bin_tag 자세로 손목 컬러에서
              AprilTag(tag36h11)를 읽음(DOCK 처럼 붙어서 bin_tag 자세, 읽고 UNDOCK). 위의 2 개(carton, pet)만 가고 남은 하나(can)는 남은 종류.
              둘 다 읽혀야 반영(다르면 태그를 따름), 못 읽으면 waypoints -> PATROL(수거)
GOTO_OBJECT   후보 앞 STANDOFF m까지 후보를 향해 Nav2로 이동 -> INSPECT. 이미 STANDOFF + NEAR 안이면 이동 없이 후보 쪽으로만 회전
INSPECT       VLM(/perception/inspect): 없음 -> ignored, SCAN / 명령 외 분류 -> skipped, SCAN /
              확신 부족(< HOLD) -> REINSPECT / 확신 충분 -> CONFIRM
REINSPECT     팔을 look으로 옮겨 재판별. 위와 같은 결과 처리, 다시 확신 부족이면 UNKNOWN_OBJECT 오류 -> blacklisted, SCAN
CONFIRM       /mission/ask로 "pick up the <category>?" 질문, /mission/answer(chat.py)로 응답 수신.
              yes -> APPROACH / no 또는 "<다른 분류> first"(redirect) -> skipped, SCAN(남은 순서는 그대로).
              --auto-confirm이면 yes로 처리
APPROACH      팔 observe(= x 자세 = PICK 시작 자세, 그리퍼 엶): look 은 base 앞 0.21 m 안쪽 물체를 못 잼(Isaac 12-08).
              Nav2 종료 및 /cmd_vel 무수신 확인 후 FSM 직접 주행. CONFIRM 한 물체를 향해 회전하고 전방 PICK_X까지 저속 접근
              (/perception/recycling_pose 가 그 물체일 때만, 아니면 후보 목록에서 그 물체; target()). 전방 LiDAR 거리가 STOP_RANGE보다 가까우면 정지 -> PICK
PICK          팔 ready(= observe = 팀 시연 시작 자세 x), 그리퍼 열기 -> /manipulation/pick(VLA: 손가락이 물체 양옆에 오는
              잡기 직전 자세까지 접근만, 지시문 "approach the {standing|lying} {can|bottle|carton}". 꼭대기 높이로 vla_node 가 standing/lying 정함)
              -> FSM 이 그리퍼 닫기 -> 잡기 판정(그리퍼 위치 · 전류) -> 들기(carry) 후 다시 판정 -> NAV_TO_BIN.
              실패(접근 · 잡기) 시 그리퍼 열고 팔 observe, APPROACH 재시도, 두 번 실패하면 PICK_FAILED -> blacklisted, SCAN
NAV_TO_BIN    팔을 carry로 옮기고 Nav2로 bin_<category> 이동. 두 번 실패하면 PUT_DOWN(바닥에 놓고 place_failed) -> SCAN
DOCK          LiDAR에서 수거함 뒷벽까지 DOCK_RANGE가 될 때까지 FSM 직진(범퍼 간격 8.6 cm)
PLACE         팔을 place(E1은 place_can)로 이동, 그리퍼 열기, 팔을 carry로 이동. 팔이 못 가면(든 채) ARM_FAILED 정지 -> INIT
VERIFY_PLACE  미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 picked로 기록
UNDOCK        오도메트리 기준 UNDOCK_M만큼 직선 후진 -> PATROL(k), 완료 또는 진행 정체 시 RETURN_HOME
RETURN_HOME   팔을 carry로 옮겨 Nav2로 home 복귀, 팔을 stow로 이동 -> DONE -> INIT(다음 명령 대기)

도중 정지 명령은 없다(Ctrl+C: Nav2 취소, 바퀴 0 후 종료).
워치독: INIT 밖의 모든 상태에서 /scan · /odom (· 팔이 있으면 /joint_states) 수신이 STALE초 끊기면 SENSOR_STALE 오류 후
INIT으로 간다(주행 중이면 즉시, 그 밖의 상태는 그 상태가 끝나는 즉시). 명령을 받을 때마다 새 회차(기억 · 순찰 위치 초기화).
T_PROG초 동안 놓기 성공이 없으면 진행 정체로 판단한다(CONFIRM 대기는 제외).
진행 정체 시 새 후보를 받지 않고 RETURN_HOME으로 간다.
바퀴 제어 주체는 한 번에 하나뿐이다. FSM 직접 주행(APPROACH, DOCK, UNDOCK) 전에 Nav2 목표를 취소하고
종료 후 남는 0 속도 /cmd_vel도 QUIET초 동안 수신되지 않을 때까지 기다린다.
기억: INSPECT한 모든 후보의 분류와 상태(ignored / blacklisted / skipped / picked / place_failed / unknown)를 저장한다.
(12-09) 탐색 바퀴에서 찾은 물체를 모두 처리하면 끝(all_done). 결과 로그의 수는 picked + skipped / 찾은 수 N.
기억한 후보와 SAME m 이내인 후보는 같은 물체로 본다. 토픽과 QoS는 docs/qos.md 참고.
"""
import argparse
import math
import signal
import threading
import time
from pathlib import Path
from xml.dom import minidom

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from recycling_interfaces.action import Pick
from recycling_interfaces.srv import Command, Inspect
from sensor_msgs.msg import CompressedImage, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from command import CATEGORIES, parse, parse_answer

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FAULTS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATEST = QoSProfile(depth=1)
QUIET = 0.3            # FSM 주행 전 어떤 노드에서도 /cmd_vel이 오지 않아야 하는 시간(s)
GRIPPER_OPEN = 0.0225  # SRDF의 "open" 자세(상한 0.0229 바로 아래: 실물이 끝까지 열면 0.022908로 읽혀 한계 초과)
GRIPPER_SHUT = -0.0063  # 단위 m, 옛 닫기 목표. 전류를 안 내보내는 드라이버에서 위치만으로 판정할 때 기준(이보다 GRASP_MARGIN 넘게 덜 닫혔으면 물체에 막힘)
# 닫기 목표는 그보다 안쪽: 목표에 도착하면 서보가 밀기를 멈춰 쥐는 힘이 0 → 선 페트병 목(−0.0063에서 멈춤)이 매달려 흔들리다 떨어짐
# (12-10 g_1210_174326). −0.010이면 닿은 뒤에도 계속 밀어 전류 제한까지 쥠: 선 병 0.237 A·캔 0.191·누운 팩 0.194, 집기·놓기 3/3
# (g_1210_180209·180554·180804). URDF 하한 −0.018 안쪽
GRIPPER_CLOSED = -0.010
GRASP_MARGIN = 0.003  # 완전히 닫힌 위치까지 이만큼(m) 남기고 멈췄으면 물체에 막힌 것
# 본 물체를 Nav2 장애물로(12-09 사용자: LiDAR 보다 낮은 물체를 밀다 끼임, 들고 가는 중엔 손목 카메라가 물체에 가림):
# 후보로 SEEN_HITS 번 넘게 본 자리를 /mission/object_map(OccupancyGrid, /map 과 같은 격자)에 반지름 OBJECT_R 원으로 그려
# Nav2 의 objects_layer(StaticLayer, use_maximum)가 받음. 지금 다루는 물체(TARGET_STATES 의 goal)와 로봇 NEAR_ROBOT 안은 뺌.
OBJECT_R, OBJECT_MERGE, SEEN_HITS, NEAR_ROBOT = 0.05, 0.10, 3, 0.25
LYING_TOP, LYING_TOL = 0.10, 25.0  # 꼭대기 이 높이(m) 이하 = 누움(localize STANDING · vla_node --upright-m), 축과 이 각(°) 안이면 정렬됨
COST_FREE = 90  # 전역 costmap(0-100) 이 값 미만이면 GOTO 자리로 씀: 99 내접(로봇이 닿음) · 100 벽, 그 아래는 inflation 비용
# 수거함 태그(12-09 사용자: 수거함은 매 판 고정, 태그는 안쪽 뒷벽 가운데): tag36h11 id -> 종류. Isaac 씬 30 · 31 · 32,
# 실물 id 는 --bin-tags 로. 읽는 팔 자세는 SRDF 'bin_tag'(실험으로 정함, 없으면 observe 그대로)
BIN_TAGS = {30: 'can', 31: 'pet', 32: 'carton'}
WRIST_COLOR = '/camera/wrist/color/image_raw/compressed'
STANDOFF_CLEAR = 0.25  # GOTO 자리와 다른 물체 사이 최소(m): Nav2 전역 robot_radius 0.17 + OBJECT_R 0.05 + 여유
TARGET_STATES = ('GOTO_OBJECT', 'INSPECT', 'REINSPECT', 'CONFIRM', 'APPROACH', 'PICK')
HELD_A = 0.1  # 단위 A. 닫은 직후 판정. 물체를 쥐면 전류 제한값(약 0.21 A)까지 오름. 실물 12-09·12-10: 물체 0.139~0.245, 빈손 −0.024~0.030
HELD_LIFT_A = 0.025  # 단위 A. carry로 든 뒤 판정. 실물: 물체 0.046~0.234(찌그러진 팩은 들면 0.05~0.08로 떨어짐), 빈손 0.000
# 선 페트병(12-10 3b 측정 w_1210_121908~122905): 목에 걸쳐 들어 그리퍼 전류 ≈ 0 → 팔을 앞으로 뻗은 WEIGH_POSE에서 joint4 전류로 무게 판정.
#   2 s 뒤 2 s 중앙값: 빈손 −0.0753~−0.078, 선 병 −0.1103~−0.1116(흔들림 ≤ 0.004). carry 자세는 지렛대가 짧아 구분 안 됨(Δ 겹침)
WEIGH_POSE = {'joint1': 0.0, 'joint2': 0.0, 'joint3': 0.0, 'joint4': 0.0}  # 손끝 몸체 앞 0.19 m, 높이 0.31 m(URDF)
WEIGH_J4_HELD = -0.100   # 이하 = 들고 있음
WEIGH_J4_EMPTY = -0.088  # 이상 = 빈손. 사이 = 미확인 → 못 잡음으로 처리
WEIGH_MOVE_S = 4.0       # carry ↔ WEIGH_POSE 이동 시간(s, 측정 때와 같게)
PLACE_SETTLE_S = 1.0  # 캔 놓기: 프리셋 궤적 결과가 온 순간 팔은 아직 0.24 rad 뒤(뻗은 자세 + 캔), 1 s 뒤 0.025(12-10 g_1210_164337·164517)
PLACE_LOWER_S = 2.0   # place_can → place_can_low 이동 시간(s, 실물 시험과 같게)
LIFT_SETTLE_S = 2.0  # carry 도착 후 판정까지 기다리는 시간(s). 0.3 s는 팔이 흔들리는 중이라 전류가 안정되지 않음(실물은 2 s 뒤 값으로 측정)
ARM_TIME = 3.0         # 프리셋 자세로 이동하는 시간(s)
CONFIRM_HITS = 3       # PATROL을 멈추기 위해 같은 위치의 후보가 연속 검출되어야 하는 횟수
SAME = 0.25            # 단위 m: 기억한 물체와 이 거리 이내인 후보는 같은 물체로 판단
STANDOFF = 0.30        # INSPECT 시 물체와 base_footprint 사이 거리(m). observe = x 자세는 base 0.07~0.61 m 바닥이 보임. 12-08: 시연 첫 프레임
                       # (물체 0.10~0.26 m)과 비슷한 구도로 VLM 에 보이도록 0.45 -> 0.30(Isaac: localizer 0.30, 손가락에 안 가림)
NEAR = 0.10            # 물체까지 STANDOFF + NEAR 안이면 GOTO_OBJECT 는 회전만(짧은 Nav2 목표가 뒤로 가거나 제자리 도는 것 방지)
HOLD = 0.7             # INSPECT에서 판단을 보류하는 VLM 확률 임계값(SESSION_HANDOFF 3.4)
PICK_X = 0.18          # APPROACH 종료 시 물체의 base_footprint 전방 거리(m): 실물 시연 끝 자세 FK 중앙값(12-08, 0.10~0.26)
STOP_RANGE = 0.12      # 단위 m: LiDAR가 전방에서 이보다 가까운 물체를 보면 APPROACH 정지
DOCK_RANGE = 0.371     # 범퍼 간격 8.6 cm일 때 LiDAR에서 수거함 뒷벽까지 거리(m)(0.086 + 깊이 0.195 + 0.090)
UNDOCK_M = 0.30
# SCAN(12-09 사용자): 바퀴로 제자리 회전 대신 observe 자세에서 joint1 만 돌려 이 각들에 멈춰 봄(D435 가로 시야 69°, joint1
# 한계 ±162° -> 바로 뒤 약 36° 는 안 봄, 다른 순찰 점이 메움). 바퀴 회전 중 후보는 영상 · TF 시각이 어긋나 가짜가 많았음(12-09 bag)
SCAN_J1 = [math.radians(a) for a in (-150, -100, -50, 0, 50, 100, 150)]
SWEEP_W = 1.2          # joint1 을 돌리는 속도(rad/s), 한 칸(50°) 약 0.7 s
SETTLE = 0.5           # 로봇 · 팔이 멈추고 이 시간(s)이 지난 뒤의 후보만 셈(Wi-Fi 영상 지연 포함)
LOOK = 0.8             # 각 각에서 후보를 모으는 시간(s), localizer 5 Hz 로 약 4 장
MOVING_V, MOVING_W, MOVING_J = 0.02, 0.10, 0.004  # 이보다 크면 움직임: /odom m/s · rad/s, /joint_states 팔 관절 한 메시지 사이 rad
ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
STALE = 2.0            # 주행 중 /scan 또는 /odom 수신이 끊긴 상태를 허용하는 시간(s)
LOC_XY, LOC_YAW = 0.10, math.radians(8)  # INIT: AMCL 표준편차가 이보다 작아야 위치를 믿고 PATROL
T_PROG = 240.0         # 성공적으로 놓기를 완료하지 못한 채 이 시간(s)이 지나면 진행 정체로 판단
RESULT = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def srdf_pose(name):
    """model/waffle.srdf의 팔 group_state를 {관절: rad}로 반환(waffle_bringup과 함께 설치)."""
    srdf = minidom.parse(str(Path(get_package_share_directory('waffle_bringup')) / 'config/waffle.srdf'))
    state = next(g for g in srdf.getElementsByTagName('group_state') if g.getAttribute('name') == name)
    return {j.getAttribute('name'): float(j.getAttribute('value')) for j in state.getElementsByTagName('joint')}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionFSM(Node):
    def __init__(self, frame, patrol, bins, initial_pose=None, objects=3, laps=1, scan_time=5.0, auto_confirm=False,
                 arm_poses=None, nav_timeout=60.0, approach_timeout=20.0, stop_before=None, bin_tags=None):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.n_objects, self.laps, self.scan_time, self.auto_confirm = objects, laps, scan_time, auto_confirm
        self.arm_poses = arm_poses or {}  # 이름 -> {관절: rad}; 비어 있으면 팔을 제어하지 않음(테스트용)
        self.nav_timeout, self.approach_timeout = nav_timeout, approach_timeout
        self.stop_before = stop_before  # 시험용: 이 상태로 넘어가기 직전에 멈추고 INIT(다음 명령 대기)
        self.bin_tags = bin_tags if bin_tags is not None else dict(BIN_TAGS)
        self.bins_checked = False  # 수거함 태그 확인은 프로세스에서 한 번(수거함은 고정)
        g = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=g)
        self.picker = ActionClient(self, Pick, '/manipulation/pick', callback_group=g)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', callback_group=g)
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                                    callback_group=g)
        self.inspector = self.create_client(Inspect, '/perception/inspect', callback_group=g)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.fault_pub = self.create_publisher(String, '/mission/fault', FAULTS)
        self.ask_pub = self.create_publisher(String, '/mission/ask', LATCHED)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', LATEST)
        self.cmd_vel = self.create_publisher(TwistStamped, '/cmd_vel', LATEST)
        self.create_subscription(PoseArray, '/perception/recycling_candidates', self.on_candidates, LATEST)
        self.map_info, self.object_cells, self.obj_lock = None, None, threading.Lock()
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_info', m.info), LATCHED)
        self.objects_pub = self.create_publisher(OccupancyGrid, '/mission/object_map', LATCHED)
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/objects', LATCHED)  # RViz: 기억한 물체 · 상태
        self.marker_key = None
        self.costmap = None  # Nav2 전역 costmap: GOTO 자리가 갈 수 있는 곳인지
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: setattr(self, 'costmap', m), LATEST)
        self.create_subscription(PoseStamped, '/perception/recycling_pose', self.on_object, LATEST)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, LATEST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.amcl_std = None  # (xy, yaw) 표준편차, /amcl_pose 를 못 받았으면 None(가짜 환경)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, LATCHED)
        self.nomotion = self.create_client(Empty, '/request_nomotion_update', callback_group=g)
        self.j4_cur = None  # joint4 전류(A): 선 병 무게 판정(weigh)
        self.grip_pos = self.grip_cur = None  # gripper_left_joint 위치(m) · 전류(effort, A), 잡기 판정용
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_service(Command, '/mission/command', self.on_command, callback_group=g)
        self.create_service(Command, '/mission/answer', self.on_answer, callback_group=g)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.started, self.waiting, self.initial_sent = threading.Event(), False, False
        self.last_cmd_vel = self.scan_t = self.odom_t = self.joints_t = self.candidates_t = self.moved_t = 0.0
        self.arm_q = {}  # 팔 관절 마지막 위치(움직임 판정)
        self.laser, self.odom_xy = None, None
        self.nav_goal = self.nav_result = None
        self.goal_xy, self.distance = (0.0, 0.0), math.inf
        self.history = []
        self.stale_seen = False  # 워치독이 이번 상태 중에 센서 끊김을 봤음
        self.create_timer(0.1, self.watchdog, callback_group=g)
        self.new_episode()
        self.create_timer(1.0, self.publish_objects, callback_group=g)

    def new_episode(self):
        """한 번의 미션에 대한 기억·카운터·목표를 초기화(명령으로 시작하여 DONE으로 종료)."""
        self.leg = 1 if len(self.patrol_points) > 1 else 0  # patrol_points[0] = home(출발점): patrol_1 부터, home 은 한 바퀴의 끝
        self.targets = list(CATEGORIES)
        self.memory = []  # 딕셔너리 항목: x, y, category, status
        self.seen_objects = []  # 후보로 본 자리(장애물): x, y, top, axis, hits
        self.surveying = True  # 1 단계: 첫 바퀴는 집지 않고 물체 자리만 모음(12-09 사용자: 다 찾고 나서 집기)
        self.found = 0  # 탐색 한 바퀴에서 찾은 물체 수(12-09: 이 수만큼 처리하면 끝)
        self.candidates, self.object, self.object_t, self._seen = None, None, 0.0, None
        self.target_top = 0.0  # APPROACH 가 본 확인 물체의 꼭대기 높이(m)
        self.track, self.hits = None, 0
        self.goal = self.category = None
        self.pick_tries = self.bin_tries = 0
        self.reinspected = False
        self.question, self.answer = None, None
        self.arm_at, self.last_place, self.confirm_wait = None, time.monotonic(), 0.0

    # --- 공통 연결 및 입출력 -------------------------------------------------------------------------------------
    def pose(self, x, y, yaw=0.0):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def robot(self):
        """map 좌표계에서 base_footprint의 (x, y, yaw). TF가 없으면 None."""
        try:
            t = self.tf.lookup_transform(self.frame, 'base_footprint', Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    @staticmethod
    def wait(future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end or not rclpy.ok():
                return None
            time.sleep(0.01)
        return future.result()

    def enter(self, state):
        self.history.append(state)
        self.state_pub.publish(String(data=state))
        self.get_logger().info(state)

    def fault(self, code, why=''):
        text = f'{self.history[-1] if self.history else "-"}: {code}' + (f' {why}' if why else '')
        if rclpy.ok():
            self.fault_pub.publish(String(data=text))
        self.get_logger().warning(text)

    def on_joints(self, msg):
        self.joints_t = time.monotonic()
        arm = {n: q for n, q in zip(msg.name, msg.position) if n in ARM_JOINTS}
        if any(abs(q - self.arm_q.get(n, q)) > MOVING_J for n, q in arm.items()):
            self.moved_t = self.joints_t
        self.arm_q.update(arm)
        if 'gripper_left_joint' in msg.name:
            i = msg.name.index('gripper_left_joint')
            self.grip_pos = msg.position[i]
            self.grip_cur = msg.effort[i] if len(msg.effort) == len(msg.name) else None
        if 'joint4' in msg.name and len(msg.effort) == len(msg.name):
            self.j4_cur = msg.effort[msg.name.index('joint4')]

    def on_candidates(self, msg):
        self.candidates, self.candidates_t = msg, time.monotonic()
        if msg.header.frame_id != self.frame or not self.still():  # 움직이는 중 후보는 위치가 틀어져 가짜가 많음
            return
        with self.obj_lock:
            for p in msg.poses:
                x, y = p.position.x, p.position.y
                o = next((o for o in self.seen_objects if math.hypot(o['x'] - x, o['y'] - y) < OBJECT_MERGE), None)
                q = p.orientation  # localizer: z = 바닥 위 최고 높이, yaw = 긴 축(PCA, map)
                top, axis = p.position.z, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
                if o:
                    o.update(x=x, y=y, top=top, axis=axis, hits=o['hits'] + 1)  # 밀려 움직였으면 새 자리로
                else:
                    self.seen_objects.append(dict(x=x, y=y, top=top, axis=axis, hits=1))

    def forget_object(self, x, y):
        with self.obj_lock:
            self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - x, o['y'] - y) >= SAME]

    def publish_objects(self):
        """본 물체 자리를 /map 과 같은 격자의 장애물 지도로(바뀔 때만). 지금 다루는 물체와 로봇 바로 앞은 뺌."""
        with self.obj_lock:
            objects = [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS]
        self.publish_markers(objects)  # 지도 없이도(가짜 환경)
        info = self.map_info
        if info is None:
            return
        state = self.history[-1] if self.history else 'INIT'
        target = self.goal if state in TARGET_STATES else None
        r, res, n = self.robot(), info.resolution, int(math.ceil(OBJECT_R / info.resolution))
        ox, oy = info.origin.position.x, info.origin.position.y
        cells = set()
        for x, y in objects:
            if target and math.hypot(x - target[0], y - target[1]) < SAME:
                continue
            if r and math.hypot(x - r[0], y - r[1]) < NEAR_ROBOT:  # 막 내려놓은 물체 · 범퍼 앞: 로봇이 장애물 안에 갇히지 않게
                continue
            i0, j0 = int((x - ox) / res), int((y - oy) / res)
            for i in range(i0 - n, i0 + n + 1):
                for j in range(j0 - n, j0 + n + 1):
                    if 0 <= i < info.width and 0 <= j < info.height and math.hypot((i - i0) * res, (j - j0) * res) <= OBJECT_R:
                        cells.add(j * info.width + i)
        if cells == self.object_cells:
            return
        self.object_cells = cells
        m = OccupancyGrid(info=info)
        m.header.frame_id, m.header.stamp = self.frame, self.get_clock().now().to_msg()
        data = [0] * (info.width * info.height)
        for k in cells:
            data[k] = 100
        m.data = data
        self.objects_pub.publish(m)

    def publish_markers(self, objects):
        """RViz /mission/objects: 기억한 물체마다 원기둥(지름 2 * OBJECT_R, 상태 색) + 번호 · 종류 · 상태 글자. 바뀔 때만."""
        rows = []
        for x, y in objects:
            o = self.known(x, y)
            rows.append((round(x, 2), round(y, 2), (o or {}).get('category') or '?', o['status'] if o else 'seen'))
        if rows == self.marker_key:
            return
        self.marker_key = rows
        color = {'seen': (1.0, 0.85, 0.1), 'unknown': (1.0, 0.85, 0.1), 'picked': (0.2, 0.9, 0.2), 'skipped': (0.6, 0.6, 0.6)}
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        stamp = self.get_clock().now().to_msg()
        for i, (x, y, category, status) in enumerate(rows):
            for k, kind in enumerate((Marker.CYLINDER, Marker.TEXT_VIEW_FACING)):
                m = Marker(type=kind, id=2 * i + k, ns='mission_objects')
                m.header.frame_id, m.header.stamp = self.frame, stamp
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = x, y, 1.0
                if kind == Marker.CYLINDER:
                    m.scale.x, m.scale.y, m.scale.z = 2 * OBJECT_R, 2 * OBJECT_R, 0.06
                    m.pose.position.z = 0.03
                    m.color.r, m.color.g, m.color.b = color.get(status, (0.9, 0.2, 0.2))  # blacklisted 등 = 빨강
                else:
                    m.scale.z, m.pose.position.z, m.text = 0.06, 0.15, f'{i + 1} {category} {status}'
                    m.color.r = m.color.g = m.color.b = 1.0
                m.color.a = 1.0
                arr.markers.append(m)
        self.markers_pub.publish(arr)

    def on_object(self, msg):
        self.object, self.object_t = msg, time.monotonic()

    def on_cmd_vel(self, _):
        self.last_cmd_vel = time.monotonic()

    def on_scan(self, msg):
        self.laser, self.scan_t = msg, time.monotonic()

    def on_amcl(self, msg):
        c = msg.pose.covariance
        # max(0, ...): AMCL 이 분산을 -1e-? 같은 작은 음수로 낼 때가 있음(Isaac 12-07: sqrt 예외가 수신 스레드를 죽여 명령을 못 받음)
        self.amcl_std = (math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))

    def localize(self, timeout=15.0):
        """정지한 채 AMCL 을 수렴시킴: 움직이지 않으면 AMCL 이 스캔으로 갱신하지 않으므로(update_min_d 5 cm)
        /request_nomotion_update 를 반복 호출. 수렴(LOC_XY, LOC_YAW 이내)하면 True. AMCL 이 없으면(가짜) True."""
        if not self.nomotion.wait_for_service(timeout_sec=2.0):
            return self.amcl_std is None
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            if self.amcl_std and self.amcl_std[0] < LOC_XY and self.amcl_std[1] < LOC_YAW:
                break
            self.wait(self.nomotion.call_async(Empty.Request()), 2.0)
            time.sleep(0.3)  # 다음 스캔으로 갱신될 시간
        ok = bool(self.amcl_std) and self.amcl_std[0] < LOC_XY and self.amcl_std[1] < LOC_YAW
        if self.amcl_std:
            r = self.robot()
            self.get_logger().info(f'AMCL {"converged" if ok else "NOT converged"}: std {self.amcl_std[0]:.3f} m, '
                                   f'{math.degrees(self.amcl_std[1]):.1f} deg' + (f' at ({r[0]:.2f}, {r[1]:.2f}, '
                                   f'{math.degrees(r[2]):.0f} deg)' if r else ''))
        return ok

    def on_odom(self, msg):
        p, t = msg.pose.pose.position, msg.twist.twist
        self.odom_xy, self.odom_t = (p.x, p.y), time.monotonic()
        if abs(t.linear.x) > MOVING_V or abs(t.angular.z) > MOVING_W:
            self.moved_t = self.odom_t

    def still(self):
        """로봇(바퀴)과 팔이 SETTLE 초 넘게 멈춰 있음: 이때의 후보만 물체로 셈."""
        return time.monotonic() - self.moved_t > SETTLE

    def stale(self):
        now = time.monotonic()
        return (now - self.scan_t > STALE) or (now - self.odom_t > STALE)

    def watchdog(self):
        """10 Hz, INIT 밖의 모든 상태: 센서 끊김을 기억해 두면 run() 이 그 상태가 끝나는 즉시 INIT 으로 보냄.
        ponytail: 카메라는 안 봄(FSM 이 구독하지 않음, /perception/recycling_candidates 주기가 실물에서 일정한지 미확인)."""
        if self.waiting or not self.history or self.history[-1] in ('INIT', 'DONE'):
            return
        if self.stale() or (self.arm_poses and time.monotonic() - self.joints_t > STALE):
            self.stale_seen = True

    def drive_twist(self, v, w):
        t = TwistStamped()
        t.header.frame_id, t.header.stamp = 'base_link', self.get_clock().now().to_msg()
        t.twist.linear.x, t.twist.angular.z = float(v), float(w)
        self.cmd_vel.publish(t)

    def front_range(self, half_angle=0.09):
        """정면에서 ±half_angle 범위 안의 가장 가까운 LiDAR 측정 거리(m). 스캔이 없으면 inf."""
        s = self.laser
        if s is None:
            return math.inf
        best = math.inf
        for i, r in enumerate(s.ranges):
            a = math.remainder(s.angle_min + i * s.angle_increment, 2 * math.pi)
            if abs(a) <= half_angle and s.range_min < r < s.range_max:
                best = min(best, r)
        return best

    # --- 물체 기억 ----------------------------------------------------------------------------------------------
    def known(self, x, y):
        return next((o for o in self.memory if math.hypot(o['x'] - x, o['y'] - y) < SAME), None)

    def remember(self, x, y, category, status):
        o = self.known(x, y)
        if o:
            o.update(category=category or o['category'], status=status)
        else:
            self.memory.append(dict(x=x, y=y, category=category, status=status))
        self.get_logger().info(f'object ({x:.2f}, {y:.2f}) {category or "?"}: {status}')

    def handled(self):
        """--objects 개수에 포함되는 상태(플로우차트 "3개 다 확인?"): picked, skipped."""
        return sum(o['status'] in ('picked', 'skipped') for o in self.memory)

    def stalled(self):
        if self.surveying:  # 탐색 바퀴는 진척 없음으로 치지 않음
            return False
        return time.monotonic() - self.last_place - self.confirm_wait > T_PROG

    def new_candidates(self):
        c = self.candidates
        if not c or c.header.frame_id != self.frame:
            return []
        return [(p.position.x, p.position.y) for p in c.poses if not self.known(p.position.x, p.position.y)]

    # --- 명령 처리 ----------------------------------------------------------------------------------------------
    def on_command(self, request, response):
        intent, categories = parse(request.text)
        response.accepted = intent == 'start'
        if intent == 'start':
            self.targets = categories
            response.reply = f'{"start" if self.waiting else "now"} collecting {", ".join(categories)}'
            self.started.set()
        else:
            response.reply = 'not an order for me: try "pick up the cans", "clean all"'
        self.get_logger().info(f'order "{request.text}": {response.reply}')
        return response

    def on_answer(self, request, response):
        if not self.question:
            response.accepted, response.reply = False, 'no question pending'
            return response
        verdict, _ = parse_answer(request.text, self.question)
        response.accepted = verdict != 'none'
        response.reply = {'yes': 'picking it', 'no': 'leaving it', 'redirect': 'leaving it (the rest keep their order)',
                          'none': 'yes, no, or "<can|bottle|carton> first"?'}[verdict]
        if response.accepted:
            self.answer = (verdict, None)
        return response

    # --- Nav2 연동 ----------------------------------------------------------------------------------------------
    def nav_start(self, goal):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            self.fault('NAV_FAILED', 'no navigate_to_pose server')
            return False
        self.distance, self.goal_xy = math.inf, (goal.pose.position.x, goal.pose.position.y)
        handle = self.wait(self.nav.send_goal_async(NavigateToPose.Goal(pose=goal),
                                                    feedback_callback=self.on_nav_feedback), 10.0)
        if handle is None or not handle.accepted:
            self.fault('NAV_FAILED', 'goal rejected')
            return False
        self.nav_goal, self.nav_result = handle, handle.get_result_async()
        return True

    def on_nav_feedback(self, msg):
        # 로봇에서 목표까지 직선거리 사용: Nav2의 distance_remaining은 플래너가 경로를 만들기 전까지 0
        p = msg.feedback.current_pose.pose.position
        self.distance = math.hypot(self.goal_xy[0] - p.x, self.goal_xy[1] - p.y)

    def drive(self, goal, watch=False):
        """SUCCEEDED, CANDIDATE(감시 중 새 후보가 확인되어 목표 취소), STALE, TIMEOUT
        또는 Nav2의 결과를 반환."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = time.monotonic() + self.nav_timeout
        self.track, self.hits = None, 0
        while not self.nav_result.done():
            if not rclpy.ok():
                return 'SHUTDOWN'
            if self.stale():
                self.stop_nav()
                return 'STALE'
            if watch and not self.stalled() and self.watch_candidates():
                return 'CANDIDATE' if self.stop_nav() else 'CANCEL_FAILED'
            if time.monotonic() > end:
                self.stop_nav()
                return 'TIMEOUT'
            time.sleep(0.05)
        self.nav_goal = None
        status = self.nav_result.result().status
        return RESULT.get(status, f'STATUS_{status}')

    def watch_candidates(self):
        """같은 새 후보가 CONFIRM_HITS번 연속 관측되면 True를 반환하고 self.goal을 설정."""
        c = self.candidates
        if c is None or c is self._seen:
            return False
        self._seen = c
        new = self.new_candidates()
        if not new:
            self.track, self.hits = None, 0
            return False
        r = self.robot() or (0.0, 0.0, 0.0)
        x, y = min(new, key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
        if self.track and math.hypot(x - self.track[0], y - self.track[1]) < 0.10:
            self.hits += 1
        else:
            self.track, self.hits = (x, y), 1
        if self.hits >= CONFIRM_HITS:
            self.goal = self.track
            return True
        return False

    def stop_nav(self):
        if self.nav_goal is None or self.nav_result.done():
            self.nav_goal = None
            return True
        self.wait(self.nav_goal.cancel_goal_async(), 5.0)
        if self.wait(self.nav_result, 5.0) is None:
            self.fault('NAV_FAILED', 'still running 5 s after cancel')
            return False
        self.nav_goal = None
        return True

    def wait_quiet_cmd_vel(self, timeout=3.0):
        start = time.monotonic()
        while time.monotonic() - max(self.last_cmd_vel, start) < QUIET:
            if time.monotonic() > start + timeout or not rclpy.ok():
                return False
            time.sleep(0.02)
        return True

    def take_wheels(self):
        """FSM 직접 주행 전 대기: Nav2와 목표 종료 후 이어지는 0 속도 발행이 모두 끝나야 함."""
        if not self.stop_nav():
            return False
        if not self.wait_quiet_cmd_vel():
            self.fault('TWO_DRIVERS', '/cmd_vel not quiet 3 s after Nav2 ended')
            return False
        return True

    # --- 팔 제어 ------------------------------------------------------------------------------------------------
    def move_arm(self, name):
        """정지한 상태에서 SRDF 프리셋으로 팔 이동. 도달했거나 팔 자세 설정이 없으면 True.
        look(REINSPECT · APPROACH, PUT_DOWN 에서 놓기)은 그리퍼를 완전히 연 자세: 팔 이동 뒤 그리퍼를 엶(12-08 사용자)."""
        joints = self.arm_poses.get(name)
        if joints is None:
            return True
        if self.arm_at == name or (self.arm_at in self.arm_poses and self.arm_poses[self.arm_at] == joints):
            return self.open_gripper() if name == 'look' else True  # 같은 자세(예: observe = ready)면 다시 안 보냄
        if not self.arm.wait_for_server(timeout_sec=5.0):
            self.fault('ARM_FAILED', 'no arm_controller')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [self.point(joints.values())]
        if not self.trajectory(self.arm, goal):
            self.fault('ARM_FAILED', f'{name} not reached')
            return False
        self.arm_at = name
        return self.open_gripper() if name == 'look' else True

    def move_arm_to(self, name, seconds):
        """SRDF 프리셋으로 seconds 동안 이동(move_arm은 ARM_TIME 고정). 도달하면 True."""
        joints = self.arm_poses.get(name)
        if joints is None:
            return True
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [self.point(joints.values(), seconds)]
        if not self.trajectory(self.arm, goal):
            self.fault('ARM_FAILED', f'{name} not reached')
            return False
        self.arm_at = name
        return True

    def turn_wrist(self, pose, j1):
        """SCAN: pose(observe)에서 joint1 만 j1 로. 실패하면 fault ARM_FAILED."""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            self.fault('ARM_FAILED', 'no arm_controller')
            return False
        joints = dict(pose, joint1=j1)
        now = self.arm_q.get('joint1', pose['joint1'])
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [self.point(joints.values(), max(0.5, abs(j1 - now) / SWEEP_W))]
        self.arm_at = None  # 이름 있는 자세가 아님: 다음 move_arm 이 다시 보냄
        if not self.trajectory(self.arm, goal):
            self.fault('ARM_FAILED', f'scan joint1 {math.degrees(j1):.0f} deg not reached')
            return False
        return True

    def open_gripper(self):
        """완전히 엶(GRIPPER_OPEN). /joint_states 로 이미 열려 있으면 명령을 다시 보내지 않음."""
        if self.grip_pos is not None and self.grip_pos >= GRIPPER_OPEN - 0.002:
            return True
        return self.grip(GRIPPER_OPEN)

    def grip(self, position):
        if not self.arm_poses:
            return True
        if not self.gripper.wait_for_server(timeout_sec=5.0):
            self.fault('ARM_FAILED', 'no gripper_controller')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_left_joint']
        goal.trajectory.points = [self.point([position], 1.5)]
        return self.trajectory(self.gripper, goal)

    @staticmethod
    def point(positions, seconds=ARM_TIME):
        return JointTrajectoryPoint(positions=[float(v) for v in positions],
                                    time_from_start=Duration(seconds=seconds).to_msg())

    def trajectory(self, client, goal):
        handle = self.wait(client.send_goal_async(goal), 5.0)
        result = self.wait(handle.get_result_async(), ARM_TIME + 10.0) if handle and handle.accepted else None
        return bool(result) and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    # --- 상태별 처리: 각 함수는 다음 상태를 반환 ------------------------------------------------------------------
    def init(self):
        if self.initial_pose and not self.initial_sent:  # 최초 한 번만 설정: 정지 후 재시작할 때 로봇은 시작 위치에 있지 않음
            end = time.monotonic() + 10.0
            while self.initial_pub.get_subscription_count() == 0 and time.monotonic() < end and rclpy.ok():
                time.sleep(0.1)
            if self.initial_pub.get_subscription_count() == 0:
                self.fault('NO_AMCL', 'nobody subscribes /initialpose')
            msg = PoseWithCovarianceStamped()
            msg.header = (p := self.pose(*self.initial_pose)).header
            msg.pose.pose = p.pose
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25 ** 2
            msg.pose.covariance[35] = 0.0685
            self.initial_pub.publish(msg)
            self.initial_sent = True
            time.sleep(0.5)  # AMCL 이 초기 자세를 받아 파티클을 뿌릴 시간
            self.localize()  # 2D Pose Estimate 대신: 시작 마크 기준으로 정지 상태에서 스캔 매칭
        self.get_logger().info('waiting for an order: ros2 run waffle_mission chat.py "clean all"')
        self.new_episode()  # 명령마다 새 회차: 정지(STALE · STOP_BEFORE) 뒤에도 이전 기억 · 순찰 위치를 이어 쓰지 않음
        self.started.clear()
        self.waiting = True
        try:
            while rclpy.ok() and not self.started.wait(0.1):
                pass
        finally:
            self.waiting = False
        problems = self.start_check()
        if problems:  # 플로우차트: INIT -> PATROL 은 점검 통과 후. 실패하면 INIT 에 남아 다음 명령을 기다림
            self.fault('START_CHECK', '; '.join(problems))
            return 'INIT'
        self.get_logger().info('start check passed')
        self.open_gripper()  # 순찰 · 탐색 · 접근은 그리퍼 완전히 열고(시연 시작 조건과 같음)
        self.last_place, self.confirm_wait = time.monotonic(), 0.0
        return 'PATROL'

    def start_check(self):
        """플로우차트 INIT 시작 점검: AMCL 수렴, 센서 수신, 위치(TF), 컨트롤러 · Nav2 · 인지 서버. 문제 목록(통과면 빈 목록).
        ponytail: 배터리 생략. 펌웨어는 전압을 재지만(제어 테이블 42) opencr_system 이 내보내지 않음, 내보내면 추가."""
        if not self.localize():  # 명령 직전에도 다시 수렴 확인(로봇을 옮겼을 수 있음)
            self.get_logger().warning('AMCL did not converge: check the robot sits on the start mark (or rviz 2D Pose '
                                      'Estimate), then order again')
        end = time.monotonic() + 5.0  # 명령 직후라 아직 첫 메시지를 못 받았을 수 있음
        while True:
            out = self.start_problems()
            if not out or time.monotonic() > end or not rclpy.ok():
                return out
            time.sleep(0.2)

    def start_problems(self):
        now, out = time.monotonic(), []
        for name, t in (('/scan', self.scan_t), ('/odom', self.odom_t), ('/perception/recycling_candidates',
                                                                          self.candidates_t)):
            if now - t > STALE:
                out.append(f'no {name}' if t == 0.0 else f'{name} stale {now - t:.1f} s')
        if self.arm_poses and now - self.joints_t > STALE:
            out.append('no /joint_states')
        if self.robot() is None:
            out.append(f'no TF {self.frame} -> base_footprint (AMCL)')
        elif self.amcl_std and not (self.amcl_std[0] < LOC_XY and self.amcl_std[1] < LOC_YAW):
            out.append(f'AMCL not converged (std {self.amcl_std[0]:.2f} m, {math.degrees(self.amcl_std[1]):.0f} deg)')
        if not self.nav.wait_for_server(timeout_sec=1.0):
            out.append('no Nav2 navigate_to_pose')
        if self.arm_poses and not self.arm.wait_for_server(timeout_sec=1.0):
            out.append('no arm_controller')
        if not self.inspector.wait_for_service(timeout_sec=1.0):
            out.append('no /perception/inspect (vlm_node)')
        return out

    def patrol(self):
        if self.all_done() or self.stalled():
            return 'RETURN_HOME'
        if not self.move_arm('observe'):
            return 'INIT'
        if not self.surveying and self.next_target():  # 2 단계: 기억한 물체부터(순찰 점으로 가지 않음)
            return 'GOTO_OBJECT'
        if not self.surveying:  # 수거 단계는 순찰하지 않음(all_done 이 아니면 next_target 이 있음)
            return 'RETURN_HOME'
        k = self.leg % len(self.patrol_points)
        x, y, yaw = self.patrol_points[k]
        start = time.monotonic()
        result = self.drive(self.pose(x, y, yaw), watch=not self.surveying)  # 탐색 중엔 후보를 봐도 멈추지 않음
        self.get_logger().info(f'patrol leg {k + 1}/{len(self.patrol_points)} ({x:.2f}, {y:.2f}): {result} '
                               f'in {time.monotonic() - start:.1f} s')
        if result == 'CANDIDATE':
            return 'GOTO_OBJECT'
        if result == 'STALE':
            return self.halt(result)
        if result != 'SUCCEEDED':  # 플로우차트: FAULT -> 다음 웨이포인트, 여기서는 SCAN하지 않음
            self.fault('NAV_FAILED', f'patrol leg {k + 1} {result}: skipping it')
            return self.next_leg()
        return 'SCAN'

    def scan(self):
        """제자리에서 joint1 을 SCAN_J1 각들로 돌려 멈춰 보며 후보를 모음(바퀴는 안 움직임). 팔이 없으면 scan_time 동안 그냥 봄."""
        if self.all_done() or self.stalled():
            return 'RETURN_HOME'
        seen = {}
        observe = self.arm_poses.get('observe')
        for a in SCAN_J1 if observe and 'joint1' in observe else [None]:
            if a is not None and not self.turn_wrist(observe, a):
                return 'INIT'
            end = time.monotonic() + (self.scan_time if a is None else SETTLE + LOOK)
            while rclpy.ok() and time.monotonic() < end:
                if self.still():
                    for x, y in self.new_candidates():
                        seen[(round(x / 0.1), round(y / 0.1))] = (x, y)
                time.sleep(0.05)
        if observe and not self.move_arm('observe'):
            return 'INIT'
        if not self.surveying and self.next_target():
            return 'GOTO_OBJECT'
        if not self.surveying and seen:  # 기억(3 번 이상 봄)에 아직 안 든 새 후보
            r = self.robot() or (0.0, 0.0, 0.0)
            self.goal = min(seen.values(), key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
            return 'GOTO_OBJECT'
        return self.next_leg()

    def next_leg(self):
        """Flowchart "계속 탐색?": 탐색 바퀴의 다음 웨이포인트. 한 바퀴가 끝나면(12-09) 찾은 개수 N 확정 → CHECK_BINS → 수거."""
        self.leg += 1
        if self.surveying and self.leg % len(self.patrol_points) == 0:  # patrol_points[0] = home = 한 바퀴의 끝
            self.end_survey()
            return 'PATROL' if self.bins_checked else 'CHECK_BINS'
        return 'PATROL' if self.surveying else 'RETURN_HOME'

    def all_done(self):
        """12-09 사용자: 탐색 한 바퀴에서 찾은 물체를 모두 처리하면 끝(picked · skipped · blacklisted · ignored · place_failed)."""
        return not self.surveying and not self.unhandled()

    def unhandled(self):
        """3 번 넘게 본 물체 중 아직 INSPECT 하지 않은 것(기억 memory 에 없는 것)."""
        with self.obj_lock:
            return [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS and not self.known(o['x'], o['y'])]

    def next_target(self):
        """가장 가까운 미처리 물체를 goal 로. 없으면 False."""
        left = self.unhandled()
        if not left:
            return False
        r = self.robot() or (0.0, 0.0, 0.0)
        self.goal = min(left, key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
        return True

    def check_bins(self):
        """탐색 뒤 한 번: 맵 +y 쪽 수거함 2 개(carton → pet)의 준비 위치에서만 손목 컬러로 AprilTag 를 읽고, 남은 한 자리(can)는
        남은 종류로 정함(12-09 사용자: 무조건 2 개만, 캔 자리는 I1 옆이라 안 감). 둘 다 읽혀야 바꿈: 다르면 태그를 따름
        (BIN_MISMATCH), 하나라도 못 읽으면 waypoints 그대로."""
        order = sorted(self.bins.items(), key=lambda kv: -kv[1][1])[:2]  # +y 부터 2 개(carton, pet)
        seen = {}  # 종류 -> 자리
        for cat, pose in order:
            if not self.move_arm('observe'):  # 주행 중 팔은 몸체 안
                return 'INIT'
            result = self.drive(self.pose(*pose))
            if result == 'STALE':
                return self.halt(result)
            if result != 'SUCCEEDED':
                self.fault('NAV_FAILED', f'bin_{cat} check {result}')
                continue
            docked = self.bin_in()  # 12-09 사용자: 1 · 2 번 수거함에는 거의 정확히 붙는다는 가정, 붙은 자리에서 태그를 봄
            if docked == 'stale':
                return self.halt('STALE')
            if 'bin_tag' in self.arm_poses and not self.move_arm('bin_tag'):
                return 'INIT'
            ids = self.read_tags() if docked == 'ok' else []
            if not self.move_arm('observe') or self.bin_out() == 'stale':
                return self.halt('STALE') if self.stale() else 'INIT'
            found = [self.bin_tags[i] for i in ids if i in self.bin_tags and self.bin_tags[i] not in seen]
            self.get_logger().info(f'bin at ({pose[0]:.2f}, {pose[1]:.2f}) (bin_{cat}): tags {ids} -> {found[:1] or "unread"}')
            if found:
                seen[found[0]] = pose
        if len(seen) == 2:  # 남은 한 자리 = 남은 종류
            left_cat = next(c for c in self.bins if c not in seen)
            left_pose = next(p for p in self.bins.values() if p not in seen.values())
            seen[left_cat] = left_pose
            self.get_logger().info(f'bin_{left_cat} = ({left_pose[0]:.2f}, {left_pose[1]:.2f}) by elimination')
        for cat, pose in seen.items():
            if self.bins.get(cat) != pose:
                self.fault('BIN_MISMATCH', f'tag says bin_{cat} is at ({pose[0]:.2f}, {pose[1]:.2f})')
        if len(seen) == len(self.bins):
            self.bins = dict(seen)
        else:
            self.get_logger().warning(f'bin tags read {len(seen)} of 2: keep the waypoint bins')
        self.bins_checked = True
        if not self.move_arm('observe'):
            return 'INIT'
        return 'PATROL'  # 수거 단계: PATROL 이 기억한 물체 중 가장 가까운 것으로

    def read_tags(self, timeout=2.0):
        """손목 컬러 한 장에서 tag36h11 id 목록. 영상이 없으면 []."""
        box = []
        sub = self.create_subscription(CompressedImage, WRIST_COLOR, lambda m: box.append(m), qos_profile_sensor_data)
        end = time.monotonic() + timeout
        try:
            while not box and time.monotonic() < end:
                time.sleep(0.05)
        finally:
            self.destroy_subscription(sub)
        if not box:
            return []
        import cv2
        import numpy as np
        img = cv2.imdecode(np.frombuffer(bytes(box[0].data), np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            return []
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV >= 4.7
            ids = cv2.aruco.ArucoDetector(d).detectMarkers(img)[1]
        else:
            ids = cv2.aruco.detectMarkers(img, d)[1]
        return [] if ids is None else sorted(int(i) for i in ids.flatten())

    def end_survey(self):
        self.surveying = False
        self.found = len(self.unhandled())
        self.last_place, self.confirm_wait = time.monotonic(), 0.0  # T_PROG 는 수거부터 잼(탐색 바퀴는 안 셈)
        self.get_logger().info(f'survey done: {self.found} objects '
                               f'{[(round(x, 2), round(y, 2)) for x, y in self.unhandled()]}')

    def lying_axis(self, gx, gy):
        """goal 의 물체가 누워 있으면 긴 축 방향(map, rad), 서 있거나 모르면 None."""
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - gx, o['y'] - gy), default=None)
        if o is None or math.hypot(o['x'] - gx, o['y'] - gy) >= OBJECT_MERGE or 'axis' not in o:
            return None
        return o['axis'] if 0.0 < o['top'] <= LYING_TOP else None

    def standoff(self, gx, gy, heading):
        """물체 앞 STANDOFF 자리와 방향. 누운 물체는 긴 축을 따라(시연: 누운 캔 · 병 · 종이팩은 늘 로봇 쪽으로 세로,
        손목 회전이 없어 가로로 누운 물체는 손가락이 양 끝에 걸림), 축의 가까운 쪽 끝에서. 다른 본 물체
        (Nav2 objects_layer) 가까이면 방향을 돌려 비어 있는 쪽."""
        with self.obj_lock:
            others = [(o['x'], o['y']) for o in self.seen_objects
                      if o['hits'] >= SEEN_HITS and math.hypot(o['x'] - gx, o['y'] - gy) >= OBJECT_MERGE]
        axis = self.lying_axis(gx, gy)
        turns = (0, 45, -45, 90, -90, 135, -135)
        if axis is not None:  # 축 방향 중 지금 방향에 가까운 쪽, 막히면 반대쪽 끝, 그다음 ±20°
            heading = axis if abs(math.remainder(axis - heading, 2 * math.pi)) <= math.pi / 2 else axis + math.pi
            turns = (0, 180, 20, -20, 160, -160)
        if axis is not None:  # 축 방향 자리가 다 막혀 있으면 아무 방향(가로로 잡히더라도 가 보는 편이 나음)
            turns = turns + (45, -45, 90, -90, 135, -135)
        for turn in turns:
            h = heading + math.radians(turn)
            sx, sy = gx - STANDOFF * math.cos(h), gy - STANDOFF * math.sin(h)
            if all(math.hypot(sx - x, sy - y) >= STANDOFF_CLEAR for x, y in others) and self.free(sx, sy):
                return sx, sy, h
        return gx - STANDOFF * math.cos(heading), gy - STANDOFF * math.sin(heading), heading

    def free(self, x, y):
        """Nav2 전역 costmap 에서 (x, y) 가 갈 수 있는 곳(내접 반경 밖). costmap 이 없으면(가짜 환경) True."""
        c = self.costmap
        if c is None:
            return True
        i = int((x - c.info.origin.position.x) / c.info.resolution)
        j = int((y - c.info.origin.position.y) / c.info.resolution)
        if not (0 <= i < c.info.width and 0 <= j < c.info.height):
            return False
        return 0 <= c.data[j * c.info.width + i] < COST_FREE

    def goto_object(self):
        if not self.move_arm('observe'):
            return 'INIT'
        gx, gy = self.goal
        r = self.robot() or (gx - STANDOFF, gy, 0.0)
        heading = math.atan2(gy - r[1], gx - r[0])
        axis = self.lying_axis(gx, gy)
        aligned = axis is None or abs(math.remainder(heading - axis, math.pi)) < math.radians(LYING_TOL)
        if aligned and math.hypot(gx - r[0], gy - r[1]) < STANDOFF + NEAR:  # 이미 충분히 가까움: 후보 쪽으로만 회전
            if abs(math.remainder(heading - r[2], 2 * math.pi)) < math.radians(10):
                self.reinspected = False
                return 'INSPECT'
            sx, sy = r[0], r[1]
        else:
            sx, sy, heading = self.standoff(gx, gy, heading)
        result = self.drive(self.pose(sx, sy, heading))
        if result == 'STALE':
            return self.halt(result)
        if result != 'SUCCEEDED':
            self.fault('NAV_FAILED', f'goto object {result}')
            self.remember(gx, gy, '', 'blacklisted')
            return 'SCAN'
        self.reinspected = False
        return 'INSPECT'

    def ask_vlm(self):
        if not self.inspector.wait_for_service(timeout_sec=5.0):
            self.fault('NO_VLM', 'no /perception/inspect')
            return None
        reply = self.wait(self.inspector.call_async(Inspect.Request(target=self.pose(*self.goal))), 30.0)
        if reply is None:
            self.fault('TIMEOUT_INSPECT', 'no VLM answer in 30 s')
        return reply

    def judge(self, reply, again):
        gx, gy = self.goal
        if reply is None:  # 답 없음 = 판정 실패: 물체일 수 있으니 ignored 가 아니라 blacklisted(3개에 안 셈)
            self.remember(gx, gy, '', 'blacklisted')
            return 'SCAN'
        if not reply.present:
            self.remember(gx, gy, '', 'ignored')
            return 'SCAN'
        if reply.confidence < HOLD or reply.category not in CATEGORIES:
            if again:
                self.fault('UNKNOWN_OBJECT', f'{reply.category} {reply.confidence:.2f} twice')
                self.remember(gx, gy, '', 'blacklisted')
                return 'SCAN'
            return 'REINSPECT'
        p = reply.pose.pose.position
        if reply.pose.header.frame_id == self.frame:
            self.goal = (p.x, p.y)
        if reply.category not in self.targets:
            self.remember(*self.goal, reply.category, 'skipped')
            return 'SCAN'
        self.category = reply.category
        self.remember(*self.goal, reply.category, 'unknown')
        return 'CONFIRM'

    def inspect(self):
        return self.judge(self.ask_vlm(), again=False)

    def reinspect(self):
        if not self.move_arm('look'):
            return 'INIT'
        return self.judge(self.ask_vlm(), again=True)

    def confirm(self):
        if self.auto_confirm:
            self.pick_tries = 0
            return 'APPROACH'
        start = time.monotonic()
        self.question, self.answer = self.category, None
        self.ask_pub.publish(String(data=f'pick up the {self.category}? (yes / no / "<category> first")'))
        try:
            while rclpy.ok() and self.answer is None:
                time.sleep(0.05)
        finally:
            self.question = None
            self.ask_pub.publish(String(data=''))
            self.confirm_wait += time.monotonic() - start  # T_PROG 시간에 포함하지 않음
        if self.answer is None:  # 종료(rclpy 끝) 중
            return 'INIT'
        verdict, _ = self.answer
        if verdict == 'yes':
            self.pick_tries = 0
            return 'APPROACH'
        self.remember(*self.goal, self.category, 'skipped')  # no 와 redirect: 이 물체만 건너뜀(남은 순서는 그대로)
        return 'SCAN'

    def approach(self):
        # x 자세에서 접근(시연 시작 자세와 같아 PICK 전에 팔을 안 옮김), 그리퍼 완전히 엶
        if not self.move_arm('observe') or not self.open_gripper() or not self.take_wheels():  # 실패 -> blacklist, SCAN
            self.remember(*self.goal, self.category, 'blacklisted')
            return 'SCAN'
        end = time.monotonic() + self.approach_timeout
        try:
            while rclpy.ok():
                if self.stale():
                    return self.halt('STALE')
                if time.monotonic() > end:
                    self.fault('APPROACH_TIMEOUT')
                    self.remember(*self.goal, self.category, 'blacklisted')
                    return 'SCAN'
                if self.front_range() < STOP_RANGE:
                    self.drive_twist(0, 0)
                    self.fault('APPROACH_BLOCKED', 'something within 12 cm ahead')
                    time.sleep(5.0)
                    continue
                t = self.target()
                if t is None:
                    self.drive_twist(0, 0)  # 확인한 물체를 놓쳤으면 localizer의 갱신을 기다림
                    time.sleep(0.05)
                    continue
                x, y = t
                bearing = math.atan2(y, x)
                if abs(x - PICK_X) < 0.01 and abs(bearing) < 0.05:
                    return 'PICK'
                w = max(-0.3, min(0.3, 1.5 * bearing))
                v = max(-0.03, min(0.05, 0.6 * (x - PICK_X))) if abs(bearing) < 0.2 else 0.0
                self.drive_twist(v, w)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'INIT'

    def target(self):
        """APPROACH 대상 = CONFIRM 한 물체(self.goal)의 base_footprint (x, y), 못 찾으면 None.
        localizer 의 recycling_pose 는 '가장 가까운' 물체라 다른 물체일 수 있음(시뮬 fuzz 12-06: 캔을 확인하고 carton 을 집음):
        goal 에서 SAME 안일 때만 쓰고, 아니면 후보 목록(map)에서 goal 에 가장 가까운 것을 로봇 좌표로 바꿔 씀."""
        r, now = self.robot(), time.monotonic()
        if r is None:
            return None
        gx, gy = self.goal
        c, s = math.cos(r[2]), math.sin(r[2])
        o = self.object
        if o is not None and now - self.object_t <= 1.0:
            x, y = o.pose.position.x, o.pose.position.y
            if math.hypot(r[0] + c * x - s * y - gx, r[1] + s * x + c * y - gy) < SAME:
                self.target_top = o.pose.position.z  # 꼭대기 높이: PICK 지시문의 upright / lying
                return x, y
        cand = self.candidates
        if cand and cand.header.frame_id == self.frame and now - self.candidates_t <= 1.0 and cand.poses:
            p = min(cand.poses, key=lambda p: math.hypot(p.position.x - gx, p.position.y - gy)).position
            if math.hypot(p.x - gx, p.y - gy) < SAME:
                self.target_top = p.z
                dx, dy = p.x - r[0], p.y - r[1]
                return c * dx + s * dy, -s * dx + c * dy
        return None

    def pick(self):
        if not self.picker.wait_for_server(timeout_sec=10.0):
            self.fault('NO_VLA', 'no /manipulation/pick')
            self.remember(*self.goal, self.category, 'blacklisted')
            return 'SCAN'
        # VLA 시작 조건 = 시연의 시작 조건(docs/data/teleop_v3.md): 팔 ready(x 자세), 그리퍼 열림
        if not self.move_arm('ready'):
            return 'INIT'
        self.grip(GRIPPER_OPEN)
        target = PoseStamped()  # 확인한 물체: z = localizer 꼭대기 높이(vla_node 가 upright / lying 결정, 0 = 모름)
        target.header.frame_id = 'base_footprint'
        target.pose.position.x, target.pose.position.z = PICK_X, float(self.target_top)
        goal = Pick.Goal(category=self.category, target=target)
        handle = self.wait(self.picker.send_goal_async(goal), 10.0)
        result = self.wait(handle.get_result_async(), 120.0) if handle and handle.accepted else None
        self.arm_at = None  # VLA 가 팔을 옮김: 다음 move_arm 은 프리셋이 같아도 다시 보냄
        if result and result.result.success:
            held, msg = self.grasp()
            if held:
                self.forget_object(*self.goal)  # 손에 있음: 더는 바닥 장애물이 아님
                self.bin_tries = 0
                return 'NAV_TO_BIN'
        else:
            msg = 'approach: ' + (result.result.message if result else 'no result')
        self.grip(GRIPPER_OPEN)
        self.pick_tries += 1
        if self.pick_tries < 2:
            self.fault('PICK_RETRY', msg)
            self.move_arm('observe')
            return 'APPROACH'
        self.fault('PICK_FAILED', msg)
        self.remember(*self.goal, self.category, 'blacklisted')
        return 'SCAN'

    def grasp(self):
        """VLA 접근 뒤(잡기 직전 자세): 그리퍼 닫기 -> 판정 -> 들기(carry) -> 다시 판정(들다가 빠짐). (잡음, 사유)."""
        if not self.arm_poses:  # 팔 없이 시험
            return True, 'no arm'
        self.grip(GRIPPER_CLOSED)  # 물체에 막히면 목표에 못 가 결과가 실패일 수 있음: 결과 대신 위치 · 전류로 판정
        time.sleep(0.5)
        if not self.holding():
            if self.category == 'pet' and self.target_top > LYING_TOP:  # 선 병: 손가락이 안 닿아 전류 ≈ 0 → 무게로
                return self.weigh_grasp()
            return False, f'grasp: {self.grip_state()}'
        self.move_arm('carry')
        time.sleep(LIFT_SETTLE_S)
        return (True, '') if self.holding(HELD_LIFT_A) else (False, f'slipped while lifting: {self.grip_state()}')

    def weigh_grasp(self):
        """선 페트병: carry로 들고 WEIGH_POSE로 뻗어 joint4 전류 2 s 중앙값으로 판정한 뒤 carry로 복귀. (잡음, 사유)."""
        self.move_arm('carry')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(WEIGH_POSE)
        goal.trajectory.points = [self.point(WEIGH_POSE.values(), WEIGH_MOVE_S)]
        self.arm_at = None  # 이름 있는 프리셋이 아님: 다음 move_arm('carry')가 다시 보냄
        if not self.trajectory(self.arm, goal):
            self.move_arm('carry')
            return False, 'weigh: pose not reached'
        time.sleep(LIFT_SETTLE_S)
        vals = []
        for _ in range(20):
            if self.j4_cur is not None:
                vals.append(self.j4_cur)
            time.sleep(0.1)
        self.move_arm('carry')
        if not vals:
            return False, 'weigh: no joint4 effort'
        j4 = sorted(vals)[len(vals) // 2]
        if j4 <= WEIGH_J4_HELD:
            return True, f'weigh: joint4 {j4:.4f} A'
        return False, f'weigh: joint4 {j4:.4f} A ({"empty" if j4 >= WEIGH_J4_EMPTY else "unsure"})'

    def holding(self, thr=HELD_A):
        """그리퍼 전류(부호 있음)가 thr 이상이면 잡음. 위치 조건은 쓰지 않음: 찌그러진 팩은 거의 끝까지 닫혀
        (−5.5~−6.2 mm) 위치 조건에 걸려 4/4 오판(실물 p_1209_24·27·28·32). 전류를 안 내보내는 드라이버면 위치만.
        한계: 선 페트병을 목에 걸쳐 들면 손가락이 닿지 않아 전류 0 → '못 잡음'(판정 v2 별도)."""
        if self.grip_cur is None:
            return self.grip_pos is not None and self.grip_pos > GRIPPER_SHUT + GRASP_MARGIN
        return self.grip_cur >= thr

    def grip_state(self):
        pos = 'no gripper' if self.grip_pos is None else f'{self.grip_pos * 1000:.1f} mm'
        return f'gripper {pos}, {self.grip_cur} A'

    def nav_to_bin(self):
        if self.category not in self.bins:
            self.fault('NO_BIN', f'no bin_{self.category} waypoint')
            return 'PUT_DOWN'
        if not self.move_arm('carry'):
            return 'INIT'
        result = self.drive(self.pose(*self.bins[self.category]))
        if result == 'SUCCEEDED':
            return 'DOCK'
        if result == 'STALE':
            return self.halt(result)
        self.bin_tries += 1
        self.fault('NAV_FAILED', f'bin {result}')
        return 'NAV_TO_BIN' if self.bin_tries < 2 else 'PUT_DOWN'

    def put_down(self):
        self.move_arm('look')  # look 은 그리퍼를 엶 = 물체를 바닥에 놓음
        self.move_arm('observe')
        r = self.robot()
        if r:  # 놓은 자리 = 로봇 앞 0.10 m(look 손끝 0.06 m): 원래 자리가 아니라 여기를 기억해야 다시 찾아가지 않음
            x, y = r[0] + 0.10 * math.cos(r[2]), r[1] + 0.10 * math.sin(r[2])
            o = self.known(*self.goal)
            if o:
                o.update(x=x, y=y)
            self.goal = (x, y)
            with self.obj_lock:
                self.seen_objects.append(dict(x=x, y=y, top=0.0, axis=r[2], hits=SEEN_HITS))
        self.remember(*self.goal, self.category, 'place_failed')
        return 'PATROL'  # flowchart "3개 다 확인?": PATROL(k) checks it on entry (RETURN_HOME when done)

    def dock(self):
        result = self.bin_in()
        if result == 'stale':
            return self.halt('STALE')
        return 'PLACE' if result == 'ok' else 'PUT_DOWN'

    def bin_in(self):
        """수거함 준비 위치에서 FSM 직접 직진, LiDAR 로 뒷벽이 DOCK_RANGE 가 될 때까지(DOCK · CHECK_BINS). ok | stale | failed."""
        if not self.take_wheels():
            return 'failed'
        end = time.monotonic() + 20.0
        try:
            while rclpy.ok():
                if self.stale():
                    return 'stale'
                r = self.front_range()
                if r <= DOCK_RANGE + 0.005:
                    return 'ok'
                if time.monotonic() > end or not math.isfinite(r):
                    self.fault('DOCK_FAILED', f'bin back wall at {r:.2f} m')
                    return 'failed'
                self.drive_twist(max(0.01, min(0.03, 0.5 * (r - DOCK_RANGE))), 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'failed'

    def bin_out(self):
        """UNDOCK_M 직선 후진(UNDOCK · CHECK_BINS). ok | stale | skipped(바퀴 못 넘겨받음)."""
        if not self.take_wheels():
            return 'skipped'
        start, end = self.odom_xy, time.monotonic() + 15.0
        try:
            while rclpy.ok() and start is not None:
                if self.stale():
                    return 'stale'
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= UNDOCK_M:
                    break
                if time.monotonic() > end:
                    self.fault('UNDOCK_TIMEOUT')
                    break
                self.drive_twist(-0.05, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'ok'

    def place(self):
        preset = 'place_can' if self.category == 'can' else 'place'
        ok = self.move_arm(preset)
        lowered = False
        if ok and preset == 'place_can' and 'place_can_low' in self.arm_poses:
            # 캔(E1, 수거함이 오른쪽): 수거함 위에서 기다렸다 → 내려서 놓기 → 다시 위로(벽에 안 걸리게) → carry.
            # 위에서 바로 놓으면 캔이 튕겨 나감(12-10 1/2), 내려 놓기 2/2
            time.sleep(PLACE_SETTLE_S)
            ok = lowered = self.move_arm_to('place_can_low', PLACE_LOWER_S)
            time.sleep(PLACE_SETTLE_S)
        ok = ok and self.grip(GRIPPER_OPEN)
        time.sleep(0.5)
        if lowered:
            self.move_arm_to('place_can', PLACE_LOWER_S)
        self.move_arm('carry')
        if not ok:  # 팔이 놓기 자세에 못 감 = 물체를 든 채: 다음 PICK 을 못 하므로 정지(플로우차트 HW 에러 → ESTOP)
            self.remember(*self.goal, self.category, 'place_failed')
            return self.halt('ARM_FAILED')
        return 'VERIFY_PLACE'

    def verify_place(self):
        # 미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 놓기를 picked로 계산
        self.remember(*self.goal, self.category, 'picked')
        self.last_place, self.confirm_wait = time.monotonic(), 0.0
        return 'UNDOCK'

    def undock(self):
        if self.bin_out() == 'stale':  # skipped: 후진 없이 Nav2 에 맡김(수거함 안에서 SCAN 회전하지 않음)
            return self.halt('STALE')
        if self.all_done() or self.stalled():
            return 'RETURN_HOME'
        return 'PATROL'

    def return_home(self):
        if self.stalled():
            self.fault('STALLED', f'no successful place in {T_PROG:.0f} s')
        self.move_arm('carry')
        result = self.drive(self.pose(*self.patrol_points[0]))
        if result == 'STALE':
            return self.halt(result)
        if result != 'SUCCEEDED':
            self.fault('NAV_FAILED', f'home {result}')
        self.move_arm('stow')
        return 'DONE'

    def done(self):
        summary = ', '.join(f"{o['category'] or '?'} {o['status']}" for o in self.memory)
        self.get_logger().info(f'done: {self.handled()} picked or skipped of {self.found} found ({summary})')
        self.summary = list(self.memory)
        self.new_episode()
        return 'INIT'

    def halt(self, why):
        """모든 동작을 정지하고 INIT에서 다음 명령을 기다림."""
        self.stop_nav()
        self.drive_twist(0, 0)
        if why == 'STALE':
            self.fault('SENSOR_STALE', f'/scan, /odom or /joint_states silent for {STALE:.0f} s')
        self.stale_seen = False
        if self.memory:  # 회차가 DONE 없이 끝남: 다음 명령이 기억을 비우기 전에 결과를 남김
            self.get_logger().info(f'halted ({why}): ' + ', '.join(f"{o['category'] or '?'} {o['status']}" for o in self.memory))
        return 'INIT'

    def run(self, episodes=0):
        """INIT부터 실행. DONE이 지정 횟수에 도달하면 반환(0이면 계속 실행)."""
        state, finished = 'INIT', 0
        while rclpy.ok():
            self.enter(state)
            if state == 'DONE':
                finished += 1
                if episodes and finished >= episodes:
                    self.done()
                    break
            nxt = getattr(self, state.lower())()
            if self.stale_seen and nxt != 'INIT':  # 워치독: 주행 밖의 상태(INSPECT · PICK ...)에서 끊긴 센서
                nxt = self.halt('STALE')
            if self.stop_before and nxt == self.stop_before:
                self.get_logger().info(f'--stop-before {nxt}: {state} -> {nxt}, stop here (goal {self.goal}, '
                                       f'category {self.category}); memory {self.memory}')
                nxt = self.halt('STOP_BEFORE')
            state = nxt
        self.stop_nav()


def load(path):
    spec = yaml.safe_load(Path(path).read_text())
    point = lambda w: (w['x'], w['y'], w.get('yaw', 0.0))
    bins = {w['name'][4:]: point(w) for w in spec['waypoints'] if w['name'].startswith('bin_')}
    patrol = [point(w) for w in spec['waypoints'] if not w['name'].startswith('bin_')]
    initial = spec.get('initial_pose')
    return spec.get('frame', 'map'), patrol, bins, point(initial) if initial else None


ARM_PRESETS = ('observe', 'look', 'ready', 'carry', 'place', 'place_can', 'place_can_low', 'stow')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('waypoints', help='waffle_navigation config/waypoints.yaml')
    ap.add_argument('--objects', type=int, default=3, help='unused since 12-09: the survey lap counts the objects')
    ap.add_argument('--laps', type=int, default=1, help='unused since 12-09: one survey lap, then collect what it found')
    ap.add_argument('--episodes', type=int, default=0, help='exit after N runs (0: wait for the next order)')
    ap.add_argument('--auto-confirm', action='store_true', help='CONFIRM answers yes by itself (simulation)')
    ap.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--scan-time', type=float, default=5.0, help='SCAN without arm poses: s to collect candidates')
    ap.add_argument('--arm-pose', default='observe', help='"none": leave the arm alone (no arm controller)')
    ap.add_argument('--use-sim-time', action='store_true')
    ap.add_argument('--bin-tags', default='', help='"id:category,..." tag36h11 ids on the bins (default Isaac 30:can,31:pet,32:carton)')
    ap.add_argument('--stop-before', metavar='STATE', help='test: halt (back to INIT) instead of entering STATE, '
                                                             'e.g. CONFIRM to run INIT..INSPECT only')
    args, _ = ap.parse_known_args()
    frame, patrol, bins, initial = load(args.waypoints)
    initial = tuple(args.initial_pose) if args.initial_pose else initial
    arm = {} if args.arm_pose == 'none' else {n: srdf_pose(n) for n in ARM_PRESETS}
    if arm:
        try:
            arm['bin_tag'] = srdf_pose('bin_tag')  # 수거함 태그 보는 자세: 실험으로 정해 SRDF 에 넣을 때까지 없음
        except StopIteration:
            pass

    # ROS가 살아 있을 때 Ctrl+C를 처리하여 Nav2를 취소하고 바퀴를 정지. 첫 번째 신호만 처리:
    # `ros2 run`에서는 두 번 전달되므로 두 번째 신호가 정리 작업을 중단하지 않도록 함.
    def interrupt(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = MissionFSM(frame, patrol, bins, initial, objects=args.objects, laps=args.laps, scan_time=args.scan_time,
                      auto_confirm=args.auto_confirm, arm_poses=arm, stop_before=args.stop_before,
                      bin_tags={int(k): v for k, v in (t.split(':') for t in args.bin_tags.split(','))} if args.bin_tags else None)
    if args.use_sim_time:
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run(args.episodes)
    except KeyboardInterrupt:
        node.get_logger().info('stopping: cancel the Nav2 goal, zero /cmd_vel')
        node.stop_nav()
        node.drive_twist(0, 0)
        time.sleep(0.1)
    executor.shutdown()  # 이후 join: Python 종료 시 spin 스레드가 실행 중이면 프로세스가 비정상 종료됨(rclpy, 종료 코드 -6)
    spin.join()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
