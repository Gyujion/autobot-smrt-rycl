#!/usr/bin/env python3
"""mission_fsm(플로우차트): SESSION_HANDOFF 4와 12월 4일 결정 사항을 반영한 재활용품 수거 미션.

    ros2 run waffle_mission mission_fsm.py <waypoints.yaml> [--auto-confirm]
        [--initial-pose X Y YAW] [--scan-time 5] [--arm-pose observe|none] [--use-sim-time] [--stop-before STATE]

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/mission_fsm.py.
waypoints.yaml(waffle_navigation)의 bin_<category>는 NAV_TO_BIN 준비 위치, 나머지는 PATROL 순찰 경로이다.
로봇 없이 실행할 때는 fake_servers.py가 전체 동작을 위한 가상 환경을 제공한다.

INIT          시작 자세를 AMCL에 한 번 전달하고 정지 상태에서 수렴시킨 뒤(/request_nomotion_update 반복) 명령 대기(chat.py -> /mission/command, 키워드: command.py).
              명령을 받으면 시작 점검(/scan · /odom · /joint_states · 후보 수신, TF, Nav2 · 팔 · inspect 서버),
              실패하면 START_CHECK 오류 후 INIT 에서 다음 명령 대기
(12-09 2차) 두 단계: 1) 탐색 = 종류가 확인된 물체가 --objects(3: can · pet · carton)개가 될 때까지 순찰(+y 먼저, 바퀴가
              끝나도 모자라면 다음 바퀴: 그 회차의 dismissed · 못 간 자리는 다시 봄). 주행 중 새 후보가 CONFIRM_HITS 번 연속 보이면 멈춰서(로봇 · 팔 정지
              SETTLE 뒤) 다시 확인하고, 있으면 GOTO_OBJECT -> INSPECT 로 종류만 기억(found, 집지 않음)한 뒤 같은 순찰 점으로 계속.
              없으면 그 자리를 dismissed 로 두고 계속. 본 물체는 집기 전까지 Nav2 장애물. box(VLM)는 obstacle 로 기억(안 집음).
              --objects 개를 찾는 즉시 -> 2) 수거 = found 를 가까운 것부터 GOTO_OBJECT -> CONFIRM(INSPECT 다시 안 함),
              남은 게 없으면 RETURN_HOME(--objects 개 종류를 다 못 찾았으면 그 전에 SCAN 으로 한 번 둘러봄). CHECK_BINS(태그) 없음: 수거함은 waypoints 고정.
(12-10 --explore unseen, 기본) 탐색 = home 에서 팔로 둘러보기(본 바닥 칠함) + LiDAR 로 지도에 없는 덩어리 -> 미확인 자리 INSPECT ->
              안 본 바닥 ÷ 이동 거리가 가장 큰 자리로(explore.py) 반복. 본 바닥 95 % 또는 --objects 개 종류를 알면 탐색 끝.
              지도가 없거나 --explore waypoints 면 아래 순찰 점 방식.
PATROL(k)     정지 상태에서 팔을 observe 로. 탐색 중: Nav2 로 k 번째 웨이포인트(도착 · 실패 모두 다음 점, SCAN 없음), 후보 감시.
              수거 중: 남은 물체 -> GOTO_OBJECT, 없으면 SCAN(회차에 한 번), 그 뒤 RETURN_HOME
SCAN          수거 중 남은 물체가 없는데 아직 --objects 개 종류를 다 못 찾았을 때 한 번: 바퀴는 멈춘 채 joint1 을 SCAN_J1 각들로 돌려 멈춰 봄(로봇 · 팔이 멈춘 뒤 후보만).
              새 후보 -> GOTO_OBJECT -> INSPECT, 없으면 RETURN_HOME
GOTO_OBJECT   후보 앞 STANDOFF m까지 후보를 향해 Nav2로 이동 -> INSPECT(수거 중 이미 종류를 아는 found 는 CONFIRM).
              이미 STANDOFF + NEAR 안이면 이동 없이 후보 쪽으로만 회전. 실패 -> blacklisted, PATROL
INSPECT       VLM(/perception/inspect): 없음 -> ignored / box -> obstacle(장애물로 남김) / 명령 외 분류 -> skipped /
              확신 부족(< HOLD) -> REINSPECT / 확신 충분 -> 탐색 중이면 found 후 PATROL, 수거 중이면 CONFIRM
REINSPECT     observe 자세로 제자리에서 20° 돌아 재판별(손가락 가림 회피). 위와 같은 결과 처리, 다시 확신 부족이면 UNKNOWN_OBJECT 오류 -> blacklisted, PATROL
CONFIRM       /mission/ask로 "pick up the <category>?" 질문, /mission/answer(chat.py)로 응답 수신.
              yes -> APPROACH / no 또는 "<다른 분류> first"(redirect) -> skipped, PATROL(남은 순서는 그대로).
              --auto-confirm이면 yes로 처리
APPROACH      팔 observe(= x 자세 = PICK 시작 자세, 그리퍼 엶): look 은 base 앞 0.21 m 안쪽 물체를 못 잼(Isaac 12-08).
              Nav2 종료 및 /cmd_vel 무수신 확인 후 FSM 직접 주행. CONFIRM 한 물체를 향해 회전하고 전방 PICK_X까지 저속 접근
              (/perception/recycling_pose 가 그 물체일 때만, 아니면 후보 목록에서 그 물체; target()). 전방 LiDAR 거리가 STOP_RANGE보다 가까우면 정지 -> PICK
PICK          팔 ready(= observe = 팀 시연 시작 자세 x), 그리퍼 열기 -> /manipulation/pick(VLA: 손가락이 물체 양옆에 오는
              잡기 직전 자세까지 접근만, 지시문 "approach the {standing|lying} {can|bottle|carton}". 꼭대기 높이로 vla_node 가 standing/lying 정함)
              -> FSM 이 그리퍼 닫기 -> 잡기 판정(그리퍼 위치 · 전류) -> 들기(carry) 후 다시 판정 -> NAV_TO_BIN.
              실패(접근 · 잡기) 시 그리퍼 열고 팔 observe, APPROACH 재시도, 두 번 실패하면 PICK_FAILED -> blacklisted, PATROL
NAV_TO_BIN    팔을 carry로 옮기고 Nav2로 bin_<category> 이동(준비 위치가 costmap 에서 막혔으면 가까운 빈 자리로 옮김,
              BIN_STAGING_MOVED). BIN_NEAR 안이면 도착(옆으로 어긋나도 됨). 두 번 실패하면 PUT_DOWN(바닥에 놓고 place_failed) -> PATROL
DOCK          수거함 쪽으로 돌고 LiDAR 정면 뒷벽 거리가 DOCK_WALL(0.30 m)이 될 때까지(범퍼 앞이 막히면 거기서) FSM 직진
PLACE         joint1 을 수거함 칸 쪽으로 돌린 carry -> 손가락 DROP_Z(벽 0.16 m 위)에서 칸 안 가장 가까운 점까지 팔 뻗기(IK)
              -> 그리퍼 열어 떨어뜨림 -> carry. 팔이 못 닿으면 PUT_DOWN, 팔이 못 가면(든 채) ARM_FAILED 정지 -> INIT
VERIFY_PLACE  미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 picked로 기록
UNDOCK        오도메트리 기준 UNDOCK_M만큼 직선 후진 -> PATROL, 진행 정체 시 RETURN_HOME
RETURN_HOME   팔을 carry로 옮겨 Nav2로 home 복귀, 팔을 stow로 이동 -> DONE -> INIT(다음 명령 대기)

도중 정지 명령은 없다(Ctrl+C: Nav2 취소, 바퀴 0 후 종료).
워치독: INIT 밖의 모든 상태에서 /scan · /odom (· 팔이 있으면 /joint_states) 수신이 STALE초 끊기면 SENSOR_STALE 오류 후
INIT으로 간다(주행 중이면 즉시, 그 밖의 상태는 그 상태가 끝나는 즉시). 명령을 받을 때마다 새 회차(기억 · 순찰 위치 초기화).
T_PROG초 동안 놓기 성공이 없으면 진행 정체로 판단한다(CONFIRM 대기는 제외).
진행 정체 시 새 후보를 받지 않고 RETURN_HOME으로 간다.
바퀴 제어 주체는 한 번에 하나뿐이다. FSM 직접 주행(APPROACH, DOCK, UNDOCK) 전에 Nav2 목표를 취소하고
종료 후 남는 0 속도 /cmd_vel도 QUIET초 동안 수신되지 않을 때까지 기다린다.
기억: INSPECT한 모든 후보의 분류와 상태(found / obstacle / ignored / blacklisted / skipped / picked / place_failed / unknown)를
저장한다. 디버그(bag): /mission/memory(JSON, 바뀔 때) · /mission/event(판단 한 줄씩) · /mission/objects(RViz 마커).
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
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from command import CATEGORIES, parse, parse_answer
from explore import Explorer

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
OBJECT_R, OBJECT_MERGE, SEEN_HITS = 0.05, 0.10, 3
# 로봇 중심이 물체(원 · 캡슐 중심선)에서 이 안이면 = 이미 겹침(Nav2 lethal 0.17 + OBJECT_R 0.05 = 0.22 안): 그 물체만 장애물 지도에서
# 뺌(Start occupied 로 갇히지 않게). 12-09 bag 1209_10: 0.30 이었을 때 다가가는 중에 캔이 지워져 MPPI 가 캔을 치고 감(11 cm 밀림)
NEAR_ROBOT = 0.20
# 보이는 범위인데 안 보이면 지움(12-09 사용자): 정지 상태에서 팔이 PATROL · observe 자세(joint1 0)이고 기억한 물체가 카메라가
# 확실히 보는 범위(VIEW 의 안쪽) 안인데 후보 메시지 MISS_FORGET 번 연속 안 나오면 기억 · 장애물에서 지움. VIEW 는 URDF FK 로
# 계산한 바닥 사다리꼴(base_footprint, 앞 x 가까운 끝 · 반폭, 먼 끝 · 반폭)
VIEW = {'observe': (0.08, 0.34, 0.67, 0.58), 'ready': (0.08, 0.34, 0.67, 0.58), 'patrol': (0.15, 0.36, 0.94, 0.74)}
VIEW_MARGIN, MISS_FORGET = 0.08, 5
LYING_TOP, LYING_TOL, LYING_LEN = 0.10, 25.0, 0.20  # 꼭대기 이 높이(m) 이하 = 누움(localize STANDING · vla_node --upright-m), 축과 이 각(°) 안이면 정렬됨,
# 누운 물체는 장애물 지도에 긴 축으로 이 길이(m)만큼 그림(병 · 종이팩 20 cm 안팎)
COST_FREE = 90  # 전역 costmap(0-100) 이 값 미만이면 GOTO 자리로 씀: 99 내접(로봇이 닿음) · 100 벽, 그 아래는 inflation 비용
# 탐색 중 후보 확인(12-09 사용자): 주행 중 CONFIRM_HITS 번 연속 본 새 후보에서 멈추고, 정지 SETTLE 뒤 VERIFY_S 동안
# VERIFY_R 안에 다시 보이면 물체. 아니면 그 자리는 dismissed(이번 회차에 다시 안 멈춤)
VERIFY_S, VERIFY_R = 1.0, 0.15
# GOTO_OBJECT 진척 없음(12-09 bag: 벽 근처 물체 앞 자리에서 60 s 시간 초과 두 번): 이 시간 동안 목표까지 거리가 이만큼도 안 줄면 포기
NO_PROGRESS_S, NO_PROGRESS_M = 30.0, 0.05
# Nav2 즉시 실패(12-09 bag 1209_8 · 9: 1 s 안에 실패하면 FSM 이 0.1 s 마다 다음 순찰 점 -> 빈 반복):
INSTANT_S = 1.0        # 이보다 빨리 끝난 실패 = 즉시 실패
STUCK_N = 6            # 연속 즉시 실패 이만큼이면 NAV_STUCK 으로 정지(INIT)
GOAL_SHIFT = 0.30      # 목표가 장애물 위면 이 반경 안 가장 가까운 빈 칸으로 옮김
PATROL_NEAR = 0.20     # 순찰 점은 이만큼 가까우면 도착(12-09 1209_9: 14 cm 앞에서 MPPI 가 36 s 머뭇거림)
# REINSPECT 손가락 피하기(12-09 1209_8 look 자세에서 손가락이 종이팩을 가림): 손목 컬러 640 px 에서 손가락은 x 165~300 px
# (화면 가운데보다 왼쪽, 빈 바닥 프레임에서 잼, 카메라와 같은 link5 라 팔 자세와 무관). 물체(반폭 OBJ_HALF m)가 손가락 오른쪽
# 또는 왼쪽으로 완전히 나오는 회전 중 작은 쪽만 돎(정면 물체면 반시계 5~8°), 이미 안 가리면 안 돎, 최대 MAX_TURN
FINGER_PX, IMG_CX, FOCAL_PX, OBJ_HALF, MAX_TURN = (165, 300), 320, 462.0, 0.05, 0.35
# 수거함 준비 위치가 막혔을 때(12-09 bag: 수거함 앞 장애물 상자) 옮겨 볼 자리: 수거함 정면 선을 따라 뒤로(-x) 당기고 y 를 조금
BIN_PULL = (0.0, 0.05, 0.10, 0.15, 0.20, 0.25)
BIN_SIDE = (0.0, 0.04, -0.04, 0.07, -0.07)  # 수거함 칸 반폭 0.12: DOCK 직진에서 뒷벽이 정면 LiDAR 에 남는 범위
STANDOFF_CLEAR = 0.25  # GOTO 자리와 다른 물체 사이 최소(m): Nav2 전역 robot_radius 0.17 + OBJECT_R 0.05 + 여유
# 지금 다루는 물체를 장애물 지도에서 빼는 상태: 다가가 집을 때만(12-09 bag: GOTO 중 뺐더니 누운 PET 를 가로질러 밀고 감)
TARGET_STATES = ('APPROACH', 'PICK')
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
LYING_STANDOFF = (0.30, 0.25, 0.35, 0.40, 0.45)  # m: 누운 물체 축 방향 자리를 찾을 거리(가까운 것부터, 0.30 = STANDOFF)
HOLD = 0.7             # INSPECT에서 판단을 보류하는 VLM 확률 임계값(SESSION_HANDOFF 3.4)
PICK_X = 0.18          # APPROACH 종료 시 물체의 base_footprint 전방 거리(m): 실물 시연 끝 자세 FK 중앙값(12-08, 0.10~0.26)
STOP_RANGE = 0.12      # 단위 m: LiDAR가 전방에서 이보다 가까운 물체를 보면 APPROACH 정지
UNDOCK_M = 0.30
# 수거함에 넣기(12-10 사용자): 수거함 칸은 앞 · 위가 열리고 옆 · 뒤 벽이 바닥에서 0.16 m. 준비 위치에 정확히 서는 대신(12-10 bag
# 1210_2: 준비 위치 15~24 cm 옆에서 칸막이 끝 때문에 못 돌아 2 분 움찔) 칸 앞까지 직진해 팔을 뻗어 벽 위에서 떨어뜨림.
# 로봇 x DROP_X 면 칸 가운데에서 옆으로 ±0.2~0.25 m 어긋나도 닿음(URDF FK + map_6, 손가락 0.31 m · 닿는 거리 0.31 m)
BIN_NEAR = 0.20        # m: 수거함 준비 위치까지 이만큼이면 도착(DOCK 이 직진만 하므로 옆 오차는 팔이 메움)
# DOCK 끝(12-10 사용자 실측): 수거함 바닥이 뒷벽에서 0.195 m, 앞 범퍼가 LiDAR 앞 0.07 m -> LiDAR 정면 뒷벽 거리
# 0.07 + 0.195 + 여유 0.035 = 0.30 m 에서 멈춤(범퍼와 수거함 앞 끝 3.5 cm). 1210_3 은 map x 1.83 + 앞 4 cm 로 x 1.82 에서 '애매하게' 섬
DOCK_WALL = 0.30
BUMPER = 0.07 - 0.021  # m: base_footprint 에서 앞 범퍼(LiDAR 가 base_footprint 뒤 2.1 cm, 범퍼는 LiDAR 앞 7 cm)
DROP_X = 2.23 - DOCK_WALL + 0.021  # m: 그때 로봇 map x(뒷벽 x 2.23) = 1.95, DOCK 이 돌 방향을 정할 때만 씀
FRONT_GAP = 0.015      # m: 직진 중 로봇 폭(±0.17) 안 LiDAR 점이 범퍼에서 이만큼이면 멈춤(옆으로 어긋나 칸막이 끝을 마주볼 때)
DOCK_AIM_Y = 0.08      # m: DOCK 은 (DROP_X, 준비 위치 y ± 이만큼 안의 로봇 y) 를 향해 돌고 직진(1210_3: 캔 준비 위치 0.18 m 옆에서
                       # 도착 처리 -> 정면 직진이 PET 칸 앞에 서서 캔 칸까지 0.39 m, 못 닿음)
BIN_INSIDE = {'can': (0.38, 0.62), 'pet': (0.84, 1.08), 'carton': (1.30, 1.54)}  # 칸 안쪽 y(waypoints.yaml, map_6 실측)
BIN_X_IN = (2.03, 2.16)  # m: 떨어뜨릴 x(칸 안 1.97~2.23 에서 물체 반폭 + 여유 6 cm 씩). 닿으면 가운데(BIN_X_MID)에 가깝게
BIN_X_MID = 2.10
BIN_MARGIN = 0.06      # m: 떨어뜨릴 점의 옆벽까지 거리(물체 반폭 3.5 cm + 여유)
DROP_Z = 0.31          # m: 손가락 높이 = 벽 0.16 + 물체 바닥이 손가락 아래 0.13(실물 carton 잡은 높이) + 여유 0.02
DROP_REACH = 0.31      # m: 팔 축에서 손가락까지 최대(이론 0.33: 다 펴면 들고 버티기 힘듦)
PLACE_LOWER = 0.10     # m: DROP_Z 에서 이만큼 내려 엶(develop place_can_low 와 같게: 물체 바닥이 벽 위 -> 칸 안)
# SCAN(12-09 사용자): 바퀴로 제자리 회전 대신 observe 자세에서 joint1 만 돌려 이 각들에 멈춰 봄(D435 가로 시야 69°, joint1
# 한계 ±162° -> 바로 뒤 약 36° 는 안 봄, 다른 순찰 점이 메움). 바퀴 회전 중 후보는 영상 · TF 시각이 어긋나 가짜가 많았음(12-09 bag)
SCAN_J1 = [math.radians(a) for a in (-150, -100, -50, 0, 50, 100, 150)]
# 탐색(12-10, --explore unseen, 기본): home 에서 팔로 둘러보기 + LiDAR 로 지도에 없는 것 -> 그다음 '안 본 바닥 ÷ 이동 거리'가 가장 큰
# 자리로(explore.py). 본 바닥 SEEN_DONE 이상이거나 --objects 개 종류를 다 알면 탐색 끝. 지도가 없으면(가짜 환경) 순찰 점 방식
SEEN_DONE = 0.95
VIEW_NEAR = 0.15       # m: 탐색 자리는 이만큼 가까우면 도착(시야만 맞으면 됨)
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
                 arm_poses=None, nav_timeout=60.0, approach_timeout=20.0, stop_before=None, explore='unseen'):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.n_objects, self.laps, self.scan_time, self.auto_confirm = objects, laps, scan_time, auto_confirm
        self.arm_poses = arm_poses or {}  # 이름 -> {관절: rad}; 비어 있으면 팔을 제어하지 않음(테스트용)
        self.nav_timeout, self.approach_timeout = nav_timeout, approach_timeout
        self.stop_before = stop_before  # 시험용: 이 상태로 넘어가기 직전에 멈추고 INIT(다음 명령 대기)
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
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.explore, self.explorer = explore, None  # unseen: 안 본 바닥 탐색(지도 받으면 Explorer), waypoints: 순찰 점
        self.explore_legs = 0  # 지금까지 간 탐색 자리 수(누적, 시험용)
        self.lidar = None  # /perception/lidar_candidates(지도에 없는 LiDAR 덩어리)
        self.create_subscription(PoseArray, '/perception/lidar_candidates', lambda m: setattr(self, 'lidar', m), LATEST)
        self.seen_pub = self.create_publisher(OccupancyGrid, '/mission/seen_floor', LATCHED)  # RViz: 본 바닥 0, 안 본 50
        self.objects_pub = self.create_publisher(OccupancyGrid, '/mission/object_map', LATCHED)
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/objects', LATCHED)  # RViz: 기억한 물체 · 상태
        self.marker_key = None
        self.memory_pub = self.create_publisher(String, '/mission/memory', LATCHED)  # 디버그: 기억 전체(JSON)
        self.event_pub = self.create_publisher(String, '/mission/event', FAULTS)  # 디버그: 판단 한 줄씩(bag 분석용)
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
        self.laser, self.odom_xy, self.odom_yaw = None, None, 0.0
        self.nav_error, self.instant_fails = '', 0
        self.nav_goal = self.nav_result = None
        self.goal_xy, self.distance = (0.0, 0.0), math.inf
        self.history = []
        self.stale_seen = False  # 워치독이 이번 상태 중에 센서 끊김을 봤음
        self.create_timer(0.1, self.watchdog, callback_group=g)
        self.new_episode()
        self.create_timer(1.0, self.publish_objects, callback_group=g)
        self.create_timer(0.2, self.mark_seen, callback_group=g)
        self.create_timer(1.0, self.update_occluders, callback_group=g)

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
        self.dismissed = []  # 탐색 중 멈춰 봤는데 없던 자리(이번 회차에 다시 안 멈춤)
        self.scanned = False  # 수거 끝 SCAN 은 회차에 한 번
        self.home_scanned = False  # 탐색 처음: home 에서 팔로 둘러보기 + LiDAR 후보
        if self.explorer is not None:
            self.explorer.reset()
        self.question, self.answer = None, None
        self.arm_at, self.last_place, self.confirm_wait = None, self.t(), 0.0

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

    def t(self):
        """FSM 시계(s): ROS 시계 = 실물은 시스템 시각, use_sim_time 이면 /clock(시뮬 시간). 시간 제한 · 신선도는 모두 이 시계로
        (12-09 Isaac: RTF 0.2 에서 벽시계 13 s 제한이 시뮬 2.6 s 라 팔 이동 3 s 가 ARM_FAILED). /clock 을 받기 전(0)이면 벽시계."""
        ns = self.get_clock().now().nanoseconds
        return ns * 1e-9 if ns else time.monotonic()

    def wait(self, future, timeout):
        """future 결과(시간 제한 timeout s, FSM 시계). 시뮬 시계가 멈춰도 벽시계 10 배에서 포기."""
        end, wall = self.t() + timeout, time.monotonic() + 10 * timeout
        while not future.done():
            if self.t() > end or time.monotonic() > wall or not rclpy.ok():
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

    def event(self, text):
        """판단 기록: 로그 + /mission/event(bag 에서 시간순으로 다시 보기)."""
        if rclpy.ok():
            self.event_pub.publish(String(data=f'{self.history[-1] if self.history else "-"}: {text}'))
        self.get_logger().info(text)

    def on_joints(self, msg):
        self.joints_t = self.t()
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
        self.candidates, self.candidates_t = msg, self.t()
        if msg.header.frame_id != self.frame or not self.still():  # 움직이는 중 후보는 위치가 틀어져 가짜가 많음
            return
        matched = set()
        with self.obj_lock:
            for p in msg.poses:
                x, y = p.position.x, p.position.y
                o = next((o for o in self.seen_objects if math.hypot(o['x'] - x, o['y'] - y) < OBJECT_MERGE), None)
                q = p.orientation  # localizer: z = 바닥 위 최고 높이, yaw = 긴 축(PCA, map)
                top, axis = p.position.z, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
                if o:  # 밀려 움직였으면 새 자리로. top_max: 지금까지 잰 가장 높은 꼭대기(화면 끝에 잘리면 낮게 잼)
                    o.update(x=x, y=y, top=top, axis=axis, hits=o['hits'] + 1, miss=0, top_max=max(o.get('top_max', 0.0), top))
                else:
                    o = dict(x=x, y=y, top=top, axis=axis, hits=1, miss=0, top_max=top)
                    self.seen_objects.append(o)
                matched.add(id(o))
            gone = self.count_misses(matched)
        for o in gone:
            self.lost(o)

    def in_view(self, x, y):
        """map (x, y) 가 지금 카메라가 확실히 보는 바닥(VIEW 안쪽 VIEW_MARGIN)인지. 팔이 patrol · observe 자세가 아니면 False."""
        view, r = VIEW.get(self.arm_at), self.robot()
        if view is None or r is None or abs(self.arm_q.get('joint1', 0.0)) > 0.05:
            return False
        c, s = math.cos(r[2]), math.sin(r[2])
        bx, by = c * (x - r[0]) + s * (y - r[1]), -s * (x - r[0]) + c * (y - r[1])
        x0, w0, x1, w1 = view
        if not x0 + VIEW_MARGIN < bx < x1 - VIEW_MARGIN:
            return False
        return abs(by) < w0 + (w1 - w0) * (bx - x0) / (x1 - x0) - VIEW_MARGIN

    def count_misses(self, matched):
        """obj_lock 안: 이번 후보 메시지에 없는데 확실히 보이는 자리여야 하는 기억의 miss 를 셈. MISS_FORGET 번이면 지우고 반환.
        지금 다가가는 물체(APPROACH · PICK)는 빼고(손가락 · 범퍼 앞)."""
        if self.history and self.history[-1] in TARGET_STATES:
            return []
        gone = []
        for o in self.seen_objects:
            if id(o) in matched or not self.in_view(o['x'], o['y']):
                continue
            o['miss'] = o.get('miss', 0) + 1
            if o['miss'] >= MISS_FORGET:
                gone.append(o)
        self.seen_objects = [o for o in self.seen_objects if o not in gone]
        return gone

    def lost(self, o):
        """보여야 하는 자리에서 MISS_FORGET 번 안 보인 기억: 장애물에서 지웠고, 종류를 알던 물체면 lost(수거 대상에서 뺌)."""
        m = self.known(o['x'], o['y'])
        self.event(f"object ({o['x']:.2f}, {o['y']:.2f}) {m['category'] if m else '?'} not seen {MISS_FORGET} times "
                   f"in plain view: forgotten")
        if m and m['status'] in ('found', 'unknown', 'skipped'):
            # 기억에서 아예 뺌: lost 로 남기면 그 자리 SAME 안의 새 후보를 known 으로 막아, 밀려난 물체를 다시 못 찾음(12-09 Isaac)
            self.memory = [x for x in self.memory if x is not m]
            self.event(f"object ({m['x']:.2f}, {m['y']:.2f}) {m['category']}: lost (will be found again if it is seen)")
            self.publish_memory()

    def forget_object(self, x, y):
        with self.obj_lock:
            self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - x, o['y'] - y) >= SAME]

    def publish_objects(self):
        """본 물체 자리를 /map 과 같은 격자의 장애물 지도로(바뀔 때만). 지금 다루는 물체와 로봇 바로 앞은 뺌."""
        with self.obj_lock:
            seen = [o for o in self.seen_objects if o['hits'] >= SEEN_HITS]
        objects = [(o['x'], o['y']) for o in seen]
        self.publish_markers(objects)  # 지도 없이도(가짜 환경)
        info = self.map_info
        if info is None:
            return
        state = self.history[-1] if self.history else 'INIT'
        target = self.goal if state in TARGET_STATES else None
        r, res, n = self.robot(), info.resolution, int(math.ceil(OBJECT_R / info.resolution))
        ox, oy = info.origin.position.x, info.origin.position.y
        cells = set()
        for o in seen:
            x, y = o['x'], o['y']
            if target and math.hypot(x - target[0], y - target[1]) < SAME:
                continue
            # 누운 물체: 긴 축으로 LYING_LEN 선분 둘레 OBJECT_R(캡슐), 서 있으면 원(12-09 bag: 20 cm PET 양 끝이 빠졌음)
            half = LYING_LEN / 2 if 0.0 < o.get('top', 0.0) <= LYING_TOP else 0.0
            ax, ay = math.cos(o.get('axis', 0.0)), math.sin(o.get('axis', 0.0))
            if r:  # 로봇에서 캡슐 선분까지 거리 < NEAR_ROBOT: 막 내려놓은 물체 · 범퍼 앞, 로봇이 장애물 안에 갇히지 않게
                along = max(-half, min(half, (r[0] - x) * ax + (r[1] - y) * ay))
                if math.hypot(r[0] - x - along * ax, r[1] - y - along * ay) < NEAR_ROBOT:
                    continue
            m = n + int(math.ceil(half / res))
            i0, j0 = int((x - ox) / res), int((y - oy) / res)
            for i in range(i0 - m, i0 + m + 1):
                for j in range(j0 - m, j0 + m + 1):
                    dx, dy = (i - i0) * res, (j - j0) * res
                    along = max(-half, min(half, dx * ax + dy * ay))
                    if 0 <= i < info.width and 0 <= j < info.height and math.hypot(dx - along * ax, dy - along * ay) <= OBJECT_R:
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
        for o in self.memory:  # 장애물 지도에 아직 안 든(3 번 미만) 기억도 보이게: box · found 가 한 번만 보였을 수 있음
            if not any(math.hypot(o['x'] - x, o['y'] - y) < SAME for x, y, *_ in rows):
                rows.append((round(o['x'], 2), round(o['y'], 2), o['category'] or '?', o['status']))
        if rows == self.marker_key:
            return
        self.marker_key = rows
        # 흰색 = 봤지만 아직 INSPECT 전, 노랑 = 종류 앎(found · 확인 중), 초록 = 집음, 갈색 = box(장애물), 회색 = 건너뜀,
        # 빨강 = 실패해서 제외(blacklisted · place_failed · ignored)
        color = {'seen': (0.95, 0.95, 0.95), 'found': (1.0, 0.85, 0.1), 'unknown': (1.0, 0.6, 0.0), 'picked': (0.2, 0.9, 0.2),
                 'obstacle': (0.55, 0.35, 0.15), 'skipped': (0.6, 0.6, 0.6), 'lost': (0.4, 0.4, 0.9)}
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
        self.object, self.object_t = msg, self.t()

    def on_cmd_vel(self, _):
        self.last_cmd_vel = self.t()

    def on_scan(self, msg):
        self.laser, self.scan_t = msg, self.t()

    def on_amcl(self, msg):
        c = msg.pose.covariance
        # max(0, ...): AMCL 이 분산을 -1e-? 같은 작은 음수로 낼 때가 있음(Isaac 12-07: sqrt 예외가 수신 스레드를 죽여 명령을 못 받음)
        self.amcl_std = (math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))

    def localize(self, timeout=15.0):
        """정지한 채 AMCL 을 수렴시킴: 움직이지 않으면 AMCL 이 스캔으로 갱신하지 않으므로(update_min_d 5 cm)
        /request_nomotion_update 를 반복 호출. 수렴(LOC_XY, LOC_YAW 이내)하면 True. AMCL 이 없으면(가짜) True."""
        if not self.nomotion.wait_for_service(timeout_sec=2.0):
            return self.amcl_std is None
        end = self.t() + timeout
        while rclpy.ok() and self.t() < end:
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
        self.odom_xy, self.odom_t = (p.x, p.y), self.t()
        self.odom_yaw = yaw_of(msg.pose.pose.orientation)
        if abs(t.linear.x) > MOVING_V or abs(t.angular.z) > MOVING_W:
            self.moved_t = self.odom_t

    def still(self):
        """로봇(바퀴)과 팔이 SETTLE 초 넘게 멈춰 있음: 이때의 후보만 물체로 셈."""
        return self.t() - self.moved_t > SETTLE

    def stale(self):
        now = self.t()
        return (now - self.scan_t > STALE) or (now - self.odom_t > STALE)

    def watchdog(self):
        """10 Hz, INIT 밖의 모든 상태: 센서 끊김을 기억해 두면 run() 이 그 상태가 끝나는 즉시 INIT 으로 보냄.
        ponytail: 카메라는 안 봄(FSM 이 구독하지 않음, /perception/recycling_candidates 주기가 실물에서 일정한지 미확인)."""
        if self.waiting or not self.history or self.history[-1] in ('INIT', 'DONE'):
            return
        if self.stale() or (self.arm_poses and self.t() - self.joints_t > STALE):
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
        self.event(f'object ({x:.2f}, {y:.2f}) {category or "?"}: {status}')
        self.publish_memory()

    def publish_memory(self):
        import json
        if rclpy.ok():
            self.memory_pub.publish(String(data=json.dumps(
                [dict(o, x=round(o['x'], 3), y=round(o['y'], 3)) for o in self.memory])))

    def handled(self):
        """--objects 개수에 포함되는 상태(플로우차트 "3개 다 확인?"): picked, skipped."""
        return sum(o['status'] in ('picked', 'skipped') for o in self.memory)

    def stalled(self):
        if self.surveying:  # 탐색 바퀴는 진척 없음으로 치지 않음
            return False
        return self.t() - self.last_place - self.confirm_wait > T_PROG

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

    def drive(self, goal, watch=False, progress=False, near=0.0):
        """Nav2 주행. 목표가 장애물 위면 GOAL_SHIFT 안 빈 칸으로 옮기고(GOAL_MOVED), 1 s 안에 끝난 실패는 원인별로 처리
        (instant_failure). near > 0 이면 그만큼 가까우면 도착(SUCCEEDED)."""
        gx, gy = goal.pose.position.x, goal.pose.position.y
        if not self.free(gx, gy):
            moved = self.free_near(gx, gy)
            if moved:
                self.fault('GOAL_MOVED', f'({gx:.2f}, {gy:.2f}) in an obstacle -> ({moved[0]:.2f}, {moved[1]:.2f})')
                goal.pose.position.x, goal.pose.position.y = moved
        for attempt in range(2):  # Start occupied 면 뒤로 빠진 뒤 한 번 더(물체를 바로 blacklisted 로 버리지 않게)
            start = self.t()
            result = self.drive_once(goal, watch, progress, near)
            if result in ('SUCCEEDED', 'CANDIDATE', 'STALE', 'SHUTDOWN') or self.t() - start > INSTANT_S:
                self.instant_fails = 0
                return result
            result = self.instant_failure(result)
            if result == 'STUCK' or 'Start occupied' not in self.nav_error:
                return result
        return result

    def instant_failure(self, result):
        """Nav2 가 1 s 안에 실패(12-09 bag 1209_8 · 9 빈 반복): 원인별로 한 번 손쓰고, STUCK_N 번 연속이면 NAV_STUCK.
        Start occupied = 로봇이 장애물 칸 안(물체 기억 · 수거함 벽): 뒤로 0.10 m 빠짐. 위치 없음(TF) · 거부 = Nav2 가 아직 준비
        안 됨: 2 s 기다림. 그 밖 = 1 s 기다림(바로 다음 목표를 보내 빈 반복이 되지 않게)."""
        self.instant_fails += 1
        why = self.nav_error or result
        self.fault('NAV_INSTANT', f'{result} in < {INSTANT_S:.0f} s ({why}), {self.instant_fails} in a row')
        if self.instant_fails >= STUCK_N:
            self.instant_fails = 0
            return 'STUCK'
        if 'Start occupied' in why:
            self.back_off(0.10)
        else:
            time.sleep(2.0 if result == 'REJECTED' or 'pose' in why else 1.0)
        return result

    def back_off(self, dist):
        """FSM 직접 후진 dist m(뒤 LiDAR 0.20 m 안에 뭐가 있으면 안 함)."""
        if self.rear_range() < 0.20 or not self.take_wheels():
            return
        start, end = self.odom_xy, self.t() + 5.0
        try:
            while rclpy.ok() and start and self.t() < end and not self.stale():
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= dist:
                    break
                self.drive_twist(-0.05, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)

    def rear_range(self):
        s = self.laser
        if s is None:
            return math.inf
        best = math.inf
        for i, r in enumerate(s.ranges):  # 뒤 ±30°, 몸체 안(팔 받침 0.05 m 등)은 빼고
            a = math.remainder(s.angle_min + i * s.angle_increment - math.pi, 2 * math.pi)
            if abs(a) <= 0.52 and 0.15 < r < s.range_max:
                best = min(best, r)
        return best

    def free_near(self, x, y):
        """(x, y) 에서 GOAL_SHIFT 안 가장 가까운 갈 수 있는 칸(2.5 cm 간격, 가까운 링부터). 없으면 None."""
        step = 0.025
        for k in range(1, int(GOAL_SHIFT / step) + 1):
            ring = [(x + k * step * math.cos(a), y + k * step * math.sin(a)) for a in
                    [i * 2 * math.pi / max(8, 8 * k) for i in range(max(8, 8 * k))]]
            ok = [p for p in ring if self.free(*p)]
            if ok:
                return ok[0]
        return None

    def drive_once(self, goal, watch=False, progress=False, near=0.0):
        """SUCCEEDED, CANDIDATE(감시 중 새 후보가 확인되어 목표 취소), STALE, TIMEOUT, NO_PROGRESS(progress=True 이고
        NO_PROGRESS_S 동안 목표까지 거리가 NO_PROGRESS_M 도 안 줆) 또는 Nav2의 결과를 반환."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = self.t() + self.nav_timeout
        self.track, self.hits = None, 0
        best, best_t = math.inf, self.t()
        self.nav_error = ''
        while not self.nav_result.done():
            if near and self.distance < near:
                self.stop_nav()
                return 'SUCCEEDED'
            if progress and math.isfinite(self.distance):
                if self.distance < best - NO_PROGRESS_M:
                    best, best_t = self.distance, self.t()
                elif self.t() - best_t > NO_PROGRESS_S:
                    self.stop_nav()
                    return 'NO_PROGRESS'
            if not rclpy.ok():
                return 'SHUTDOWN'
            if self.stale():
                self.stop_nav()
                return 'STALE'
            if watch and not self.stalled() and self.watch_candidates():
                return 'CANDIDATE' if self.stop_nav() else 'CANCEL_FAILED'
            if self.t() > end:
                self.stop_nav()
                return 'TIMEOUT'
            time.sleep(0.05)
        self.nav_goal = None
        res = self.nav_result.result()
        self.nav_error = getattr(res.result, 'error_msg', '') or ''
        return RESULT.get(res.status, f'STATUS_{res.status}')

    def watch_candidates(self):
        """같은 새 후보가 CONFIRM_HITS번 연속 관측되면 True를 반환하고 self.goal을 설정."""
        c = self.candidates
        if c is None or c is self._seen:
            return False
        self._seen = c
        new = [p for p in self.new_candidates()
               if all(math.hypot(p[0] - x, p[1] - y) >= VERIFY_R for x, y in self.dismissed)]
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
            self.event(f'candidate ({x:.2f}, {y:.2f}) seen {self.hits} times while driving: stop and check')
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
        start = self.t()
        while self.t() - max(self.last_cmd_vel, start) < QUIET:
            if self.t() > start + timeout or not rclpy.ok():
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
        self.arm_at = None  # 가는 동안은 시야 모름: in_view False -> miss 안 셈(12-10 bag: patrol->observe 중 carton 을 lost 로 지움)
        if not self.trajectory(self.arm, goal):
            self.fault('ARM_FAILED', f'{name} not reached')
            return False
        self.arm_at = name
        return self.open_gripper() if name == 'look' else True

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

    def trajectory(self, client, goal, seconds=ARM_TIME):
        handle = self.wait(client.send_goal_async(goal), 5.0)
        result = self.wait(handle.get_result_async(), seconds + 10.0) if handle and handle.accepted else None
        return bool(result) and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    # --- 상태별 처리: 각 함수는 다음 상태를 반환 ------------------------------------------------------------------
    def init(self):
        if self.initial_pose and not self.initial_sent:  # 최초 한 번만 설정: 정지 후 재시작할 때 로봇은 시작 위치에 있지 않음
            end = self.t() + 10.0
            while self.initial_pub.get_subscription_count() == 0 and self.t() < end and rclpy.ok():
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
        self.last_place, self.confirm_wait = self.t(), 0.0
        return 'PATROL'

    def start_check(self):
        """플로우차트 INIT 시작 점검: AMCL 수렴, 센서 수신, 위치(TF), 컨트롤러 · Nav2 · 인지 서버. 문제 목록(통과면 빈 목록).
        ponytail: 배터리 생략. 펌웨어는 전압을 재지만(제어 테이블 42) opencr_system 이 내보내지 않음, 내보내면 추가."""
        if not self.localize():  # 명령 직전에도 다시 수렴 확인(로봇을 옮겼을 수 있음)
            self.get_logger().warning('AMCL did not converge: check the robot sits on the start mark (or rviz 2D Pose '
                                      'Estimate), then order again')
        end = self.t() + 5.0  # 명령 직후라 아직 첫 메시지를 못 받았을 수 있음
        while True:
            out = self.start_problems()
            if not out or self.t() > end or not rclpy.ok():
                return out
            time.sleep(0.2)

    def start_problems(self):
        now, out = self.t(), []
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

    def on_map(self, msg):
        self.map_info = msg.info
        if self.explore != 'unseen' or self.explorer is not None:
            return
        import numpy as np
        cells = np.asarray(msg.data, np.int16).reshape(msg.info.height, msg.info.width)
        o = msg.info.origin.position
        self.explorer = Explorer(cells >= 65, (cells >= 0) & (cells < 25), msg.info.resolution, (o.x, o.y), VIEW['patrol'])
        self.get_logger().info(f'explore: {len(self.explorer.views)} candidate views, floor {int(self.explorer.floor.sum())} cells')

    def mark_seen(self):
        """5 Hz: 탐색 중 팔이 patrol · observe 자세(joint1 0)면 지금 시야의 바닥을 본 것으로(움직이는 중도)."""
        e, r = self.explorer, None
        if e is None or not self.surveying or self.arm_at not in VIEW or abs(self.arm_q.get('joint1', 0.0)) > 0.05:
            return
        r = self.robot()
        if r is not None:
            e.mark(r[0], r[1], r[2], 0.0, VIEW[self.arm_at])

    def update_occluders(self):
        """1 Hz, 탐색 중: Nav2 전역 costmap 의 장애물 칸(100 = LiDAR · 지도 벽 · 물체 기억)에서 물체 기억 자리(낮은 물체, 카메라가
        넘어 봄)를 뺀 것을 가림막으로(예: 장애물 상자). 상자 뒤 바닥은 '안 봄'으로 남아 다른 자리에서 다시 봄."""
        e, c = self.explorer, self.costmap
        if e is None or c is None or not self.surveying:
            return
        import numpy as np
        data = np.asarray(c.data, np.int16).reshape(c.info.height, c.info.width)
        jj, ii = np.nonzero(data >= 100)
        x = c.info.origin.position.x + (ii + 0.5) * c.info.resolution
        y = c.info.origin.position.y + (jj + 0.5) * c.info.resolution
        with self.obj_lock:
            objs = [(o['x'], o['y']) for o in self.seen_objects]
        keep = np.ones(len(x), bool)
        for ox, oy in objs:
            keep &= np.hypot(x - ox, y - oy) > LYING_LEN / 2 + OBJECT_R + 0.03
        cells = np.zeros_like(e.occ)
        rj = ((y[keep] - e.oy) / e.res).astype(int)
        ri = ((x[keep] - e.ox) / e.res).astype(int)
        ok = (rj >= 0) & (rj < cells.shape[0]) & (ri >= 0) & (ri < cells.shape[1])
        cells[rj[ok], ri[ok]] = True
        e.set_dynamic(cells)

    def ask_partial(self):
        """탐색이 끝났는데 --objects 개 종류를 다 못 찾음: 찾은 것만 집을지 채팅으로 물음. True = 수거, False = 집으로."""
        found = [o['category'] for o in self.memory if o['status'] == 'found']
        if not found:
            self.event('explore done with nothing to collect: going home')
            return False
        if self.auto_confirm:
            return True
        start = self.t()
        self.question, self.answer = 'partial', None
        self.ask_pub.publish(String(data=f'explored {self.explorer.ratio() * 100:.0f} % of the floor and found only '
                                         f'{", ".join(found)} ({len(found)} of {self.n_objects}): collect these? (yes / no)'))
        try:
            while rclpy.ok() and self.answer is None:
                time.sleep(0.05)
        finally:
            self.question = None
            self.ask_pub.publish(String(data=''))
            self.confirm_wait += self.t() - start
        return bool(self.answer) and self.answer[0] == 'yes'

    def publish_seen(self):
        e, info = self.explorer, self.map_info
        if e is None or info is None or not rclpy.ok():
            return
        m = OccupancyGrid(info=info)
        m.header.frame_id, m.header.stamp = self.frame, self.get_clock().now().to_msg()
        m.data = e.seen_grid()
        self.seen_pub.publish(m)

    def home_scan(self):
        """탐색 처음 한 번: 제자리에서 joint1 을 SCAN_J1 각들로 돌려 멈춰 보며(본 바닥 칠함) 후보를 모으고, LiDAR 로 지도에 없는
        덩어리도 후보로(서 있는 PET · 장애물 상자). 후보는 정지 상태 3 번으로 기억 -> next_unseen 이 하나씩 INSPECT."""
        self.home_scanned = True
        pose = self.arm_poses.get('patrol') or self.arm_poses.get('observe')
        r = self.robot()
        for a in SCAN_J1 if pose and 'joint1' in pose else []:
            if not self.turn_wrist(pose, a):
                return False
            end = self.t() + SETTLE + LOOK
            while rclpy.ok() and self.t() < end:
                time.sleep(0.05)
            if r is not None and self.explorer is not None:
                self.explorer.mark(r[0], r[1], r[2], a, VIEW['patrol'])
        lidar = self.lidar
        added = []
        if lidar is not None and lidar.header.frame_id == self.frame:
            with self.obj_lock:
                for p in lidar.poses:
                    x, y = p.position.x, p.position.y
                    if not any(math.hypot(o['x'] - x, o['y'] - y) < SAME for o in self.seen_objects):
                        self.seen_objects.append(dict(x=x, y=y, top=0.0, axis=0.0, hits=SEEN_HITS, miss=0, top_max=0.0))
                        added.append((round(x, 2), round(y, 2)))
        self.publish_seen()
        self.event(f'home scan: seen {self.explorer.ratio() * 100 if self.explorer else 0:.0f} % of the floor, '
                   f'LiDAR off-map candidates {added}')
        return self.move_arm('patrol' if 'patrol' in self.arm_poses else 'observe')

    def explore_leg(self):
        """탐색 한 걸음: 안 본 바닥이 가장 많이 보이는 자리로. 본 바닥 SEEN_DONE 이상이거나 갈 자리가 없으면 탐색 끝."""
        e, r = self.explorer, self.robot()
        seen = e.ratio()
        view = e.next_view(r[0], r[1]) if r is not None and seen < SEEN_DONE else None
        if view is None:
            self.event(f'explore done: {seen * 100:.1f} % of the floor seen, found {self.found_kinds()} '
                       f'({len(self.found_kinds())} of {self.n_objects})')
            collect = len(self.found_kinds()) >= self.n_objects or self.ask_partial()
            self.end_survey()
            if not collect:
                self.event('collect only what was found: no -> going home')
                return 'RETURN_HOME'
            return 'PATROL'
        x, y, yaw, gain, k = view
        e.visit(k)
        self.explore_legs += 1
        self.event(f'explore: seen {seen * 100:.1f} %, next view ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg) '
                   f'for {gain} unseen cells')
        start = self.t()
        result = self.drive(self.pose(x, y, yaw), watch=True, near=VIEW_NEAR)
        self.get_logger().info(f'explore leg ({x:.2f}, {y:.2f}): {result} in {self.t() - start:.1f} s'
                               + (f' ({self.nav_error})' if self.nav_error else ''))
        self.publish_seen()
        if result == 'CANDIDATE':
            return self.verify_candidate()
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        if result != 'SUCCEEDED':  # 못 간 자리: visit 로 다시 고르지 않음(못 본 바닥은 안 본 채로 둠: 다른 자리에서 봄)
            self.fault('NAV_FAILED', f'explore view ({x:.2f}, {y:.2f}) {result}: giving it up')
        else:
            e.mark(x, y, yaw)  # 도착: 서서 본 시야(이동 중 칠한 것에 더해, 상자 등 가림 반영)
        return 'PATROL'

    def patrol(self):
        if self.stalled():
            return 'RETURN_HOME'
        if not self.move_arm('patrol' if 'patrol' in self.arm_poses else 'observe'):
            return 'INIT'
        if self.survey_complete():
            self.end_survey()
        if not self.surveying:  # 2 단계 수거: 기억한 물체부터(순찰 점으로 가지 않음), 다 했으면 한 번 둘러보고 집으로
            if self.next_target():
                return 'GOTO_OBJECT'
            # 12-09 사용자: --objects 개(can · pet · carton)의 종류를 다 알면 더 찾을 게 없음 -> 바로 집으로(SCAN 약 19 s 아낌)
            kinds = {o['category'] for o in self.memory if o['category'] in CATEGORIES}
            return 'RETURN_HOME' if self.scanned or len(kinds) >= self.n_objects else 'SCAN'
        if self.explorer is not None and not self.home_scanned:
            if not self.home_scan():
                return 'INIT'
            return 'PATROL'
        if self.next_unseen():  # 정지 상태에서 3 번 넘게 본 미확인 자리부터 확인(12-09 1209_9: 종이팩이 흰색 seen 으로 끝까지 남음)
            return 'GOTO_OBJECT'
        if self.explorer is not None:
            return self.explore_leg()
        k = self.leg % len(self.patrol_points)
        x, y, yaw = self.patrol_points[k]
        start = self.t()
        result = self.drive(self.pose(x, y, yaw), watch=True, near=PATROL_NEAR)
        self.get_logger().info(f'patrol leg {k + 1}/{len(self.patrol_points)} ({x:.2f}, {y:.2f}): {result} '
                               f'in {self.t() - start:.1f} s' + (f' ({self.nav_error})' if self.nav_error else ''))
        if result == 'CANDIDATE':
            return self.verify_candidate()
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        if result != 'SUCCEEDED':  # 플로우차트: FAULT -> 다음 웨이포인트
            self.fault('NAV_FAILED', f'patrol leg {k + 1} {result}: skipping it')
        return self.next_leg()

    def next_unseen(self):
        """탐색 중: INSPECT 안 한 자리(unhandled) 중 가장 가까운 것을 goal 로."""
        left = self.unhandled()
        if not left:
            return False
        r = self.robot() or (0.0, 0.0, 0.0)
        self.goal = min(left, key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
        self.event(f'not inspected yet: ({self.goal[0]:.2f}, {self.goal[1]:.2f}) -> go and look')
        return True

    def verify_candidate(self):
        """주행 중 본 후보(self.goal)에서 멈춘 뒤: 로봇 · 팔이 SETTLE 넘게 멈춘 상태에서 VERIFY_S 동안 VERIFY_R 안에 다시 보이면
        GOTO_OBJECT(INSPECT), 아니면 dismissed 로 두고 같은 순찰 점으로 계속(12-09 bag: 주행 중 후보의 다수가 가짜)."""
        gx, gy = self.goal
        end = self.t() + SETTLE + 2.0 + VERIFY_S
        look_end = None
        while rclpy.ok() and self.t() < end:
            if self.still():
                look_end = look_end or self.t() + VERIFY_S
                near = [p for p in self.new_candidates() if math.hypot(p[0] - gx, p[1] - gy) < VERIFY_R]
                if near:
                    self.goal = near[0]
                    self.event(f'candidate ({gx:.2f}, {gy:.2f}) confirmed standing still at ({near[0][0]:.2f}, {near[0][1]:.2f})')
                    return 'GOTO_OBJECT'
                if self.t() > look_end:
                    break
            time.sleep(0.05)
        if not self.in_view(gx, gy):  # 멈추니 시야 밖(먼 끝에서 봤음): 없다고 할 수 없음 -> 가서 봄(12-09 1209_9 종이팩)
            self.event(f'candidate ({gx:.2f}, {gy:.2f}) out of view when standing still: go and look')
            return 'GOTO_OBJECT'
        self.dismissed.append((gx, gy))
        with self.obj_lock:  # 무시한 자리는 장애물 기억에서도 지움(12-09 1209_9: 흰색 seen 으로 남아 순찰 점 p2 를 막음)
            self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - gx, o['y'] - gy) >= VERIFY_R
                                 or self.known(o['x'], o['y'])]
        self.event(f'candidate ({gx:.2f}, {gy:.2f}) gone when standing still: dismissed and forgotten')
        return 'PATROL'

    def scan(self):
        """수거 중 남은 물체가 없을 때 한 번: 제자리에서 joint1 을 SCAN_J1 각들로 돌려 멈춰 보며 후보를 모음(바퀴는 안 움직임).
        팔이 없으면 scan_time 동안 그냥 봄."""
        if self.stalled():
            return 'RETURN_HOME'
        seen = {}
        observe = self.arm_poses.get('patrol') or self.arm_poses.get('observe')
        for a in SCAN_J1 if observe and 'joint1' in observe else [None]:
            if a is not None and not self.turn_wrist(observe, a):
                return 'INIT'
            end = self.t() + (self.scan_time if a is None else SETTLE + LOOK)
            while rclpy.ok() and self.t() < end:
                if self.still():
                    for x, y in self.new_candidates():
                        seen[(round(x / 0.1), round(y / 0.1))] = (x, y)
                time.sleep(0.05)
        self.scanned = True
        if observe and not self.move_arm('patrol' if 'patrol' in self.arm_poses else 'observe'):
            return 'INIT'
        self.event(f'scan: {len(seen)} new candidates {[(round(x, 2), round(y, 2)) for x, y in seen.values()]}')
        if self.next_target():
            return 'GOTO_OBJECT'
        if seen:  # 기억(3 번 이상 봄)에 아직 안 든 새 후보
            r = self.robot() or (0.0, 0.0, 0.0)
            self.goal = min(seen.values(), key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
            return 'GOTO_OBJECT'
        return 'RETURN_HOME'

    def next_leg(self):
        """Flowchart "계속 탐색?": 탐색의 다음 웨이포인트. 바퀴가 끝났는데 --objects 개를 못 찾았으면 다음 바퀴(그 회차의
        dismissed 와 못 간 자리는 다시 볼 수 있게 지움)."""
        self.leg += 1
        if self.surveying and self.leg % len(self.patrol_points) == 0:  # patrol_points[0] = home = 한 바퀴의 끝
            self.dismissed = []
            retry = [o for o in self.memory if o['status'] == 'blacklisted' and not o['category']]
            self.memory = [o for o in self.memory if o not in retry]
            self.event(f'lap done: {len(self.found_kinds())} of {self.n_objects} found {self.found_kinds()}, '
                       f'next lap (retry {len(retry)} unreachable spots)')
            self.publish_memory()
        return 'PATROL'

    def found_kinds(self):
        """종류를 확인한 재활용품(명령 밖이라 건너뛴 것 포함: "pick up the cans" 여도 셋을 다 찾아야 끝)."""
        return sorted(o['category'] for o in self.memory if o['category'] in CATEGORIES and o['status'] in ('found', 'skipped'))

    def survey_complete(self):
        """탐색 끝: 종류를 확인한 물체가 --objects 개(12-09 사용자: can · pet · carton 셋만 나옴)."""
        return self.surveying and len(self.found_kinds()) >= self.n_objects

    def all_done(self):
        """12-09 사용자: 찾은 물체를 모두 처리하면 끝(picked · skipped · blacklisted · ignored · place_failed · obstacle)."""
        return not self.surveying and not self.todo()

    def todo(self):
        """수거할 것: 종류를 아는 found + 3 번 넘게 봤지만 INSPECT 안 한 자리."""
        return [(o['x'], o['y']) for o in self.memory if o['status'] == 'found'] + self.unhandled()

    def unhandled(self):
        """3 번 넘게 본 물체 중 아직 INSPECT 하지 않은 것(기억 memory 에 없는 것)."""
        with self.obj_lock:
            return [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS and not self.known(o['x'], o['y'])]

    def next_target(self):
        """가장 가까운 미처리 물체를 goal 로. 없으면 False."""
        left = self.todo()
        if not left:
            return False
        r = self.robot() or (0.0, 0.0, 0.0)
        self.goal = min(left, key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
        return True

    def end_survey(self):
        self.surveying = False
        self.found = len(self.todo())
        self.last_place, self.confirm_wait = self.t(), 0.0  # T_PROG 는 수거부터 잼(탐색 바퀴는 안 셈)
        kinds = [f"{o['category']}({o['x']:.2f}, {o['y']:.2f})" for o in self.memory if o['status'] == 'found']
        self.event(f'survey done: {self.found} objects {kinds} + not inspected '
                   f'{[(round(x, 2), round(y, 2)) for x, y in self.unhandled()]}; memory '
                   f'{[(o["category"] or "?", o["status"]) for o in self.memory]}')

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
        tries = [(t, STANDOFF) for t in (0, 45, -45, 90, -90, 135, -135)]
        if axis is not None:  # 축 방향 중 지금 방향에 가까운 쪽, 막히면 반대쪽 끝, 그다음 ±20°. 거리는 LYING_STANDOFF 차례로
            # (12-10 사용자: 벽 · 다른 물체 옆이라도 한쪽 끝은 대개 빔. APPROACH 가 물체로 직진하니 조금 멀어도 축 방향만 맞으면 됨)
            heading = axis if abs(math.remainder(axis - heading, 2 * math.pi)) <= math.pi / 2 else axis + math.pi
            tries = [(t, d) for d in LYING_STANDOFF for t in (0, 180, 20, -20, 160, -160)]
            # 축 방향 자리가 다 막혀 있으면 아무 방향(가로로 잡히더라도 가 보는 편이 나음)
            tries += [(t, STANDOFF) for t in (45, -45, 90, -90, 135, -135)]
        for turn, dist in tries:
            h = heading + math.radians(turn)
            sx, sy = gx - dist * math.cos(h), gy - dist * math.sin(h)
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
                return self.arrived()
            sx, sy = r[0], r[1]
        else:
            sx, sy, heading = self.standoff(gx, gy, heading)
        result = self.drive(self.pose(sx, sy, heading), progress=True)
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        if result != 'SUCCEEDED' and self.in_view(gx, gy):  # 목표 자리 옆에서 못 맞췄어도 물체가 보이면 됨(12-10: 12 cm 옆에서 30 s)
            self.event(f'goto object {result}, but ({gx:.2f}, {gy:.2f}) is in view: inspect from here')
            return self.arrived()
        if result != 'SUCCEEDED':
            self.fault('NAV_FAILED', f'goto object {result}')
            self.remember(gx, gy, '', 'blacklisted')
            return 'PATROL'
        return self.arrived()

    def arrived(self):
        """물체 앞 도착: 수거 중 이미 종류를 아는 물체(found)면 바로 CONFIRM, 아니면 INSPECT."""
        self.reinspected = False
        o = self.known(*self.goal)
        if not self.surveying and o and o['status'] == 'found':
            self.category = o['category']
            if self.category not in self.targets:  # 탐색 뒤에 명령이 바뀌지는 않지만 안전하게
                self.remember(*self.goal, self.category, 'skipped')
                return 'PATROL'
            self.remember(*self.goal, self.category, 'unknown')
            return 'CONFIRM'
        return 'INSPECT'

    def ask_vlm(self):
        if not self.inspector.wait_for_service(timeout_sec=5.0):
            self.fault('NO_VLM', 'no /perception/inspect')
            return None
        target = self.pose(*self.goal)
        with self.obj_lock:  # z = 지금까지 잰 가장 높은 꼭대기(기록용: vlm_node 는 판정에 높이를 쓰지 않음, 12-09 사용자)
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]), default=None)
        if o and math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < SAME:
            target.pose.position.z = float(o.get('top_max', o.get('top', 0.0)))
        reply = self.wait(self.inspector.call_async(Inspect.Request(target=target)), 30.0)
        if reply is None:
            self.fault('TIMEOUT_INSPECT', 'no VLM answer in 30 s')
        return reply

    def judge(self, reply, again):
        gx, gy = self.goal
        if reply is None:  # 답 없음 = 판정 실패: 물체일 수 있으니 ignored 가 아니라 blacklisted(3개에 안 셈)
            self.remember(gx, gy, '', 'blacklisted')
            return 'PATROL'
        self.event(f'VLM at ({gx:.2f}, {gy:.2f}): {reply.detail or reply.category or "unknown"}')
        if not reply.present:  # VLM(LoRA)이 확실히 nothing: 물체 아님 -> 기억 · 장애물에서 지움(REINSPECT 안 함)
            self.remember(gx, gy, '', 'ignored')
            with self.obj_lock:
                self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - gx, o['y'] - gy) >= SAME]
            return 'PATROL'
        if reply.category == 'box' and reply.confidence >= HOLD:  # 장애물 상자: 집지 않고 장애물로 남김(12-09 bag)
            self.remember(gx, gy, 'box', 'obstacle')
            return 'PATROL'
        if reply.confidence < HOLD or reply.category not in CATEGORIES:
            if again:
                self.fault('UNKNOWN_OBJECT', f'not sure twice, last: {reply.detail or reply.category}')
                self.remember(gx, gy, '', 'blacklisted')
                return 'PATROL'
            return 'REINSPECT'
        p = reply.pose.pose.position
        if reply.pose.header.frame_id == self.frame:
            self.goal = (p.x, p.y)
        if reply.category not in self.targets:
            self.remember(*self.goal, reply.category, 'skipped')
            return 'PATROL'
        if self.surveying:  # 1 단계: 종류만 기억하고 순찰 계속(집기는 한 바퀴 뒤)
            self.remember(*self.goal, reply.category, 'found')
            return 'PATROL'
        self.category = reply.category
        self.remember(*self.goal, reply.category, 'unknown')
        return 'CONFIRM'

    def inspect(self):
        """물체 앞(정지): 먼저 localizer 가 그 자리에 뭔가 보는지 확인(VERIFY_S). 확실히 보이는 자리인데 없으면 ignored 로 두고
        기억에서 지움(가짜 후보 · 밀려난 물체). 시야 밖이면(물체 앞 자리가 어긋남) 그대로 VLM 에 물어봄."""
        gx, gy = self.goal
        end = self.t() + SETTLE + 2.0 + VERIFY_S
        seen = False
        while rclpy.ok() and self.t() < end and not seen:
            if self.still():
                seen = any(math.hypot(x - gx, y - gy) < VERIFY_R for x, y in self.all_candidates())
                end = min(end, self.t() + VERIFY_S)
            time.sleep(0.05)
        if not seen and self.in_view(gx, gy):
            self.event(f'nothing at ({gx:.2f}, {gy:.2f}) in plain view: ignored and forgotten')
            self.remember(gx, gy, '', 'ignored')
            with self.obj_lock:
                self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - gx, o['y'] - gy) >= VERIFY_R]
            return 'PATROL'
        return self.judge(self.ask_vlm(), again=False)

    def all_candidates(self):
        c = self.candidates
        if not c or c.header.frame_id != self.frame or self.t() - self.candidates_t > 1.0:
            return []
        return [(p.position.x, p.position.y) for p in c.poses]

    def reinspect(self):
        """observe 자세 그대로 제자리에서 REINSPECT_TURN 만큼 돌아(물체가 화면 옆으로: 손가락은 화면 가운데 아래) 다시 판별.
        12-09 1209_8: look 자세에서는 손가락이 종이팩 앞을 가려 더 나빴음."""
        if not self.move_arm('observe'):
            return 'INIT'
        turn = self.finger_clear_turn()
        if turn:
            self.event(f'reinspect: turn {math.degrees(turn):+.0f} deg so the finger does not cover the object')
            self.turn_by(turn)
        return self.judge(self.ask_vlm(), again=True)

    def finger_clear_turn(self):
        """물체가 손가락(FINGER_PX)에 안 가리게 하는 최소 제자리 회전(rad, + = 반시계 = 물체가 화면 오른쪽으로). 0 = 안 돎."""
        r = self.robot()
        if r is None:
            return 0.0
        dx, dy = self.goal[0] - r[0], self.goal[1] - r[1]
        dist = max(0.1, math.hypot(dx, dy))
        b = math.remainder(math.atan2(dy, dx) - r[2], 2 * math.pi)  # 물체 방위(+ = 왼쪽)
        x = IMG_CX - FOCAL_PX * math.tan(b)  # 화면 x(px)
        hw = FOCAL_PX * OBJ_HALF / dist + 10  # 물체 반폭(px) + 여유
        if x - hw >= FINGER_PX[1] or x + hw <= FINGER_PX[0]:
            return 0.0
        turns = [b - math.atan((IMG_CX - tx) / FOCAL_PX) for tx in (FINGER_PX[1] + hw, FINGER_PX[0] - hw)]
        turn = min(turns, key=abs)
        return max(-MAX_TURN, min(MAX_TURN, turn))

    def turn_by(self, angle, w=0.4):
        """FSM 직접 제자리 회전(odom yaw 기준). 바퀴를 못 넘겨받으면 안 돎."""
        if not self.take_wheels():
            return False
        start, end = self.odom_yaw, self.t() + abs(angle) / w + 3.0
        try:
            while rclpy.ok() and self.t() < end and not self.stale():
                done = math.remainder(self.odom_yaw - start, 2 * math.pi)
                if abs(done) >= abs(angle) - 0.02:
                    break
                self.drive_twist(0.0, math.copysign(w, angle))
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        time.sleep(SETTLE)  # 영상 · 후보가 멈춘 상태로 갱신될 시간
        return True

    def align_lying(self):
        """CONFIRM -> APPROACH 직전: 누운 물체인데 로봇이 긴 축을 따라 보고 있지 않으면 축 방향 STANDOFF 자리로 다시 감(12-10 사용자:
        VLA 는 로봇 쪽으로 세로로 누운 물체만 배움. 1210_3: GOTO 때는 높이를 몰라(화면 끝에 잘림) 아무 방향으로 왔고, INSPECT 에서
        4 cm = 누움을 알았지만 그대로 비스듬히 접근 -> 손가락이 빗나감). 물체가 아직 장애물 지도에 있는 CONFIRM 에서 주행.
        못 가면 그 자리에서 접근."""
        gx, gy = self.goal
        axis, r = self.lying_axis(gx, gy), self.robot()
        if axis is None or r is None:
            return
        heading = math.atan2(gy - r[1], gx - r[0])
        if abs(math.remainder(heading - axis, math.pi)) < math.radians(LYING_TOL):
            return
        sx, sy, h = self.standoff(gx, gy, heading)
        self.event(f'lying object axis {math.degrees(axis):.0f} deg, robot looks along {math.degrees(heading):.0f} deg: '
                   f'realign to ({sx:.2f}, {sy:.2f}, {math.degrees(h):.0f} deg)')
        result = self.drive(self.pose(sx, sy, h), progress=True)
        if result != 'SUCCEEDED':
            self.fault('REALIGN_FAILED', f'{result}: approach from here')

    def confirm(self):
        if self.auto_confirm:
            self.pick_tries = 0
            self.align_lying()
            return 'APPROACH'
        start = self.t()
        self.question, self.answer = self.category, None
        self.ask_pub.publish(String(data=f'pick up the {self.category}? (yes / no / "<category> first")'))
        try:
            while rclpy.ok() and self.answer is None:
                time.sleep(0.05)
        finally:
            self.question = None
            self.ask_pub.publish(String(data=''))
            self.confirm_wait += self.t() - start  # T_PROG 시간에 포함하지 않음
        if self.answer is None:  # 종료(rclpy 끝) 중
            return 'INIT'
        verdict, _ = self.answer
        if verdict == 'yes':
            self.pick_tries = 0
            self.align_lying()
            return 'APPROACH'
        self.remember(*self.goal, self.category, 'skipped')  # no 와 redirect: 이 물체만 건너뜀(남은 순서는 그대로)
        return 'PATROL'

    def approach(self):
        # x 자세에서 접근(시연 시작 자세와 같아 PICK 전에 팔을 안 옮김), 그리퍼 완전히 엶
        if not self.move_arm('observe') or not self.open_gripper() or not self.take_wheels():  # 실패 -> blacklist, PATROL
            self.remember(*self.goal, self.category, 'blacklisted')
            return 'PATROL'
        end = self.t() + self.approach_timeout
        try:
            while rclpy.ok():
                if self.stale():
                    return self.halt('STALE')
                if self.t() > end:
                    self.fault('APPROACH_TIMEOUT')
                    self.remember(*self.goal, self.category, 'blacklisted')
                    return 'PATROL'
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
        r, now = self.robot(), self.t()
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
            return 'PATROL'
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
        return 'PATROL'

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
        result = self.drive(self.pose(*self.bin_staging(self.category)), near=BIN_NEAR)
        if result == 'SUCCEEDED':
            return 'DOCK'
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        self.bin_tries += 1
        self.fault('NAV_FAILED', f'bin {result}')
        return 'NAV_TO_BIN' if self.bin_tries < 2 else 'PUT_DOWN'

    def bin_staging(self, category):
        """수거함 준비 위치. Nav2 전역 costmap 에서 막혔으면(장애물 상자 등) 수거함 정면 선을 따라 뒤로 당기고 y 를 조금 옮긴
        첫 빈 자리(BIN_STAGING_MOVED), 다 막혔으면 원래 자리(Nav2 가 실패 -> PUT_DOWN)."""
        x, y, yaw = self.bins[category]
        for pull in BIN_PULL:
            for side in BIN_SIDE:
                sx, sy = x - pull * math.cos(yaw) - side * math.sin(yaw), y - pull * math.sin(yaw) + side * math.cos(yaw)
                if self.free(sx, sy):
                    if pull or side:
                        self.fault('BIN_STAGING_MOVED', f'bin_{category} ({x:.2f}, {y:.2f}) blocked -> ({sx:.2f}, {sy:.2f})')
                    return sx, sy, yaw
        self.fault('BIN_STAGING_BLOCKED', f'bin_{category} ({x:.2f}, {y:.2f}) and every nearby spot')
        return x, y, yaw

    def put_down(self):
        if self.move_arm('drop'):  # drop = VLA 가 집은 자세 그대로 바닥에(look 은 로봇 위판 위라 물체가 로봇 위에 떨어짐, 12-10)
            self.grip(GRIPPER_OPEN)
            time.sleep(0.5)
        self.move_arm('observe')
        r = self.robot()
        if r:  # 놓은 자리 = 로봇 앞 0.20 m(drop 손가락 가운데): 원래 자리가 아니라 여기를 기억해야 다시 찾아가지 않음
            x, y = r[0] + 0.20 * math.cos(r[2]), r[1] + 0.20 * math.sin(r[2])
            o = self.known(*self.goal)
            if o:
                o.update(x=x, y=y)
            self.goal = (x, y)
            with self.obj_lock:
                self.seen_objects.append(dict(x=x, y=y, top=0.0, axis=r[2], hits=SEEN_HITS))
        self.remember(*self.goal, self.category, 'place_failed')
        return 'PATROL'  # flowchart "3개 다 확인?": PATROL(k) checks it on entry (RETURN_HOME when done)

    def dock(self):
        # 직진할 방향: (DROP_X, 준비 위치 y ± DOCK_AIM_Y 안으로 당긴 로봇 y). 준비 위치 근처(BIN_NEAR)에서 도착 처리하므로 옆으로
        # 0.2 m 까지 어긋날 수 있음: 그대로 정면 직진하면 옆 칸 앞에 섬(1210_3). 준비 위치는 벽에서 0.30 m 넘어 제자리 회전 가능
        r = self.robot()
        if r is not None:
            sy = self.bins[self.category][1]
            ay = min(max(r[1], sy - DOCK_AIM_Y), sy + DOCK_AIM_Y)
            err = math.remainder(math.atan2(ay - r[1], max(DROP_X - r[0], 0.05)) - r[2], 2 * math.pi)
            if abs(err) > math.radians(3):
                self.turn_by(err, w=0.25)
        result = self.bin_in()
        if result == 'stale':
            return self.halt('STALE')
        return 'PLACE' if result == 'ok' else 'PUT_DOWN'

    def bin_in(self):
        """FSM 직접 직진: LiDAR 정면(뒷벽) 거리가 DOCK_WALL 이 될 때까지(DOCK). 로봇 폭 안 LiDAR 점이 범퍼에서 FRONT_GAP 이면
        거기서 멈춤(칸막이 끝을 마주봄: 팔이 닿는지는 PLACE 가 봄). ok | stale | failed."""
        if not self.take_wheels():
            return 'failed'
        end = self.t() + 20.0
        try:
            while rclpy.ok():
                if self.stale():
                    return 'stale'
                wall, ahead = self.front_range(), self.front_gap()
                if wall <= DOCK_WALL + 0.005 or ahead <= FRONT_GAP:
                    return 'ok'
                if self.t() > end or not math.isfinite(wall):
                    self.fault('DOCK_FAILED', f'bin back wall at {wall:.2f} m after 20 s')
                    return 'failed'
                self.drive_twist(max(0.01, min(0.04, 0.5 * min(wall - DOCK_WALL, ahead - FRONT_GAP))), 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'failed'

    def front_gap(self):
        """앞 범퍼(base_footprint x BUMPER)에서 로봇 폭(±0.17 m) 안 가장 가까운 LiDAR 점까지 거리(m). 없으면 inf."""
        s = self.laser
        if s is None:
            return math.inf
        best = math.inf
        for i, rng in enumerate(s.ranges):
            if not s.range_min < rng < s.range_max:
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = rng * math.cos(a) - 0.021, rng * math.sin(a)  # base_scan 은 base_footprint 뒤 2.1 cm
            if x > BUMPER and abs(y) < 0.17:
                best = min(best, x - BUMPER)
        return best

    def bin_out(self):
        """UNDOCK_M 직선 후진(UNDOCK). ok | stale | skipped(바퀴 못 넘겨받음)."""
        if not self.take_wheels():
            return 'skipped'
        start, end = self.odom_xy, self.t() + 15.0
        try:
            while rclpy.ok() and start is not None:
                if self.stale():
                    return 'stale'
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= UNDOCK_M:
                    break
                if self.t() > end:
                    self.fault('UNDOCK_TIMEOUT')
                    break
                self.drive_twist(-0.05, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'ok'

    def place(self):
        """칸 안 점(옆벽 BIN_MARGIN 안 y 는 팔 축에 가깝게, x 는 가운데 BIN_X_MID 부터 닿는 데까지 앞으로)을 골라 joint1 을 그쪽으로, 손가락 DROP_Z 수평으로 뻗고
        PLACE_SETTLE_S 기다렸다 PLACE_LOWER 내려서 엶 -> 다시 위로 -> carry. carry -> (carry, joint1 돌림) -> 뻗기: 들고 있는 물체가
        벽 0.16 m 위로만 지나감(carry 손가락 0.37 m). 내려 놓기는 develop(12-10 pa24 캔): 위에서 바로 놓으면 캔이 튕겨 나감 1/2,
        10 cm 내려 놓으면 2/2."""
        r = self.robot()
        lo, hi = BIN_INSIDE.get(self.category, (None, None))
        if r is None or lo is None:
            self.fault('PLACE_FAILED', 'no robot pose' if r is None else f'no bin interior for {self.category}')
            return 'PUT_DOWN'
        px, py = r[0] - ARM_PIVOT * math.cos(r[2]), r[1] - ARM_PIVOT * math.sin(r[2])
        ty = min(max(py, lo + BIN_MARGIN), hi - BIN_MARGIN)
        tx = BIN_X_MID  # 칸 가운데부터 앞으로 당기며 닿는 첫 점(12-10 사용자: 입구 쪽에 애매하게 놓임)
        while True:
            d = math.hypot(tx - px, ty - py)
            high, low = drop_ik(d, DROP_Z), drop_ik(d, DROP_Z - PLACE_LOWER)
            if (high and low) or tx <= BIN_X_IN[0]:
                break
            tx = max(tx - 0.01, BIN_X_IN[0])
        j1 = math.remainder(math.atan2(ty - py, tx - px) - r[2], 2 * math.pi)
        if high is None or low is None or abs(j1) > 2.8:
            self.fault('PLACE_OUT_OF_REACH', f'({tx:.2f}, {ty:.2f}) {d:.2f} m from the arm, joint1 {math.degrees(j1):.0f} deg')
            return 'PUT_DOWN'
        self.event(f'drop into bin_{self.category} at ({tx:.2f}, {ty:.2f}): {d:.2f} m, joint1 {math.degrees(j1):.0f} deg')
        carry = self.arm_poses.get('carry')
        turned = dict(carry, joint1=j1) if carry else None
        above = dict(joint1=j1, joint2=high[0], joint3=high[1], joint4=high[2])
        ok = self.arm_path([turned, above])
        if ok:
            time.sleep(PLACE_SETTLE_S)  # 뻗은 자세 + 물체: 궤적 끝 알림 때 팔은 아직 0.24 rad 뒤(develop 실측)
            ok = self.arm_path([dict(joint1=j1, joint2=low[0], joint3=low[1], joint4=low[2])], PLACE_LOWER_S)
            time.sleep(PLACE_SETTLE_S)
        ok = ok and self.grip(GRIPPER_OPEN)
        time.sleep(0.5)
        self.arm_path([above], PLACE_LOWER_S)  # 벽에 안 걸리게 위로 먼저
        self.arm_path([turned, carry])
        if not ok:  # 팔이 놓기 자세에 못 감 = 물체를 든 채: 다음 PICK 을 못 하므로 정지(플로우차트 HW 에러 → ESTOP)
            self.remember(*self.goal, self.category, 'place_failed')
            return self.halt('ARM_FAILED')
        return 'VERIFY_PLACE'

    def arm_path(self, poses, seconds=ARM_TIME):
        """팔을 poses(joint 이름 -> 값) 순서로, 한 구간 seconds. 팔 자세 설정이 없으면(가짜 · arm_pose none) True."""
        if not self.arm_poses or None in poses:
            return True
        if not self.arm.wait_for_server(timeout_sec=5.0):
            self.fault('ARM_FAILED', 'no arm_controller')
            return False
        names = ['joint1', 'joint2', 'joint3', 'joint4']
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [self.point([p[n] for n in names], seconds * (k + 1)) for k, p in enumerate(poses)]
        self.arm_at = None  # 이름 있는 자세가 아님: 다음 move_arm 이 다시 보냄
        if not self.trajectory(self.arm, goal, seconds * len(poses)):
            self.fault('ARM_FAILED', 'bin drop path not followed')
            return False
        return True

    def verify_place(self):
        # 미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 놓기를 picked로 계산
        self.remember(*self.goal, self.category, 'picked')
        self.last_place, self.confirm_wait = self.t(), 0.0
        return 'UNDOCK'

    def undock(self):
        if self.bin_out() == 'stale':  # skipped: 후진 없이 Nav2 에 맡김(수거함 안에서 SCAN 회전하지 않음)
            return self.halt('STALE')
        if self.stalled():
            return 'RETURN_HOME'
        return 'PATROL'  # PATROL 이 남은 물체 -> GOTO_OBJECT, 없으면 SCAN 한 번, 그 뒤 RETURN_HOME

    def return_home(self):
        if self.stalled():
            self.fault('STALLED', f'no successful place in {T_PROG:.0f} s')
        self.move_arm('carry')
        result = self.drive(self.pose(*self.patrol_points[0]), near=PATROL_NEAR)
        if result in ('STALE', 'STUCK'):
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
        if why == 'STUCK':
            self.fault('NAV_STUCK', f'Nav2 failed at once {STUCK_N} times in a row (last: {self.nav_error or "rejected"})')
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


# PLACE IK(URDF model/waffle.urdf): joint1 축 = base_footprint 뒤 ARM_PIVOT, joint2 축 높이 J2_Z, link3 (0.024, 0.128),
# link4 0.124, joint4 -> 손가락 가운데 0.112(end_effector 0.126 - 손끝 반). joint2 + 는 앞으로 숙임(y 축).
ARM_PIVOT, J2_Z = 0.080, 0.1775
L1, L1_ANGLE, L2, GRIP = math.hypot(0.024, 0.128), math.atan2(0.128, 0.024), 0.124, 0.112
LIMITS = {'joint2': (-2.1, 1.57), 'joint3': (-1.83, 1.55), 'joint4': (-1.53, 2.18)}


def drop_ik(d, z):
    """팔 축에서 수평 d, 높이 z 에 손가락 가운데를 그리퍼 수평(물체가 서 있게)으로: (joint2, joint3, joint4), 못 닿으면 None.
    팔꿈치 위쪽 해."""
    if d > DROP_REACH:
        return None
    wx, wz = d - GRIP, z - J2_Z  # joint4 축(손목) 자리, joint2 축 기준
    c = (wx * wx + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1.0 <= c <= 1.0:
        return None
    g = -math.acos(c)  # link4 가 link3 에서 아래로 꺾임 = 팔꿈치 위
    t1 = math.atan2(wz, wx) - math.atan2(L2 * math.sin(g), L1 + L2 * math.cos(g))  # link3 방향(수평에서 반시계)
    q2 = L1_ANGLE - t1
    q3 = -(t1 + g) - q2
    q4 = -(q2 + q3)
    q = (q2, q3, q4)
    if any(not lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS.values())):
        return None
    return q


ARM_PRESETS = ('patrol', 'observe', 'look', 'ready', 'carry', 'drop', 'stow')  # place · place_can: 12-10 부터 IK(drop_ik)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('waypoints', help='waffle_navigation config/waypoints.yaml')
    ap.add_argument('--objects', type=int, default=3, help='survey until this many objects have a known kind (can, pet, carton)')
    ap.add_argument('--laps', type=int, default=1, help='unused since 12-09: one survey lap, then collect what it found')
    ap.add_argument('--episodes', type=int, default=0, help='exit after N runs (0: wait for the next order)')
    ap.add_argument('--auto-confirm', action='store_true', help='CONFIRM answers yes by itself (simulation)')
    ap.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--scan-time', type=float, default=5.0, help='SCAN without arm poses: s to collect candidates')
    ap.add_argument('--arm-pose', default='observe', help='"none": leave the arm alone (no arm controller)')
    ap.add_argument('--use-sim-time', action='store_true')
    ap.add_argument('--explore', default='unseen', choices=('unseen', 'waypoints'),
                    help='survey: unseen = home scan then views with the most unseen floor (needs /map); waypoints = patrol loop')
    ap.add_argument('--stop-before', metavar='STATE', help='test: halt (back to INIT) instead of entering STATE, '
                                                             'e.g. CONFIRM to run INIT..INSPECT only')
    args, _ = ap.parse_known_args()
    frame, patrol, bins, initial = load(args.waypoints)
    initial = tuple(args.initial_pose) if args.initial_pose else initial
    arm = {} if args.arm_pose == 'none' else {n: srdf_pose(n) for n in ARM_PRESETS}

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
                      auto_confirm=args.auto_confirm, arm_poses=arm, stop_before=args.stop_before, explore=args.explore)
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
