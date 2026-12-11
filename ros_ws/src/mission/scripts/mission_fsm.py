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
PATROL(k)     정지 상태에서 팔을 observe 로. 탐색 중: Nav2 로 k 번째 웨이포인트(도착 · 실패 모두 다음 점, SCAN 없음), 후보 감시.
              수거 중: 남은 물체 -> GOTO_OBJECT, 없으면 SCAN(회차에 한 번), 그 뒤 RETURN_HOME
SCAN          수거 중 남은 물체가 없는데 아직 --objects 개 종류를 다 못 찾았을 때 한 번: 바퀴는 멈춘 채 joint1 을 SCAN_J1 각들로 돌려 멈춰 봄(로봇 · 팔이 멈춘 뒤 후보만).
              새 후보 -> GOTO_OBJECT -> INSPECT, 없으면 RETURN_HOME
GOTO_OBJECT   후보 앞 STANDOFF m까지 후보를 향해 Nav2로 이동 -> INSPECT(수거 중 이미 종류를 아는 found 는 CONFIRM).
              이미 STANDOFF + NEAR 안이면 이동 없이 후보 쪽으로만 회전. 실패 -> 탐색 중 blacklisted(다음 바퀴에 다시 봄),
              수거 중 retry_later(포기 없음: RETRY_WAIT 뒤 다른 방향 자리로 다시), PATROL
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
              잡기 직전 자세까지 접근만, 지시문 "pick up the {standing|lying} {can|bottle|carton}"(12-10 v4, 예전 v3 는 "approach the ...").
              꼭대기 높이로 vla_node 가 standing/lying 정함. v4 시작 자세는 ready 와 joint4 0.055 달라 vla_node 가 먼저 옮김)
              -> FSM 이 그리퍼 닫기(−0.010) -> 잡기 판정(전류 HELD_A, 선 병은 팔을 뻗어 joint4 전류 = 무게) -> 들기(carry) 후
              다시 판정(HELD_LIFT_A) -> NAV_TO_BIN (12-11 develop 판정 그대로).
              실패(접근 · 잡기) 시 그리퍼 열고 팔 observe, APPROACH 재시도, 두 번 실패하면 PICK_FAILED -> retry_later(다른 방향에서 다시), PATROL
NAV_TO_BIN    팔을 carry로 옮기고 Nav2로 bin_<category> 이동(준비 위치가 costmap 에서 막혔으면 가까운 빈 자리로 옮김,
              BIN_STAGING_MOVED). 두 번 실패하면 PUT_DOWN(바닥에 놓고 retry_later: 다시 집으러 옴) -> PATROL
DOCK          (12-11 develop) 캔처럼 준비 위치가 칸 가운데에서 벗어났으면 먼저 칸 정면 줄(BIN_ENTRY_X, 칸 가운데 y)로 FSM 이 들어감.
              칸 쪽으로 돌고 범퍼 앞 로봇 폭 안 가장 가까운 것까지 DOCK_GAP(3.5 cm, LiDAR-뒷벽 0.30 m)이 될 때까지 FSM 직진.
              LiDAR 가 못 보면(Isaac 0.4 m 안) 칸 AprilTag(BIN_TAGS, 거리만)의 뒷벽 거리, 둘 다 없으면 마지막 값 - odom 이동거리
              끝에 DOCK 동안 본 칸 태그로 확인: 다른 종류 칸이면 기억하고 확인 안 한 다른 칸으로(NAV_TO_BIN), 못 보면 그냥 넣음
PLACE         (12-11 develop) joint1 을 수거함 칸 쪽으로 돌린 carry -> 손가락 DROP_Z(벽 0.16 m 위)에서 칸 안 점까지 팔 뻗기(IK)
              -> 10 cm 내려 그리퍼 열어 놓음 -> 위 -> carry. 팔이 안 닿으면 한 번: 0.15 m 뒤로 빠져 칸 가운데를 보고 다시 DOCK,
              그래도 안 닿으면 PUT_DOWN. 팔이 못 가면(든 채) ARM_FAILED 정지 -> INIT
VERIFY_PLACE  미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 picked로 기록
UNDOCK        오도메트리 기준 UNDOCK_M만큼 직선 후진 -> PATROL, 진행 정체 시 RETURN_HOME
RETURN_HOME   팔을 carry로 옮겨 Nav2로 home 복귀, 팔을 stow로 이동 -> DONE -> INIT(다음 명령 대기)

도중 정지 명령은 없다(Ctrl+C: Nav2 취소, 바퀴 0 후 종료).
워치독: INIT 밖의 모든 상태에서 /scan · /odom (· 팔이 있으면 /joint_states) 수신이 STALE초 끊기면 SENSOR_STALE 오류 후
INIT으로 간다(주행 중이면 즉시, 그 밖의 상태는 그 상태가 끝나는 즉시). 명령을 받을 때마다 새 회차(기억 · 순찰 위치 초기화).
T_PROG초 동안 놓기 성공이 없으면 진행 정체로 판단한다(CONFIRM 대기는 제외). 12-11 사용자(포기 없음): T_PROG = inf, 다 집을 때까지.
진행 정체 시 새 후보를 받지 않고 RETURN_HOME으로 간다. --give-up N(시험용)이면 같은 물체 N 번 실패에 예전처럼 blacklisted.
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

import cv2
import numpy as np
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
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState, LaserScan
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
# (12-11 develop 63cfd4c 에서 가져옴) 닫기 목표는 그보다 안쪽: 목표에 도착하면 서보가 밀기를 멈춰 쥐는 힘이 0 → 선 페트병 목(−0.0063에서 멈춤)이
# 매달려 흔들리다 떨어짐(12-10 g_1210_174326). −0.010이면 닿은 뒤에도 계속 밀어 전류 제한까지 쥠: 선 병 0.237 A·캔 0.191·누운 팩 0.194,
# 집기·놓기 3/3(g_1210_180209·180554·180804, pa24). URDF 하한 −0.018 안쪽
GRIPPER_CLOSED = -0.010
GRASP_MARGIN = 0.003  # 완전히 닫힌 위치까지 이만큼(m) 남기고 멈췄으면 물체에 막힌 것
# 본 물체를 Nav2 장애물로(12-09 사용자: LiDAR 보다 낮은 물체를 밀다 끼임, 들고 가는 중엔 손목 카메라가 물체에 가림):
# 후보로 SEEN_HITS 번 넘게 본 자리를 /mission/object_map(OccupancyGrid, /map 과 같은 격자)에 반지름 OBJECT_R 원으로 그려
# Nav2 의 objects_layer(StaticLayer, use_maximum)가 받음. 지금 다루는 물체(TARGET_STATES 의 goal)와 로봇 NEAR_ROBOT 안은 뺌.
OBJECT_R, OBJECT_MERGE, SEEN_HITS = 0.05, 0.10, 3
# 로봇 둘레 이 안(물체 원 · 캡슐 가장자리까지)의 기억은 장애물 지도에서 뺌: 로봇 반지름 0.17 + OBJECT_R + 여유. 예전 0.25 는 물체
# 중심까지라 캡슐 끝(+0.10)이 로봇에 닿아 Nav2 가 "Start occupied" 로 출발 못 함(12-09 bag mission_1209_9, 470 번).
# 12-10 사용자: 0.30 은 가까운 낮은 물체(LiDAR 아래)를 너무 일찍 지워 밟고 지나감 -> 0.24(로봇 0.17 + OBJECT_R 0.05 + 0.02)
NEAR_ROBOT = 0.24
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
# 15 s(12-10, 예전 30): 물체 사이 좁은 틈에서 30~37 s 씩 7 번 버티다 포기(bag integ_1210_1044). 빨리 포기하고 다음 물체 · 순찰로
NO_PROGRESS_S, NO_PROGRESS_M = 15.0, 0.05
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
# 잡기 판정(12-11 develop 에서 가져옴): 닫은 직후 HELD_A, carry 로 든 뒤 HELD_LIFT_A, 선 페트병만 WEIGH_POSE 의 joint4 전류(무게)
HELD_A = 0.1  # 단위 A. 닫은 직후 판정. 물체를 쥐면 전류 제한값(약 0.21 A)까지 오름. 실물 12-09·12-10: 물체 0.139~0.245, 빈손 −0.024~0.030
HELD_LIFT_A = 0.025  # 단위 A. carry로 든 뒤 판정. 실물: 물체 0.046~0.234(찌그러진 팩은 들면 0.05~0.08로 떨어짐), 빈손 0.000
# 선 페트병(12-10 3b 측정 w_1210_121908~122905, pa24): 목에 걸쳐 들어 그리퍼 전류 ≈ 0 → 팔을 앞으로 뻗은 WEIGH_POSE에서 joint4 전류로 무게 판정.
#   2 s 뒤 2 s 중앙값: 빈손 −0.0753~−0.078, 선 병 −0.1103~−0.1116(흔들림 ≤ 0.004). carry 자세는 지렛대가 짧아 구분 안 됨(Δ 겹침).
#   (예전 우리 무게 판정 = carry 의 joint3 처짐은 12-10 pa06 빈 캔을 못 가렸음: 다른 자세 · 관절)
WEIGH_POSE = {'joint1': 0.0, 'joint2': 0.0, 'joint3': 0.0, 'joint4': 0.0}  # 손끝 몸체 앞 0.19 m, 높이 0.31 m(URDF)
WEIGH_J4_HELD = -0.100   # 이하 = 들고 있음
WEIGH_J4_EMPTY = -0.088  # 이상 = 빈손. 사이 = 미확인 → 못 잡음으로 처리
WEIGH_MOVE_S = 4.0       # carry ↔ WEIGH_POSE 이동 시간(s, 측정 때와 같게)
PLACE_SETTLE_S = 1.0  # 놓기: 뻗은 자세 궤적 결과가 온 순간 팔은 아직 0.24 rad 뒤(뻗은 자세 + 캔), 1 s 뒤 0.025(12-10 g_1210_164337·164517)
PLACE_LOWER_S = 2.0   # 놓기 위 → 10 cm 아래 이동 시간(s, 실물 시험과 같게)
LIFT_SETTLE_S = 2.0  # carry 도착 후 판정까지 기다리는 시간(s). 0.3 s는 팔이 흔들리는 중이라 전류가 안정되지 않음(실물은 2 s 뒤 값으로 측정)
ARM_TIME = 2.0         # 프리셋 자세로 이동하는 시간(s). 12-10 사용자: 3.0 은 너무 느림
CONFIRM_HITS = 3       # PATROL을 멈추기 위해 같은 위치의 후보가 연속 검출되어야 하는 횟수
SAME = 0.25            # 단위 m: 기억한 물체와 이 거리 이내인 후보는 같은 물체로 판단
STANDOFF = 0.30        # INSPECT 시 물체와 base_footprint 사이 거리(m). observe = x 자세는 base 0.07~0.61 m 바닥이 보임. 12-08: 시연 첫 프레임
                       # (물체 0.10~0.26 m)과 비슷한 구도로 VLM 에 보이도록 0.45 -> 0.30(Isaac: localizer 0.30, 손가락에 안 가림)
NEAR = 0.10            # 물체까지 STANDOFF + NEAR 안이면 GOTO_OBJECT 는 회전만(짧은 Nav2 목표가 뒤로 가거나 제자리 도는 것 방지)
NEARBY_R = 0.60        # 로봇 이 거리 안의 후보는 1 번만 봤어도 순찰 재개 전에 먼저 확인(12-10 사용자: 옆에 있는 물체부터)
# 12-11 사용자: 목표까지 직선이 전역 costmap 에서 비어 있으면 Nav2 대신 FSM 이 한 번 돌고 쭉 직진(12-10 20:08: 장애물 없는 길에서도
# MPPI 가 가다 서다, 플래너가 costmap 갱신을 0.3~0.6 s 씩 기다림). 막히면(LiDAR · 갱신된 costmap) 멈추고 Nav2 로
STRAIGHT_MAX = 2.0     # 이보다 먼 목표는 Nav2(m)
STRAIGHT_V, STRAIGHT_A = 0.22, 0.4  # 직진 최고 속도(m/s, Nav2 vx_max 와 같음) · 가속(m/s²)
STRAIGHT_W = 0.8       # 제자리 회전 속도(rad/s)
# 차체 폭(반폭 STRAIGHT_HALF) 앞 STRAIGHT_STOP 안에 LiDAR 점이 있으면 멈추고 Nav2 로(목표가 더 가까우면 목표까지만 봄).
# Isaac LiDAR 는 0.4 m 안을 못 봄: 0.09(base_scan -> 범퍼 앞) + 0.35 = 0.44 m 면 시뮬에서도 멈출 거리에서 봄
STRAIGHT_STOP, SCAN_FRONT, STRAIGHT_HALF = 0.35, 0.09, 0.16
SCAN_X = -0.0212       # base_footprint 에서 base_scan 의 x(URDF scan_joint)
STRAIGHT_SKIP = 0.15   # 로봇 둘레 이 안은 costmap 검사에서 뺌(로봇이 inflation 안에 서 있을 수 있음, m)
GOTO_NEAR = 0.12       # GOTO_OBJECT 자리까지 남은 거리가 이보다 작으면 도착(12-10 Isaac: 0.10 m 앞에서 미세 조정하다 NO_PROGRESS)
HOLD = 0.7             # INSPECT에서 판단을 보류하는 VLM 확률 임계값(SESSION_HANDOFF 3.4)
PICK_X = 0.18          # APPROACH 종료 시 물체의 base_footprint 전방 거리(m): 실물 시연 끝 자세 FK 중앙값(12-08, 0.10~0.26)
# 12-11 사용자(너무 느림): 최고 0.05 -> 0.10 m/s, 비례 이득 0.6 -> 1.0, 끝 허용 1 -> 2 cm(VLA 가 시연 0.10~0.26 m 범위에서 맞춤)
APPROACH_V, APPROACH_TOL = 0.10, 0.02
STOP_RANGE = 0.12      # 단위 m: LiDAR가 전방에서 이보다 가까운 물체를 보면 APPROACH 정지
# 수거함에 넣기(12-11 develop 740e17e · 63cfd4c 에서 가져옴): 칸 앞까지 직진해 팔을 뻗어 벽(0.16 m) 위에서 떨어뜨림.
# DOCK 끝(12-10 실측): 수거함 바닥이 뒷벽에서 0.195 m, 앞 범퍼가 LiDAR 앞 0.07 m -> LiDAR 정면 뒷벽 거리
# 0.07 + 0.195 + 여유 0.035 = 0.30 m 에서 멈춤(범퍼와 수거함 앞 끝 3.5 cm). 예전 0.371 은 칸 가운데까지 팔(0.31 m)이 겨우 닿음
DOCK_WALL = 0.30
BUMPER = 0.07 - 0.021  # m: base_footprint 에서 앞 범퍼(LiDAR 가 base_footprint 뒤 2.1 cm, 범퍼는 LiDAR 앞 7 cm)
DROP_X = 2.23 - DOCK_WALL + 0.021  # m: 그때 로봇 map x(뒷벽 x 2.23) = 1.95, DOCK 이 돌 방향을 정할 때만 씀
# DOCK 멈춤: 범퍼 앞 로봇 폭 안 가장 가까운 LiDAR 점까지 DOCK_GAP(칸 정면이면 칸 옆벽 끝 = LiDAR-뒷벽 0.30 m, 칸막이를 마주보면
# 그 앞 3.5 cm). LiDAR 가 못 보면(Isaac 0.4 m 안) 칸 태그의 뒷벽 거리 - DOCK_WALL, 둘 다 없으면 마지막 값 - odom 이동거리(우리 것)
DOCK_GAP = 0.035
# 12-11 Isaac(bag sim_1211_1526): LiDAR 가 0.4 m 안을 못 봐 칸 앞 끝이 사라지고 0.4 m 언저리 칸 옆벽 점만 남아 남은 거리가 0.31 m 에
# 머묾 -> 범퍼로 수거함을 60 s 밀다 DOCK_FAILED. 그래서 남은 거리는 줄기만 함(새 값이 '마지막 값 - odom 이동거리' 보다 크면 안 믿음),
# 앞으로 가라는데 DOCK_STALL_S 동안 DOCK_STALL_M 도 못 가면 이미 닿은 것 -> 멈추고 PLACE(더 밀지 않음)
DOCK_STALL_S, DOCK_STALL_M = 1.5, 0.005
# 움직이는 장애물(12-11 사용자: FSM 직접 주행은 Nav2 처럼 돌아가지 못함). FSM 주행(DOCK · 칸 정면 줄 · 후진) 중 진행 방향 차체 폭 안
# DYN_STOP 안에 '아는 것'이 아닌 LiDAR 점이 있으면 멈춰 기다리고, DYN_WAIT 동안 안 비키면 그 주행을 그만둠(DOCK 은 빠져서 NAV_TO_BIN
# 부터 다시: Nav2 가 돌아감, 실패로 세지 않음). 아는 것 = 지도 벽(MAP_TOL 안) 또는 수거함 구역 BIN_ZONE(지도마다 수거함이 다르게
# 그려져 있음: map_6 는 칸막이까지, arena · sim_scene 은 일부만). 지도 · 위치가 없으면(가짜 환경) 검사 안 함.
DYN_STOP, DYN_WAIT, MAP_TOL = 0.25, 5.0, 0.08  # m, s, m(MAP_TOL: AMCL 오차 몇 cm 로 벽이 장애물로 보이지 않게)
BIN_ZONE = ((1.95, 2.40), (0.30, 1.62))  # map x, y: 수거함 3 칸(칸 안 x 1.97~2.23, y 0.38~1.54) + 칸막이 · 옆벽 끝
# 칸 정면 줄 들어가기: 준비 위치가 칸 가운데에서 BIN_ENTRY_DY 넘게 벗어나면(캔 y 0.70 vs 0.50) FSM 이
# (BIN_ENTRY_X, 칸 가운데 y) 까지 직접 감. x 1.75 면 I1 끝(1.48, 0.39)을 지나 제자리 회전(0.264 m)이 I1(0.29 m) · 칸 옆벽 끝(x 2.035)에 안 닿음
BIN_ENTRY_X, BIN_ENTRY_DY = 1.75, 0.05
# 12-11 사용자: 캔 칸은 정면 줄로 들어가지 않고 측면 주차(준비 위치 y 0.70, 칸막이 앞까지 똑바로) + 팔(joint1)만 돌려 넣기.
# 칸 입구를 향해 들어가지 않으므로 수거함을 밀 일이 없음. 칸막이 앞 3.5 cm 에서 joint1 축 -> 칸 안 (2.03, 0.56) 약 0.25 m(팔 0.31 m 안)
SIDE_PARK = {'can'}
FOOT = (-0.21, 0.08, 0.16)  # nav2_params footprint: x 최소 · 최대, 반폭(m)
TURN_MARGIN = 0.01     # m: 칸 정면 줄 회전 확인(turn_clear_by)의 footprint 여유
DOCK_AIM_Y = 0.08      # m: DOCK 은 (DROP_X, 준비 위치 y ± 이만큼 안의 로봇 y) 를 향해 돌고 직진(1210_3: 캔 준비 위치 0.18 m 옆에서
                       # 도착 처리 -> 정면 직진이 PET 칸 앞에 서서 캔 칸까지 0.39 m, 못 닿음)
BIN_INSIDE = {'can': (0.38, 0.62), 'pet': (0.84, 1.08), 'carton': (1.30, 1.54)}  # 칸 안쪽 y(waypoints.yaml, map_6 실측)
BIN_X_IN = (2.03, 2.16)  # m: 떨어뜨릴 x(칸 안 1.97~2.23 에서 물체 반폭 + 여유 6 cm 씩). 닿으면 가운데(BIN_X_MID)에 가깝게
BIN_X_MID = 2.10
BIN_MARGIN = 0.06      # m: 떨어뜨릴 점의 옆벽까지 거리(물체 반폭 3.5 cm + 여유)
DROP_Z = 0.31          # m: 손가락 높이 = 벽 0.16 + 물체 바닥이 손가락 아래 0.13(실물 carton 잡은 높이) + 여유 0.02
DROP_REACH = 0.31      # m: 팔 축에서 손가락까지 최대(이론 0.33: 다 펴면 들고 버티기 힘듦)
PLACE_LOWER = 0.10     # m: DROP_Z 에서 이만큼 내려 엶(develop place_can_low 와 같게: 물체 바닥이 벽 위 -> 칸 안)
PLACE_ARM_S = 1.5      # s: PLACE 의 carry -> 돌림 -> 위, 위 -> carry 각 구간
# 12-11 사용자: DOCK 뒷벽 거리를 파이카메라 AprilTag 로(Isaac LiDAR 는 0.4 m 안을 못 봐 inf -> DOCK_FAILED, 12-10 20:08 시험).
# Isaac 수거함(sim/assets/recycle_bin): 칸 안쪽 뒷벽 가운데 tag36h11, 검은 사각 0.0488 m(6.1 cm 판의 80 %), 중심 높이 0.10 m.
# 실물(12-11 튜터 인쇄 시트 project3-apriltag-A4.pdf): tag36h11 ID 30 캔 · 31 페트 · 32 종이팩, 검은 사각 48 mm(흰 여백 포함 60 mm),
# Isaac 과 같은 자리(우리가 정한 수거함 위치)에 붙임. 실물은 bringup picam:=true 여야 /camera/front 가 나옴
BIN_TAGS = {'can': 30, 'pet': 31, 'carton': 32}
TAG_CATEGORY = {i: c for c, i in BIN_TAGS.items()}
TAG_SIZE = 0.048       # m: 인쇄 시트 48 mm(Isaac 은 0.0488, 거리 1.6 % 차이)
# 수거함 확인(12-11 사용자): DOCK 동안 본 태그로 그 칸이 맞는지 확인. 다르면 '이 칸 = 태그 종류'로 기억하고 아직 확인 안 한 다른 칸으로,
# 맞으면 넣음. 태그를 못 보면 waypoints 칸을 믿고 넣음. 기억은 한 회차(명령) 동안 다음 물체에도 씀
TAG_VOTES = 3          # DOCK 동안 이만큼 본 태그 id 를 그 칸의 태그로(가장 많이 본 것)
PI_CAM, PI_CAM_INFO = '/camera/front/image_raw/compressed', '/camera/front/camera_info'
PI_K = (497.38, 497.06, 316.68, 232.57)  # camera_info 가 없을 때(Isaac 은 안 냄): sim/build_robot.py 의 pi_camera fx fy cx cy
TAG_FRESH = 0.5        # 이보다 오래된 태그 · LiDAR 거리는 안 씀(s)
DOCK_V = 0.05          # DOCK 직진 최고 속도(m/s), 뒷벽에 가까워지면 0.01 까지 줄임
UNDOCK_M = 0.30
# SCAN(12-09 사용자): 바퀴로 제자리 회전 대신 observe 자세에서 joint1 만 돌려 이 각들에 멈춰 봄(D435 가로 시야 69°, joint1
# 한계 ±162° -> 바로 뒤 약 36° 는 안 봄, 다른 순찰 점이 메움). 바퀴 회전 중 후보는 영상 · TF 시각이 어긋나 가짜가 많았음(12-09 bag)
SCAN_J1 = [math.radians(a) for a in (-150, -100, -50, 0, 50, 100, 150)]
SWEEP_W = 1.2          # joint1 을 돌리는 속도(rad/s), 한 칸(50°) 약 0.7 s
# 12-10 사용자: GOTO_OBJECT 중 손목 카메라가 물체에 시선 고정(joint1), 가까우면 차체 대신 팔을 돌려 봄
J1_X = -0.080          # base_footprint 에서 joint1 축의 x(m): URDF base_fixed -0.092 + joint1 0.012
GAZE_MAX = math.radians(60)  # 주행 중 시선 고정 joint1 한계: observe 팔(앞 0.3 m)이 차체 옆으로 너무 나가 벽에 닿지 않게
GAZE_DT, GAZE_STEP, GAZE_T = 0.3, math.radians(3), 0.5  # 시선 명령 간격(s) · 이보다 작은 변화는 안 보냄 · 도달 시간(s)
LOOK_MAX = math.radians(90)  # 탐색 중 물체가 STANDOFF + NEAR 안이면 이 각 안에서 팔(joint1)만 돌려 INSPECT
# 12-10 사용자: 수거함 준비 위치는 근처(BIN_NEAR)면 도착, AMCL 오차가 BIN_OK 넘으면 BIN_BACK 뒤로 빠져 한 번 직진 재접근
BIN_NEAR, BIN_OK, BIN_BACK = 0.15, 0.10, 0.30  # m
SETTLE = 0.5           # 로봇 · 팔이 멈추고 이 시간(s)이 지난 뒤의 후보만 셈(Wi-Fi 영상 지연 포함)
LOOK = 0.8             # 각 각에서 후보를 모으는 시간(s), localizer 5 Hz 로 약 4 장
MOVING_V, MOVING_W, MOVING_J = 0.02, 0.10, 0.004  # 이보다 크면 움직임: /odom m/s · rad/s, /joint_states 팔 관절 한 메시지 사이 rad
ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
STALE = 2.0            # 주행 중 /scan 또는 /odom 수신이 끊긴 상태를 허용하는 시간(s)
LOC_XY, LOC_YAW = 0.10, math.radians(8)  # INIT: AMCL 표준편차가 이보다 작아야 위치를 믿고 PATROL
# 12-11 사용자(포기 없음): "끝까지 미션을 수행해야 해" -> 시간으로 포기하지 않음(예전 240 s 뒤 RETURN_HOME, 실물 12-11: 마지막 캔
# 앞을 막자 30 s 만에 blacklisted 후 집으로). 수거 중 실패한 물체는 RETRY_WAIT 뒤 다른 방향 자리에서 다시(retry_later)
T_PROG = math.inf      # 성공적으로 놓기를 완료하지 못한 채 이 시간(s)이 지나면 진행 정체로 판단(inf = 안 함)
RETRY_WAIT = 5.0       # 수거 중 실패한 물체를 다시 가기 전 기다리는 시간(s): 막은 사람 · 물체가 비킬 시간, 그동안 다른 물체 먼저
# 12-11 실물: 직진 끝 제자리 회전에서 벽(LiDAR 0.19~0.21 m)에 차체 뒤 모서리가 닿음. 와플 차체는 base 중심이 앞쪽이라 제자리
# 회전 때 뒤 모서리가 반경 0.24 m(박스 -0.197..+0.069, 반폭 0.133)를 쓸음 -> 이 안에 LiDAR 점이 있으면 돌지 않음
TURN_R = 0.26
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
                 arm_poses=None, nav_timeout=60.0, approach_timeout=20.0, stop_before=None, give_up=None):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.n_objects, self.laps, self.scan_time, self.auto_confirm = objects, laps, scan_time, auto_confirm
        self.arm_poses = arm_poses or {}  # 이름 -> {관절: rad}; 비어 있으면 팔을 제어하지 않음(테스트용)
        self.nav_timeout, self.approach_timeout = nav_timeout, approach_timeout
        self.stop_before = stop_before  # 시험용: 이 상태로 넘어가기 직전에 멈추고 INIT(다음 명령 대기)
        self.give_up = give_up  # 시험용: 수거 중 같은 물체 실패가 이 횟수면 예전처럼 blacklisted(None = 포기 없음, 12-11 사용자)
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
        self.static_map = None  # /map 전체: FSM 주행 중 지도에 없는 점(움직이는 장애물) 구분
        self.create_subscription(OccupancyGrid, '/map', self.on_static_map, LATCHED)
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
        self.grip_pos = self.grip_cur = None  # gripper_left_joint 위치(m) · 전류(effort, A), 잡기 판정용
        self.j4_cur = None  # joint4 전류(A): 선 병 무게 판정(weigh)
        self.redock = False  # PLACE 에서 안 닿아 다시 대는 중(물체 하나에 한 번)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_service(Command, '/mission/command', self.on_command, callback_group=g)
        self.create_service(Command, '/mission/answer', self.on_answer, callback_group=g)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.started, self.waiting, self.initial_sent = threading.Event(), False, False
        self.last_cmd_vel = self.scan_t = self.odom_t = self.joints_t = self.candidates_t = self.moved_t = 0.0
        self.arm_q = {}  # 팔 관절 마지막 위치(움직임 판정)
        self.gaze_t, self.gaze_j1 = 0.0, None  # 시선 고정: 마지막 명령 시각 · joint1
        # DOCK 태그: 파이카메라 영상은 DOCK 동안만 구독(bin_in), 최신 한 장 · 받은 시각 · camera_info 의 fx fy cx cy
        self.front_img, self.front_img_t, self.front_k, self.cam_to_scan = None, 0.0, None, None
        tags = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV 4.7+
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.minMarkerDistanceRate = 0.02  # 기본 0.05 면 흰 테두리 바깥 사각(회색 벽 위)이 태그를 가려 버림(12-11 합성 영상)
            self.detect_tags = cv2.aruco.ArucoDetector(tags, params).detectMarkers
        else:  # 4.6(Ubuntu 패키지)
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.minMarkerDistanceRate = 0.02  # 기본 0.05 면 흰 테두리 바깥 사각(회색 벽 위)이 태그를 가려 버림(12-11 합성 영상)
            self.detect_tags = lambda img: cv2.aruco.detectMarkers(img, tags, parameters=params)
        self.laser, self.odom_xy, self.odom_yaw = None, None, 0.0
        self.nav_error, self.instant_fails = '', 0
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
        self.slot_of, self.slot_cat = {}, {}  # 태그로 확인한 수거함: 종류 -> 칸(waypoints bin_<칸>), 칸 -> 종류
        self.slot, self.dock_tags = None, {}  # 지금 가는 칸, 이번 DOCK 에서 본 태그 id -> 횟수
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

    def drive(self, goal, watch=False, progress=False, near=0.0, gaze=None):
        """Nav2 주행. 목표가 장애물 위면 GOAL_SHIFT 안 빈 칸으로 옮기고(GOAL_MOVED), 1 s 안에 끝난 실패는 원인별로 처리
        (instant_failure). near > 0 이면 그만큼 가까우면 도착(SUCCEEDED). gaze = map (x, y) 면 가는 동안 손목 카메라가 그쪽을 봄.
        목표까지 직선이 비어 있으면(line_free) 먼저 FSM 직진(drive_straight), 막히면 그 자리에서 Nav2 로."""
        gx, gy = goal.pose.position.x, goal.pose.position.y
        if not self.free(gx, gy):
            moved = self.free_near(gx, gy)
            if moved:
                self.fault('GOAL_MOVED', f'({gx:.2f}, {gy:.2f}) in an obstacle -> ({moved[0]:.2f}, {moved[1]:.2f})')
                goal.pose.position.x, goal.pose.position.y = moved
        if self.line_free(goal.pose.position.x, goal.pose.position.y):
            start = self.t()
            result = self.drive_straight(goal, watch, near, gaze)
            self.event(f'straight to ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f}): {result} '
                       f'in {self.t() - start:.1f} s' + ('' if result in ('SUCCEEDED', 'CANDIDATE', 'STALE', 'SHUTDOWN')
                                                         else ' -> Nav2'))
            if result in ('SUCCEEDED', 'CANDIDATE', 'STALE', 'SHUTDOWN'):
                return result
        for attempt in range(2):  # Start occupied 면 뒤로 빠진 뒤 한 번 더(물체를 바로 blacklisted 로 버리지 않게)
            start = self.t()
            result = self.drive_once(goal, watch, progress, near, gaze)
            if result in ('SUCCEEDED', 'CANDIDATE', 'STALE', 'SHUTDOWN') or self.t() - start > INSTANT_S:
                self.instant_fails = 0
                return result
            result = self.instant_failure(result)
            if result == 'STUCK' or 'Start occupied' not in self.nav_error:
                return result
        return result

    def line_free(self, x, y):
        """로봇에서 (x, y) 까지 STRAIGHT_MAX 안이고, 그 직선이 전역 costmap 에서 비어 있음(2.5 cm 간격, 로봇 둘레
        STRAIGHT_SKIP 은 뺌). costmap · TF 가 없으면(가짜 환경) False = Nav2."""
        r = self.robot()
        if r is None or self.costmap is None:
            return False
        d = math.hypot(x - r[0], y - r[1])
        if d > STRAIGHT_MAX:
            return False
        n = max(1, int(d / 0.025))
        return all(self.free(r[0] + (x - r[0]) * k / n, r[1] + (y - r[1]) * k / n)
                   for k in range(n + 1) if d * k / n >= STRAIGHT_SKIP)

    def ahead_blocked(self, limit):
        """차체 폭(±STRAIGHT_HALF) 앞, 범퍼에서 limit m 안에 LiDAR 점이 있음."""
        s = self.laser
        if s is None:
            return False
        for i, r in enumerate(s.ranges):
            if s.range_min < r < s.range_max:
                a = s.angle_min + i * s.angle_increment
                x, y = r * math.cos(a), r * math.sin(a)
                if SCAN_FRONT < x < SCAN_FRONT + limit and abs(y) < STRAIGHT_HALF:
                    return True
        return False

    def turn_clear(self):
        """제자리 회전해도 차체가 안 닿음: base_footprint 에서 TURN_R 안에 LiDAR 점이 없음(몸체 안 0.12 m 미만 점은 뺌)."""
        s = self.laser
        if s is None:
            return False
        for i, r in enumerate(s.ranges):
            if 0.12 < r < s.range_max:
                a = s.angle_min + i * s.angle_increment
                if math.hypot(r * math.cos(a) + SCAN_X, r * math.sin(a)) < TURN_R:
                    return False
        return True

    def obstacle_points(self):
        """(develop) base_footprint 의 (x, y, 반지름): LiDAR 점(0.6 m 안, 반지름 0) + 3 번 넘게 본 물체(OBJECT_R). 지금 footprint 안에 있는
        것은 뺌(팔 받침 같은 몸체 반사 · 이미 겹친 것: 넣으면 어느 쪽으로도 못 움직임)."""
        pts = []
        s = self.laser
        if s is not None:
            for i, rng in enumerate(s.ranges):
                if s.range_min < rng < min(s.range_max, 0.6):
                    a = s.angle_min + i * s.angle_increment
                    pts.append((rng * math.cos(a) + SCAN_X, rng * math.sin(a), 0.0))  # base_scan 은 2.1 cm 뒤
        r = self.robot()
        if r is not None:
            c, sn = math.cos(r[2]), math.sin(r[2])
            with self.obj_lock:
                objs = [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS]
            for ox, oy in objs:
                dx, dy = ox - r[0], oy - r[1]
                pts.append((c * dx + sn * dy, -sn * dx + c * dy, OBJECT_R))
        return [p for p in pts if not in_foot(p[0], p[1], p[2])]

    def turn_clear_by(self, pts, deg):
        """(develop 의 turn_clear) 제자리에서 deg 만큼 도는 동안(5° 마다) footprint 가 pts 에 닿지 않으면 True.
        turn_clear(우리 것)는 방향 없이 차체 둘레 원(TURN_R)만 봄: 이것은 실제로 도는 각만 봐서 덜 보수적."""
        steps = [math.radians(a) for a in range(0, deg, 5 if deg > 0 else -5)] + [math.radians(deg)]
        for a in steps:
            c, sn = math.cos(a), math.sin(a)
            for x, y, rad in pts:  # 로봇이 a 돌면 점은 로봇 좌표에서 -a 돈 자리
                if in_foot(c * x + sn * y, -sn * x + c * y, rad + TURN_MARGIN):
                    return False
        return True

    def on_static_map(self, msg):
        self.map_info = msg.info
        self.static_map = (msg.info, np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width))

    def known_point(self, mx, my):
        """map 점이 아는 것: 수거함 구역(BIN_ZONE) 또는 지도 벽 칸에서 MAP_TOL 안."""
        (x0, x1), (y0, y1) = BIN_ZONE
        if x0 < mx < x1 and y0 < my < y1:
            return True
        info, grid = self.static_map
        res = info.resolution
        c, r = int((mx - info.origin.position.x) / res), int((my - info.origin.position.y) / res)
        n = int(math.ceil(MAP_TOL / res))
        win = grid[max(r - n, 0):r + n + 1, max(c - n, 0):c + n + 1]
        return win.size == 0 or bool((win > 50).any())  # 지도 밖도 아는 것(벽 바깥)

    def dyn_gap(self, back=False, reach=0.45):
        """진행 방향(앞, back 이면 뒤) 차체 폭 안 reach 안에 있는 '아는 것'이 아닌 LiDAR 점까지 차체 끝에서 거리(m). 없으면 inf.
        지도 · 위치 · 스캔이 없으면 inf(검사 안 함)."""
        s, r = self.laser, self.robot()
        if s is None or r is None or self.static_map is None:
            return math.inf
        c, sn = math.cos(r[2]), math.sin(r[2])
        best = math.inf
        for i, rng in enumerate(s.ranges):
            if not max(s.range_min, 0.12) < rng < min(s.range_max, 1.0):
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = rng * math.cos(a) + SCAN_X, rng * math.sin(a)
            gap = (FOOT[0] - x) if back else (x - FOOT[1])
            if not 0.0 < gap < min(reach, best) or abs(y) > FOOT[2] + 0.02:
                continue
            if not self.known_point(r[0] + c * x - sn * y, r[1] + sn * x + c * y):
                best = gap
        return best

    def dyn_hold(self, back, hold, what):
        """FSM 주행 루프 안에서: 진행 방향에 움직이는 장애물이 DYN_STOP 안이면 바퀴 0 으로 기다림.
        돌려줌 (hold: 기다리기 시작한 시각 또는 None, 그만둘지). DYN_WAIT 넘게 안 비키면 그만둠(fault DYN_BLOCKED)."""
        d = self.dyn_gap(back)
        if d >= DYN_STOP:
            if hold is not None:
                self.event(f'{what}: way clear again after {self.t() - hold:.1f} s')
            return None, False
        self.drive_twist(0, 0)
        if hold is None:
            self.event(f'{what}: something not on the map {d:.2f} m {"behind" if back else "ahead"}: wait up to {DYN_WAIT:.0f} s')
            return self.t(), False
        if self.t() - hold > DYN_WAIT:
            self.fault('DYN_BLOCKED', f'{what}: still blocked {d:.2f} m {"behind" if back else "ahead"} after {DYN_WAIT:.0f} s')
            return hold, True
        return hold, False

    def creep(self, dist):
        """(develop) FSM 직접 직진(+) · 후진(-) dist m, 0.05 m/s, odom 기준(거리에 맞춘 시간 + 2 s 안). 움직이는 장애물이
        DYN_WAIT 넘게 안 비키면 False(멈춘 자리)."""
        if not self.take_wheels():
            return False
        start, end, hold = self.odom_xy, self.t() + abs(dist) / 0.05 + 2.0, None
        try:
            while rclpy.ok() and start and self.t() < end and not self.stale():
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= abs(dist):
                    break
                hold, quit_ = self.dyn_hold(dist < 0, hold, 'creep')
                if quit_:
                    return False
                if hold is not None:  # 기다리는 동안은 시간에서 뺌
                    end += 0.05
                    time.sleep(0.05)
                    continue
                self.drive_twist(math.copysign(0.05, dist), 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return True

    def drive_straight(self, goal, watch=False, near=0.0, gaze=None):
        """FSM 직접 주행: 목표 쪽으로 제자리 회전 -> 직진(AMCL 로 방향 보정, 가감속) -> 목표 방향으로 회전(순찰 watch 는 안 함).
        SUCCEEDED, CANDIDATE, STALE, SHUTDOWN 또는 Nav2 로 넘길 이유(BLOCKED, OFF_LINE, TIMEOUT, NO_WHEELS, NO_TF)."""
        gx, gy, yaw = goal.pose.position.x, goal.pose.position.y, yaw_of(goal.pose.orientation)
        if not self.take_wheels():
            return 'NO_WHEELS'
        r = self.robot()
        if r is None:
            return 'NO_TF'
        # 직진은 MPPI 처럼 목표 앞에서 머뭇거리지 않으므로 3 cm 까지(near 는 순찰 watch 에만: 정확할 필요 없음)
        stop_at, d = max(near, 0.03) if watch else 0.03, math.hypot(gx - r[0], gy - r[1])
        self.track, self.hits = None, 0
        if d > stop_at:
            err = math.remainder(math.atan2(gy - r[1], gx - r[0]) - r[2], 2 * math.pi)
            if abs(err) > math.radians(5):
                if not self.turn_clear():  # 좁아서 제자리 회전 못 함: Nav2(회전 shim 이 footprint 를 봄)
                    return 'TIGHT'
                if not self.turn_by(err, w=STRAIGHT_W, settle=False):
                    return 'NO_WHEELS'
            v, end, check_t = 0.0, self.t() + d / 0.08 + 10.0, self.t()
            try:
                while True:
                    if not rclpy.ok():
                        return 'SHUTDOWN'
                    if self.stale():
                        return 'STALE'
                    r = self.robot()
                    if r is None:
                        return 'NO_TF'
                    d = math.hypot(gx - r[0], gy - r[1])
                    if d < stop_at or (gx - r[0]) * math.cos(r[2]) + (gy - r[1]) * math.sin(r[2]) < 0.01:
                        break  # 도착 또는 지나침
                    if self.t() > end:
                        return 'TIMEOUT'
                    err = math.remainder(math.atan2(gy - r[1], gx - r[0]) - r[2], 2 * math.pi)
                    if abs(err) > 0.6 and d > 0.10:  # AMCL 이 튀었거나 밀림: Nav2 로
                        return 'OFF_LINE'
                    if self.ahead_blocked(min(STRAIGHT_STOP, d + 0.05)):
                        return 'BLOCKED'
                    if self.t() - check_t > 0.5:  # 새로 본 물체 · 깊이 장애물이 전역 costmap 에 들어왔는지
                        check_t = self.t()
                        if not self.line_free(gx, gy):
                            return 'BLOCKED'
                    if watch and not self.stalled() and self.watch_candidates():
                        return 'CANDIDATE'
                    if gaze:
                        self.gaze(*gaze)
                    v = min(STRAIGHT_V, 0.05 + 0.8 * d, v + STRAIGHT_A * 0.05)
                    self.drive_twist(v, max(-0.6, min(0.6, 1.5 * err)))
                    time.sleep(0.05)
            finally:
                self.drive_twist(0, 0)
        r = self.robot()
        if not watch and r is not None:
            err = math.remainder(yaw - r[2], 2 * math.pi)
            if abs(err) > math.radians(8):
                if self.turn_clear():
                    self.turn_by(err, w=STRAIGHT_W, settle=False)
                else:  # 도착은 했으니 방향만 못 맞춤(INSPECT · GOTO 는 팔 joint1 로 봄)
                    self.event(f'straight: no room to turn {math.degrees(err):.0f} deg (something within {TURN_R} m), staying')
        return 'SUCCEEDED'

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
        start, end, hold = self.odom_xy, self.t() + 5.0, None
        try:
            while rclpy.ok() and start and self.t() < end and not self.stale():
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= dist:
                    break
                hold, quit_ = self.dyn_hold(True, hold, 'back off')
                if quit_:
                    break
                if hold is not None:
                    end += 0.05
                    time.sleep(0.05)
                    continue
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

    def drive_once(self, goal, watch=False, progress=False, near=0.0, gaze=None):
        """SUCCEEDED, CANDIDATE(감시 중 새 후보가 확인되어 목표 취소), STALE, TIMEOUT, NO_PROGRESS(progress=True 이고
        NO_PROGRESS_S 동안 목표까지 거리가 NO_PROGRESS_M 도 안 줆) 또는 Nav2의 결과를 반환."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = self.t() + self.nav_timeout
        self.track, self.hits = None, 0
        best, best_t = math.inf, self.t()
        self.nav_error = ''
        while not self.nav_result.done():
            if gaze:
                self.gaze(*gaze)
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

    def move_joints(self, joints, label):
        """이름 없는 팔 자세로 ARM_TIME 동안 이동(기다림). 실패하면 fault ARM_FAILED."""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            self.fault('ARM_FAILED', 'no arm_controller')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [self.point(joints.values())]
        self.arm_at = None
        if not self.trajectory(self.arm, goal):
            self.fault('ARM_FAILED', f'{label} not reached')
            return False
        return True

    def bearing_j1(self, gx, gy):
        """map (gx, gy) 를 손목 카메라가 정면으로 보는 joint1(rad, joint1 축 기준 방위). TF 가 없으면 None."""
        r = self.robot()
        if r is None:
            return None
        c, s = math.cos(r[2]), math.sin(r[2])
        bx, by = c * (gx - r[0]) + s * (gy - r[1]), -s * (gx - r[0]) + c * (gy - r[1])
        return math.atan2(by, bx - J1_X)

    def gaze(self, gx, gy):
        """주행 중 시선 고정: observe 자세에서 joint1 만 물체 쪽으로(GAZE_MAX 안). 결과를 기다리지 않고 GAZE_DT 마다 목표만 보냄."""
        pose = self.arm_poses.get('observe')
        if not pose or self.t() - self.gaze_t < GAZE_DT:
            return
        j1 = self.bearing_j1(gx, gy)
        if j1 is None:
            return
        j1 = max(-GAZE_MAX, min(GAZE_MAX, j1))
        self.gaze_t = self.t()
        if self.gaze_j1 is not None and abs(j1 - self.gaze_j1) < GAZE_STEP:
            return
        joints = dict(pose, joint1=j1)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [self.point(joints.values(), GAZE_T)]
        self.arm.send_goal_async(goal)
        self.gaze_j1, self.arm_at = j1, None  # 이름 있는 자세가 아님: 다음 move_arm 이 다시 보냄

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
        if self.next_unseen():  # 정지 상태에서 3 번 넘게 본 미확인 자리부터 확인(12-09 1209_9: 종이팩이 흰색 seen 으로 끝까지 남음)
            return 'GOTO_OBJECT'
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
        """수거할 것: 종류를 아는 found + 다시 갈 retry(종류 모름) + 3 번 넘게 봤지만 INSPECT 안 한 자리."""
        return [(o['x'], o['y']) for o in self.memory if o['status'] in ('found', 'retry')] + self.unhandled()

    def retry_later(self, why):
        """12-11 사용자(포기 없음): 수거 중 실패한 goal 을 blacklisted 로 버리지 않음. 종류를 알면 found, 모르면 retry 로 두고
        tries +1 · RETRY_WAIT 뒤에(next_target 이 안 기다린 · 덜 실패한 물체를 먼저), 다음엔 다른 방향 자리(standoff)로.
        --give-up(시험용) 번 실패하면 예전처럼 blacklisted."""
        o = self.known(*self.goal)
        if o is None:
            self.memory.append(dict(x=self.goal[0], y=self.goal[1], category=self.category or '', status='found'))
            o = self.memory[-1]
        tries = o.get('tries', 0) + 1
        if self.give_up is not None and tries >= self.give_up:
            self.remember(*self.goal, o['category'], 'blacklisted')
            return 'PATROL'
        o.update(status='found' if o['category'] in CATEGORIES else 'retry', tries=tries, after=self.t() + RETRY_WAIT)
        self.event(f"retry later ({o['x']:.2f}, {o['y']:.2f}) {o['category'] or '?'}: {why} (failed {tries} times)")
        self.publish_memory()
        return 'PATROL'

    def unhandled(self):
        """3 번 넘게 본 물체 중 아직 INSPECT 하지 않은 것(기억 memory 에 없는 것). 로봇 NEARBY_R 안이면 1 번만 봤어도 넣음
        (이번 회차 dismissed 자리는 빼고)."""
        r = self.robot()
        def nearby(o):
            return (r is not None and math.hypot(o['x'] - r[0], o['y'] - r[1]) < NEARBY_R
                    and all(math.hypot(o['x'] - x, o['y'] - y) >= VERIFY_R for x, y in self.dismissed))
        with self.obj_lock:
            return [(o['x'], o['y']) for o in self.seen_objects
                    if (o['hits'] >= SEEN_HITS or nearby(o)) and not self.known(o['x'], o['y'])]

    def next_target(self):
        """미처리 물체를 goal 로: 덜 실패한 것 -> 가까운 것. 실패해서 기다리는 중(after)인 것뿐이면 그때까지 기다림. 없으면 False."""
        left = self.todo()
        if not left:
            return False
        r = self.robot() or (0.0, 0.0, 0.0)
        def info(p):
            o = self.known(*p)
            return (o or {}).get('tries', 0), (o or {}).get('after', 0.0)
        ready = [p for p in left if info(p)[1] <= self.t()]
        if not ready:  # 다 방금 실패: 가장 먼저 풀리는 것까지 기다림(막은 것이 비킬 시간)
            wait = min(info(p)[1] for p in left) - self.t()
            self.event(f'every object left failed just now: waiting {wait:.0f} s before trying again')
            time.sleep(max(0.0, wait))
            ready = left
        self.goal = min(ready, key=lambda p: (info(p)[0], math.hypot(p[0] - r[0], p[1] - r[1])))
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
        turns = (0, 45, -45, 90, -90, 135, -135)
        if axis is not None:  # 축 방향 중 지금 방향에 가까운 쪽, 막히면 반대쪽 끝, 그다음 ±20°
            heading = axis if abs(math.remainder(axis - heading, 2 * math.pi)) <= math.pi / 2 else axis + math.pi
            turns = (0, 180, 20, -20, 160, -160)
        if axis is not None:  # 축 방향 자리가 다 막혀 있으면 아무 방향(가로로 잡히더라도 가 보는 편이 나음)
            turns = turns + (45, -45, 90, -90, 135, -135)
        o = self.known(gx, gy)  # 12-11: 전에 실패한 물체는 다른 방향 자리부터(같은 막힌 길로 또 가지 않게)
        k = (o or {}).get('tries', 0) % len(turns)
        for turn in turns[k:] + turns[:k]:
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
        if self.surveying and 'observe' in self.arm_poses and math.hypot(gx - r[0], gy - r[1]) < STANDOFF + NEAR:
            # 12-10 사용자: 이미 가까우면 차체를 물체 정면으로 돌리지 않고 팔(joint1)을 돌려 내려다봄(탐색 = 판별만)
            j1 = self.bearing_j1(gx, gy)
            if j1 is not None and abs(j1) <= LOOK_MAX and self.turn_wrist(self.arm_poses['observe'], j1):
                self.event(f'object ({gx:.2f}, {gy:.2f}) close: looking with joint1 {math.degrees(j1):.0f} deg')
                return self.arrived()
        axis = self.lying_axis(gx, gy)
        aligned = axis is None or abs(math.remainder(heading - axis, math.pi)) < math.radians(LYING_TOL)
        if aligned and math.hypot(gx - r[0], gy - r[1]) < STANDOFF + NEAR:  # 이미 충분히 가까움: 후보 쪽으로만 회전
            if abs(math.remainder(heading - r[2], 2 * math.pi)) < math.radians(10):
                return self.arrived()
            sx, sy = r[0], r[1]
        else:
            sx, sy, heading = self.standoff(gx, gy, heading)
        self.gaze_j1 = None
        result = self.drive(self.pose(sx, sy, heading), progress=True, near=GOTO_NEAR, gaze=(gx, gy))
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        if result != 'SUCCEEDED':
            # 12-10 사용자: 다가가지 못하면 팔을 patrol 로 들어(바닥 0.15~0.94 m) 보이면 그 자리에서 INSPECT.
            # 12-11: 탐색 중만(수거 중에 걸리면 누운 물체의 축 정렬 없이 APPROACH -> 가로로 잡아 PICK 두 번 실패)
            # 가다가 막힌 경우만(REJECTED 등 Nav2 가 목표를 못 받은 경우는 제자리에서 같은 물체를 되풀이해 봄: 12-10 Isaac)
            if (self.surveying and result in ('NO_PROGRESS', 'TIMEOUT', 'ABORTED') and 'patrol' in self.arm_poses
                    and self.move_arm('patrol') and self.in_view(gx, gy)):
                self.event(f'goto object {result}: inspecting ({gx:.2f}, {gy:.2f}) from here with the arm up')
                return self.arrived()
            self.fault('NAV_FAILED', f'goto object {result}')
            if not self.surveying:  # 12-11 사용자: 수거 중엔 포기 없음(탐색은 다음 바퀴에 blacklisted 자리를 다시 봄)
                return self.retry_later(f'goto {result}')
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

    def turn_by(self, angle, w=0.4, settle=True):
        """FSM 직접 제자리 회전(odom yaw 기준). 바퀴를 못 넘겨받으면 안 돎. settle 이면 멈춘 뒤 SETTLE 기다림(영상 갱신)."""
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
        if settle:
            time.sleep(SETTLE)  # 영상 · 후보가 멈춘 상태로 갱신될 시간
        return True

    def confirm(self):
        if self.auto_confirm:
            self.pick_tries = 0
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
            return 'APPROACH'
        self.remember(*self.goal, self.category, 'skipped')  # no 와 redirect: 이 물체만 건너뜀(남은 순서는 그대로)
        return 'PATROL'

    def approach(self):
        # x 자세에서 접근(시연 시작 자세와 같아 PICK 전에 팔을 안 옮김), 그리퍼 완전히 엶
        if not self.move_arm('observe') or not self.open_gripper() or not self.take_wheels():  # 실패 -> 나중에 다시, PATROL
            return self.retry_later('approach: arm or wheels not ready')
        end = self.t() + self.approach_timeout
        try:
            while rclpy.ok():
                if self.stale():
                    return self.halt('STALE')
                if self.t() > end:
                    self.fault('APPROACH_TIMEOUT')
                    return self.retry_later('approach timeout')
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
                if abs(x - PICK_X) < APPROACH_TOL and abs(bearing) < 0.05:
                    return 'PICK'
                w = max(-0.5, min(0.5, 2.0 * bearing))
                v = max(-0.05, min(APPROACH_V, 1.0 * (x - PICK_X))) if abs(bearing) < 0.2 else 0.0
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
                self.bin_tries, self.redock = 0, False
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
        self.move_arm('observe')
        return self.retry_later(f'pick failed twice ({msg})')  # 다른 방향 자리에서 다시 정렬 · 접근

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
        if not self.trajectory(self.arm, goal, WEIGH_MOVE_S):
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
        선 페트병을 목에 걸쳐 들면 손가락이 닿지 않아 전류 0 → weigh_grasp."""
        if self.grip_cur is None:
            return self.grip_pos is not None and self.grip_pos > GRIPPER_SHUT + GRASP_MARGIN
        return self.grip_cur >= thr

    def grip_state(self):
        pos = 'no gripper' if self.grip_pos is None else f'{self.grip_pos * 1000:.1f} mm'
        return f'gripper {pos}, {self.grip_cur} A'

    def bin_slot(self, category):
        """넣으러 갈 칸: 태그로 확인한 칸 -> 이름이 같은 칸(다른 종류로 확인되지 않았으면) -> 아직 확인 안 한 다른 칸. 없으면 None."""
        if category in self.slot_of:
            return self.slot_of[category]
        if category in self.bins and category not in self.slot_cat:
            return category
        return next((k for k in self.bins if k in BIN_TAGS and k not in self.slot_cat), None)

    def nav_to_bin(self):
        self.slot = self.bin_slot(self.category)
        if self.slot is None:
            self.fault('NO_BIN', f'no bin_{self.category} waypoint' if not self.slot_cat
                       else f'no unchecked bin left for {self.category} (tags: {self.slot_cat})')
            return 'PUT_DOWN'
        if self.slot != self.category:
            self.event(f'{self.category}: going to bin_{self.slot} (tags so far: {self.slot_cat})')
        if not self.move_arm('carry'):
            return 'INIT'
        sx, sy, yaw = self.bin_staging(self.slot)
        result = self.drive(self.pose(sx, sy, yaw), near=BIN_NEAR)
        if result == 'SUCCEEDED':
            r = self.robot()
            if r is not None and math.hypot(sx - r[0], sy - r[1]) > BIN_OK:  # 한 번만: 뒤로 빠져 수거함 방향으로 직진 재접근
                self.event(f'bin_{self.slot}: {math.hypot(sx - r[0], sy - r[1]):.2f} m off -> back off and come in straight')
                back = self.pose(sx - BIN_BACK * math.cos(yaw), sy - BIN_BACK * math.sin(yaw), yaw)
                if self.drive(back, near=0.08) == 'SUCCEEDED':
                    self.bin_straight(sx, sy, yaw)
            return 'DOCK'
        if result in ('STALE', 'STUCK'):
            return self.halt(result)
        self.bin_tries += 1
        self.fault('NAV_FAILED', f'bin {result}')
        return 'NAV_TO_BIN' if self.bin_tries < 2 else 'PUT_DOWN'

    def bin_straight(self, sx, sy, yaw):
        """재접근: 준비 위치 뒤에서 FSM 직접 주행으로 준비 위치까지. 준비 위치 0.15 m 너머 점을 향해 가며(AMCL) 옆 오차를 줄이고,
        수거함 방향 거리가 0.02 m 안이면 멈춤. 도착하면 True."""
        if not self.take_wheels():
            return False
        ax, ay = sx + 0.15 * math.cos(yaw), sy + 0.15 * math.sin(yaw)
        end = self.t() + 15.0
        try:
            while rclpy.ok() and self.t() < end and not self.stale():
                r = self.robot()
                if r is None:
                    return False
                if (sx - r[0]) * math.cos(yaw) + (sy - r[1]) * math.sin(yaw) < 0.02:
                    return True
                err = math.remainder(math.atan2(ay - r[1], ax - r[0]) - r[2], 2 * math.pi)
                self.drive_twist(0.05, max(-0.4, min(0.4, 1.5 * err)))
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return False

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
        if self.move_arm('drop'):  # drop = VLA 가 집은 자세 그대로 바닥에(look 은 로봇 위판 위라 물체가 로봇 위에 떨어짐, develop 12-10)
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
        if self.give_up is not None:  # 시험용: 예전처럼 place_failed 로 끝
            self.remember(*self.goal, self.category, 'place_failed')
            return 'PATROL'
        # 12-11 사용자(포기 없음): 내려놓은 물체도 다시 집어 수거함으로(found + tries)
        return self.retry_later('put down instead of the bin')

    def dock(self):
        # 직진할 방향: (DROP_X, 준비 위치 y ± DOCK_AIM_Y 안으로 당긴 로봇 y). 준비 위치 근처(BIN_NEAR)에서 도착 처리하므로 옆으로
        # 어긋날 수 있음: 그대로 정면 직진하면 옆 칸 앞에 섬(develop 1210_3). 칸 정면 줄 · 다시 대기면 칸 가운데를 봄(develop 12-10)
        r = self.robot()
        cy = sum(BIN_INSIDE[self.slot]) / 2 if self.slot in BIN_INSIDE else None
        entered = False
        # 측면 주차: 칸 정면 줄 · 칸 가운데 보기 없이 준비 위치 y 그대로 똑바로. 팔이 안 닿아 다시 댈 때(redock)만 칸 가운데를 봄
        # (check_fsm 7: 준비 위치 0.15 m 옆에 서서 측면 주차가 0.31 m, 같은 방향으로 다시 대도 안 닿음)
        side = self.slot in SIDE_PARK and not self.redock
        if r is not None and cy is not None and abs(self.bins[self.slot][1] - cy) > BIN_ENTRY_DY and not self.redock \
                and not side:
            entered = self.enter_bin_line(cy)
            r = self.robot()
        if r is not None:
            sy = self.bins[self.slot][1]
            ay = min(max(r[1], sy - DOCK_AIM_Y), sy + DOCK_AIM_Y)
            if side:
                ay = sy
            elif (self.redock or entered) and cy is not None:  # 칸 가운데를 봄(캔 준비 위치 y 0.70 은 칸 가운데 0.50 에서 0.20 옆)
                ay = cy
            err = math.remainder(math.atan2(ay - r[1], max(DROP_X - r[0], 0.05)) - r[2], 2 * math.pi)
            if abs(err) > math.radians(3):
                self.turn_by(err, w=0.25)
        result = self.bin_in(use_tag=not side)  # 측면 주차: 칸 태그는 뒷벽 거리라 앞의 칸막이와 다름 -> LiDAR · odom 만(확인은 함)
        if result == 'stale':
            return self.halt('STALE')
        if result == 'blocked':  # 움직이는 장애물이 안 비킴: 빠져서 Nav2 로 다시(돌아감), 실패로 세지 않음
            self.back_off(0.15)
            self.redock = False
            return 'NAV_TO_BIN'
        if result != 'ok':
            return 'PUT_DOWN'
        return self.check_bin_tag()

    def check_bin_tag(self):
        """DOCK 끝: 이번 DOCK 에서 가장 많이 본 태그(TAG_VOTES 번 이상)로 칸 확인. 맞음 · 못 봄 -> PLACE, 다름 -> 기억하고
        아직 확인 안 한 다른 칸으로(NAV_TO_BIN), 갈 칸이 없으면 PUT_DOWN(다시 집으러 옴)."""
        votes = {i: n for i, n in self.dock_tags.items() if i in TAG_CATEGORY and n >= TAG_VOTES}
        if not votes:
            self.event(f'bin_{self.slot}: no tag seen ({self.dock_tags}) -> trust the waypoint, drop {self.category}')
            return 'PLACE'
        seen = TAG_CATEGORY[max(votes, key=votes.get)]
        self.slot_cat[self.slot], self.slot_of[seen] = seen, self.slot
        if seen == self.category:
            self.event(f'bin_{self.slot}: tag {BIN_TAGS[seen]} = {seen}, matches -> drop')
            return 'PLACE'
        nxt = self.bin_slot(self.category)
        self.fault('BIN_TAG_MISMATCH', f'bin_{self.slot} has tag {BIN_TAGS[seen]} ({seen}), not {self.category}: '
                                       + (f'remembered, try bin_{nxt}' if nxt else 'no unchecked bin left -> put down'))
        if nxt is None:
            return 'PUT_DOWN'
        if self.bin_out() == 'stale':  # 칸에서 똑바로 빠진 뒤 다른 칸으로
            return self.halt('STALE')
        self.bin_tries, self.redock = 0, False
        return 'NAV_TO_BIN'

    def enter_bin_line(self, cy):
        """준비 위치가 칸 가운데에서 벗어난 수거함(캔: I1 벽 때문에 y 0.70, 칸 가운데 0.50): Nav2 대신 FSM 이 칸 정면 줄의
        (BIN_ENTRY_X, cy) 로 돌아 직진(develop 12-10: I1 과 캔 칸 사이 0.47 m 통로는 inflation 때문에 MPPI 가 못 들어감). 실제 LiDAR ·
        기억한 물체로 돌 자리 · 앞을 보고, 막히면 덜 감. 그다음 dock() 이 칸 가운데로 돌아 정면 도킹. 들어갔으면 True."""
        r = self.robot()
        dx, dy = BIN_ENTRY_X - r[0], cy - r[1]
        dist = math.hypot(dx, dy)
        if dist < 0.03:
            return True
        turn = math.remainder(math.atan2(dy, dx) - r[2], 2 * math.pi)
        if abs(turn) > math.radians(3):
            if not self.turn_clear_by(self.obstacle_points(), round(math.degrees(turn))):
                self.fault('BIN_ENTRY_BLOCKED', f'no room to turn {math.degrees(turn):.0f} deg toward ({BIN_ENTRY_X:.2f}, {cy:.2f})')
                return False
            self.turn_by(turn, w=0.3)
        free = min((x - rad - FOOT[1] for x, y, rad in self.obstacle_points()
                    if x > FOOT[1] and abs(y) < FOOT[2] + rad), default=math.inf)
        go = min(dist, free - 0.03)
        self.event(f'bin_{self.slot}: FSM into the bin line ({BIN_ENTRY_X:.2f}, {cy:.2f}): {go:.2f} of {dist:.2f} m')
        if go > 0.02 and not self.creep(go):  # 움직이는 장애물이 안 비킴: 칸 정면 줄 못 들어감
            return False
        return go >= dist - 0.03

    def bin_in(self, use_tag=True):
        """FSM 직접 직진, 남은 거리가 0 이 될 때까지(DOCK, 팔이 닿는지는 PLACE 가 봄). ok | stale | failed.
        남은 거리: 범퍼에서 로봇 폭 안 가장 가까운 LiDAR 점까지 - DOCK_GAP(develop, 칸막이 앞에서도 멈춤)과 칸 태그(파이카메라,
        거리만: 태그 쪽으로 돌지 않음)의 뒷벽 거리 - DOCK_WALL 중 작은 것 -> 둘 다 없으면 마지막으로 잰 값 - 그 뒤 odom 으로 간 거리
        (12-10 Isaac: LiDAR 가 0.4 m 안에서 안 보여 DOCK_FAILED)."""
        if not self.take_wheels():
            return 'failed'
        self.front_img = None
        subs = [self.create_subscription(CompressedImage, PI_CAM, self.on_front_image, qos_profile_sensor_data),
                self.create_subscription(CameraInfo, PI_CAM_INFO, self.on_front_info, qos_profile_sensor_data)]
        last, used = None, set()  # last = (잰 남은 거리, 그때 odom xy)
        self.dock_tags = {}
        stall = None  # (시각, odom xy): 마지막으로 DOCK_STALL_M 넘게 움직인 때
        hold = None  # 움직이는 장애물 때문에 기다리기 시작한 시각
        start = self.t()
        end = start + 20.0
        try:
            while rclpy.ok():
                if self.stale():
                    return 'stale'
                hold, quit_ = self.dyn_hold(False, hold, f'DOCK bin_{self.slot}')
                if quit_:
                    return 'blocked'
                if hold is not None:  # 기다리는 동안: 시간 · 정체 판정 멈춤
                    end += 0.05
                    stall = None
                    time.sleep(0.05)
                    continue
                tag, gap = self.bin_tag(), self.front_gap()
                if tag is not None:
                    self.dock_tags[tag[2]] = self.dock_tags.get(tag[2], 0) + 1
                    if not use_tag:
                        tag = None
                seen = {}
                if math.isfinite(gap):
                    seen['lidar'] = gap - DOCK_GAP
                if tag is not None:
                    seen['tag'] = tag[0] - DOCK_WALL
                if last is not None and self.odom_xy:  # 남은 거리는 줄기만 함(Isaac: 가까운 것이 안 보이면 먼 점이 남음)
                    seen['odom'] = last[0] - math.hypot(self.odom_xy[0] - last[1][0], self.odom_xy[1] - last[1][1])
                if seen:
                    src = min(seen, key=seen.get)
                    left = seen[src]
                    last = (left, self.odom_xy)
                else:
                    left, src = None, None
                if src:
                    used.add(src)
                if left is not None and left <= 0.005:
                    self.event(f'DOCK bin_{self.slot}: {left + DOCK_GAP:.3f} m bumper gap by {src} (used {sorted(used)}, '
                               f'tags {self.dock_tags})')
                    return 'ok'
                if self.t() > end or (left is None and self.t() - start > 3.0):
                    self.fault('DOCK_FAILED', f'bin {"unseen" if left is None else f"still {left:.2f} m away"} '
                                              f'(tag / LiDAR / odom used: {sorted(used)})')
                    return 'failed'
                if self.odom_xy and (stall is None or math.hypot(self.odom_xy[0] - stall[1][0],
                                                                 self.odom_xy[1] - stall[1][1]) > DOCK_STALL_M):
                    stall = (self.t(), self.odom_xy)
                elif stall and left is not None and self.t() - stall[0] > DOCK_STALL_S:  # 밀어도 안 나감 = 이미 닿음
                    self.fault('DOCK_STALLED', f'bin_{self.slot}: no progress for {DOCK_STALL_S:.1f} s at {left:.3f} m '
                                               f'left by {src} (used {sorted(used)}): touching, stop and place')
                    return 'ok'
                v = 0.0 if left is None else max(0.01, min(DOCK_V, 0.5 * left))
                self.drive_twist(v, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
            for s in subs:
                self.destroy_subscription(s)
        return 'failed'

    def front_gap(self):
        """앞 범퍼(base_footprint x BUMPER)에서 로봇 폭(±0.17 m) 안 가장 가까운 LiDAR 점까지 거리(m). 없으면 inf.
        지도가 있으면 지도 벽 · 수거함 구역의 점만(known_point)."""
        s = self.laser
        if s is None:
            return math.inf
        r = self.robot() if self.static_map is not None else None
        c, sn = (math.cos(r[2]), math.sin(r[2])) if r is not None else (1.0, 0.0)
        best = math.inf
        for i, rng in enumerate(s.ranges):
            if not s.range_min < rng < s.range_max:
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = rng * math.cos(a) + SCAN_X, rng * math.sin(a)  # base_scan 은 base_footprint 뒤 2.1 cm
            if x > BUMPER and abs(y) < 0.17 and x - BUMPER < best:
                if r is not None and not self.known_point(r[0] + c * x - sn * y, r[1] + sn * x + c * y):
                    continue  # 지도 · 수거함이 아닌 점(움직이는 장애물): 수거함으로 착각해 그 앞에 서지 않음(dyn_hold 가 기다림)
                best = x - BUMPER
        return best

    def on_front_image(self, msg):
        self.front_img, self.front_img_t = msg, self.t()

    def on_front_info(self, msg):
        if msg.k[0] > 0:
            self.front_k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def bin_tag(self):
        """파이카메라 최신 영상(TAG_FRESH 안)에서 수거함 태그(BIN_TAGS) 중 화면 가운데에 가장 가까운 것의 base_scan 좌표와 id
        (x 앞, y 왼쪽, id), 없으면 None. 어느 칸인지는 id 로(check_bin_tag)."""
        msg = self.front_img
        if msg is None or self.t() - self.front_img_t > TAG_FRESH:
            return None
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            return None
        corners, ids, _ = self.detect_tags(img)
        ours = [k for k, i in enumerate(ids.ravel()) if i in TAG_CATEGORY] if ids is not None else []
        if not ours:
            return None
        k = min(ours, key=lambda k: abs(corners[k].reshape(4, 2)[:, 0].mean() - img.shape[1] / 2))
        want = int(ids.ravel()[k])
        c = corners[k].reshape(4, 2).astype(np.float64)
        s = TAG_SIZE / 2  # 모서리 순서: 왼쪽 위, 오른쪽 위, 오른쪽 아래, 왼쪽 아래(SOLVEPNP_IPPE_SQUARE)
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
        fx, fy, cx, cy = self.front_k or PI_K
        ok, _, t = cv2.solvePnP(obj, c, np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64), None,
                                flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        if self.cam_to_scan is None:  # 고정 TF(URDF): pi_camera_optical_frame -> base_scan
            try:
                self.cam_to_scan = self.tf.lookup_transform('base_scan', 'pi_camera_optical_frame', Time()).transform
            except Exception:
                return None
        q, p = self.cam_to_scan.rotation, self.cam_to_scan.translation
        u, v = np.array([q.x, q.y, q.z]), t.ravel()
        k = 2 * np.cross(u, v)
        x, y, _ = v + q.w * k + np.cross(u, k) + np.array([p.x, p.y, p.z])  # 사원수 회전 + 이동
        return float(x), float(y), want

    def bin_out(self):
        """UNDOCK_M 직선 후진(UNDOCK). ok | stale | skipped(바퀴 못 넘겨받음)."""
        if not self.take_wheels():
            return 'skipped'
        start, end, hold = self.odom_xy, self.t() + 15.0, None
        try:
            while rclpy.ok() and start is not None:
                if self.stale():
                    return 'stale'
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= UNDOCK_M:
                    break
                hold, quit_ = self.dyn_hold(True, hold, 'undock')
                if quit_:  # 뒤가 계속 막힘: 여기서 Nav2 에 맡김
                    break
                if hold is not None:
                    end += 0.05
                    time.sleep(0.05)
                    continue
                if self.t() > end:
                    self.fault('UNDOCK_TIMEOUT')
                    break
                self.drive_twist(-0.05, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'ok'

    def place(self):
        """(develop 740e17e · 63cfd4c) 칸 안 점(옆벽 BIN_MARGIN 안 y 는 팔 축에 가깝게, x 는 가운데 BIN_X_MID 부터 닿는 데까지 앞으로)을
        골라 joint1 을 그쪽으로, 손가락 DROP_Z 수평으로 뻗고 PLACE_SETTLE_S 기다렸다 PLACE_LOWER 내려서 엶 -> 다시 위로 -> carry.
        carry -> (carry, joint1 돌림) -> 뻗기: 들고 있는 물체가 벽 0.16 m 위로만 지나감. 내려 놓기(12-10 pa24 캔): 위에서 바로 놓으면
        캔이 튕겨 나감 1/2, 10 cm 내려 놓으면 2/2. 안 닿으면 한 번 0.15 m 빠져 칸 가운데를 보고 다시 DOCK, 그래도 안 닿으면 PUT_DOWN."""
        r = self.robot()
        lo, hi = BIN_INSIDE.get(self.slot, (None, None))
        if r is None or lo is None:
            self.fault('PLACE_FAILED', 'no robot pose' if r is None else f'no bin interior for {self.slot}')
            return 'PUT_DOWN'
        px, py = r[0] - ARM_PIVOT * math.cos(r[2]), r[1] - ARM_PIVOT * math.sin(r[2])
        ty = min(max(py, lo + BIN_MARGIN), hi - BIN_MARGIN)
        tx = BIN_X_MID  # 칸 가운데부터 앞으로 당기며 닿는 첫 점(develop 12-10: 입구 쪽에 애매하게 놓임)
        while True:
            d = math.hypot(tx - px, ty - py)
            high, low = drop_ik(d, DROP_Z), drop_ik(d, DROP_Z - PLACE_LOWER)
            if (high and low) or tx <= BIN_X_IN[0]:
                break
            tx = max(tx - 0.01, BIN_X_IN[0])
        j1 = math.remainder(math.atan2(ty - py, tx - px) - r[2], 2 * math.pi)
        if high is None or low is None or abs(j1) > 2.8:
            self.fault('PLACE_OUT_OF_REACH', f'({tx:.2f}, {ty:.2f}) {d:.2f} m from the arm, joint1 {math.degrees(j1):.0f} deg'
                       + ('' if self.redock else ': back off and dock again facing the bin centre'))
            if self.redock:  # 다시 대도 안 닿음
                return 'PUT_DOWN'
            self.redock = True  # 바로 버리지 말고 한 번 다시 대기(develop 1210_7: 칸막이 앞에서 캔을 버림)
            self.back_off(0.15)
            return 'DOCK'
        self.event(f'{self.category}: drop into bin_{self.slot} at ({tx:.2f}, {ty:.2f}): {d:.2f} m, joint1 {math.degrees(j1):.0f} deg')
        carry = self.arm_poses.get('carry')
        turned = dict(carry, joint1=j1) if carry else None
        above = dict(joint1=j1, joint2=high[0], joint3=high[1], joint4=high[2])
        ok = self.arm_path([turned, above], PLACE_ARM_S)
        if ok:
            time.sleep(PLACE_SETTLE_S)  # 뻗은 자세 + 물체: 궤적 끝 알림 때 팔은 아직 0.24 rad 뒤(develop 실측)
            ok = self.arm_path([dict(joint1=j1, joint2=low[0], joint3=low[1], joint4=low[2])], PLACE_LOWER_S)
            time.sleep(PLACE_SETTLE_S)
        ok = ok and self.grip(GRIPPER_OPEN)
        time.sleep(0.5)
        self.arm_path([above, carry], PLACE_ARM_S)  # 벽에 안 걸리게 위로 먼저, 그다음 바로 carry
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


# PLACE IK(develop, URDF model/waffle.urdf): joint1 축 = base_footprint 뒤 ARM_PIVOT, joint2 축 높이 J2_Z, link3 (0.024, 0.128),
# link4 0.124, joint4 -> 손가락 가운데 0.112(end_effector 0.126 - 손끝 반). joint2 + 는 앞으로 숙임(y 축).
ARM_PIVOT, J2_Z = 0.080, 0.1775
L1, L1_ANGLE, L2, GRIP = math.hypot(0.024, 0.128), math.atan2(0.128, 0.024), 0.124, 0.112
LIMITS = {'joint2': (-2.1, 1.57), 'joint3': (-1.83, 1.55), 'joint4': (-1.53, 2.18)}


def in_foot(x, y, margin=0.0):
    """base_footprint 의 (x, y) 가 footprint(FOOT) + margin 안."""
    return FOOT[0] - margin < x < FOOT[1] + margin and abs(y) < FOOT[2] + margin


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


ARM_PRESETS = ('patrol', 'observe', 'look', 'ready', 'carry', 'drop', 'stow')  # place · place_can: 12-11 부터 IK(drop_ik, develop)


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
    ap.add_argument('--give-up', type=int, metavar='N', help='test: blacklist an object after N failed tries while '
                    'collecting (default: never give up, 12-11)')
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
                      auto_confirm=args.auto_confirm, arm_poses=arm, stop_before=args.stop_before,
                      give_up=args.give_up)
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
