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
(12-10 사용자) 보면 바로 집기: 후보로 GOTO_OBJECT -> INSPECT(12-12: 둘러보기 뺌) -> 집을 것이면 바로 CONFIRM -> APPROACH -> PICK -> 수거함
              -> PATROL 이 다음 후보(여럿이면 가장 가까운 것). 명령 밖 종류는 skipped, box 는 obstacle(안 집음), nothing 은 지움.
              --objects 개 종류를 다 처리했거나 탐색이 끝나면 넣은 것 · 못 찾은 것을 보고하고 RETURN_HOME(묻지 않음).
              (12-09 의 '다 찾고 나서 집기' 두 단계는 물체마다 두 번 찾아가고, 안 집은 물체 사이에 끼어서 뺌)
(12-10 --explore unseen, 기본) 탐색 = home 에서 팔로 둘러보기(본 바닥 칠함) + LiDAR 로 지도에 없는 덩어리 -> 미확인 자리 INSPECT ->
              안 본 바닥 ÷ 이동 거리가 가장 큰 자리로(explore.py) 반복. 본 바닥 95 % 또는 --objects 개 종류를 알면 탐색 끝.
              지도가 없거나 --explore waypoints 면 아래 순찰 점 방식.
PATROL(k)     정지 상태에서 팔을 observe 로. 가장 가까운 미확인 후보 -> GOTO_OBJECT, 없으면 탐색(안 본 바닥 · 순찰 점), 후보 감시.
SCAN          (지금은 안 씀) 바퀴는 멈춘 채 joint1 을 SCAN_J1 각들로 돌려 멈춰 봄. 새 후보 -> GOTO_OBJECT, 없으면 RETURN_HOME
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
DOCK          수거함 쪽으로 돌고 범퍼에서 로봇 폭 안 가장 가까운 것까지 DOCK_GAP(3.5 cm)이 될 때까지 FSM 직진.
              캔 칸은 옆 도킹(side_dock): -90° 로 내려가며 왼쪽 면을 칸막이 끝 SIDE_GAP 에 붙임, PLACE 는 joint1 +90°
              PLACE 에서 팔이 안 닿으면 한 번: 0.15 m 뒤로 빠져 칸 가운데를 보고 다시 DOCK
PLACE         joint1 을 수거함 칸 쪽으로 돌린 carry -> 손가락 DROP_Z(벽 0.16 m 위)에서 칸 안 가장 가까운 점까지 팔 뻗기(IK)
              -> 그리퍼 열어 떨어뜨림 -> carry. 팔이 못 닿으면 PUT_DOWN, 팔이 못 가면(든 채) ARM_FAILED 정지 -> INIT
VERIFY_PLACE  (명세 v2) 연 직후 그리퍼 위치 · 전류로 분리, 투하점 쪽으로 숙인 새 영상의 VLM 목록 점이 칸 바닥 영역 안이고 종류가
              맞으면 placed(cell_hits · place_verdict), 아니면 unverified, 쥐고 있으면 not_released(place_failed). /mission/verify
UNDOCK        오도메트리 기준 UNDOCK_M만큼 직선 후진(캔 칸: 준비 위치 x 로 수렴하며 그 y 까지 후진) -> PATROL, 진행 정체 시 RETURN_HOME
RETURN_HOME   팔을 carry로 옮겨 Nav2로 home 복귀, 팔을 stow로 이동 -> DONE -> INIT(다음 명령 대기)

도중 정지 명령은 없다(Ctrl+C: Nav2 취소, 바퀴 0 후 종료).
워치독: INIT 밖의 모든 상태에서 /scan · /odom (· 팔이 있으면 /joint_states) 수신이 STALE초 끊기면 SENSOR_STALE 오류 후
INIT으로 간다(주행 중이면 즉시, 그 밖의 상태는 그 상태가 끝나는 즉시). 명령을 받을 때마다 새 회차(기억 · 순찰 위치 초기화).
T_PROG초 동안 놓기 성공이 없으면 진행 정체로 판단한다(CONFIRM 대기는 제외).
진행 정체 시 새 후보를 받지 않고 RETURN_HOME으로 간다.
바퀴 제어 주체는 한 번에 하나뿐이다. FSM 직접 주행(APPROACH, DOCK, UNDOCK) 전에 Nav2 목표를 취소하고
종료 후 남는 0 속도 /cmd_vel도 QUIET초 동안 수신되지 않을 때까지 기다린다. FSM 직접 주행은 collision_monitor 입력
(--cmd-vel, 기본 /cmd_vel_smoothed)으로 보내 Nav2 주행과 같이 footprint 1 s 앞 LiDAR 점에서 감속 · 정지한다(12-12).
기억: INSPECT한 모든 후보의 분류와 상태(found / obstacle / ignored / blacklisted / skipped / picked / place_failed / unknown)를
저장한다. 디버그(bag): /mission/memory(JSON, 바뀔 때) · /mission/event(판단 한 줄씩) · /mission/objects(RViz 마커).
(12-09) 탐색 바퀴에서 찾은 물체를 모두 처리하면 끝(all_done). 결과 로그의 수는 picked + skipped / 찾은 수 N.
기억한 후보와 SAME m 이내인 후보는 같은 물체로 본다. 토픽과 QoS는 docs/qos.md 참고.
"""
import argparse
import json
import math
import re
import signal
import subprocess
import sys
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
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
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
# 확인할 자리(12-11 사용자, bag 1211_14: 구석 carton 은 잘린 채 4 번 · PET 는 주행 중 5 번 보였는데 정지 3 번도, 주행 중 '가장 가까운
# 것 3 번 연속'도 못 채워 탐색이 끝남): 움직이든 잘렸든 후보 메시지마다 자리별(SIGHT_R 안)로 셈, SIGHT_MIN 번 넘은 미확인 자리는
# PATROL 이 탐색 전에 찾아가 정면에서 봄(한 자리 한 번)
SIGHT_R, SIGHT_MIN = 0.15, 3
# 자세(12-11 사용자, v9 업데이트 뒤): VLM v9 자세가 먼저, VLM 자세가 없으면 localizer 높이. (v8 때는 높이 먼저였음: 멈춰서(APPROACH · PICK 빼고) 잰 안 잘린 높이를 물체마다 최근
# POSTURE_KEEP 개, POSTURE_N 개 넘으면 중앙값 POSTURE_H 이상 standing · 미만 lying, 모자라면 VLM 자세(bag 1211_3~5: 선 캔 0.133 ·
# 선 carton 0.121, 누운 PET 0.053~0.056 · 캔 0.052 · carton 0.036; 한 장씩 0.094 · 0.275 튐 -> 중앙값; v8 은 누운 투명 PET 6/6 틀림)
POSTURE_H, POSTURE_N, POSTURE_KEEP = 0.09, 3, 10
# 로봇 중심이 물체(원 · 캡슐 중심선)에서 이 안이면 = 이미 겹침(Nav2 lethal 0.17 + OBJECT_R 0.05 = 0.22 안): 그 물체만 장애물 지도에서
# 뺌(Start occupied 로 갇히지 않게). 12-09 bag 1209_10: 0.30 이었을 때 다가가는 중에 캔이 지워져 MPPI 가 캔을 치고 감(11 cm 밀림)
NEAR_ROBOT = 0.20
# 보이는 범위인데 안 보이면 지움(12-09 사용자): 정지 상태에서 팔이 PATROL · observe 자세(joint1 0)이고 기억한 물체가 카메라가
# 확실히 보는 범위(VIEW 의 안쪽) 안인데 후보 메시지 MISS_FORGET 번 연속 안 나오면 기억 · 장애물에서 지움. VIEW 는 URDF FK 로
# 계산한 바닥 사다리꼴(base_footprint, 앞 x 가까운 끝 · 반폭, 먼 끝 · 반폭)
VIEW = {'observe': (0.08, 0.34, 0.67, 0.58), 'ready': (0.08, 0.34, 0.67, 0.58), 'patrol': (0.15, 0.36, 0.94, 0.74)}
VIEW_MARGIN, MISS_FORGET = 0.08, 5
LYING_TOP, LYING_TOL, LYING_LEN = 0.10, 40.0, 0.20  # 12-12 사용자: LYING_TOL 12 -> 40(can · PET · carton 모두 12~40° 어긋나도 잡힘; 12-11 은 25 -> 12, 20° PET 2/2 실패). 꼭대기 이 높이(m) 이하 = 누움(localize STANDING · vla_node --upright-m), 축과 이 각(°) 안이면 정렬됨,
# 누운 물체는 장애물 지도에 긴 축으로 이 길이(m)만큼 그림(병 · 종이팩 20 cm 안팎)
COST_FREE = 69  # 전역 costmap(0-100) 이 값 미만이면 GOTO 자리로 씀: 99 내접 · 100 벽, 그 아래는 inflation 비용. 벽에서 0.20 m
                # (12-12: 내접 반경 0.17 -> 0.08 m 라 90 -> 69 로 바꿔 같은 거리)
# 탐색 중 후보 확인(12-09 사용자): 주행 중 CONFIRM_HITS 번 연속 본 새 후보에서 멈추고, 정지 SETTLE 뒤 VERIFY_S 동안
# VERIFY_R 안에 다시 보이면 물체. 아니면 그 자리는 dismissed(이번 회차에 다시 안 멈춤)
VERIFY_S, VERIFY_R = 1.0, 0.15
# GOTO_OBJECT 진척 없음(12-09 bag: 벽 근처 물체 앞 자리에서 60 s 시간 초과 두 번): 이 시간 동안 목표까지 거리가 이만큼도 안 줄면 포기
NO_PROGRESS_S, NO_PROGRESS_M = 30.0, 0.05
GOTO_NEAR = 0.15       # m: GOTO 자리까지 이만큼이고 물체가 시야 안 · 정면 GOTO_AHEAD 안이면 도착
GOTO_AHEAD = math.radians(20)  # 12-10 bag 1210_7 2차: 시야 모델 가장자리(왼쪽 50°)에서 도착 처리 -> 실제 영상에 없음 -> nothing
FACE_TOL = math.radians(15)    # INSPECT 시작: 물체가 정면에서 이만큼 넘게 벗어나 있으면 바퀴로 그쪽을 봄
STANDOFF_COST_TOL = 8
PLACE_ARM_S = 1.5      # s: PLACE 의 carry -> 돌림 -> 위, 위 -> carry 각 구간
CLOSER = 0.10          # m: INSPECT 에서 물체가 화면 끝에 잘렸으면(localizer edge) 이만큼 다가가 다시 봄(물체마다 한 번)
EXPLORE_ROUNDS = 3     # 탐색을 다 해도 물체가 모자라면 처음부터 다시(이만큼 회까지). ponytail: 회수 상한, 무한이면 끝나지 않음
EXPLORE_FAILS = 3      # 탐색 자리가 연속으로 이만큼 실패하면 탐색 끝(12-10 bag 1210_7: 갇힌 채 12 자리를 5.7 s 씩, 후보 424 곳)
# Nav2 즉시 실패(12-09 bag 1209_8 · 9: 1 s 안에 실패하면 FSM 이 0.1 s 마다 다음 순찰 점 -> 빈 반복):
INSTANT_S = 1.0        # 이보다 빨리 끝난 실패 = 즉시 실패
AVOID_STOPS = 3        # GOTO · 수거함 주행 한 번에 새 물체를 보고 멈추는 최대 횟수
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
# 놓은 뒤 확인(12-12, 발제 '새 관측으로 배치 · 그리퍼 분리 확인'): 그리퍼를 연 직후 위치 · 전류(분리), 손이 칸 위(above)에 있는
# 동안 손목 영상으로 VLM 에 투하점을 물음(vlm_node 는 요청 뒤 첫 영상을 씀: VERIFY_GRAB_S 뒤 carry 로). 판정은 place_verdict()
VERIFY_GRAB_S = 1.0
# 12-12 bag 20261212_203658: 위(above) 자세는 손이 수평이라 카메라가 앞을 봐 투하점이 화면 밖(off-image) -> 3/3 unverified.
# 확인할 때 joint4 를 숙여(joint1 도 미세) 투하점(칸 바닥 VERIFY_Z)을 카메라 가운데로(aim_camera). 손끝이 벽(0.16 m) 아래로 안 가게
# above 에서 VERIFY_TILT rad 까지만 숙임(손끝 0.112 m: 1.0 rad 면 0.31 -> 약 0.22 m)
VERIFY_Z, VERIFY_TILT = 0.03, 1.0
# 명세 v2(12-12): 놓은 뒤 확인은 투하점 100 px(vlm_node LIST_NEAR) 대신 칸 영역으로. VLM 목록 답의 각 점 시선이 칸 바닥(VERIFY_Z)과
# 만나는 곳이 그 칸 안(입구 BIN_MOUTH_X ~ 뒷벽 + 여유, 옆벽 ± CELL_MARGIN)이면 그 종류를 칸에서 봄(cell_hits). 평가 1 · 2 회차: 물체가
# 굴러 투하점보다 5~7 cm 안쪽(실측 x 2.15~2.17)에 멈추고 20~30 cm 에서 내려다보면 100 px 넘게 벌어져 4/6 unverified. 뒷벽 쪽 여유가
# 큰 것은 선 물체(중심 ~10 cm)의 시선이 바닥 높이에서는 물체 너머에 닿아서. 옆 칸(y 로 0.22 m 떨어짐)은 margin 으로 막음
BIN_MOUTH_X, CELL_BACK_MARGIN, CELL_MARGIN = 1.97, 0.12, 0.03
LIST_ITEM = re.compile(r'(can|plastic bottle|carton) (standing|lying) (\d{1,2}) (\d{1,2})')  # vlm_worker ITEM 과 같은 형식
LIST_KIND = {'can': 'can', 'plastic bottle': 'pet', 'carton': 'carton'}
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
REACH_WAIT, REACH_TOL = 1.0, 0.05  # s, rad: 궤적 결과가 안 오면 이 시간 뒤 관절이 목표 이 안이면 도착으로 봄
CONFIRM_HITS = 3       # PATROL을 멈추기 위해 같은 위치의 후보가 연속 검출되어야 하는 횟수
SAME = 0.25            # 단위 m: 기억한 물체와 이 거리 이내인 후보는 같은 물체로 판단
SAME_OTHER = 0.12      # 단위 m: 종류 없는 기억(ignored · blacklisted)과 상자가 옆 후보를 가리는 반경
STANDOFF = 0.30        # INSPECT 시 물체와 base_footprint 사이 거리(m). observe = x 자세는 base 0.07~0.61 m 바닥이 보임. 12-08: 시연 첫 프레임
                       # (물체 0.10~0.26 m)과 비슷한 구도로 VLM 에 보이도록 0.45 -> 0.30(Isaac: localizer 0.30, 손가락에 안 가림)
NEAR = 0.10            # 물체까지 STANDOFF + NEAR 안이면 GOTO_OBJECT 는 회전만(짧은 Nav2 목표가 뒤로 가거나 제자리 도는 것 방지)
REALIGN_STANDOFF = (0.40, 0.45, 0.35)  # m: reorient 실패 뒤 축 방향 자리 거리(먼 것부터)
LYING_STANDOFF = (0.30, 0.25, 0.35, 0.40, 0.45)  # m: 누운 물체 축 방향 자리를 찾을 거리(가까운 것부터, 0.30 = STANDOFF)
HOLD = 0.7             # INSPECT에서 판단을 보류하는 VLM 확률 임계값(SESSION_HANDOFF 3.4)
PICK_X = 0.18          # APPROACH 종료 시 물체의 base_footprint 전방 거리(m): 실물 시연 끝 자세 FK 중앙값(12-08, 0.10~0.26)
# APPROACH 끝(12-11 bag 1211_7 163144: 누운 PET 앞 끝을 밀며 목표가 0.197~0.199 m 에서 안 줄어 20 s 타임아웃 -> blacklisted):
# PICK_X 에서 -1 ~ +2 cm 면 도착(비례 제어가 끝에서 느려 ±1 cm 에 잘 안 닿음), 또 odom 으로 PUSH_ODOM 넘게 나갔는데 목표 거리가
# PUSH_GAIN 도 안 줄면 이미 물체를 밀고 있음 -> 그 자리에서 PICK
PICK_TOL = (-0.01, 0.02)
# 누운 물체(12-11 사용자, 데모 20 회 17 성공 vs 미션 구석 0/4): 중심 PICK_X 0.18(시연 '끝' 자세의 물체 거리)로 맞추면 20 cm 병의
# 앞 끝(뚜껑)이 0.15 m, 그리퍼 바로 밑 -> VLA 가 빈 곳으로 감. 데모 성공은 앞 끝 0.21 ~ 0.25 m 에서 시작. 누운 물체는 localizer 앞 끝
# (recycling_pose z)을 LYING_NEAR_X 로, 앞 끝을 모르면(잘림) 중심을 LYING_CENTER_X 로
# 12-11 사용자(bag 1211_18: 앞 끝 0.225~0.233 에서 멈춰 너무 멂, 누운 PET 2/2 실패): 3 cm 당김. PICK_TOL 위쪽(+2 cm)에 닿자마자
# 멈추므로 실제 정지는 앞 끝 약 0.20 m · 중심 약 0.29 m
LYING_NEAR_X, LYING_CENTER_X = 0.18, 0.27
# 진입로 검사(12-11 사용자, bag 1211_16: I2 끝 옆 주머니의 carton 을 축 방향으로 들어가다 I2 끝에 낌): standoff 자리만 비었는지가 아니라
# 그 자리에서 물체 쪽으로 APPROACH 가 멈출 거리(누운 축 방향 LYING_CENTER_X, 그 밖 PICK_X)까지 PATH_STEP 마다 footprint(+ PATH_MARGIN)
# 가 지도 벽에 안 닿아야 그 자리. 축 방향이 다 막히면 2순위(옆) 자리로 들어가고, 종이팩은 PICK 앞 reorient 가 세로로 돌림
PATH_STEP, PATH_MARGIN = 0.03, 0.01
# 12-11 bag 1211_12: 0.35 m 에서 또 오판(localizer 갱신이 느려 3 cm 동안 목표가 안 바뀜) -> 새 측정 PUSH_MEAS 번 넘게, 6 cm,
# 물체가 PUSH_NEAR 안일 때만
PUSH_ODOM, PUSH_GAIN, PUSH_MEAS, PUSH_NEAR = 0.06, 0.01, 3, 0.25
# APPROACH 몸통 충돌(12-11 사용자, bag 1211_16: I2 끝 옆 carton, 출발 때 이미 I2 끝이 base (0.16, -0.11) = 몸 폭 안 진로인데
# 정면 ±5° STOP_RANGE 만 봐서 그대로 직진 -> 오른쪽 앞 모서리가 끼어 바퀴만 돎). 남은 거리만큼 앞으로 간 footprint(+ APPROACH_SIDE_M)
# 안에 LiDAR 점(몸체 반사 0.12 m 안 · 대상 물체 APPROACH_TARGET_R 안은 뺌)이 APPROACH_SIDE_WAIT 넘게 있으면 -> 멈추고 조금 뒤로 빠져
# 옆 진입 · blacklist. (헛돎 감지는 뺌, bag 1211_17: 정면 ±20° 최소 거리가 돌며 가는 동안 늘어 3 번 오탐 -> 밀당 끝에 blacklist)
APPROACH_SIDE_M, APPROACH_TARGET_R, APPROACH_SIDE_WAIT = 0.01, 0.08, 3.0
STOP_RANGE = 0.12      # 단위 m: LiDAR가 전방에서 이보다 가까운 물체를 보면 APPROACH 정지
UNDOCK_M = 0.30
# 가로로 누운 종이팩 돌리기(12-11 사용자, develop PR #58 vla/robot/reorient_auto.py, 실물 평가 v3 누운 팩 5/5): 손목 깊이로 긴 축을
# 재고 로봇 쪽 옆면을 그리퍼로 바깥으로 밀어 세로(로봇 방향)로 돌림, 밀려 멀어지면 몸체로 다가감, 끝나면 VLA 자리(x 0.18).
# 캔 · PET 는 안 함(둥글어 구를 수 있음, 미시험). 이 동안 바퀴 · 팔은 그 스크립트가 씀(FSM 은 기다림)
REORIENT_SCRIPT = Path(__file__).resolve().parents[4] / 'vla/robot/reorient_auto.py'
# 밀기 1 번(12-11 사용자, bag 1211_9: 3 번 밀어도 δ 56.7 -> 73.4°, 106 s): 안 되면 PICK 앞에서 축 방향 자리로 다시 감(realign)
REORIENT_ARGS = ['--yes', '--category', 'carton', '--min-deg', '40', '--max-tries', '1', '--mode-eval', 'practice',
                 '--out', str(Path('~/autobot_data/push_runs').expanduser())]
REORIENT_TIMEOUT = 240.0  # s: 평가 v3 가장 길었던 회차 73 s(밀기 2 · 다가가기 4)
PICK_BACK = 0.12       # m: PICK 실패 뒤 다시 묻기 전 후진(잡기 자리 0.18 m 앞 물체는 손가락 · 화면 아래에 잘림)
# 수거함에 넣기(12-10 사용자): 수거함 칸은 앞 · 위가 열리고 옆 · 뒤 벽이 바닥에서 0.16 m. 준비 위치에 정확히 서는 대신(12-10 bag
# 1210_2: 준비 위치 15~24 cm 옆에서 칸막이 끝 때문에 못 돌아 2 분 움찔) 칸 앞까지 직진해 팔을 뻗어 벽 위에서 떨어뜨림.
# 로봇 x DROP_X 면 칸 가운데에서 옆으로 ±0.2~0.25 m 어긋나도 닿음(URDF FK + map_6, 손가락 0.31 m · 닿는 거리 0.31 m)
BIN_NEAR = 0.20        # m: 수거함 준비 위치까지 이만큼이면 도착(DOCK 이 직진만 하므로 옆 오차는 팔이 메움)
# DOCK 끝(12-10 사용자 실측): 수거함 바닥이 뒷벽에서 0.195 m, 앞 범퍼가 LiDAR 앞 0.07 m -> LiDAR 정면 뒷벽 거리
# 0.07 + 0.195 + 여유 0.035 = 0.30 m 에서 멈춤(범퍼와 수거함 앞 끝 3.5 cm). 1210_3 은 map x 1.83 + 앞 4 cm 로 x 1.82 에서 '애매하게' 섬
DOCK_WALL = 0.30
BUMPER = 0.07 - 0.021  # m: base_footprint 에서 앞 범퍼(LiDAR 가 base_footprint 뒤 2.1 cm, 범퍼는 LiDAR 앞 7 cm)
DROP_X = 2.23 - DOCK_WALL + 0.021  # m: 그때 로봇 map x(뒷벽 x 2.23) = 1.95, DOCK 이 돌 방향을 정할 때만 씀
# DOCK 멈춤(12-10 bag 1210_7): 'LiDAR 정면 0.30 m' 는 칸 안 뒷벽을 볼 때만 맞음. 캔 준비 위치(y 0.70)는 캔 · PET 칸 사이 칸막이 앞이라
# 정면에 칸막이 앞면(x 1.98)이 0.30 m 에서 걸려 x 1.70 에 섬 -> 캔 칸까지 0.45 m, 못 닿음. 범퍼 앞 로봇 폭 안 가장 가까운 것까지
# 3.5 cm 로 멈추면 칸 정면에서는 칸 옆벽 끝(뒷벽에서 0.195 m)이 가장 가까워 같은 자리(LiDAR-뒷벽 0.30 m), 칸막이를 마주보면 그 앞 3.5 cm
DOCK_GAP = 0.035
# 캔 칸 옆 도킹(12-11 사용자, bag 1211_3 113733: 정면 도킹이 26° 기운 채 끝나 UNDOCK 직선 후진이 I1 끝을 박음). I1 과 캔 칸 사이는
# 제자리 회전이 안 됨(칸막이 끝 x 2.00, 회전 반경 0.264). 준비 위치 bin_can(1.65, 0.95, -90°, PET 칸 앞)에서 칸 쪽으로 기울여 돌고,
# 내려가며(-y) 왼쪽 면이 칸막이 끝에서 SIDE_GAP 인 선 x SIDE_X 로 수렴 -> 팔 축이 칸 가운데 y 에 오면 멈춤 -> PLACE 가 joint1 +90°로
# 옆으로 투하 -> 후진하며 준비 위치 x 로 거꾸로 수렴(x 1.65 면 다시 돌 수 있음) -> Nav2. LiDAR 왼쪽 칸막이 끝이 보이면 그 거리로, 안
# 보이면 map x 로 선 오차를 잼. heading = -90° + atan(SIDE_K · 선 오차), SIDE_MAX 까지
# 12-11 사용자(bag 1211_9: 투하 x 2.08 이 팔 닿는 끝 0.31 m, 캔이 덜 들어감): 5 -> 3 cm, 내려간 뒤 -90° 로 마저 폄
TIP_X, SIDE_GAP = 2.00, 0.03   # m: 칸막이 앞끝 x(fake_servers 실측 벽), 왼쪽 면과 칸막이 끝 사이
SIDE_X = TIP_X - SIDE_GAP - 0.16  # m: 1.81, 내려가는 선(0.16 = 로봇 반폭 FOOT[2])
SIDE_WAIT, SIDE_TRIES = 3.0, 2  # s, 번: 옆 도킹 중 막히면 기다렸다 계속, 그래도 막히면 준비 위치로 빠져 다시(들고 있는 채)
SIDE_V, SIDE_K, SIDE_MAX, SIDE_WK = 0.05, 4.0, math.radians(25), 3.0  # m/s, 1/m, rad, 1/s
STALL_S, STALL_M = 3.0, 0.01  # collision_monitor 가 멈춘 FSM 직접 주행: STALL_S 동안 STALL_M 도 못 가면 막힘
SIDE_NEAR = 0.10       # m: 캔 준비 위치는 이만큼 가까워야 도착(더 칸 쪽이면 못 돌고, 멀면 0.53 m 안에 선으로 못 모임)
# 비상 대피(12-10 사용자): costmap 으로는 footprint 가 이미 장애물 안이라 MPPI 가 모든 궤적을 충돌로 보고(Controller patience
# exceeded) BackUp 도 'Collision Ahead' 일 때(bag 1210_7: 뒤 모서리가 칸막이 inflation 안, 실제로는 10 cm 여유, 70 s 꼼짝 안 함).
# 실제 LiDAR 점 + 기억한 물체(LiDAR 보다 낮음)로 ±15 · ±30° 돌 때 footprint 가 닿지 않는 가장 작은 회전 -> 열린 쪽(앞 먼저)으로 0.10 m
FOOT = (-0.21, 0.08, 0.16)  # nav2_params footprint: x 최소 · 최대, 반폭(m)
# 12-12 Isaac 미션: NEAR_ROBOT 원(중심에서 0.20)은 뒤 모서리(0.26)를 못 덮어 PICK 실패 뒤 옆 물체 원이 footprint 뒤쪽과
# 겹쳤고, local costmap(rolling window)의 objects_layer 는 footprint_clearing 이 안 먹어 RPP · BackUp · DriveOnHeading 이 모두
# "collision" 으로 4 분 갇힘. footprint 상자에서 OBJECT_R + FOOT_GAP 안에 닿는 물체도 장애물 지도에서 뺌
FOOT_GAP = 0.03  # 한 칸(0.025) + 여유
# footprint 외곽선 위 점(2.5 cm 간격): fits() 가 Smac 처럼 외곽선만 검사
FOOT_EDGE = ([(FOOT[0] + k * 0.025, sy * FOOT[2]) for k in range(12) for sy in (-1, 1)]
             + [(fx, -FOOT[2] + k * 0.025) for k in range(14) for fx in (FOOT[0], FOOT[1])])


def touches_footprint(robot, x, y, ax, ay, half):
    """물체 캡슐(중심 x, y · 축 ax, ay · 반길이 half)이 로봇 footprint 상자에서 OBJECT_R + FOOT_GAP 안인가."""
    rx, ry, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    for k in range(5):
        a = half * (k / 2 - 1)
        px, py = x + a * ax - rx, y + a * ay - ry
        bx, by = c * px + s * py, -s * px + c * py
        if math.hypot(max(FOOT[0] - bx, 0.0, bx - FOOT[1]), max(abs(by) - FOOT[2], 0.0)) < OBJECT_R + FOOT_GAP:
            return True
    return False
UNSTICK_TURNS = (15, -15, 30, -30)  # 도
UNSTICK_MOVE, UNSTICK_MARGIN = 0.10, 0.01
DOCK_AIM_Y = 0.08      # m: DOCK 은 (DROP_X, 준비 위치 y ± 이만큼 안의 로봇 y) 를 향해 돌고 직진(1210_3: 캔 준비 위치 0.18 m 옆에서
                       # 도착 처리 -> 정면 직진이 PET 칸 앞에 서서 캔 칸까지 0.39 m, 못 닿음)
BIN_INSIDE = {'can': (0.38, 0.62), 'pet': (0.84, 1.08), 'carton': (1.30, 1.54)}  # 칸 안쪽 y(waypoints.yaml, map_6 실측)
# 수거함 순서 읽기(12-11 사용자): 세 칸 자리는 그대로, 어느 칸이 어느 종류인지만 바뀜. 칸 이름 = 기본 배치의 종류(can = I1 옆 칸,
# 옆 도킹). 홈 스캔 전에 joint1 · joint4 로 손목 카메라를 수거함 앞면 가운데로 돌려(아래만 보던 patrol 자세에서 들어 올림) AprilTag
# 를 읽고, 태그 중심을 지나는 시선이 앞면(x BIN_FACE_X)과 만나는 y 로 가장 가까운 칸 -> 종류(waypoints.yaml bin_tags: id -> 종류)
BIN_FACE_X, BIN_TAG_Z = 2.00, 0.10   # m: 칸막이 앞끝 x, 카메라를 맞출 높이(벽 0.16 m 의 가운데쯤)
BIN_SLOT_TOL = 0.25                  # m: 태그 y 가 칸 가운데에서 이 안이어야 그 칸
# PnP(12-11 사용자, bag 1211_12: 수거함이 지도보다 0.1~0.2 m -y 로 옮겨져 carton 도킹이 칸을 지나침): 태그 한 변 TAG_SIZE 로
# solvePnP(IPPE_SQUARE) -> 태그(칸 안 뒷벽 가운데) map 위치 -> 가장 가까운 칸. 칸 자리는 지도 좌표 그대로(12-11 사용자, bag 1211_18:
# PnP 이동량을 더했더니 회차마다 ±6~9 cm 흔들려 캔 옆 도킹 선이 I1 쪽으로 8 cm · 태그 못 읽은 carton 칸이 평균만큼 옮겨져 칸막이
# 끝에 박고 칸막이 위에 떨어뜨림): 태그는 어느 칸이 어느 종류인지만, 지도와의 차이는 로그로만
TAG_SIZE, BIN_BACK_X = 0.047, 2.23
TAG_DICTS = ('DICT_APRILTAG_36h11', 'DICT_APRILTAG_25h9')
CAMERA_FRAME = 'camera_color_optical_frame'
BIN_X_IN = (2.03, 2.16)  # m: 떨어뜨릴 x(칸 안 1.97~2.23 에서 물체 반폭 + 여유 6 cm 씩). 닿으면 가운데(BIN_X_MID)에 가깝게
BIN_X_MID = 2.10
BIN_MARGIN = 0.06      # m: 떨어뜨릴 점의 옆벽까지 거리(물체 반폭 3.5 cm + 여유)
DROP_Z = 0.31          # m: 손가락 높이 = 벽 0.16 + 물체 바닥이 손가락 아래 0.13(실물 carton 잡은 높이) + 여유 0.02
DROP_REACH = 0.31      # m: 팔 축에서 손가락까지 최대(이론 0.33: 다 펴면 들고 버티기 힘듦)
PLACE_LOWER = 0.10     # m: DROP_Z 에서 이만큼 내려 엶(develop place_can_low 와 같게: 물체 바닥이 벽 위 -> 칸 안)
# SCAN(12-09 사용자): 바퀴로 제자리 회전 대신 observe 자세에서 joint1 만 돌려 이 각들에 멈춰 봄(D435 가로 시야 69°, joint1
# 한계 ±162° -> 바로 뒤 약 36° 는 안 봄, 다른 순찰 점이 메움). 바퀴 회전 중 후보는 영상 · TF 시각이 어긋나 가짜가 많았음(12-09 bag)
SCAN_J1 = [math.radians(a) for a in (-150, -100, -50, 0, 50, 100, 150)]
# INSPECT 전 주변 보기(12-10 사용자): 물체 앞에 멈춘 김에 joint1 을 좌우로 돌려 멈춰 봄 -> 근처 다른 물체가 장애물로 기억되고(멈춘 뒤
# 약 2~3 s 면 Nav2 경로에 반영) 다음 GOTO 가 그 사이에 끼지 않음(bag 1210_4 · 1210_6: 기억 못 한 물체 사이에 끼어 30 s 씩). 정면은
# 도착하며 이미 봤고 뒤는 지나온 길이라 앞쪽 좌우만. 한 자리 SETTLE + LOOK
# 탐색(12-10, --explore unseen, 기본): home 에서 팔로 둘러보기 + LiDAR 로 지도에 없는 것 -> 그다음 '안 본 바닥 ÷ 이동 거리'가 가장 큰
# 자리로(explore.py). 본 바닥 SEEN_DONE 이상이거나 --objects 개 종류를 다 알면 탐색 끝. 지도가 없으면(가짜 환경) 순찰 점 방식
SEEN_DONE = 0.95
VIEW_NEAR = 0.15       # m: 탐색 자리는 이만큼 가까우면 도착(시야만 맞으면 됨)
SWEEP_W = 1.2          # joint1 을 돌리는 속도(rad/s), 한 칸(50°) 약 0.7 s
SETTLE = 0.5           # 로봇 · 팔이 멈추고 이 시간(s)이 지난 뒤의 후보만 셈(Wi-Fi 영상 지연 포함)
LABEL_VOTES = 2        # v8 라벨: 같은 종류가 이만큼 나오면 그 후보의 종류로 씀(INSPECT 없이 CONFIRM)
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
                 arm_poses=None, nav_timeout=60.0, approach_timeout=20.0, stop_before=None, explore='unseen',
                 reorient='carton', bin_tags=None, cmd_vel='/cmd_vel_smoothed', fake_grasp=False):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.n_objects, self.laps, self.scan_time, self.auto_confirm = objects, laps, scan_time, auto_confirm
        self.arm_poses = arm_poses or {}  # 이름 -> {관절: rad}; 비어 있으면 팔을 제어하지 않음(테스트용)
        self.fake_grasp = fake_grasp  # 시뮬(fake:=ai): 가짜 PICK 은 팔을 물체로 안 가져가 잡기 판정을 건너뜀
        self.reorient = reorient == 'carton' and REORIENT_SCRIPT.exists() and bool(self.arm_poses)
        self.reoriented = None  # 이미 돌려 본 물체 자리(PICK 재시도에선 다시 안 함)
        self.side_tried = None  # APPROACH 가 막혀 옆 진입으로 다시 간 물체 자리(한 번만)
        self.target_obstacle = False  # APPROACH · PICK 중 Nav2 로 자리를 옮길 때 대상도 장애물로(drive_around)
        self.bin_tags = {int(k): v for k, v in (bin_tags or {}).items()}  # AprilTag id -> 종류
        self.bin_slot = {c: c for c in BIN_INSIDE}  # 종류 -> 칸 이름(기본 배치 그대로, 태그를 읽으면 바뀜)
        self.sightings = []  # 자리별 본 횟수(확인할 자리, count_sightings)
        self.bins_read = False
        self.nav_timeout, self.approach_timeout = nav_timeout, approach_timeout
        self.stop_before = stop_before  # 시험용: 이 상태로 넘어가기 직전에 멈추고 INIT(다음 명령 대기)
        g = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=g)
        self.picker = ActionClient(self, Pick, '/manipulation/pick', callback_group=g)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', callback_group=g)
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                                    callback_group=g)
        self.inspector = self.create_client(Inspect, '/perception/inspect', callback_group=g)
        # v8 VLM(12-11 사용자): 멈춰 볼 때마다 사진 한 장으로 보이는 후보 전부에 종류 · 자세(vlm_node --list 일 때만 있음)
        self.labeler = self.create_client(Trigger, '/perception/label', callback_group=g)
        self.label_future = None  # 보낸 라벨 요청: 메인 루프가 label_async 안에서 직접 확인(실행기 콜백 안 씀)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.fault_pub = self.create_publisher(String, '/mission/fault', FAULTS)
        self.ask_pub = self.create_publisher(String, '/mission/ask', LATCHED)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', LATEST)
        # 12-12 사용자: 옆 도킹 중 동적 장애물에 못 멈춤(정면 3 cm 만 봄). collision_monitor 입력으로 보내 Nav2 와 같이
        # FootprintApproach(1 s 앞 footprint)로 감속 · 정지. 막혀 멈추면 STALL_S 진행 없음으로 앎(side_drive). Nav2 없으면 /cmd_vel
        self.cmd_vel = self.create_publisher(TwistStamped, cmd_vel, LATEST)
        self.create_subscription(PoseArray, '/perception/recycling_candidates', self.on_candidates, LATEST)
        self.map_info, self.object_cells, self.obj_lock = None, None, threading.Lock()
        self.walls = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.explore, self.explorer = explore, None  # unseen: 안 본 바닥 탐색(지도 받으면 Explorer), waypoints: 순찰 점
        self.explore_legs = 0  # 지금까지 간 탐색 자리 수(누적, 시험용)
        self.explore_fails = 0  # 연속으로 실패한 탐색 자리 수
        self.lidar = None  # /perception/lidar_candidates(지도에 없는 LiDAR 덩어리)
        self.create_subscription(PoseArray, '/perception/lidar_candidates', lambda m: setattr(self, 'lidar', m), LATEST)
        self.seen_pub = self.create_publisher(OccupancyGrid, '/mission/seen_floor', LATCHED)  # RViz: 본 바닥 0, 안 본 50
        self.objects_pub = self.create_publisher(OccupancyGrid, '/mission/object_map', LATCHED)
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/objects', LATCHED)  # RViz: 기억한 물체 · 상태
        self.bins_pub = self.create_publisher(MarkerArray, '/mission/bins', LATCHED)  # RViz: 칸마다 어느 수거함인지
        # RViz: 확인할 자리(자리별 본 횟수)와 주행 중 따라가는 후보(12-11 사용자)
        self.cands_pub = self.create_publisher(MarkerArray, '/mission/candidates', LATCHED)
        self.cands_t = 0.0
        self.marker_key = None
        self.memory_pub = self.create_publisher(String, '/mission/memory', LATCHED)  # 디버그: 기억 전체(JSON)
        self.event_pub = self.create_publisher(String, '/mission/event', FAULTS)  # 디버그: 판단 한 줄씩(bag 분석용)
        self.verify_pub = self.create_publisher(String, '/mission/verify', FAULTS)  # 놓은 뒤 확인(JSON, bag 재현)
        self.place_obs = None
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
        self.surveying = True  # 탐색 중(본 바닥 칠하기 · 가림막): 12-10 부터 미션 내내 True(보면 바로 집기)
        self.found = 0  # 탐색 한 바퀴에서 찾은 물체 수(12-09: 이 수만큼 처리하면 끝)
        self.candidates, self.object, self.object_t, self._seen = None, None, 0.0, None
        self.target_top = 0.0  # APPROACH 가 본 확인 물체의 꼭대기 높이(m)
        self.track, self.hits = None, 0
        self.goal = self.category = None
        self.pick_tries = self.bin_tries = 0
        self.redock = False  # PLACE 에서 안 닿아 다시 대는 중(물체 하나에 한 번)
        self.side_docked = False  # 캔 칸 옆 도킹으로 들어와 있음: UNDOCK 이 같은 선으로 빠짐
        self.reinspected = False
        self.closer_tried = False
        self.dismissed = []  # 탐색 중 멈춰 봤는데 없던 자리(이번 회차에 다시 안 멈춤)
        self.scanned = False  # 수거 끝 SCAN 은 회차에 한 번
        self.home_scanned = False  # 탐색 처음: home 에서 팔로 둘러보기 + LiDAR 후보
        self.explore_fails = 0
        self.explore_round = 1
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
        if msg.header.frame_id == self.frame and not (self.history and self.history[-1] in TARGET_STATES):
            self.count_sightings(msg)
        if msg.header.frame_id != self.frame or not self.still():  # 움직이는 중 후보는 위치가 틀어져 가짜가 많음
            return
        matched = set()
        with self.obj_lock:
            for p in msg.poses:
                x, y = p.position.x, p.position.y
                o = next((o for o in self.seen_objects if math.hypot(o['x'] - x, o['y'] - y) < OBJECT_MERGE), None)
                q = p.orientation  # localizer: z = 바닥 위 최고 높이(화면 끝에 잘리면 -1), yaw = 긴 축(PCA, map)
                top, axis = max(p.position.z, 0.0), math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
                if o:  # 밀려 움직였으면 새 자리로. top_max: 지금까지 잰 가장 높은 꼭대기(화면 끝에 잘리면 낮게 잼)
                    o.update(x=x, y=y, top=top, axis=axis, hits=o['hits'] + 1, miss=0, top_max=max(o.get('top_max', 0.0), top))
                else:
                    o = dict(x=x, y=y, top=top, axis=axis, hits=1, miss=0, top_max=top)
                    self.seen_objects.append(o)
                if p.position.z >= 0.0 and not (self.history and self.history[-1] in TARGET_STATES):  # 팔 · 손가락이 화면에
                    o['tops'] = (o.get('tops', []) + [p.position.z])[-POSTURE_KEEP:]
                matched.add(id(o))
            gone = self.count_misses(matched)
        for o in gone:
            self.lost(o)

    def count_sightings(self, msg):
        """후보 메시지마다 자리별 본 횟수(움직이는 중 · 화면 끝에 잘린 것 포함). 이미 아는 물체 자리는 셈하지 않음."""
        with self.obj_lock:
            for p in msg.poses:
                x, y = p.position.x, p.position.y
                if self.known(x, y):
                    continue
                o = next((o for o in self.sightings if math.hypot(o['x'] - x, o['y'] - y) < SIGHT_R), None)
                if o:
                    n = o['n'] + 1
                    o.update(x=(o['x'] * o['n'] + x) / n, y=(o['y'] * o['n'] + y) / n, n=n)
                else:
                    self.sightings.append(dict(x=x, y=y, n=1, tried=False))
        if self.t() - self.cands_t > 0.5:
            self.cands_t = self.t()
            self.publish_candidates()

    def publish_candidates(self):
        """RViz /mission/candidates: 확인할 자리 = 원(회색 SIGHT_MIN 미만, 주황 찾아갈 것, 파랑 이미 가 봄) + 본 횟수,
        주행 중 따라가는 후보 = 노란 고리 + 연속 횟수."""
        with self.obj_lock:
            spots = [(o['x'], o['y'], o['n'], o['tried']) for o in self.sightings]
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        stamp = self.get_clock().now().to_msg()
        k = 0
        rows = [(x, y, f'{n}', (0.3, 0.5, 1.0) if tried else (1.0, 0.55, 0.0) if n >= SIGHT_MIN else (0.6, 0.6, 0.6), 0.06)
                for x, y, n, tried in spots]
        if self.track:
            rows.append((self.track[0], self.track[1], f'track {self.hits}/{CONFIRM_HITS}', (1.0, 1.0, 0.0), 0.10))
        for x, y, text, rgb, size in rows:
            for kind in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                m = Marker(type=kind, id=k, ns='mission_candidates')
                k += 1
                m.header.frame_id, m.header.stamp = self.frame, stamp
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = x, y, 1.0
                if kind == Marker.CYLINDER:
                    m.scale.x, m.scale.y, m.scale.z = size, size, 0.01
                    m.pose.position.z = 0.005
                    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 0.7
                else:
                    m.scale.z, m.pose.position.z, m.text = 0.05, 0.10, text
                    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1.0
                arr.markers.append(m)
        self.cands_pub.publish(arr)

    def bearing(self, x, y):
        """로봇 정면에서 map (x, y) 까지 각(rad, 왼쪽 +). 위치를 모르면 0."""
        r = self.robot()
        if r is None:
            return 0.0
        return math.remainder(math.atan2(y - r[1], x - r[0]) - r[2], 2 * math.pi)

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
        # 기억(종류를 아는 물체)까지 지우는 것은 진짜 사라졌을 때만(12-10 bag 1210_6: 한두 번 잡힌 가짜 덩어리가 진짜 pet · can 옆
        # 0.15~0.2 m 에 있다 지워지면서 SAME 0.25 안의 진짜 물체 기억까지 지움). 지운 덩어리가 SEEN_HITS 번 넘게 본 것이고,
        # 그 기억 자리 SAME 안에 지금도 보이는(SEEN_HITS 번 넘게 본) 다른 덩어리가 없을 때만
        if m:
            with self.obj_lock:
                still_there = any(s['hits'] >= SEEN_HITS and math.hypot(s['x'] - m['x'], s['y'] - m['y']) < SAME
                                  for s in self.seen_objects if s is not o)
            if o['hits'] < SEEN_HITS or still_there:
                m = None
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
        target = self.goal if state in TARGET_STATES and not self.target_obstacle else None
        r, res, n = self.robot(), info.resolution, int(math.ceil(OBJECT_R / info.resolution))
        ox, oy = info.origin.position.x, info.origin.position.y
        cells = set()
        for o in seen:
            x, y = o['x'], o['y']
            if target and math.hypot(x - target[0], y - target[1]) < SAME:
                continue
            # 누운 물체: 긴 축으로 LYING_LEN 선분 둘레 OBJECT_R(캡슐), 서 있으면 원(12-09 bag: 20 cm PET 양 끝이 빠졌음)
            half = LYING_LEN / 2 if object_posture(o) == 'lying' else 0.0
            ax, ay = math.cos(o.get('axis', 0.0)), math.sin(o.get('axis', 0.0))
            if r:  # 로봇에서 캡슐 선분까지 거리 < NEAR_ROBOT: 막 내려놓은 물체 · 범퍼 앞, 로봇이 장애물 안에 갇히지 않게
                along = max(-half, min(half, (r[0] - x) * ax + (r[1] - y) * ay))
                if math.hypot(r[0] - x - along * ax, r[1] - y - along * ay) < NEAR_ROBOT:
                    continue
                if touches_footprint(r, x, y, ax, ay, half):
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

    def front_range(self, half_angle=0.09, skip=None):
        """정면에서 ±half_angle 범위 안의 가장 가까운 LiDAR 측정 거리(m). 스캔이 없으면 inf. skip = (x, y) base_footprint: 그
        APPROACH_TARGET_R 안 점(대상 물체)은 뺌."""
        s = self.laser
        if s is None:
            return math.inf
        best = math.inf
        for i, r in enumerate(s.ranges):
            a = math.remainder(s.angle_min + i * s.angle_increment, 2 * math.pi)
            if abs(a) <= half_angle and s.range_min < r < s.range_max:
                if skip and math.hypot(r * math.cos(a) - 0.021 - skip[0], r * math.sin(a) - skip[1]) < APPROACH_TARGET_R:
                    continue
                best = min(best, r)
        return best

    # --- 물체 기억 ----------------------------------------------------------------------------------------------
    def known(self, x, y):
        """(x, y) 를 이미 아는 물체 기억. 종류가 확인된 재활용품은 SAME 안, 종류 없는 자리(ignored · blacklisted)와 상자는
        SAME_OTHER 안만(12-10 사용자, bag 1211_1: 상자 ignored 기억의 0.25 m 가 0.25 m 옆 캔을 450 s 가려 후보에서 뺌)."""
        return next((o for o in self.memory
                     if math.hypot(o['x'] - x, o['y'] - y) < (SAME if o['category'] in CATEGORIES else SAME_OTHER)), None)

    def remember(self, x, y, category, status):
        o = self.known(x, y)
        posture, note = self.posture_note(x, y) if category in CATEGORIES else ('', '')
        if o:
            o.update(category=category or o['category'], status=status, posture=posture or o.get('posture', ''))
        else:
            self.memory.append(dict(x=x, y=y, category=category, status=status, posture=posture))
        self.event(f'object ({x:.2f}, {y:.2f}) {category or "?"}{" " + note if note else ""}: {status}')
        self.publish_memory()

    def posture_note(self, x, y):
        """(x, y) 본 물체의 자세와 근거 글(12-11 사용자: 로그에 standing · lying): ('lying', 'lying (h 0.051 m, 8 views)') 또는
        ('standing', 'standing (VLM)'), 모르면 ('', '')."""
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - x, o['y'] - y), default=None)
            if o is None or math.hypot(o['x'] - x, o['y'] - y) >= VERIFY_R:
                return '', ''
            h, tops, vlm = height_posture(o), sorted(o.get('tops', [])), o.get('posture', '')
        if vlm:
            return vlm, f'{vlm} (VLM)' + (f', h {tops[len(tops) // 2]:.3f} m' if tops else '')
        if h:
            return h, f'{h} (h {tops[len(tops) // 2]:.3f} m, {len(tops)} views)'
        return '', ''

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

    def drive(self, goal, watch=False, progress=False, near=0.0, near_ok=None, avoid=False):
        """_drive + avoid: 주행 중 처음 보는 물체가 CONFIRM_HITS 번 연속 보이면 멈춰서(SETTLE + LOOK) 장애물로 기억시킨 뒤 같은
        목표로 다시 감(AVOID_STOPS 번까지). 12-10 사용자(bag 1210_7 4차: 누운 캔이 바퀴 · 팔이 움직일 때만 보여 장애물 지도에 한 번도
        안 올라감 -> carton 을 들고 수거함 가다 밀어 버림). 탐색(watch)처럼 그 물체를 보러 가지는 않음."""
        stops = 0
        while True:
            result = self._drive(goal, watch, progress, near, near_ok, avoid and stops < AVOID_STOPS)
            if result != 'SEEN':
                return result
            stops += 1
            end = self.t() + SETTLE + LOOK
            while rclpy.ok() and self.t() < end:
                self.label_async()
                time.sleep(0.05)
            x, y = self.track or (0.0, 0.0)
            self.event(f'object ({x:.2f}, {y:.2f}) ahead while driving: stopped to remember it as an obstacle, going on')

    def _drive(self, goal, watch=False, progress=False, near=0.0, near_ok=None, avoid=False):
        """Nav2 주행. 목표가 장애물 위면 GOAL_SHIFT 안 빈 칸으로 옮기고(GOAL_MOVED), 1 s 안에 끝난 실패는 원인별로 처리
        (instant_failure). near > 0 이면 그만큼 가까우면 도착(SUCCEEDED)."""
        gx, gy = goal.pose.position.x, goal.pose.position.y
        if not self.free(gx, gy):
            moved = self.free_near(gx, gy)
            if moved:
                self.fault('GOAL_MOVED', f'({gx:.2f}, {gy:.2f}) in an obstacle -> ({moved[0]:.2f}, {moved[1]:.2f})')
                goal.pose.position.x, goal.pose.position.y = moved
        unstuck = False
        for attempt in range(2):  # Start occupied 면 뒤로 빠진 뒤 한 번 더(물체를 바로 blacklisted 로 버리지 않게)
            start = self.t()
            result = self.drive_once(goal, watch, progress, near, near_ok, avoid)
            if 'patience' in self.nav_error and not unstuck:  # footprint 가 costmap 장애물 안: 비상 대피 뒤 한 번 더
                unstuck = True
                if self.unstick():
                    continue
            if result in ('SUCCEEDED', 'CANDIDATE', 'SEEN', 'STALE', 'SHUTDOWN') or self.t() - start > INSTANT_S:
                self.instant_fails = 0
                return result
            result = self.instant_failure(result)
            if result == 'STUCK' or 'Start occupied' not in self.nav_error:
                return result
        return result

    def obstacle_points(self):
        """base_footprint 의 (x, y, 반지름): LiDAR 점(0.6 m 안, 반지름 0) + 3 번 넘게 본 물체(OBJECT_R). 지금 footprint 안에 있는 것은
        뺌(팔 받침 같은 몸체 반사 · 이미 겹친 것: 넣으면 어느 쪽으로도 못 움직임)."""
        pts = []
        s = self.laser
        if s is not None:
            for i, rng in enumerate(s.ranges):
                if s.range_min < rng < min(s.range_max, 0.6):
                    a = s.angle_min + i * s.angle_increment
                    pts.append((rng * math.cos(a) - 0.021, rng * math.sin(a), 0.0))  # base_scan 은 2.1 cm 뒤
        r = self.robot()
        if r is not None:
            c, sn = math.cos(r[2]), math.sin(r[2])
            with self.obj_lock:
                objs = [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS]
            for ox, oy in objs:
                dx, dy = ox - r[0], oy - r[1]
                pts.append((c * dx + sn * dy, -sn * dx + c * dy, OBJECT_R))
        return [p for p in pts if not in_foot(p[0], p[1], p[2])]

    def turn_clear(self, pts, deg):
        """제자리에서 deg 만큼 도는 동안(5° 마다) footprint 가 pts 에 닿지 않으면 True."""
        steps = [math.radians(a) for a in range(0, deg, 5 if deg > 0 else -5)] + [math.radians(deg)]
        for a in steps:
            c, sn = math.cos(a), math.sin(a)
            for x, y, rad in pts:  # 로봇이 a 돌면 점은 로봇 좌표에서 -a 돈 자리
                if in_foot(c * x + sn * y, -sn * x + c * y, rad + UNSTICK_MARGIN):
                    return False
        return True

    def unstick(self):
        """비상 대피: 안 닿는 가장 작은 회전(UNSTICK_TURNS 차례) 뒤, 앞 -> 뒤 순으로 열린 쪽 UNSTICK_MOVE. 움직였으면 True."""
        pts = self.obstacle_points()
        turn = next((d for d in UNSTICK_TURNS if self.turn_clear(pts, d)), 0)
        if turn:
            self.turn_by(math.radians(turn), w=0.3)
            pts = self.obstacle_points()
        fwd = not any(FOOT[1] <= x - rad < FOOT[1] + UNSTICK_MOVE + UNSTICK_MARGIN and abs(y) < FOOT[2] + rad
                      for x, y, rad in pts)
        back = not any(FOOT[0] - UNSTICK_MOVE - UNSTICK_MARGIN < x + rad <= FOOT[0] and abs(y) < FOOT[2] + rad
                       for x, y, rad in pts)
        move = UNSTICK_MOVE if fwd else -UNSTICK_MOVE if back else 0.0
        self.fault('UNSTICK', f'controller found no free move: turn {turn} deg, then '
                              + (f'{"forward" if move > 0 else "back"} {abs(move):.2f} m' if move else 'no free side'))
        if move:
            self.creep(move)
        return bool(turn or move)

    def creep(self, dist):
        """FSM 직접 직진(+) · 후진(-) dist m, 0.05 m/s, odom 기준(거리에 맞춘 시간 + 2 s 안)."""
        if not self.take_wheels():
            return
        start, end = self.odom_xy, self.t() + abs(dist) / 0.05 + 2.0
        try:
            while rclpy.ok() and start and self.t() < end and not self.stale():
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= abs(dist):
                    break
                self.drive_twist(math.copysign(0.05, dist), 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)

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

    def drive_once(self, goal, watch=False, progress=False, near=0.0, near_ok=None, avoid=False):
        """SUCCEEDED, CANDIDATE(감시 중 새 후보가 확인되어 목표 취소), STALE, TIMEOUT, NO_PROGRESS(progress=True 이고
        NO_PROGRESS_S 동안 목표까지 거리가 NO_PROGRESS_M 도 안 줆) 또는 Nav2의 결과를 반환."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = self.t() + self.nav_timeout
        self.track, self.hits = None, 0
        best, best_t = math.inf, self.t()
        self.nav_error = ''
        while not self.nav_result.done():
            if near and self.distance < near and (near_ok is None or near_ok()):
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
            if avoid and self.watch_candidates(obstacle=True):
                return 'SEEN' if self.stop_nav() else 'CANCEL_FAILED'
            if self.t() > end:
                self.stop_nav()
                return 'TIMEOUT'
            time.sleep(0.05)
        self.nav_goal = None
        res = self.nav_result.result()
        self.nav_error = getattr(res.result, 'error_msg', '') or ''
        return RESULT.get(res.status, f'STATUS_{res.status}')

    def watch_candidates(self, obstacle=False):
        """같은 새 후보가 CONFIRM_HITS번 연속 관측되면 True를 반환하고 self.goal을 설정.
        obstacle=True(GOTO · 수거함 주행): goal 은 그대로 두고, 이미 장애물로 기억한 것과 지금 가는 물체(goal SAME 안)는 뺌."""
        c = self.candidates
        if c is None or c is self._seen:
            return False
        self._seen = c
        new = [p for p in self.new_candidates()
               if all(math.hypot(p[0] - x, p[1] - y) >= VERIFY_R for x, y in self.dismissed)]
        if obstacle:
            with self.obj_lock:
                known = [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS]
            g = self.goal if self.history and self.history[-1] == 'GOTO_OBJECT' and self.goal else None
            new = [p for p in new if all(math.hypot(p[0] - x, p[1] - y) >= OBJECT_MERGE for x, y in known)
                   and not (g and math.hypot(p[0] - g[0], p[1] - g[1]) < SAME)]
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
            if obstacle:
                return True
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
        """궤적을 보내고 결과를 기다림. 결과가 안 와도(12-11 bag 1211_3: 팔은 -100° 에 도착 · 컨트롤러 SUCCEEDED 인데 Wi-Fi 로
        get_result 응답이 빠져 12 s 뒤 ARM_FAILED) 궤적 시간 + REACH_WAIT 뒤 /joint_states 의 팔 관절이 모두 목표 REACH_TOL 안이면
        성공. 그리퍼처럼 팔 관절이 아닌 궤적은 결과만 봄(물체에 막혀 목표에 못 가는 게 정상)."""
        handle = self.wait(client.send_goal_async(goal), 5.0)
        if not handle or not handle.accepted:
            return False
        future = handle.get_result_async()
        names, want = list(goal.trajectory.joint_names), list(goal.trajectory.points[-1].positions)
        arm = all(n in self.arm_q for n in names)
        start = self.t()
        end, wall = start + seconds + 10.0, time.monotonic() + 10 * (seconds + 10.0)
        while not future.done():
            if self.t() > end or time.monotonic() > wall or not rclpy.ok():
                return False
            if arm and self.t() - start > seconds + REACH_WAIT and \
                    all(abs(self.arm_q[n] - w) < REACH_TOL for n, w in zip(names, want)):
                self.get_logger().warning('arm at the goal but no trajectory result yet: taking it as reached')
                return True
            time.sleep(0.02)
        result = future.result()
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
        self.walls = [v >= 65 for v in msg.data]  # 진입로 검사(path_clear)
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
        덩어리도 후보로(서 있는 PET · 장애물 상자). 후보는 정지 상태 3 번으로 기억 -> next_any 가 가까운 것부터 INSPECT."""
        self.home_scanned = True
        pose = self.arm_poses.get('patrol') or self.arm_poses.get('observe')
        if not self.bins_read and self.bin_tags and pose:
            self.bins_read = True
            self.read_bins(pose)
        elif not self.bins_read:
            self.bins_read = True
            self.publish_bins()
        r = self.robot()
        for a in SCAN_J1 if pose and 'joint1' in pose else []:
            if not self.turn_wrist(pose, a):
                return False
            end = self.t() + SETTLE + LOOK
            while rclpy.ok() and self.t() < end:
                self.label_async()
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

    def slot(self, category):
        """종류가 들어갈 칸 이름(BIN_INSIDE · bins 키). 태그를 못 읽었으면 기본 배치."""
        return self.bin_slot.get(category, category)

    def read_bins(self, pose):
        """홈에서: 손목 카메라를 수거함 앞면 가운데로 돌려(joint1 좌우, joint4 위아래, TF 로 두 번 맞춤) AprilTag 를 읽어 칸마다
        종류를 정함(self.bin_slot). 못 읽은 종류는 남은 칸으로(둘 읽으면 셋째는 자동), 그래도 모르면 기본 배치."""
        self.publish_bins()  # 읽기 전(또는 중간에 못 읽으면) 기본 배치를 회색으로
        r = self.robot()
        if r is None:
            return
        slots_y = {s: sum(BIN_INSIDE[s]) / 2 for s in BIN_INSIDE}
        aim = (BIN_FACE_X, sum(slots_y.values()) / len(slots_y), BIN_TAG_Z)
        joints = dict(pose, joint1=math.remainder(math.atan2(aim[1] - r[1], aim[0] - r[0]) - r[2], 2 * math.pi))
        if self.aim_camera(joints, aim, 3, ARM_TIME) is None:
            self.fault('BIN_TAGS', f'no TF {self.frame} -> {CAMERA_FRAME} or arm failed')
            return
        seen = self.find_tags()
        cam = self.camera_pose()
        found, notes = {}, []
        for tag, u, v, corners in seen:
            p = self.tag_in_map(cam, corners) if cam and self.camera_k else None
            how = 'PnP'
            if p is None:  # PnP 실패: 태그 중심 시선이 뒷벽 평면과 만나는 점
                p, how = (ray_plane(cam, self.camera_k, u, v, BIN_BACK_X) if cam and self.camera_k else None), 'ray'
            if p is None:
                continue
            slot = min(slots_y, key=lambda s: abs(slots_y[s] - p[1]))
            category = self.bin_tags.get(tag)
            dx, dy = p[0] - BIN_BACK_X, p[1] - slots_y[slot]
            notes.append(f'tag {tag} {category or "(not in bin_tags)"} at ({p[0]:.2f}, {p[1]:.2f}) {how} -> slot {slot} '
                         f'(map diff {dx:+.2f}, {dy:+.2f})')
            if category and abs(dy) < BIN_SLOT_TOL and slot not in found.values():
                found[category] = slot
        left_c = [c for c in BIN_INSIDE if c not in found]
        left_s = [s for s in BIN_INSIDE if s not in found.values()]
        if len(left_c) == 1:  # 둘 읽으면 셋째는 남은 칸
            found[left_c[0]] = left_s[0]
        read = {s for c, s in found.items() if any(self.bin_tags.get(t) == c for t, *_ in seen)}
        if len(found) == len(BIN_INSIDE):
            self.bin_slot = found
            self.event('bins: ' + ', '.join(f'{c} in the {s} slot (y {slots_y[s]:.2f})' for c, s in found.items())
                       + ' | ' + '; '.join(notes))
        else:
            read = set()
            self.fault('BIN_TAGS', f'read {len(seen)} tags ({"; ".join(notes) or "none"}): keep the default bins')
        self.publish_bins(read)

    def aim_camera(self, joints, aim, tries, seconds, tilt=None):
        """팔을 joints 로 보내고 손목 카메라 가운데가 map 점 aim 을 보게 joint1(좌우) · joint4(위아래)를 TF 로 tries 번 맞춤.
        tilt = joint4 를 처음 값에서 이만큼까지만 바꿈(None = 한계까지). 맞춘 자세(dict) 반환, 팔 · TF 실패면 None."""
        joints = dict(joints)
        lo4, hi4 = LIMITS['joint4']
        if tilt is not None:
            lo4, hi4 = max(lo4, joints['joint4'] - tilt), min(hi4, joints['joint4'] + tilt)
        for _ in range(tries):
            if not self.arm_path([joints], seconds):
                return None
            time.sleep(SETTLE)
            cam = self.camera_pose()
            if cam is None:
                return None
            x, y, z = to_frame(cam, aim)
            h, v = math.atan2(x, z), math.atan2(y, z)  # 광학: x 오른쪽, y 아래, z 앞
            if abs(h) < 0.05 and abs(v) < 0.05:
                break
            joints['joint1'] -= h                                           # joint1 + = 왼쪽
            joints['joint4'] = min(max(joints['joint4'] + v, lo4 + 0.05), hi4 - 0.05)  # joint4 + = 아래로 숙임
        return joints

    def tag_in_map(self, cam, corners):
        """태그 네 모서리(화소, aruco 순서) -> solvePnP 로 태그 중심 map (x, y, z), 실패면 None."""
        import cv2
        import numpy as np
        h = TAG_SIZE / 2
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
        k = np.array(self.camera_k, np.float64).reshape(3, 3)
        d = np.array(getattr(self, 'camera_d', None) or [0.0] * 5, np.float64)
        ok, _, tvec = cv2.solvePnP(obj, np.asarray(corners, np.float64), k, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or tvec[2, 0] <= 0:
            return None
        v = rotate(cam[1], tuple(float(t) for t in tvec.flatten()))
        return cam[0][0] + v[0], cam[0][1] + v[1], cam[0][2] + v[2]

    def publish_bins(self, read=()):
        """RViz /mission/bins: 칸마다 들어갈 종류 글자 + 칸 바닥 판(초록 = 태그로 읽음, 노랑 = 남은 칸으로 정함, 회색 = 기본 배치)."""
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        stamp = self.get_clock().now().to_msg()
        tagged = bool(read) or self.bin_slot != {c: c for c in BIN_INSIDE}
        for i, (category, slot) in enumerate(sorted(self.bin_slot.items(), key=lambda cs: cs[1])):
            lo, hi = BIN_INSIDE[slot]
            rgb = (0.2, 0.9, 0.2) if slot in read else (1.0, 0.85, 0.1) if tagged else (0.6, 0.6, 0.6)
            for k, kind in enumerate((Marker.CUBE, Marker.TEXT_VIEW_FACING)):
                m = Marker(type=kind, id=2 * i + k, ns='mission_bins')
                m.header.frame_id, m.header.stamp = self.frame, stamp
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = (BIN_FACE_X + 2.23) / 2, (lo + hi) / 2, 1.0
                if kind == Marker.CUBE:
                    m.scale.x, m.scale.y, m.scale.z, m.pose.position.z = 2.23 - BIN_FACE_X, hi - lo, 0.02, 0.01
                    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 0.6
                else:
                    m.scale.z, m.pose.position.z, m.text = 0.08, 0.25, category.upper()
                    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1.0
                arr.markers.append(m)
        self.bins_pub.publish(arr)

    def camera_pose(self):
        """map 에서 손목 컬러 광학 좌표계 (위치, 쿼터니언 x y z w), 없으면 None."""
        try:
            t = self.tf.lookup_transform(self.frame, CAMERA_FRAME, Time())
        except Exception:
            return None
        p, q = t.transform.translation, t.transform.rotation
        return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def find_tags(self, frames=10, timeout=5.0):
        """손목 컬러 몇 장에서 AprilTag (id, u, v) 목록(같은 id 는 한 번). camera_info 로 self.camera_k 도 받음."""
        import cv2
        import numpy as np
        images = []
        subs = [self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed',
                                         lambda m: images.append(bytes(m.data)), qos_profile_sensor_data),
                self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info',
                                         lambda m: (setattr(self, 'camera_k', list(m.k)), setattr(self, 'camera_d', list(m.d))),
                                         qos_profile_sensor_data)]
        end = self.t() + timeout
        try:
            while rclpy.ok() and self.t() < end and (len(images) < frames or not getattr(self, 'camera_k', None)):
                time.sleep(0.05)
        finally:
            for sub in subs:
                self.destroy_subscription(sub)
        out, where = {}, {}
        for data in images[-frames:]:
            gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            # 2 배로 키워 찾음(12-11 bag 1211_9: 홈에서 1.5~1.7 m 태그가 약 14 px, 가운데 31 을 못 읽음), 좌표는 원래 크기로
            gray = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
            for name in TAG_DICTS:
                d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
                if hasattr(cv2.aruco, 'ArucoDetector'):
                    corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
                else:
                    corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=cv2.aruco.DetectorParameters_create())
                for c, i in zip(corners, ids.flatten() if ids is not None else []):
                    corners = c[0] / 2
                    u, v = corners.mean(axis=0)
                    where.setdefault(int(i), []).append((float(u), float(v)))
                    out[int(i)] = (int(i), float(u), float(v), corners)
        # 같은 번호가 화면의 두 자리에서 나오면(12-11 1211_14: 31 을 30 으로 잘못 읽어 30 이 둘) 그 번호는 믿지 않음
        for i, uv in where.items():
            if max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in uv for b in uv) > 40.0:
                self.get_logger().warning(f'bin tag {i} seen at two places {sorted(set((round(u), round(v)) for u, v in uv))}: ignored')
                out.pop(i, None)
        self.get_logger().info(f'bin tags: {len(images)} images, ids {sorted(out)}')
        return list(out.values())

    def explore_leg(self):
        """탐색 한 걸음: 안 본 바닥이 가장 많이 보이는 자리로. 본 바닥 SEEN_DONE 이상이거나 갈 자리가 없으면 탐색 끝."""
        e, r = self.explorer, self.robot()
        seen = e.ratio()
        view = e.next_view(r[0], r[1]) if r is not None and seen < SEEN_DONE else None
        if view is None:
            # 12-10 사용자: 탐색이 끝나도 --objects 개를 다 처리 못 했으면 본 바닥을 지우고 다시 탐색(탐색 끝보다 물체가 우선).
            # 못 간 자리(종류 모르는 blacklisted)와 dismissed 도 다시 봄(1210_7 3차: 출발 자리가 나빠 못 간 can 이 끝까지 '?')
            if not self.survey_complete() and self.explore_round < EXPLORE_ROUNDS:
                self.explore_round += 1
                retry = [o for o in self.memory if o['status'] == 'blacklisted' and not o['category']]
                self.memory = [o for o in self.memory if o not in retry]
                self.dismissed = []
                e.reset()
                self.event(f'explore done at {seen * 100:.1f} % with {self.found_kinds()} handled: explore again '
                           f'(round {self.explore_round} of {EXPLORE_ROUNDS}), retry {len(retry)} unreached spots')
                self.publish_memory()
                self.publish_seen()
                return 'PATROL'
            self.report(f'explore done: {seen * 100:.1f} % of the floor seen, round {self.explore_round}')
            return 'RETURN_HOME'
        x, y, yaw, gain, k = view
        e.visit(k)
        if not self.free(x, y) and not self.free_near(x, y):  # 12-12 Isaac: 로봇이 못 서는 자리로 가서 60 s TIMEOUT
            self.event(f'explore: view ({x:.2f}, {y:.2f}) has no spot the robot fits in within {GOAL_SHIFT} m: skipped')
            return 'PATROL'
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
            self.explore_fails += 1
            if self.explore_fails >= EXPLORE_FAILS:  # 비상 대피로도 못 움직이는 중: 다음 자리도 같음
                self.report(f'explore failed {self.explore_fails} times in a row at {e.ratio() * 100:.1f} % seen')
                return 'RETURN_HOME'
        else:
            self.explore_fails = 0
            e.mark(x, y, yaw)  # 도착: 서서 본 시야(이동 중 칠한 것에 더해, 상자 등 가림 반영)
        return 'PATROL'

    def patrol(self):
        if self.stalled():
            return 'RETURN_HOME'
        if not self.move_arm('patrol' if 'patrol' in self.arm_poses else 'observe'):
            return 'INIT'
        # 12-10 사용자: 정찰 · 수거 두 단계 대신 보면 바로 집기. 후보로 가서 둘러보기 -> INSPECT -> 집을 것이면 바로 CONFIRM ->
        # APPROACH -> PICK -> 수거함 -> 여기로 돌아와 다음 후보(가장 가까운 것), 없으면 안 본 바닥 탐색. 물체마다 한 번만 찾아가고
        # 집은 물체는 장애물 지도에서 바로 빠짐(정찰 동안 안 집은 물체 사이에 끼던 것, bag 1210_4 · 1210_6)
        if self.explorer is not None and not self.home_scanned:
            if not self.home_scan():
                return 'INIT'
            return 'PATROL'
        # 종류를 다 처리했으면 남은 미확인 자리는 안 봄(12-11 bag 1211_3 113733: 3 개 다 넣고 주행 중 기억한 상자 두 곳을 INSPECT, 60 s)
        if self.survey_complete():  # --objects 개 종류를 다 처리(넣음 · 건너뜀): 더 찾을 게 없음
            self.report('all kinds handled')
            return 'RETURN_HOME'
        if self.next_any():  # 확정 물체 · 확인할 자리 중 가장 가까운 것(12-11 사용자)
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

    def next_any(self):
        """아직 INSPECT 안 한 물체(정지 3 번)와 확인할 자리(SIGHT_MIN 번) 중 로봇에서 가장 가까운 것을 goal 로. 없으면 False."""
        r = self.robot() or (0.0, 0.0, 0.0)
        d = lambda p: math.hypot(p[0] - r[0], p[1] - r[1])
        objs = self.unhandled()
        with self.obj_lock:
            seen = [(o['x'], o['y']) for o in self.seen_objects if o['hits'] >= SEEN_HITS]
            spots = [o for o in self.sightings if o['n'] >= SIGHT_MIN and not o['tried'] and not self.known(o['x'], o['y'])
                     and all(math.hypot(o['x'] - x, o['y'] - y) >= SIGHT_R for x, y in seen)]
        best_o = min(objs, key=d, default=None)
        best_s = min(spots, key=lambda o: d((o['x'], o['y'])), default=None)
        if best_o is None and best_s is None:
            return False
        if best_s is not None and (best_o is None or d((best_s['x'], best_s['y'])) < d(best_o)):
            with self.obj_lock:
                best_s['tried'] = True
            self.goal = (best_s['x'], best_s['y'])
            self.event(f"seen {best_s['n']} times at ({best_s['x']:.2f}, {best_s['y']:.2f}) (far, moving or cut at the "
                       f"image edge): go and look")
            return True
        self.goal = best_o
        self.event(f'not inspected yet: ({best_o[0]:.2f}, {best_o[1]:.2f}) -> go and look')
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
        """처리한 재활용품 종류(넣음 · 건너뜀: "pick up the cans" 여도 셋을 다 봐야 끝)."""
        return sorted({o['category'] for o in self.memory if o['category'] in CATEGORIES and o['status'] in ('picked', 'skipped')})

    def survey_complete(self):
        """끝: 처리한 종류가 --objects 개(12-09 사용자: can · pet · carton 셋만 나옴)."""
        return len(self.found_kinds()) >= self.n_objects

    def report(self, why):
        """끝 보고(12-10 사용자: 못 찾은 것은 묻지 않고 알리기): 넣은 것 · 건너뛴 것 · 못 넣은 것 · 못 찾은 종류."""
        by = lambda st: sorted(o['category'] for o in self.memory if o['category'] in CATEGORIES and o['status'] == st)
        missing = sorted(set(CATEGORIES) & set(self.targets) - {o['category'] for o in self.memory})
        self.event(f'done ({why}): put in bins {by("picked")}, skipped {by("skipped")}, '
                   f'failed {by("place_failed") + by("blacklisted")}, not found {missing}')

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

    def lying_axis(self, gx, gy):
        """goal 의 물체가 누워 있으면 긴 축 방향(map, rad), 서 있거나 모르면 None."""
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - gx, o['y'] - gy), default=None)
        if o is None or math.hypot(o['x'] - gx, o['y'] - gy) >= OBJECT_MERGE or 'axis' not in o:
            return None
        return o['axis'] if object_posture(o) == 'lying' else None

    def standoff(self, gx, gy, heading, far=False, side=False):
        """물체 앞 STANDOFF 자리와 방향. 누운 물체는 긴 축을 따라(시연: 누운 캔 · 병 · 종이팩은 늘 로봇 쪽으로 세로,
        손목 회전이 없어 가로로 누운 물체는 손가락이 양 끝에 걸림), 축의 가까운 쪽 끝에서. 다른 본 물체
        (Nav2 objects_layer) 가까이면 방향을 돌려 비어 있는 쪽. 자리에서 물체까지 APPROACH 진입로가 벽에 막히면(path_clear) 다음 자리,
        축 방향이 다 막히면 2순위(옆). side = 축 방향은 건너뜀(APPROACH 가 실제로 막힘)."""
        with self.obj_lock:
            others = [(o['x'], o['y']) for o in self.seen_objects
                      if o['hits'] >= SEEN_HITS and math.hypot(o['x'] - gx, o['y'] - gy) >= OBJECT_MERGE]
        axis = self.lying_axis(gx, gy)
        tiers = [[(t, STANDOFF) for t in (0, 45, -45, 90, -90, 135, -135)]]
        if axis is not None:  # 축 방향 양 끝 · ±20°, 거리 LYING_STANDOFF
            # (12-10 사용자: 벽 · 다른 물체 옆이라도 한쪽 끝은 대개 빔. APPROACH 가 물체로 직진하니 조금 멀어도 축 방향만 맞으면 됨)
            heading = axis if abs(math.remainder(axis - heading, 2 * math.pi)) <= math.pi / 2 else axis + math.pi
            # 각도 단계(12-11 사용자, bag 1211_18: 거리 먼저 섞으니 벽 옆 PET 가 cost 로 +20° 자리에 뽑혀 VLA 2/2 빗나감): 정면 · 반대편
            # (모든 거리) -> ±10° -> ±20°, 앞 단계에 빈 자리가 있으면 다음 단계는 안 봄. 축 방향이 다 막혀 있을 때만 아무 방향(옆)
            along = lambda ds: [[(t, d) for d in ds for t in ts] for ts in ((0, 180), (10, -10, 170, -170), (20, -20, 160, -160))]
            tiers = along(LYING_STANDOFF) + [[(t, STANDOFF) for t in (45, -45, 90, -90, 135, -135)]]
            if far:  # reorient 뒤 realign: 축 방향만, 멀리서(가까우면 MPPI 가 물체 캡슐 옆에서 움찔, bag 1211_5), 없으면 None
                tiers = along(REALIGN_STANDOFF)
            elif side:
                tiers = tiers[-1:]
        n_along = 0 if axis is None or side else 3  # 앞 n_along 단계 = 축 방향(APPROACH 가 중심 LYING_CENTER_X 에서 멈춤)
        ends = [LYING_CENTER_X if k < n_along else PICK_X for k in range(len(tiers))]
        # 한 단계 안에서는 전역 costmap 값이 확실히 낮은 자리(12-10 bag 1210_5: 처음 찾은 빈 자리가 I1 벽 끝과 PET 사이 높은 cost
        # 틈이라 MPPI 가 마지막 10 cm 를 10 s 기어감). 최저 + STANDOFF_COST_TOL 안이면 앞 순서(지금 방향에 가까운 쪽 · STANDOFF 거리)
        for tier, end in zip(tiers, ends):
            ok = []  # (cost, 자리) 원래 순서대로
            for turn, dist in tier:
                h = heading + math.radians(turn)
                sx, sy = gx - dist * math.cos(h), gy - dist * math.sin(h)
                # free(.., h): footprint 를 실제로 설 방향 h 로 검사(12-12 bag 171537: 아무 방향이나 들어가면 통과시켜, -73° 로는 뒤가
                # 캔에 닿아 GridBased 실패 -> AnyHeading 이 176° 로 세우고 '성공' -> APPROACH 가 시야 밖 종이팩을 21 s 기다림)
                if (all(math.hypot(sx - x, sy - y) >= STANDOFF_CLEAR for x, y in others) and self.free(sx, sy, h)
                        and self.path_clear(gx, gy, h, dist, end)):
                    ok.append((self.cost(sx, sy), (sx, sy, h)))
            if ok:  # 최저 + STANDOFF_COST_TOL 안의 첫 자리(확실히 나은 곳이 아니면 정면 쪽)
                low = min(c for c, _ in ok)
                return next(spot for c, spot in ok if c <= low + STANDOFF_COST_TOL)
        if far:
            return None
        return gx - STANDOFF * math.cos(heading), gy - STANDOFF * math.sin(heading), heading

    def path_clear(self, gx, gy, h, start, end):
        """물체 (gx, gy) 를 h 방향으로 보며 거리 start 에서 end 까지 다가가는 동안(PATH_STEP 마다) footprint + PATH_MARGIN 이 지도 벽
        칸에 안 닿으면 True. 지도가 없으면 True."""
        info, walls = self.map_info, self.walls
        if info is None or walls is None:
            return True
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        c, s = math.cos(h), math.sin(h)
        xs = [FOOT[0] - PATH_MARGIN + k * 0.02 for k in range(int((FOOT[1] - FOOT[0] + 2 * PATH_MARGIN) / 0.02) + 1)]
        ys = [-FOOT[2] - PATH_MARGIN + k * 0.02 for k in range(int((2 * FOOT[2] + 2 * PATH_MARGIN) / 0.02) + 1)]
        d = start
        while True:
            rx, ry = gx - d * c, gy - d * s
            for fx in xs:
                for fy in ys:
                    i, j = int((rx + c * fx - s * fy - ox) / res), int((ry + s * fx + c * fy - oy) / res)
                    if 0 <= i < info.width and 0 <= j < info.height and walls[j * info.width + i]:
                        return False
            if d <= end:
                return True
            d = max(end, d - PATH_STEP)

    def free(self, x, y, heading=None):
        """Nav2 전역 costmap 에서 (x, y) 가 갈 수 있는 곳: 중심이 COST_FREE 미만이고 footprint 가 어느 한 방향으로는(heading 을
        주면 그 방향으로) 들어감. costmap 이 없으면(가짜 환경) True."""
        return 0 <= self.cost(x, y) < COST_FREE and self.fits(x, y, heading)

    def fits(self, x, y, heading=None):
        """footprint 외곽선이 lethal(100) · 지도 밖에 안 닿는 방향(15° 간격)이 하나라도 있나(heading 을 주면 그 방향만). Smac 은
        goal_heading_mode ALL_DIRECTION 에서도 외곽선이 lethal 에 닿으면 "Goal was in lethal cost". 12-12 Isaac 미션: 탐색 목표
        (1.35, 1.03) 이 중심 cost 89 · 24 방향 모두 안 들어가 60 s TIMEOUT(중심 한 칸만 보면 뒤 모서리 0.26 m 를 놓침)"""
        for a in ([heading] if heading is not None else [math.radians(d) for d in range(0, 360, 15)]):
            c, s = math.cos(a), math.sin(a)
            if all(self.cost(x + c * fx - s * fy, y + s * fx + c * fy) < 100 for fx, fy in FOOT_EDGE):
                return True
        return False

    def cost(self, x, y):
        """Nav2 전역 costmap 값(0~100, 모름 -1). 지도 밖은 101, costmap 이 없으면(가짜 환경) 0."""
        c = self.costmap
        if c is None:
            return 0
        i = int((x - c.info.origin.position.x) / c.info.resolution)
        j = int((y - c.info.origin.position.y) / c.info.resolution)
        if not (0 <= i < c.info.width and 0 <= j < c.info.height):
            return 101
        return c.data[j * c.info.width + i]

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
        # 목표 자리 GOTO_NEAR 안이고 물체가 이미 시야 안이면 도착(12-10 bag 1210_7: 0.18 m 앞에서 MPPI 가 최종 방향부터 맞추다 목표가
        # 옆에 놓여 30 s). INSPECT 는 시야만, APPROACH 는 물체 쪽으로 스스로 돎
        result = self.drive(self.pose(sx, sy, heading), progress=True, near=GOTO_NEAR, avoid=True,
                            near_ok=lambda: self.in_view(gx, gy) and abs(self.bearing(gx, gy)) < GOTO_AHEAD)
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
        self.closer_tried = False
        o = self.known(*self.goal)
        if not self.surveying and o and o['status'] == 'found':
            self.category = o['category']
            if self.category not in self.targets:  # 탐색 뒤에 명령이 바뀌지는 않지만 안전하게
                self.remember(*self.goal, self.category, 'skipped')
                return 'PATROL'
            self.remember(*self.goal, self.category, 'unknown')
            return 'CONFIRM'
        lab = self.labeled(*self.goal)
        if lab:  # v8 라벨이 이미 붙음: INSPECT 없이(12-11 사용자). 명령 밖 종류면 건너뜀
            self.category = lab[0]
            self.event(f'({self.goal[0]:.2f}, {self.goal[1]:.2f}) already labeled {lab[0]} {lab[1]} by the VLM: no INSPECT')
            if self.category not in self.targets:
                self.remember(*self.goal, self.category, 'skipped')
                return 'PATROL'
            self.remember(*self.goal, self.category, 'unknown')
            return 'CONFIRM'
        return 'INSPECT'

    def ask_vlm(self):
        return self.vlm_reply(self.send_vlm())

    def send_vlm(self):
        """/perception/inspect 요청을 보내고 future 를 반환(못 보내면 None)."""
        if not self.inspector.wait_for_service(timeout_sec=5.0):
            self.fault('NO_VLM', 'no /perception/inspect')
            return None
        target = self.pose(*self.goal)
        with self.obj_lock:  # z = 지금까지 잰 가장 높은 꼭대기(기록용: vlm_node 는 판정에 높이를 쓰지 않음, 12-09 사용자)
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]), default=None)
        if o and math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < SAME:
            target.pose.position.z = float(o.get('top_max', o.get('top', 0.0)))
        return self.inspector.call_async(Inspect.Request(target=target))

    def vlm_reply(self, future):
        if future is None:
            return None
        reply = self.wait(future, 30.0)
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
            with self.obj_lock:  # 옆 물체의 기억까지 지우지 않게 SAME_OTHER 안만(1211_1: 상자 옆 캔)
                self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - gx, o['y'] - gy) >= SAME_OTHER]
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
        self.category = reply.category
        self.set_posture(reply.category, posture_of(reply))  # v8 INSPECT: 자세도 기억(누운 축 · PICK 지시문)
        self.remember(*self.goal, reply.category, 'unknown')
        return 'CONFIRM'

    def set_posture(self, category, posture):
        """goal 의 본 물체에 VLM 종류 · 자세(v9: 자세도 VLM 이 먼저)를 붙이고, 높이 자세와 다르면 알림(VLM 학습 데이터용)."""
        if not posture:
            return
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]), default=None)
            if not o or math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) >= VERIFY_R:
                return
            o['category'], o['posture'] = category, posture
            h, tops = height_posture(o), o.get('tops', [])
        if h and h != posture:
            self.event(f'posture: localizer {h} (h {sorted(tops)[len(tops) // 2]:.3f} m, {len(tops)} views) vs VLM {posture} -> {posture}')

    def recheck_posture(self):
        """PICK 실패 뒤 다시 잡기 전(12-11 사용자, bag 1211_4: 누운 PET 를 선 병으로 알고 두 번 다 선 병 지시): 그 물체의 높이 기록을
        지우고 PICK_BACK 물러나 멈춰 다시 잼(쓰러졌거나 밀렸을 수 있음). VLM 에 다시 물음(v9 자세 먼저, 못 받으면 높이) -> align_lying(누웠으면
        지금 긴 축 방향으로 다시 섬). CONFIRM 은 안 거침(사용자에게 다시 묻지 않게)."""
        with self.obj_lock:
            for o in self.seen_objects:
                if math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < VERIFY_R:
                    o['tops'] = []
        self.back_off(PICK_BACK)
        time.sleep(SETTLE + 1.5)  # 멈춘 뒤 localizer 높이 몇 장
        lab = self.labeled(*self.goal)
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]), default=None)
            h = height_posture(o) if o and math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < VERIFY_R else ''
        reply = self.ask_vlm()  # v9: VLM 자세가 먼저, 못 받으면 높이
        if reply and reply.category == self.category and posture_of(reply):
            self.set_posture(self.category, posture_of(reply))
        else:
            with self.obj_lock:
                if o and math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < VERIFY_R:
                    o['posture'] = ''  # 예전 VLM 자세 대신 새 높이
        self.event(f'pick failed, looked again: VLM {reply.detail if reply else "no answer"}, height {h or "?"} -> '
                   f'{(self.labeled(*self.goal) or ("", "?"))[1] or "?"} (was {lab[1] if lab else "?"})')
        self.align_lying()

    def inspect(self):
        """물체 앞(정지): 먼저 localizer 가 그 자리에 뭔가 보는지 확인(VERIFY_S). 확실히 보이는 자리인데 없으면 ignored 로 두고
        기억에서 지움(가짜 후보 · 밀려난 물체). 시야 밖이면(물체 앞 자리가 어긋남) 그대로 VLM 에 물어봄."""
        gx, gy = self.goal
        b = self.bearing(gx, gy)
        if abs(b) > FACE_TOL:  # 물체 쪽을 봄(VLM 영상 · 있음 확인 모두 정면 기준). 돌다 모서리가 닿을 자리면 그대로
            if self.turn_clear(self.obstacle_points(), round(math.degrees(b))):
                self.turn_by(b, w=0.3)
            else:
                self.fault('FACE_BLOCKED', f'object {math.degrees(b):.0f} deg off, no room to turn')
        # 정면만 봄: 있음 확인(VERIFY_S). 12-12 사용자: 둘러보기(joint1 ±60°)는 뺌(필요 없고 시간만 듦)
        seen = self.front_seen(gx, gy)
        if seen and not self.closer_tried and self.target_cut(gx, gy):  # 잘린 영상으로 묻지 않음: 다가가 다시 봄
            self.closer_tried = True
            self.event(f'({gx:.2f}, {gy:.2f}) cut at the image edge or not in front: {CLOSER:.2f} m closer before asking')
            self.move_closer()
        if not seen and self.in_view(gx, gy):
            self.event(f'nothing at ({gx:.2f}, {gy:.2f}) in plain view: ignored and forgotten')
            self.remember(gx, gy, '', 'ignored')
            with self.obj_lock:
                self.seen_objects = [o for o in self.seen_objects if math.hypot(o['x'] - gx, o['y'] - gy) >= VERIFY_R]
            return 'PATROL'
        return self.judge(self.vlm_reply(self.send_vlm()), again=False)

    def front_seen(self, gx, gy):
        """정면(지금 자세) 후보에 goal 이 VERIFY_S 안에 보이면 True."""
        end = self.t() + SETTLE + 2.0 + VERIFY_S
        while rclpy.ok() and self.t() < end:
            if self.still():
                if any(math.hypot(x - gx, y - gy) < VERIFY_R for x, y in self.all_candidates()):
                    return True
                end = min(end, self.t() + VERIFY_S)
            time.sleep(0.05)
        return False

    def target_cut(self, gx, gy):
        """정면 후보에서 goal 이 화면 끝에 잘림(localizer 가 z = 0 으로 보냄) 또는 정면에 안 보임."""
        c = self.candidates
        if not c or c.header.frame_id != self.frame or self.t() - self.candidates_t > 1.0:
            return True
        near = [p for p in c.poses if math.hypot(p.position.x - gx, p.position.y - gy) < VERIFY_R]
        return not near or all(p.position.z < 0.0 for p in near)  # localizer: 잘린 덩어리 z = -1

    def move_closer(self):
        """물체 쪽(정면)으로 CLOSER 만큼 직진(앞 범퍼 LiDAR 에 막히면 덜), 그 뒤 SETTLE + 후보 갱신 기다림."""
        room = self.front_gap() - 0.05
        if room > 0.02:
            self.creep(min(CLOSER, room))
        end = self.t() + SETTLE + LOOK
        while rclpy.ok() and self.t() < end:
            time.sleep(0.05)

    def label_async(self):
        """멈춰 보는 중(메인 루프에서 자주 부름): 보낸 라벨 요청이 끝났으면 후보 기억에 붙이고, 없고 정지 상태면 새로 보냄
        (한 번에 하나). 서버가 없으면(--list 아님) 그냥 둠.
        12-11 bag 1211_3: 답을 add_done_callback 으로 ROS 실행기 스레드에서 처리하자 첫 답 뒤로 /joint_states · 팔 결과가 끊겨
        home 스캔 -100° 에서 두 번 ARM_FAILED -> 답은 여기(메인 스레드)서만 읽음."""
        f = self.label_future
        if f is not None:
            if not f.done():
                return
            self.label_future = None
            try:
                r = f.result()
                self.on_labels(json.loads(r.message) if r and r.success else [])
            except Exception as e:  # 라벨 하나 때문에 미션이 멈추면 안 됨
                self.get_logger().warning(f'label reply ignored: {type(e).__name__}: {e}')
            return
        if self.labeler.service_is_ready() and self.still():
            self.label_future = self.labeler.call_async(Trigger.Request())

    def on_labels(self, labels):
        with self.obj_lock:
            for lab in labels:
                o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - lab['x'], o['y'] - lab['y']), default=None)
                if o is None or math.hypot(o['x'] - lab['x'], o['y'] - lab['y']) >= VERIFY_R:
                    continue
                votes = o.setdefault('votes', [])
                votes.append((lab['category'], lab['posture']))
                cats = [c for c, _ in votes]
                top = max(set(cats), key=cats.count)
                if cats.count(top) >= LABEL_VOTES:
                    postures = [p for c, p in votes if c == top]
                    o['category'], o['posture'] = top, max(set(postures), key=postures.count)

    def labeled(self, x, y):
        """(x, y) 후보에 붙은 v8 라벨 (종류, 자세) 또는 None."""
        with self.obj_lock:
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - x, o['y'] - y), default=None)
        if o is None or math.hypot(o['x'] - x, o['y'] - y) >= VERIFY_R or not o.get('category'):
            return None
        return o['category'], object_posture(o)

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

    def align_lying(self, force=False):
        """CONFIRM -> APPROACH 직전: 누운 물체인데 로봇이 긴 축을 따라 보고 있지 않으면 축 방향 STANDOFF 자리로 다시 감(12-10 사용자:
        VLA 는 로봇 쪽으로 세로로 누운 물체만 배움. 1210_3: GOTO 때는 높이를 몰라(화면 끝에 잘림) 아무 방향으로 왔고, INSPECT 에서
        4 cm = 누움을 알았지만 그대로 비스듬히 접근 -> 손가락이 빗나감). 대상은 장애물 지도에 둔 채 주행(drive_around).
        축 방향으로 서 있어도 거기서 물체까지 진입로가 벽에 막히면(path_clear, bag 1211_16 I2 주머니) 2순위(옆) 자리로.
        못 가면 그 자리에서 접근."""
        gx, gy = self.goal
        axis, r = self.lying_axis(gx, gy), self.robot()
        if axis is None or r is None:
            return
        heading = math.atan2(gy - r[1], gx - r[0])
        side = False
        if abs(math.remainder(heading - axis, math.pi)) < math.radians(LYING_TOL):
            if force or self.path_clear(gx, gy, heading, math.hypot(gx - r[0], gy - r[1]), LYING_CENTER_X):
                return
            side = True
            self.event('along the axis but the way in is blocked by a wall: side entry')
        spot = self.standoff(gx, gy, heading, far=force, side=side)
        if spot is None:
            self.fault('REALIGN_FAILED', f'no free spot along the axis {math.degrees(axis):.0f} deg: approach from here')
            return
        sx, sy, h = spot
        self.event(f'lying object axis {math.degrees(axis):.0f} deg, robot looks along {math.degrees(heading):.0f} deg: '
                   f'realign to ({sx:.2f}, {sy:.2f}, {math.degrees(h):.0f} deg)')
        result = self.drive_around(self.pose(sx, sy, h))
        if result != 'SUCCEEDED':
            self.fault('REALIGN_FAILED', f'{result}: approach from here')

    def drive_around(self, pose):
        """대상 물체를 장애물 지도에 둔 채 Nav2 주행(APPROACH · PICK 중에는 대상이 빠져 있어 그 위로 지나갈 수 있음)."""
        self.target_obstacle = True
        self.publish_objects()
        try:
            return self.drive(pose, progress=True)
        finally:
            self.target_obstacle = False
            self.publish_objects()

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
        lab = self.labeled(*self.goal)
        lying = bool(lab and lab[1] == 'lying')
        ref = None  # 밀기 감지 기준: (odom xy, 그때 목표 거리, 그때 측정 수)
        meas, last_meas = 0, None  # localizer 새 측정 수(recycling_pose · 후보 시각이 바뀔 때마다)
        blocked = None  # 몸통 진로에 점이 보인 시각
        turned = 0.0  # 놓친 물체 쪽으로 마지막에 돈 시각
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
                    # 기억한 자리가 정면 밖이면 그쪽으로 돎(12-12 bag 171537: realign 이 176° 로 끝나 종이팩이 왼쪽 100°, 21 s 0 속도
                    # -> APPROACH_TIMEOUT). 돈 뒤 2 s 는 localizer 를 기다림
                    b = self.bearing(*self.goal)
                    if abs(b) > FACE_TOL and self.t() - turned > 2.0:
                        turned = self.t()
                        if self.turn_clear(self.obstacle_points(), round(math.degrees(b))):
                            self.event(f'approach: object out of view {math.degrees(b):.0f} deg off: turn to it')
                            self.turn_by(b, w=0.3)
                        else:
                            self.fault('FACE_BLOCKED', f'object {math.degrees(b):.0f} deg off, no room to turn')
                    time.sleep(0.05)
                    continue
                x, y, near = t
                bearing = math.atan2(y, x)
                # 거리 오차: 누운 물체는 앞 끝(모르면 중심을 더 멀리), 서 있으면 중심
                err = (near - LYING_NEAR_X if near is not None else x - LYING_CENTER_X) if lying else x - PICK_X
                hit = self.body_hit(max(err, 0.0), x, y)
                if hit is None:
                    blocked = None
                elif blocked is None:
                    blocked = self.t()
                    self.drive_twist(0, 0)
                    self.event(f'approach: LiDAR point ({hit[0]:.2f}, {hit[1]:+.2f}) in the robot path: wait '
                               f'{APPROACH_SIDE_WAIT:.0f} s')
                if blocked is not None:
                    if self.t() - blocked > APPROACH_SIDE_WAIT:
                        return self.approach_stuck(f'LiDAR point ({hit[0]:.2f}, {hit[1]:+.2f}) in the robot path '
                                                   f'{err:.2f} m before the pick spot')
                    self.drive_twist(0, 0)
                    time.sleep(0.05)
                    continue
                if PICK_TOL[0] < err < PICK_TOL[1] and abs(bearing) < 0.05:
                    if lying:
                        self.event(f'approach lying: center {x:.3f} m, front end {f"{near:.3f} m" if near is not None else "unknown"}')
                    return 'PICK'
                # 밀기 감지는 직선 거리로, 앞으로 나갈 때만(12-11 bag 1211_9: x 로 재니 물체 쪽으로 도는 동안 x 가 커져 0.37 m 에서
                # '밀고 있음' 오판 -> VLA 가 빈 카펫을 잡음)
                dist = math.hypot(x, y)
                if (self.object_t, self.candidates_t) != last_meas:
                    last_meas, meas = (self.object_t, self.candidates_t), meas + 1
                if abs(bearing) >= 0.2 or dist > PUSH_NEAR:  # 제자리에서 도는 중(v 0) · 아직 멂
                    ref = None
                elif ref is None or ref[1] - dist >= PUSH_GAIN:  # 가까워지는 중: 기준을 지금으로
                    ref = (self.odom_xy, dist, meas)
                elif (ref[0] and self.odom_xy and meas - ref[2] >= PUSH_MEAS
                      and math.hypot(self.odom_xy[0] - ref[0][0], self.odom_xy[1] - ref[0][1]) >= PUSH_ODOM):
                    self.event(f'object stays {dist:.3f} m away while driving {PUSH_ODOM:.2f} m: pushing it, pick from here')
                    return 'PICK'
                w = max(-0.3, min(0.3, 1.5 * bearing))
                v = max(-0.03, min(0.05, 0.6 * err)) if abs(bearing) < 0.2 else 0.0
                self.drive_twist(v, w)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'INIT'

    def body_hit(self, ahead, tx, ty):
        """앞으로 ahead m 더 갈 footprint(+ APPROACH_SIDE_M) 안의 LiDAR 점 (x, y)(base_footprint), 없으면 None. 몸체 반사(0.12 m 안)와
        대상 물체(tx, ty 에서 APPROACH_TARGET_R 안, 서 있으면 LiDAR 에 보임)는 뺌."""
        s = self.laser
        if s is None:
            return None
        for i, rng in enumerate(s.ranges):
            if not max(s.range_min, 0.12) < rng < s.range_max:
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = rng * math.cos(a) - 0.021, rng * math.sin(a)  # base_scan 은 2.1 cm 뒤
            if math.hypot(x - tx, y - ty) < APPROACH_TARGET_R:
                continue
            if FOOT[0] < x < FOOT[1] + ahead + APPROACH_SIDE_M and abs(y) < FOOT[2] + APPROACH_SIDE_M:
                return x, y
        return None

    def approach_stuck(self, why):
        """APPROACH 를 몸통 진로 막힘으로 멈춤: 조금 뒤로 빠짐. 누운 물체면 한 번 2순위(옆) 자리로 다시 가서 APPROACH(종이팩은
        PICK 앞 reorient 가 돌림), 아니면 이 물체는 blacklist, PATROL."""
        self.drive_twist(0, 0)
        self.fault('APPROACH_STUCK', why)
        self.back_off(0.05)
        gx, gy = self.goal
        r = self.robot()
        if self.side_tried != self.goal and r is not None and self.lying_axis(gx, gy) is not None:
            self.side_tried = self.goal
            sx, sy, h = self.standoff(gx, gy, math.atan2(gy - r[1], gx - r[0]), side=True)
            self.event(f'approach blocked along the axis: side entry ({sx:.2f}, {sy:.2f}, {math.degrees(h):.0f} deg)')
            if self.drive_around(self.pose(sx, sy, h)) == 'SUCCEEDED':
                return 'APPROACH'
            self.fault('REALIGN_FAILED', 'side entry not reached')
        self.remember(*self.goal, self.category, 'blacklisted')
        return 'PATROL'

    def target(self):
        """APPROACH 대상 = CONFIRM 한 물체(self.goal)의 base_footprint (x, y, 앞 끝 x 또는 None), 못 찾으면 None.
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
                near = o.pose.position.z
                return x, y, (near if near > 0.0 else None)
        cand = self.candidates
        if cand and cand.header.frame_id == self.frame and now - self.candidates_t <= 1.0 and cand.poses:
            p = min(cand.poses, key=lambda p: math.hypot(p.position.x - gx, p.position.y - gy)).position
            if math.hypot(p.x - gx, p.y - gy) < SAME:
                dx, dy = p.x - r[0], p.y - r[1]
                return c * dx + s * dy, -s * dx + c * dy, None
        return None

    def pick(self):
        if not self.picker.wait_for_server(timeout_sec=10.0):
            self.fault('NO_VLA', 'no /manipulation/pick')
            self.remember(*self.goal, self.category, 'blacklisted')
            return 'PATROL'
        lab = self.labeled(*self.goal)
        # 12-11 사용자: 축 방향 진입이 먼저, 축 방향으로 못 들어와(2순위 옆 자리) 축과 어긋나 있을 때만 reorient
        if (self.reorient and self.category == 'carton' and lab and lab[1] == 'lying' and self.reoriented != self.goal
                and not self.along_axis()):
            self.reoriented = self.goal
            if not self.run_reorient():
                self.realign_after_reorient()
                return 'APPROACH'  # 축 방향 자리에서 다시 다가가 잡음(reorient 는 다시 안 함)
        # VLA 시작 조건 = 시연의 시작 조건(docs/data/teleop_v3.md): 팔 ready(x 자세), 그리퍼 열림
        if not self.move_arm('ready'):
            return 'INIT'
        self.grip(GRIPPER_OPEN)
        target = PoseStamped()  # 확인한 물체: z = localizer 꼭대기 높이(vla_node 가 upright / lying 결정, 0 = 모름)
        target.header.frame_id = 'base_footprint'
        lab = self.labeled(*self.goal)
        # z = 자세(v8): lying 0.05 · standing 0.15(vla_node 가 0.10 m 경계로 지시문을 정함, README), 모르면 0
        self.target_top = (0.05 if lab[1] == 'lying' else 0.15) if lab and lab[1] else 0.0
        target.pose.position.x, target.pose.position.z = PICK_X, float(self.target_top)
        self.event(f'VLA pick {self.category} {self.posture_note(*self.goal)[1] or "posture unknown"}')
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
            self.recheck_posture()
            return 'APPROACH'
        self.fault('PICK_FAILED', msg)
        self.remember(*self.goal, self.category, 'blacklisted')
        return 'PATROL'

    def along_axis(self):
        """로봇이 goal 쪽을 보는 방향이 누운 물체의 긴 축과 LYING_TOL 안이면 True(축 · 위치를 모르면 True)."""
        gx, gy = self.goal
        axis, r = self.lying_axis(gx, gy), self.robot()
        if axis is None or r is None:
            return True
        return abs(math.remainder(math.atan2(gy - r[1], gx - r[0]) - axis, math.pi)) < math.radians(LYING_TOL)

    def run_reorient(self):
        """가로 누운 종이팩을 VLA 가 잡을 방향으로 밀어 돌림(REORIENT_SCRIPT). 실패해도 그대로 PICK(평가 v3 도 reorient 결과와
        상관없이 VLA 실행). 대상 = APPROACH 가 맞춘 목표(base_footprint, --near)."""
        t = self.target()
        if not self.take_wheels():
            return
        cmd = [sys.executable, str(REORIENT_SCRIPT)] + REORIENT_ARGS + (['--near', f'{t[0]:.3f}', f'{t[1]:.3f}'] if t else [])
        self.event(f'reorient lying carton: {" ".join(cmd[2:])}')
        start = self.t()
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=REORIENT_TIMEOUT)
            out, code = p.stdout, p.returncode
        except subprocess.TimeoutExpired as e:
            out, code = (e.stdout or b'').decode() if isinstance(e.stdout, bytes) else (e.stdout or ''), -1
        finally:
            self.arm_at = None  # 그 스크립트가 팔을 옮김: 다음 move_arm 은 다시 보냄
        last = next((l for l in reversed(out.splitlines()) if '결과' in l), 'no result line')
        msg = f'{"done" if code == 0 else "failed"} in {self.t() - start:.0f} s: {last.strip()}'
        if code == 0:
            self.event(f'reorient {msg}')
        else:
            self.fault('REORIENT_FAILED', f'{msg} (exit {code}): realign along the axis')
        return code == 0

    def realign_after_reorient(self):
        """reorient 가 못 돌린 종이팩: 물러나 멈춰 localizer 위치 · yaw 를 다시 받고(밀려 움직였을 수 있음) 긴 축 방향 자리로 감."""
        self.back_off(PICK_BACK)
        time.sleep(SETTLE + 1.5)
        with self.obj_lock:  # 밀린 자리로 목표를 옮김
            o = min(self.seen_objects, key=lambda o: math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]), default=None)
            if o and math.hypot(o['x'] - self.goal[0], o['y'] - self.goal[1]) < SAME:
                self.goal = (o['x'], o['y'])
        self.reoriented = self.goal  # 옮긴 목표로도 reorient 다시 안 함
        self.align_lying(force=True)

    def grasp(self):
        """VLA 접근 뒤(잡기 직전 자세): 그리퍼 닫기 -> 판정 -> 들기(carry) -> 다시 판정(들다가 빠짐). (잡음, 사유)."""
        if not self.arm_poses:  # 팔 없이 시험
            return True, 'no arm'
        if self.fake_grasp:  # 12-12 시뮬: 허공에서 닫혀 매번 빈손(-9.9 mm, 0.01 A) -> 닫고 들기만 하고 잡음으로 둠
            self.grip(GRIPPER_CLOSED)
            self.move_arm('carry')
            return True, 'fake grasp'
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
        if self.slot(self.category) not in self.bins:
            self.fault('NO_BIN', f'no bin_{self.category} waypoint')
            return 'PUT_DOWN'
        if not self.move_arm('carry'):
            return 'INIT'
        result = self.drive(self.pose(*self.bin_staging(self.category)),
                            near=SIDE_NEAR if self.slot(self.category) == 'can' else BIN_NEAR, avoid=True)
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
        x, y, yaw = self.bins[self.slot(category)]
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
        self.side_docked = False  # PUT_DOWN 으로 UNDOCK 없이 끝난 지난 옆 도킹이 남지 않게
        if self.slot(self.category) == 'can':  # I1 옆 칸(어느 종류가 오든)은 옆 도킹
            return self.side_dock()
        r = self.robot()
        slot = self.slot(self.category)
        cy = sum(BIN_INSIDE[slot]) / 2 if slot in BIN_INSIDE else None
        if r is not None:
            sy = self.bins[slot][1]
            ay = cy if self.redock and cy is not None else min(max(r[1], sy - DOCK_AIM_Y), sy + DOCK_AIM_Y)
            err = math.remainder(math.atan2(ay - r[1], max(DROP_X - r[0], 0.05)) - r[2], 2 * math.pi)
            if abs(err) > math.radians(3):
                self.turn_by(err, w=0.25)
        result = self.bin_in()
        if result == 'stale':
            return self.halt('STALE')
        return 'PLACE' if result == 'ok' else 'PUT_DOWN'

    def side_dock(self):
        """캔 칸 옆 도킹(SIDE_X 설명): 칸 쪽으로 기운 heading 으로 돌고(실제 LiDAR · 기억한 물체로 돌 자리 확인) 팔 축이 칸 가운데
        y 에 올 때까지 선 SIDE_X 로 수렴하며 내려감."""
        cy, (bx, by, _), line = sum(BIN_INSIDE['can']) / 2, self.bins['can'], SIDE_X
        arrived = lambda p: p[1] - ARM_PIVOT * math.sin(p[2]) <= cy
        for attempt in range(1, SIDE_TRIES + 1):
            r = self.robot()
            if r is None:
                self.fault('DOCK_FAILED', 'no robot pose')
                return 'PUT_DOWN'
            turn = math.remainder(self.side_heading(line - r[0]) - r[2], 2 * math.pi)
            if abs(turn) > math.radians(3):
                if not self.turn_clear(self.obstacle_points(), round(math.degrees(turn))):
                    self.fault('BIN_ENTRY_BLOCKED', f'no room to turn {math.degrees(turn):.0f} deg at ({r[0]:.2f}, {r[1]:.2f})')
                    return 'PUT_DOWN'
                self.turn_by(turn, w=0.3)
            self.event(f'bin_can: side dock down x {line:.2f} until the arm is at y {cy:.2f} (try {attempt})')
            result = self.side_drive(SIDE_V, line, arrived)
            if result == 'blocked':  # 동적 장애물: 잠깐 기다렸다 비켰으면 계속
                self.event(f'side dock blocked ahead: wait {SIDE_WAIT:.0f} s')
                time.sleep(SIDE_WAIT)
                result = self.side_drive(SIDE_V, line, arrived)
            if result == 'stale':
                return self.halt('STALE')
            if result == 'ok':
                break
            # 들고 있는 채 같은 선으로 준비 위치까지 빠짐(통로에 내려놓지 않음), 그다음 한 번 더
            self.fault('DOCK_BLOCKED', f'side dock {result} (try {attempt}): back up to the staging spot')
            if self.side_drive(-SIDE_V, bx, lambda p: p[1] >= by) == 'stale':
                return self.halt('STALE')
        else:
            self.fault('DOCK_FAILED', f'side dock still blocked after {SIDE_TRIES} tries: put it down here')
            return 'PUT_DOWN'
        r = self.robot()  # 끝에서 -90° 로 마저 폄(팔 축이 칸 쪽으로, bag 1211_9 은 -82° 에서 멈춤)
        if r is not None:
            turn = math.remainder(-math.pi / 2 - r[2], 2 * math.pi)
            if abs(turn) > math.radians(2) and self.turn_clear(self.obstacle_points(), round(math.degrees(turn))):
                self.turn_by(turn, w=0.2)
        self.side_docked = True
        return 'PLACE'

    def stuck_for(self, ref):
        """ref = [odom xy, 시각]: STALL_M 넘게 움직였으면 ref 를 지금으로 두고 False, STALL_S 동안 못 움직였으면 True
        (collision_monitor 가 FSM 명령을 막고 있음)."""
        p = self.odom_xy
        if p is None:
            return False
        if ref[0] is None or math.hypot(p[0] - ref[0][0], p[1] - ref[0][1]) >= STALL_M:
            ref[:] = [p, self.t()]
            return False
        return self.t() - ref[1] > STALL_S

    @staticmethod
    def side_heading(err):
        """선 오차 err(m, 가야 할 쪽 +) -> 목표 heading: -90° 에서 SIDE_MAX 까지 기움(-y 로 가며 +x 로 붙음)."""
        return -math.pi / 2 + max(-SIDE_MAX, min(SIDE_MAX, math.atan(SIDE_K * err)))

    def side_gap(self):
        """로봇 왼쪽 면(y FOOT[2])에서 몸통 길이 안 가장 가까운 LiDAR 점까지(m, 0.25 m 넘으면 inf): 옆 도킹 중엔 칸막이 끝."""
        s, best = self.laser, math.inf
        if s is None:
            return best
        for i, rng in enumerate(s.ranges):
            if s.range_min < rng < s.range_max:
                a = s.angle_min + i * s.angle_increment
                x, y = rng * math.cos(a) - 0.021, rng * math.sin(a)
                if FOOT[0] <= x <= FOOT[1] + 0.05 and y > FOOT[2]:
                    best = min(best, y - FOOT[2])
        return best if best < 0.25 else math.inf

    def side_drive(self, v, line_x, stop):
        """FSM 직접 주행(옆 도킹 · 빠지기): heading 을 -90° 근처로 두고 map x line_x 로 수렴하며 v(+ 는 -y 쪽 전진, - 는 +y 쪽
        후진). 전진 중 왼쪽 칸막이 끝이 보이면 그 거리(SIDE_GAP)로 선 오차를 잼. stop(로봇 자세) 이면 ok | stale | blocked | timeout."""
        if not self.take_wheels():
            return 'blocked'
        end, ref = self.t() + 0.8 / abs(v) + 5.0, [None, 0.0]
        try:
            while rclpy.ok():
                if self.stale():
                    return 'stale'
                r = self.robot()
                if r is None or self.t() > end:
                    return 'timeout'
                if stop(r):
                    return 'ok'
                if ((self.front_gap() < 0.03) if v > 0 else (self.rear_range() < 0.22)) or self.stuck_for(ref):
                    return 'blocked'
                gap = self.side_gap() if v > 0 else math.inf
                err = gap - SIDE_GAP if math.isfinite(gap) else line_x - r[0]
                # 후진은 heading 이 반대로 작용: +x 로 가려면 앞이 -x 쪽으로 기움
                target = self.side_heading(err if v > 0 else -err)
                self.drive_twist(v, max(-0.5, min(0.5, SIDE_WK * math.remainder(target - r[2], 2 * math.pi))))
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'stale'

    def bin_in(self):
        """FSM 직접 직진: 범퍼에서 로봇 폭 안 가장 가까운 LiDAR 점까지 DOCK_GAP 이 될 때까지(DOCK, 팔이 닿는지는 PLACE 가 봄).
        ok | stale | failed."""
        if not self.take_wheels():
            return 'failed'
        end = self.t() + 20.0
        try:
            while rclpy.ok():
                if self.stale():
                    return 'stale'
                ahead = self.front_gap()
                if ahead <= DOCK_GAP:
                    return 'ok'
                if self.t() > end or not math.isfinite(ahead):
                    self.fault('DOCK_FAILED', 'nothing ahead within reach' if not math.isfinite(ahead)
                               else f'still {ahead:.2f} m from the bin after 20 s')
                    return 'failed'
                self.drive_twist(max(0.01, min(0.04, 0.5 * (ahead - DOCK_GAP))), 0.0)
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
        lo, hi = BIN_INSIDE.get(self.slot(self.category), (None, None))
        if r is None or lo is None:
            self.fault('PLACE_FAILED', 'no robot pose' if r is None else f'no bin interior for {self.category}')
            return 'PUT_DOWN'
        px, py = r[0] - ARM_PIVOT * math.cos(r[2]), r[1] - ARM_PIVOT * math.sin(r[2])
        ty = min(max(py, lo + BIN_MARGIN), hi - BIN_MARGIN)
        tx, x_in = BIN_X_MID, BIN_X_IN[0]  # 칸 가운데부터 앞으로 당기며 닿는 첫 점(12-10 사용자: 입구 쪽에 애매하게 놓임)
        while True:
            d = math.hypot(tx - px, ty - py)
            high, low = drop_ik(d, DROP_Z), drop_ik(d, DROP_Z - PLACE_LOWER)
            if (high and low) or tx <= x_in:
                break
            tx = max(tx - 0.01, x_in)
        j1 = math.remainder(math.atan2(ty - py, tx - px) - r[2], 2 * math.pi)
        if high is None or low is None or abs(j1) > 2.8:
            self.fault('PLACE_OUT_OF_REACH', f'({tx:.2f}, {ty:.2f}) {d:.2f} m from the arm, joint1 {math.degrees(j1):.0f} deg'
                       + ('' if self.redock else ': back off and dock again facing the bin centre'))
            if self.redock:  # 다시 대도 안 닿음
                return 'PUT_DOWN'
            self.redock = True  # 12-10 사용자: 바로 버리지 말고 한 번 다시 대기(1210_7: 칸막이 앞에서 캔을 버림)
            self.back_off(0.15)
            return 'DOCK'
        self.event(f'drop into bin_{self.category} at ({tx:.2f}, {ty:.2f}): {d:.2f} m, joint1 {math.degrees(j1):.0f} deg')
        carry = self.arm_poses.get('carry')
        turned = dict(carry, joint1=j1) if carry else None
        above = dict(joint1=j1, joint2=high[0], joint3=high[1], joint4=high[2])
        # 12-10 사용자: 구간 PLACE_ARM_S(3 -> 1.5 s), 돌아올 때 위 -> carry 바로(위는 손가락 0.31 m 로 벽 0.16 m 보다 높고, 놓은 뒤라
        # 매달린 물체 없음). PLACE 20 s -> 약 10 s(bag 1n1210_test)
        ok = self.arm_path([turned, above], PLACE_ARM_S)
        if ok:
            time.sleep(PLACE_SETTLE_S)  # 뻗은 자세 + 물체: 궤적 끝 알림 때 팔은 아직 0.24 rad 뒤(develop 실측)
            ok = self.arm_path([dict(joint1=j1, joint2=low[0], joint3=low[1], joint4=low[2])], PLACE_LOWER_S)
            time.sleep(PLACE_SETTLE_S)
        ok = ok and self.grip(GRIPPER_OPEN)
        time.sleep(0.5)
        # 놓은 뒤 확인 관측: 연 직후 그리퍼(분리), 위(above)에서 손목 영상으로 VLM(투하점) -> verify_place 가 판정
        self.place_obs = dict(drop=(round(tx, 3), round(ty, 3)), grip_pos=self.grip_pos, grip_cur=self.grip_cur, vlm=None)
        self.arm_path([above], PLACE_ARM_S)  # 벽에 안 걸리게 위로 먼저
        future = None
        if ok and self.inspector.service_is_ready():
            # 카메라를 투하점 쪽으로 숙임(수평 above 는 화면 밖). 못 맞추면 above 그대로
            self.aim_camera(above, (tx, ty, VERIFY_Z), 2, PLACE_ARM_S, tilt=VERIFY_TILT)
            self.place_obs['cam'] = self.camera_pose()  # 이 자세 그대로 VLM 영상(cell_hits 의 시선)
            goal, self.goal = self.goal, (tx, ty)
            future = self.send_vlm()  # 목표 = 투하점(map)
            self.goal = goal
            time.sleep(VERIFY_GRAB_S)  # vlm_node 가 이 자세의 영상을 받을 때까지
        self.arm_path([carry], PLACE_ARM_S)
        if future is not None:
            self.place_obs['vlm'] = self.vlm_reply(future)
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
        """PLACE 의 새 관측으로 판정(place_verdict): placed(그리퍼 분리 + VLM 이 칸 안에서 그 종류를 봄) / unverified(분리됐지만 영상으로
        못 봄) / not_released(연 뒤에도 쥐고 있음). 결과를 /mission/verify(JSON)와 이벤트로 남김. 분리됐으면 미션은 그대로(picked,
        기억에 verify 결과), 안 됐으면 place_failed."""
        obs = self.place_obs or dict(drop=None, grip_pos=self.grip_pos, grip_cur=self.grip_cur, vlm=None)
        reply = obs.get('vlm')
        vlm_cat = reply.category if reply is not None and reply.present else ('nothing' if reply is not None else '')
        cam, k = obs.get('cam'), getattr(self, 'camera_k', None)
        hits = cell_hits(reply.detail if reply is not None else '', cam, k, self.slot(self.category))
        near_cat = vlm_cat  # 투하점 100 px 매칭(v1) 결과, 재현용
        if self.category in hits:  # 명세 v2: 칸 안에서 그 종류를 봄
            vlm_cat = self.category
        verdict = place_verdict(obs['grip_pos'], obs['grip_cur'], vlm_cat, self.category)
        rec = dict(goal=[round(v, 3) for v in self.goal], category=self.category, slot=self.slot(self.category),
                   cam=cam, camera_k=k, cell_hits=hits, vlm_near_category=near_cat,
                   drop=obs['drop'], grip_pos=obs['grip_pos'], grip_cur=obs['grip_cur'], vlm_category=vlm_cat,
                   vlm_detail=reply.detail if reply is not None else 'no answer', verdict=verdict)
        self.verify_pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))
        self.event(f'verify place: {verdict} (gripper {obs["grip_pos"]} m, {obs["grip_cur"]} A; VLM {rec["vlm_detail"]})')
        self.place_obs = None
        self.remember(*self.goal, self.category, 'place_failed' if verdict == 'not_released' else 'picked')
        o = self.known(*self.goal)
        if o:
            o['verify'] = verdict
            self.publish_memory()
        self.last_place, self.confirm_wait = self.t(), 0.0
        return 'UNDOCK'

    def undock(self):
        if self.side_docked:  # 캔 칸: 준비 위치 x 로 거꾸로 수렴하며 그 y 까지 후진, 거기서 Nav2 가 다음 목표로 돎(돌 방향은 MPPI)
            self.side_docked = False
            bx, by, _ = self.bins['can']
            result = self.side_drive(-SIDE_V, bx, lambda p: p[1] >= by)
            if result == 'stale':
                return self.halt('STALE')
            if result != 'ok':
                self.fault('UNDOCK_FAILED', f'side undock {result}')
        elif self.bin_out() == 'stale':  # skipped: 후진 없이 Nav2 에 맡김(수거함 안에서 SCAN 회전하지 않음)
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
    return spec.get('frame', 'map'), patrol, bins, point(initial) if initial else None, spec.get('bin_tags', {})


# PLACE IK(URDF model/waffle.urdf): joint1 축 = base_footprint 뒤 ARM_PIVOT, joint2 축 높이 J2_Z, link3 (0.024, 0.128),
# link4 0.124, joint4 -> 손가락 가운데 0.112(end_effector 0.126 - 손끝 반). joint2 + 는 앞으로 숙임(y 축).
ARM_PIVOT, J2_Z = 0.080, 0.1775
L1, L1_ANGLE, L2, GRIP = math.hypot(0.024, 0.128), math.atan2(0.128, 0.024), 0.124, 0.112
LIMITS = {'joint2': (-2.1, 1.57), 'joint3': (-1.83, 1.55), 'joint4': (-1.53, 2.18)}


def height_posture(o):
    """본 물체의 안 잘린 높이 중앙값으로 'standing' | 'lying', 높이가 POSTURE_N 장 미만이면 ''."""
    tops = sorted(o.get('tops', []))
    if len(tops) < POSTURE_N:
        return ''
    return 'standing' if tops[len(tops) // 2] >= POSTURE_H else 'lying'


def object_posture(o):
    """자세: VLM v9 자세, 없으면 localizer 높이(12-11 사용자)."""
    return o.get('posture', '') or height_posture(o)


def rotate(q, v):
    """쿼터니언 (x, y, z, w) 로 벡터 v 회전."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


def to_frame(pose, p):
    """map 의 점 p 를 pose((위치, 쿼터니언) = 그 좌표계의 map 자세) 좌표로."""
    (px, py, pz), (x, y, z, w) = pose
    return rotate((-x, -y, -z, w), (p[0] - px, p[1] - py, p[2] - pz))


def ray_plane(pose, k, u, v, plane_x):
    """카메라 자세 pose · 내부 행렬 k(9) 의 화소 (u, v) 시선이 map 평면 x = plane_x 와 만나는 점, 못 만나면 None."""
    d = rotate(pose[1], ((u - k[2]) / k[0], (v - k[5]) / k[4], 1.0))
    if d[0] < 0.1:
        return None
    s = (plane_x - pose[0][0]) / d[0]
    return pose[0][0] + s * d[0], pose[0][1] + s * d[1], pose[0][2] + s * d[2]


def ray_floor(pose, k, u, v, z):
    """카메라 자세 pose · 내부 행렬 k(9) 의 화소 (u, v) 시선이 map 수평면 높이 z 와 만나는 (x, y), 아래를 안 보면 None."""
    d = rotate(pose[1], ((u - k[2]) / k[0], (v - k[5]) / k[4], 1.0))
    if d[2] > -0.1:
        return None
    s = (z - pose[0][2]) / d[2]
    return pose[0][0] + s * d[0], pose[0][1] + s * d[1]


def cell_hits(detail, cam, k, slot, w=640, h=480):
    """놓은 뒤 확인: VLM 목록 답(detail 의 따옴표 안, 점은 0~99) 중 칸 slot 바닥에 떨어지는 물체의 종류 목록."""
    if not detail or not cam or not k or detail.count('"') < 2:
        return []
    lo, hi = BIN_INSIDE[slot]
    out = []
    for name, _, x, y in LIST_ITEM.findall(detail.split('"')[1]):
        p = ray_floor(cam, k, (int(x) + .5) * w / 100, (int(y) + .5) * h / 100, VERIFY_Z)
        if p and BIN_MOUTH_X < p[0] < BIN_BACK_X + CELL_BACK_MARGIN and lo - CELL_MARGIN < p[1] < hi + CELL_MARGIN:
            out.append(LIST_KIND[name])
    return out


def place_verdict(grip_pos, grip_cur, vlm_category, category):
    """놓은 뒤 판정(verify_place, bag 재현 replay_check.py 가 같은 함수를 씀). 그리퍼가 열렸고(위치 GRIPPER_OPEN 근처) 전류가
    HELD_A 미만이면 분리. 분리 + VLM 이 투하점에서 그 종류를 봄 = placed, 분리만 = unverified, 분리 안 됨 = not_released."""
    opened = grip_pos is None or grip_pos > GRIPPER_OPEN - 0.004
    released = opened and (grip_cur is None or grip_cur < HELD_A)
    if not released:
        return 'not_released'
    return 'placed' if vlm_category == category else 'unverified'


def posture_of(reply):
    """v8 Inspect 답 detail 끝의 'posture lying|standing' -> 자세, 없으면 ''."""
    d = reply.detail or ''
    return d.rsplit('posture ', 1)[1].split()[0] if 'posture ' in d else ''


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
    ap.add_argument('--reorient', default='carton', choices=('carton', 'none'),
                    help='PICK 전 가로 누운 종이팩을 밀어 돌림(vla/robot/reorient_auto.py), none = 안 함')
    ap.add_argument('--explore', default='unseen', choices=('unseen', 'waypoints'),
                    help='survey: unseen = home scan then views with the most unseen floor (needs /map); waypoints = patrol loop')
    ap.add_argument('--cmd-vel', default='/cmd_vel_smoothed',
                    help='FSM direct driving topic: /cmd_vel_smoothed = through Nav2 collision_monitor, /cmd_vel = no Nav2')
    ap.add_argument('--fake-grasp', action='store_true',
                    help='simulation with a fake /manipulation/pick (mission.launch fake:=ai): skip the grasp check')
    ap.add_argument('--stop-before', metavar='STATE', help='test: halt (back to INIT) instead of entering STATE, '
                                                             'e.g. CONFIRM to run INIT..INSPECT only')
    args, _ = ap.parse_known_args()
    frame, patrol, bins, initial, bin_tags = load(args.waypoints)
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
                      auto_confirm=args.auto_confirm, arm_poses=arm, stop_before=args.stop_before, explore=args.explore,
                      reorient=args.reorient, bin_tags=bin_tags, cmd_vel=args.cmd_vel, fake_grasp=args.fake_grasp)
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
