#!/usr/bin/env python3
"""mission_fsm(플로우차트): SESSION_HANDOFF 4와 12월 4일 결정 사항을 반영한 재활용품 수거 미션.

    ros2 run waffle_mission mission_fsm.py <waypoints.yaml> [--objects 3] [--laps 1] [--auto-confirm]
        [--initial-pose X Y YAW] [--scan-time 5] [--arm-pose observe|none] [--use-sim-time]

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/mission_fsm.py.
waypoints.yaml(waffle_navigation)의 bin_<category>는 NAV_TO_BIN 준비 위치, 나머지는 PATROL 순찰 경로이다.
로봇 없이 실행할 때는 fake_servers.py가 전체 동작을 위한 가상 환경을 제공한다.

INIT          시작 자세를 AMCL에 한 번 전달하고 명령 대기(chat.py -> /mission/command, 키워드: command.py)
PATROL(k)     정지 상태에서 팔을 observe로 이동(stow는 몸체 영역 밖), Nav2로 k번째 웨이포인트까지 이동.
              같은 위치의 새 후보가 CONFIRM_HITS번 연속 보이면 목표 취소 -> GOTO_OBJECT, 도착하면 SCAN
SCAN          Nav2의 spin 동작으로 제자리 회전하며 후보 수집. 가장 가까운 새 후보 -> GOTO_OBJECT.
              후보가 없고 --laps 바퀴 안에 남은 점이 있으면 PATROL(k+1), 없거나 --objects 처리 완료면 RETURN_HOME
GOTO_OBJECT   후보 앞 STANDOFF m까지 후보를 향해 Nav2로 이동 -> INSPECT
INSPECT       VLM(/perception/inspect): 없음 -> ignored, SCAN / 명령 외 분류 -> skipped, SCAN /
              확신 부족(< HOLD) -> REINSPECT / 확신 충분 -> CONFIRM
REINSPECT     팔을 look으로 옮겨 재판별. 위와 같은 결과 처리, 다시 확신 부족이면 UNKNOWN_OBJECT 오류 -> SCAN
CONFIRM       /mission/ask로 "pick up the <category>?" 질문, /mission/answer(chat.py)로 응답 수신.
              yes -> APPROACH / no -> skipped, SCAN / "<다른 분류> first" -> 건너뛰고 그 분류 우선.
              --auto-confirm이면 yes로 처리
APPROACH      Nav2 종료 및 /cmd_vel 무수신 확인 후 FSM 직접 주행. 물체를 향해 회전하고 전방 PICK_X까지 저속 접근
              (/perception/recycling_pose). 전방 LiDAR 거리가 STOP_RANGE보다 가까우면 정지 -> PICK
PICK          /manipulation/pick(VLA). 실패 시 팔을 observe로 옮겨 APPROACH 재시도, 두 번 실패하면 PICK_FAILED -> SCAN
NAV_TO_BIN    팔을 carry로 옮기고 Nav2로 bin_<category> 이동. 두 번 실패하면 PUT_DOWN(바닥에 놓고 place_failed) -> SCAN
DOCK          LiDAR에서 수거함 뒷벽까지 DOCK_RANGE가 될 때까지 FSM 직진(범퍼 간격 8.6 cm)
PLACE         팔을 place(E1은 place_can)로 이동, 그리퍼 열기, 팔을 carry로 이동
VERIFY_PLACE  미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 picked로 기록
UNDOCK        오도메트리 기준 UNDOCK_M만큼 직선 후진 -> PATROL(k), 완료 또는 진행 정체 시 RETURN_HOME
RETURN_HOME   팔을 carry로 옮겨 Nav2로 home 복귀, 팔을 stow로 이동 -> DONE -> INIT(다음 명령 대기)

모든 상태에서 정지 명령은 Nav2와 FSM 직접 주행을 취소하고 INIT으로 전환한다.
주행 중 /scan 또는 /odom 수신이 STALE초 끊기면 SENSOR_STALE 오류 후 INIT으로 간다.
T_PROG초 동안 놓기 성공이 없으면 진행 정체로 판단한다(CONFIRM 대기는 제외).
진행 정체 시 새 후보를 받지 않고 RETURN_HOME으로 간다.
바퀴 제어 주체는 한 번에 하나뿐이다. FSM 직접 주행(APPROACH, DOCK, UNDOCK) 전에 Nav2 목표를 취소하고
종료 후 남는 0 속도 /cmd_vel도 QUIET초 동안 수신되지 않을 때까지 기다린다.
기억: INSPECT한 모든 후보의 분류와 상태(ignored / skipped / picked / place_failed / unknown)를 저장한다.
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
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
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
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from command import CATEGORIES, parse, parse_answer

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FAULTS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATEST = QoSProfile(depth=1)
QUIET = 0.3            # FSM 주행 전 어떤 노드에서도 /cmd_vel이 오지 않아야 하는 시간(s)
GRIPPER_OPEN = 0.0225  # SRDF의 "open" 자세(상한 0.0229 바로 아래: 실물이 끝까지 열면 0.022908로 읽혀 한계 초과)
ARM_TIME = 3.0         # 프리셋 자세로 이동하는 시간(s)
CONFIRM_HITS = 3       # PATROL을 멈추기 위해 같은 위치의 후보가 연속 검출되어야 하는 횟수
SAME = 0.25            # 단위 m: 기억한 물체와 이 거리 이내인 후보는 같은 물체로 판단
STANDOFF = 0.45        # INSPECT 시 물체와 base_footprint 사이 거리(m)(G 자세에서 전방 0.20~1.0 m 바닥 관측 가능)
HOLD = 0.7             # INSPECT에서 판단을 보류하는 VLM 확률 임계값(SESSION_HANDOFF 3.4)
PICK_X = 0.22          # APPROACH 종료 시 물체의 base_footprint 전방 거리(m)(VLA 시연 거리, 조정 필요)
STOP_RANGE = 0.12      # 단위 m: LiDAR가 전방에서 이보다 가까운 물체를 보면 APPROACH 정지
DOCK_RANGE = 0.371     # 범퍼 간격 8.6 cm일 때 LiDAR에서 수거함 뒷벽까지 거리(m)(0.086 + 깊이 0.195 + 0.090)
UNDOCK_M = 0.30
SPIN_S = 30.0          # SCAN에서 Nav2 회전에 허용하는 시간(s)(한 바퀴에 약 10초)
STALE = 2.0            # 주행 중 /scan 또는 /odom 수신이 끊긴 상태를 허용하는 시간(s)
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
                 arm_poses=None, nav_timeout=60.0, approach_timeout=20.0):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.n_objects, self.laps, self.scan_time, self.auto_confirm = objects, laps, scan_time, auto_confirm
        self.arm_poses = arm_poses or {}  # 이름 -> {관절: rad}; 비어 있으면 팔을 제어하지 않음(테스트용)
        self.nav_timeout, self.approach_timeout = nav_timeout, approach_timeout
        g = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=g)
        self.spinner = ActionClient(self, Spin, 'spin', callback_group=g)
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
        self.create_subscription(PoseStamped, '/perception/recycling_pose', self.on_object, LATEST)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, LATEST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_service(Command, '/mission/command', self.on_command, callback_group=g)
        self.create_service(Command, '/mission/answer', self.on_answer, callback_group=g)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.started, self.waiting, self.stop_requested, self.initial_sent = threading.Event(), False, False, False
        self.last_cmd_vel = self.scan_t = self.odom_t = 0.0
        self.laser, self.odom_xy = None, None
        self.nav_goal = self.nav_result = None
        self.goal_xy, self.distance = (0.0, 0.0), math.inf
        self.history = []
        self.new_episode()

    def new_episode(self):
        """한 번의 미션에 대한 기억·카운터·목표를 초기화(명령으로 시작하여 DONE으로 종료)."""
        self.leg = 0
        self.targets, self.priority = list(CATEGORIES), None
        self.memory = []  # 딕셔너리 항목: x, y, category, status
        self.candidates, self.object, self.object_t, self._seen = None, None, 0.0, None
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

    def on_candidates(self, msg):
        self.candidates = msg

    def on_object(self, msg):
        self.object, self.object_t = msg, time.monotonic()

    def on_cmd_vel(self, _):
        self.last_cmd_vel = time.monotonic()

    def on_scan(self, msg):
        self.laser, self.scan_t = msg, time.monotonic()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_xy, self.odom_t = (p.x, p.y), time.monotonic()

    def stale(self):
        now = time.monotonic()
        return (now - self.scan_t > STALE) or (now - self.odom_t > STALE)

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
        """--objects 개수에 포함되는 상태: picked, skipped, place_failed(ignored는 물체로 세지 않음)."""
        return sum(o['status'] in ('picked', 'skipped', 'place_failed') for o in self.memory)

    def stalled(self):
        return time.monotonic() - self.last_place - self.confirm_wait > T_PROG

    def new_candidates(self):
        c = self.candidates
        if not c or c.header.frame_id != self.frame:
            return []
        return [(p.position.x, p.position.y) for p in c.poses if not self.known(p.position.x, p.position.y)]

    # --- 명령 처리 ----------------------------------------------------------------------------------------------
    def on_command(self, request, response):
        intent, categories = parse(request.text)
        response.accepted = intent in ('start', 'stop')
        if intent == 'start':
            self.targets = categories
            response.reply = f'{"start" if self.waiting else "now"} collecting {", ".join(categories)}'
            self.started.set()
        elif intent == 'stop' and self.waiting:
            response.reply = 'not running: waiting for an order'
        elif intent == 'stop':
            self.stop_requested = True
            response.reply = 'stopping: Nav2 goal and driving cancelled, back to INIT'
        else:
            response.reply = 'not an order for me: try "pick up the cans", "clean all", "stop"'
        self.get_logger().info(f'order "{request.text}": {response.reply}')
        return response

    def on_answer(self, request, response):
        if not self.question:
            response.accepted, response.reply = False, 'no question pending'
            return response
        verdict, category = parse_answer(request.text, self.question)
        response.accepted = verdict != 'none'
        response.reply = {'yes': 'picking it', 'no': 'leaving it', 'redirect': f'leaving it, {category} next',
                          'none': 'yes, no, or "<can|bottle|carton> first"?'}[verdict]
        if response.accepted:
            self.answer = (verdict, category)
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
        """SUCCEEDED, CANDIDATE(감시 중 새 후보가 확인되어 목표 취소), STOPPED, STALE, TIMEOUT
        또는 Nav2의 결과를 반환."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = time.monotonic() + self.nav_timeout
        self.track, self.hits = None, 0
        while not self.nav_result.done():
            if not rclpy.ok():
                return 'SHUTDOWN'
            if self.stop_requested:
                self.stop_nav()
                return 'STOPPED'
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
        """정지한 상태에서 SRDF 프리셋으로 팔 이동. 도달했거나 팔 자세 설정이 없으면 True."""
        joints = self.arm_poses.get(name)
        if joints is None or self.arm_at == name:
            return True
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
        return True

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
        self.get_logger().info('waiting for an order: ros2 run waffle_mission chat.py "clean all"')
        self.stop_requested = False
        self.started.clear()
        self.waiting = True
        try:
            while rclpy.ok() and not self.started.wait(0.1):
                pass
        finally:
            self.waiting = False
        self.last_place, self.confirm_wait = time.monotonic(), 0.0
        return 'PATROL'

    def patrol(self):
        if self.handled() >= self.n_objects or self.stalled():
            return 'RETURN_HOME'
        if not self.move_arm('observe'):
            return 'INIT'
        k = self.leg % len(self.patrol_points)
        x, y, yaw = self.patrol_points[k]
        start = time.monotonic()
        result = self.drive(self.pose(x, y, yaw), watch=True)
        self.get_logger().info(f'patrol leg {k + 1}/{len(self.patrol_points)} ({x:.2f}, {y:.2f}): {result} '
                               f'in {time.monotonic() - start:.1f} s')
        if result == 'CANDIDATE':
            return 'GOTO_OBJECT'
        if result in ('STOPPED', 'STALE'):
            return self.halt(result)
        if result != 'SUCCEEDED':  # 플로우차트: FAULT -> 다음 웨이포인트, 여기서는 SCAN하지 않음
            self.fault('NAV_FAILED', f'patrol leg {k + 1} {result}: skipping it')
            return self.next_leg()
        return 'SCAN'

    def scan(self):
        if self.handled() >= self.n_objects or self.stalled():
            return 'RETURN_HOME'
        if self.priority:  # 사용자가 우선 지정한 분류부터 처리: 기억한 물체 중 해당 분류이며 아직 처리하지 않은 것
            o = next((o for o in self.memory if o['category'] == self.priority and o['status'] == 'unknown'), None)
            self.priority = None
            if o:
                self.goal = (o['x'], o['y'])
                return 'GOTO_OBJECT'
        seen, handle, future = {}, None, None
        if self.spinner.wait_for_server(timeout_sec=2.0):
            # time_allowance: 지정하지 않으면 막힌 Nav2 회전이 끝나지 않았음(Isaac 2026-12-04, I1 끝 부근)
            goal = Spin.Goal(target_yaw=2 * math.pi, time_allowance=Duration(seconds=SPIN_S).to_msg())
            handle = self.wait(self.spinner.send_goal_async(goal), 5.0)
            future = handle.get_result_async() if handle and handle.accepted else None
        start = time.monotonic()
        while rclpy.ok() and not self.stop_requested:
            for x, y in self.new_candidates():
                seen[(round(x / 0.1), round(y / 0.1))] = (x, y)
            if future is not None and not future.done() and time.monotonic() > start + SPIN_S + 5.0:
                self.get_logger().warn('SCAN: no spin result, cancelling it')
                self.wait(handle.cancel_goal_async(), 3.0)
                break
            if (future is None and time.monotonic() > start + self.scan_time) or (future is not None and future.done()):
                break
            time.sleep(0.05)
        if self.stop_requested:
            if future is not None and not future.done():
                self.wait(handle.cancel_goal_async(), 3.0)
                self.wait(future, 3.0)  # INIT에 진입하기 전에 회전이 실제로 멈췄는지 확인
            return self.halt('STOPPED')
        if seen:
            r = self.robot() or (0.0, 0.0, 0.0)
            self.goal = min(seen.values(), key=lambda p: math.hypot(p[0] - r[0], p[1] - r[1]))
            return 'GOTO_OBJECT'
        return self.next_leg()

    def next_leg(self):
        """Flowchart "계속 탐색?": the next waypoint, or home after the last lap."""
        self.leg += 1
        return 'RETURN_HOME' if self.leg >= self.laps * len(self.patrol_points) else 'PATROL'

    def goto_object(self):
        if not self.move_arm('observe'):
            return 'INIT'
        gx, gy = self.goal
        r = self.robot() or (gx - STANDOFF, gy, 0.0)
        heading = math.atan2(gy - r[1], gx - r[0])
        sx, sy = gx - STANDOFF * math.cos(heading), gy - STANDOFF * math.sin(heading)
        result = self.drive(self.pose(sx, sy, heading))
        if result in ('STOPPED', 'STALE'):
            return self.halt(result)
        if result != 'SUCCEEDED':
            self.fault('NAV_FAILED', f'goto object {result}')
            self.remember(gx, gy, '', 'ignored')
            return 'SCAN'
        self.reinspected = False
        return 'INSPECT'

    def ask_vlm(self):
        if not self.inspector.wait_for_service(timeout_sec=5.0):
            self.fault('NO_VLM', 'no /perception/inspect')
            return None
        return self.wait(self.inspector.call_async(Inspect.Request(target=self.pose(*self.goal))), 30.0)

    def judge(self, reply, again):
        gx, gy = self.goal
        if reply is None:
            self.remember(gx, gy, '', 'ignored')
            return 'SCAN'
        if not reply.present:
            self.remember(gx, gy, '', 'ignored')
            return 'SCAN'
        if reply.confidence < HOLD or reply.category not in CATEGORIES:
            if again:
                self.fault('UNKNOWN_OBJECT', f'{reply.category} {reply.confidence:.2f} twice')
                self.remember(gx, gy, '', 'ignored')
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
            while rclpy.ok() and not self.stop_requested and self.answer is None:
                time.sleep(0.05)
        finally:
            self.question = None
            self.ask_pub.publish(String(data=''))
            self.confirm_wait += time.monotonic() - start  # T_PROG 시간에 포함하지 않음
        if self.stop_requested:
            return self.halt('STOPPED')
        verdict, category = self.answer
        if verdict == 'yes':
            self.pick_tries = 0
            return 'APPROACH'
        self.remember(*self.goal, self.category, 'skipped')
        if verdict == 'redirect':
            self.priority = category
        return 'SCAN'

    def approach(self):
        if not self.move_arm('look') or not self.take_wheels():
            return 'SCAN'
        end = time.monotonic() + self.approach_timeout
        try:
            while rclpy.ok():
                if self.stop_requested:
                    return self.halt('STOPPED')
                if self.stale():
                    return self.halt('STALE')
                if time.monotonic() > end:
                    self.fault('APPROACH_TIMEOUT')
                    self.remember(*self.goal, self.category, 'place_failed')
                    return 'SCAN'
                if self.front_range() < STOP_RANGE:
                    self.drive_twist(0, 0)
                    self.fault('APPROACH_BLOCKED', 'something within 12 cm ahead')
                    time.sleep(5.0)
                    continue
                o = self.object
                if o is None or time.monotonic() - self.object_t > 1.0:
                    self.drive_twist(0, 0)  # 대상을 놓쳤으면 localizer의 갱신을 기다림
                    time.sleep(0.05)
                    continue
                x, y = o.pose.position.x, o.pose.position.y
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

    def pick(self):
        if not self.picker.wait_for_server(timeout_sec=10.0):
            self.fault('NO_VLA', 'no /manipulation/pick')
            self.remember(*self.goal, self.category, 'place_failed')
            return 'SCAN'
        # VLA 시작 조건 = 시범의 시작 조건: 팔 ready(손목 카메라가 0.22 m 물체를 가리지 않고 봄), 그리퍼 열림
        if not self.move_arm('ready'):
            return 'INIT'
        self.grip(GRIPPER_OPEN)
        goal = Pick.Goal(category=self.category, target=self.object or PoseStamped())
        handle = self.wait(self.picker.send_goal_async(goal), 10.0)
        result = self.wait(handle.get_result_async(), 120.0) if handle and handle.accepted else None
        if result and result.result.success:
            self.bin_tries = 0
            return 'NAV_TO_BIN'
        self.pick_tries += 1
        msg = result.result.message if result else 'no result'
        if self.pick_tries < 2:
            self.fault('PICK_RETRY', msg)
            self.move_arm('observe')
            return 'APPROACH'
        self.fault('PICK_FAILED', msg)
        self.remember(*self.goal, self.category, 'place_failed')
        return 'SCAN'

    def nav_to_bin(self):
        if self.category not in self.bins:
            self.fault('NO_BIN', f'no bin_{self.category} waypoint')
            return 'PUT_DOWN'
        if not self.move_arm('carry'):
            return 'INIT'
        result = self.drive(self.pose(*self.bins[self.category]))
        if result == 'SUCCEEDED':
            return 'DOCK'
        if result in ('STOPPED', 'STALE'):
            return self.halt(result)
        self.bin_tries += 1
        self.fault('NAV_FAILED', f'bin {result}')
        return 'NAV_TO_BIN' if self.bin_tries < 2 else 'PUT_DOWN'

    def put_down(self):
        self.move_arm('look')
        self.grip(GRIPPER_OPEN)
        self.move_arm('observe')
        self.remember(*self.goal, self.category, 'place_failed')
        return 'PATROL'  # flowchart "3개 다 확인?": PATROL(k) checks it on entry (RETURN_HOME when done)

    def dock(self):
        if not self.take_wheels():
            return 'PUT_DOWN'
        end = time.monotonic() + 20.0
        try:
            while rclpy.ok():
                if self.stop_requested:
                    return self.halt('STOPPED')
                if self.stale():
                    return self.halt('STALE')
                r = self.front_range()
                if r <= DOCK_RANGE + 0.005:
                    return 'PLACE'
                if time.monotonic() > end or not math.isfinite(r):
                    self.fault('DOCK_FAILED', f'bin back wall at {r:.2f} m')
                    return 'PUT_DOWN'
                self.drive_twist(max(0.01, min(0.03, 0.5 * (r - DOCK_RANGE))), 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        return 'INIT'

    def place(self):
        preset = 'place_can' if self.category == 'can' else 'place'
        ok = self.move_arm(preset) and self.grip(GRIPPER_OPEN)
        time.sleep(0.5)
        self.move_arm('carry')
        if not ok:
            self.remember(*self.goal, self.category, 'place_failed')
            return 'UNDOCK'
        return 'VERIFY_PLACE'

    def verify_place(self):
        # 미구현(ponytail): look 자세에서 D435로 수거함을 확인하는 기능이 없어 놓기를 picked로 계산
        self.remember(*self.goal, self.category, 'picked')
        self.last_place, self.confirm_wait = time.monotonic(), 0.0
        return 'UNDOCK'

    def undock(self):
        if not self.take_wheels():
            return 'SCAN'
        start, end = self.odom_xy, time.monotonic() + 15.0
        try:
            while rclpy.ok() and start is not None:
                if self.stop_requested:
                    return self.halt('STOPPED')
                if math.hypot(self.odom_xy[0] - start[0], self.odom_xy[1] - start[1]) >= UNDOCK_M:
                    break
                if time.monotonic() > end:
                    self.fault('UNDOCK_TIMEOUT')
                    break
                self.drive_twist(-0.05, 0.0)
                time.sleep(0.05)
        finally:
            self.drive_twist(0, 0)
        if self.handled() >= self.n_objects or self.stalled():
            return 'RETURN_HOME'
        return 'PATROL'

    def return_home(self):
        if self.stalled():
            self.fault('STALLED', f'no successful place in {T_PROG:.0f} s')
        self.move_arm('carry')
        result = self.drive(self.pose(*self.patrol_points[0]))
        if result in ('STOPPED', 'STALE'):
            return self.halt(result)
        if result != 'SUCCEEDED':
            self.fault('NAV_FAILED', f'home {result}')
        self.move_arm('stow')
        return 'DONE'

    def done(self):
        summary = ', '.join(f"{o['category'] or '?'} {o['status']}" for o in self.memory)
        self.get_logger().info(f'done: {self.handled()} of {self.n_objects} handled ({summary})')
        self.summary = list(self.memory)
        self.new_episode()
        return 'INIT'

    def halt(self, why):
        """모든 동작을 정지하고 INIT에서 다음 명령을 기다림."""
        self.stop_nav()
        self.drive_twist(0, 0)
        if why == 'STALE':
            self.fault('SENSOR_STALE', f'/scan or /odom silent for {STALE:.0f} s')
        return 'INIT'

    def run(self, episodes=0):
        """INIT부터 실행. DONE이 지정 횟수에 도달하면 반환(0이면 계속 실행)."""
        state, finished = 'INIT', 0
        while rclpy.ok():
            if self.stop_requested and state != 'INIT':
                self.get_logger().info('stopped by order')
                state = self.halt('STOPPED')
            self.enter(state)
            if state == 'DONE':
                finished += 1
                if episodes and finished >= episodes:
                    self.done()
                    break
            state = getattr(self, state.lower())()
        self.stop_nav()


def load(path):
    spec = yaml.safe_load(Path(path).read_text())
    point = lambda w: (w['x'], w['y'], w.get('yaw', 0.0))
    bins = {w['name'][4:]: point(w) for w in spec['waypoints'] if w['name'].startswith('bin_')}
    patrol = [point(w) for w in spec['waypoints'] if not w['name'].startswith('bin_')]
    initial = spec.get('initial_pose')
    return spec.get('frame', 'map'), patrol, bins, point(initial) if initial else None


ARM_PRESETS = ('observe', 'look', 'ready', 'carry', 'place', 'place_can', 'stow')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('waypoints', help='waffle_navigation config/waypoints.yaml')
    ap.add_argument('--objects', type=int, default=3, help='objects in the arena (picked + skipped ends the run)')
    ap.add_argument('--laps', type=int, default=1, help='patrol laps before RETURN_HOME without all objects')
    ap.add_argument('--episodes', type=int, default=0, help='exit after N runs (0: wait for the next order)')
    ap.add_argument('--auto-confirm', action='store_true', help='CONFIRM answers yes by itself (simulation)')
    ap.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--scan-time', type=float, default=5.0, help='SCAN without Nav2 spin: s to collect candidates')
    ap.add_argument('--arm-pose', default='observe', help='"none": leave the arm alone (no arm controller)')
    ap.add_argument('--use-sim-time', action='store_true')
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
                      auto_confirm=args.auto_confirm, arm_poses=arm)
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
