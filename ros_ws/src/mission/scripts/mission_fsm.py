#!/usr/bin/env python3
"""mission_fsm (flowchart): the recycling mission, SESSION_HANDOFF 4 with the 12-04 decisions.

    ros2 run waffle_mission mission_fsm.py <waypoints.yaml> [--objects 3] [--laps 1] [--auto-confirm]
        [--initial-pose X Y YAW] [--scan-time 5] [--arm-pose observe|none] [--use-sim-time]

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/mission_fsm.py. waypoints.yaml (waffle_navigation): bin_<category>
= NAV_TO_BIN staging poses, the rest = the PATROL loop. Without a robot: fake_servers.py is a small world for all of it.

INIT          start pose to AMCL (once), wait for an order (chat.py -> /mission/command, keywords: command.py)
PATROL(k)     arm to observe (standing still: stow is outside the footprint), Nav2 to waypoint k; a new candidate
              seen CONFIRM_HITS times in a row at one spot cancels the goal -> GOTO_OBJECT; arrival -> SCAN
SCAN          spin in place (Nav2 behavior "spin") while collecting candidates; nearest new one -> GOTO_OBJECT; none ->
              PATROL(k+1) while waypoints are left in --laps laps, else RETURN_HOME; all --objects handled -> RETURN_HOME
GOTO_OBJECT   Nav2 to STANDOFF m in front of the candidate, facing it -> INSPECT
INSPECT       VLM (/perception/inspect): nothing -> ignored, SCAN; not ordered -> skipped, SCAN; unsure (< HOLD) ->
              REINSPECT; sure -> CONFIRM
REINSPECT     arm to look, ask again: the same three outcomes, unsure again -> fault UNKNOWN_OBJECT, SCAN
CONFIRM       /mission/ask "pick up the <category>?", answer on /mission/answer (chat.py): yes -> APPROACH, no ->
              skipped, SCAN; "<other category> first" -> skipped, that category next; --auto-confirm says yes
APPROACH      Nav2 ended, /cmd_vel quiet, then the FSM drives: turn to the object and creep until it is PICK_X ahead
              (/perception/recycling_pose); LiDAR closer than STOP_RANGE ahead stops it -> PICK
PICK          /manipulation/pick (VLA); failed: arm to observe, APPROACH again, twice -> fault PICK_FAILED, SCAN
NAV_TO_BIN    arm to carry, Nav2 to bin_<category>; failed twice -> PUT_DOWN (on the floor, place_failed) -> SCAN
DOCK          the FSM drives straight on until the LiDAR sees the bin's back wall at DOCK_RANGE (bumper 8.6 cm off)
PLACE         arm to place (place_can at E1), gripper open, arm to carry
VERIFY_PLACE  (ponytail: the D435 check of the bin from the look pose is not written yet: recorded as picked)
UNDOCK        the FSM backs UNDOCK_M straight out (odometry) -> PATROL(k), or RETURN_HOME when done or stalled
RETURN_HOME   arm to carry, Nav2 home, arm to stow -> DONE -> INIT (the next order)

Any state: a stop order cancels Nav2 and the FSM's own driving and goes to INIT; /scan or /odom silent for STALE s
while driving -> fault SENSOR_STALE, INIT; no successful place for T_PROG s (CONFIRM waits not counted) -> stalled:
no new candidates, RETURN_HOME. Only one node drives the wheels at a time: before the FSM drives (APPROACH, DOCK,
UNDOCK) the Nav2 goal is cancelled and its zero /cmd_vel tail has stopped (QUIET s).
Memory: every candidate that INSPECT saw, with its category and status (ignored / skipped / picked / place_failed /
unknown); a candidate within SAME m of a remembered one is that one. Topics and QoS: docs/qos.md.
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
QUIET = 0.3            # s without anyone's /cmd_vel before the FSM drives
GRIPPER_OPEN = 0.0229  # SRDF "open"
ARM_TIME = 3.0         # s per preset move
CONFIRM_HITS = 3       # localizer outputs in a row at one spot before PATROL stops for it
SAME = 0.25            # m: a candidate this close to a remembered object is that object
STANDOFF = 0.45        # m from the object to base_footprint for INSPECT (pose G sees the floor 0.20-1.0 m ahead)
HOLD = 0.7             # VLM probability under which INSPECT holds (SESSION_HANDOFF 3.4)
PICK_X = 0.22          # m ahead of base_footprint where APPROACH stops the object (VLA demo distance; tune)
STOP_RANGE = 0.12      # m: APPROACH stops if the LiDAR sees anything closer ahead
DOCK_RANGE = 0.371     # m LiDAR -> bin back wall when the bumper is 8.6 cm off (0.086 + 0.195 deep + 0.090)
UNDOCK_M = 0.30
STALE = 2.0            # s without /scan or /odom while driving
T_PROG = 240.0         # s without a successful place -> stalled
RESULT = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def srdf_pose(name):
    """{joint: rad} of an arm group_state in model/waffle.srdf (installed with waffle_bringup)."""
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
        self.arm_poses = arm_poses or {}  # name -> {joint: rad}; empty: the arm is left alone (tests)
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
        """Memory, counters and targets of one run (an order starts it, DONE ends it)."""
        self.leg = 0
        self.targets, self.priority = list(CATEGORIES), None
        self.memory = []  # dicts: x, y, category, status
        self.candidates, self.object, self.object_t, self._seen = None, None, 0.0, None
        self.track, self.hits = None, 0
        self.goal = self.category = None
        self.pick_tries = self.bin_tries = 0
        self.reinspected = False
        self.question, self.answer = None, None
        self.arm_at, self.last_place, self.confirm_wait = None, time.monotonic(), 0.0

    # --- plumbing -------------------------------------------------------------------------------------------------
    def pose(self, x, y, yaw=0.0):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def robot(self):
        """(x, y, yaw) of base_footprint in the map, None without TF."""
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
        """Nearest LiDAR return within +-half_angle of straight ahead (m), inf without a scan."""
        s = self.laser
        if s is None:
            return math.inf
        best = math.inf
        for i, r in enumerate(s.ranges):
            a = math.remainder(s.angle_min + i * s.angle_increment, 2 * math.pi)
            if abs(a) <= half_angle and s.range_min < r < s.range_max:
                best = min(best, r)
        return best

    # --- remembered objects ---------------------------------------------------------------------------------------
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
        """Objects that count toward --objects: picked, skipped, place_failed (ignored ones are no objects)."""
        return sum(o['status'] in ('picked', 'skipped', 'place_failed') for o in self.memory)

    def stalled(self):
        return time.monotonic() - self.last_place - self.confirm_wait > T_PROG

    def new_candidates(self):
        c = self.candidates
        if not c or c.header.frame_id != self.frame:
            return []
        return [(p.position.x, p.position.y) for p in c.poses if not self.known(p.position.x, p.position.y)]

    # --- orders ---------------------------------------------------------------------------------------------------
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

    # --- Nav2 -----------------------------------------------------------------------------------------------------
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
        # straight line from the robot to the goal: Nav2's distance_remaining is 0 until its planner has a path
        p = msg.feedback.current_pose.pose.position
        self.distance = math.hypot(self.goal_xy[0] - p.x, self.goal_xy[1] - p.y)

    def drive(self, goal, watch=False):
        """SUCCEEDED, CANDIDATE (watch: a new candidate confirmed, goal cancelled), STOPPED, STALE, TIMEOUT, or
        Nav2's result."""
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
        """True once the same new candidate has been seen CONFIRM_HITS times in a row (sets self.goal)."""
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
        """Before the FSM drives: Nav2 ended and its zero tail over."""
        if not self.stop_nav():
            return False
        if not self.wait_quiet_cmd_vel():
            self.fault('TWO_DRIVERS', '/cmd_vel not quiet 3 s after Nav2 ended')
            return False
        return True

    # --- arm ------------------------------------------------------------------------------------------------------
    def move_arm(self, name):
        """Arm to an SRDF preset, standing still; True once reached (or no arm poses configured)."""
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

    # --- states: each returns the next one ------------------------------------------------------------------------
    def init(self):
        if self.initial_pose and not self.initial_sent:  # once: after a stop the robot is not at the start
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
        if result != 'SUCCEEDED':  # flowchart: FAULT -> next waypoint, no SCAN here
            self.fault('NAV_FAILED', f'patrol leg {k + 1} {result}: skipping it')
            return self.next_leg()
        return 'SCAN'

    def scan(self):
        if self.handled() >= self.n_objects or self.stalled():
            return 'RETURN_HOME'
        if self.priority:  # the redirected category first: a remembered object of it that is not done yet
            o = next((o for o in self.memory if o['category'] == self.priority and o['status'] == 'unknown'), None)
            self.priority = None
            if o:
                self.goal = (o['x'], o['y'])
                return 'GOTO_OBJECT'
        seen, handle, future = {}, None, None
        if self.spinner.wait_for_server(timeout_sec=2.0):
            handle = self.wait(self.spinner.send_goal_async(Spin.Goal(target_yaw=2 * math.pi)), 5.0)
            future = handle.get_result_async() if handle and handle.accepted else None
        end = time.monotonic() + self.scan_time
        while rclpy.ok() and not self.stop_requested:
            for x, y in self.new_candidates():
                seen[(round(x / 0.1), round(y / 0.1))] = (x, y)
            if (future is None and time.monotonic() > end) or (future is not None and future.done()):
                break
            time.sleep(0.05)
        if self.stop_requested:
            if future is not None and not future.done():
                self.wait(handle.cancel_goal_async(), 3.0)
                self.wait(future, 3.0)  # the spin has really stopped before INIT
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
            self.confirm_wait += time.monotonic() - start  # not counted against T_PROG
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
                    self.drive_twist(0, 0)  # lost it: wait for the localizer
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
        # ponytail: the D435 check of the bin from the look pose is not written: a place counts as picked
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
        """Stop everything; INIT waits for the next order."""
        self.stop_nav()
        self.drive_twist(0, 0)
        if why == 'STALE':
            self.fault('SENSOR_STALE', f'/scan or /odom silent for {STALE:.0f} s')
        return 'INIT'

    def run(self, episodes=0):
        """Run from INIT; return after this many DONEs (0: run on)."""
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


ARM_PRESETS = ('observe', 'look', 'carry', 'place', 'place_can', 'stow')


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

    # Ctrl+C reaches this code while ROS is still up (cancel Nav2, stop the wheels); only the first signal counts:
    # under `ros2 run` it comes twice and the second would cut the cleanup short.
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
    executor.shutdown()  # then join: a spin thread still running when Python exits aborts it (rclpy, exit -6)
    spin.join()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
