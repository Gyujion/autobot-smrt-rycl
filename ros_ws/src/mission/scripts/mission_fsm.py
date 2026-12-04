#!/usr/bin/env python3
"""Mission state machine of the flowchart: INIT -> PATROL -> SCAN -> GOTO_OBJECT -> INSPECT (-> REINSPECT) ->
APPROACH -> PICK -> BIN -> PLACE -> PATROL.

    ros2 run waffle_mission mission_fsm.py <waypoints.yaml> [--cycles N] [--handoff 0.3] [--initial-pose X Y YAW]
        [--scan-time 5] [--arm-pose observe|none] [--use-sim-time]

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/mission_fsm.py. waypoints.yaml is the patrol file of
waffle_navigation (frame, initial_pose, waypoints): the waypoints named bin_<category> are the bins, the others the
patrol. Without a robot: fake_servers.py serves everything this talks to (scripts/check_fsm.py runs both).

Only one node drives the wheels at a time. Nav2 drives in PATROL, GOTO_OBJECT and BIN; the FSM itself publishes
/cmd_vel in APPROACH, which does not pass collision_monitor. So APPROACH starts with stop_nav(): a running
navigate_to_pose goal is cancelled and the FSM waits until Nav2 reports it ended; if it does not end, no /cmd_vel is
sent. Nav2 keeps sending zero /cmd_vel for a moment after the goal ends (velocity_smoother, collision_monitor),
so APPROACH then waits until /cmd_vel has been quiet for QUIET s. --handoff: GOTO_OBJECT leaves Nav2 that many
metres before the goal (cancels it) instead of waiting out the slow last centimetres; 0 waits for Nav2's arrival.

INIT sends the start pose to AMCL once, then waits for an order in English on the service /mission/command
(chat.py "pick up the cans"), read by keywords (command.py; the VLM is for INSPECT). A start order sets the categories to collect (all if it names none) and
goes to PATROL; INSPECT leaves other categories where they are. A stop order, in any state, cancels the Nav2 goal and
goes back to INIT to wait for the next order.

PATROL first moves the arm, standing still, to the SRDF group_state --arm-pose (observe = G, the wrist camera's floor
view) and drives only once the arm_controller reports it there: the bringup's stow pose sticks 2.9 cm out of the body
at the back, the footprint Nav2 plans with. If the arm does not get there, the FSM faults and goes back to INIT.
The patrol legs are the non-bin waypoints in file order, lap after lap; each leg is logged with its result and time.

Topics and QoS as docs/qos.md: /mission/state latched, /mission/fault latched (last 10), commands keep last 1.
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
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from recycling_interfaces.action import Pick
from recycling_interfaces.srv import Command, Inspect
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from command import CATEGORIES, parse

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FAULTS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATEST = QoSProfile(depth=1)
QUIET = 0.3  # s without anyone's /cmd_vel before APPROACH drives
GRIPPER_OPEN = 0.0229  # model/waffle.srdf group_state "open" (gripper_left_joint, m)
ARM_TIME = 3.0  # s for an arm preset move
RESULT = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


class MissionFSM(Node):
    def __init__(self, frame, patrol, bins, initial_pose=None, handoff=0.0, nav_timeout=60.0, scan_time=5.0,
                 approach_speed=0.03, approach_time=1.0, arm_pose=None):
        super().__init__('mission_fsm')
        self.frame, self.patrol_points, self.bins, self.initial_pose = frame, patrol, bins, initial_pose
        self.handoff, self.nav_timeout, self.scan_time = handoff, nav_timeout, scan_time
        self.approach_speed, self.approach_time = approach_speed, approach_time
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.picker = ActionClient(self, Pick, '/manipulation/pick')
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.arm_pose, self.arm_at = arm_pose, None  # ({joint: rad} for PATROL, None: leave the arm), pose reached
        self.inspector = self.create_client(Inspect, '/perception/inspect')
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.fault_pub = self.create_publisher(String, '/mission/fault', FAULTS)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', LATEST)
        self.cmd_vel = self.create_publisher(TwistStamped, '/cmd_vel', LATEST)
        self.gripper = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', LATEST)
        self.create_subscription(PoseArray, '/perception/recycling_candidates', self.on_candidates, LATEST)
        self.last_cmd_vel = 0.0  # monotonic time of the last /cmd_vel seen (anyone's)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, LATEST)
        self.history, self.leg, self.cycles_left = [], 0, 0
        self.latest_candidates = self.candidate = self.category = None
        self.nav_goal = self.nav_result = None
        self.distance = math.inf
        self.reinspected = False
        # orders: served by the executor's threads while the states run here, so a stop gets through in any state
        self.targets = list(CATEGORIES)
        self.started, self.waiting, self.stop_requested, self.initial_sent = threading.Event(), False, False, False
        self.create_service(Command, '/mission/command', self.on_command)

    # --- plumbing -------------------------------------------------------------------------------------------------
    def pose(self, x, y, yaw=0.0):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    @staticmethod
    def wait(future, timeout):
        """The future's result, or None after timeout s (the executor runs in another thread)."""
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end or not rclpy.ok():  # Ctrl+C: rclpy shuts down, the waits end
                return None
            time.sleep(0.01)
        return future.result()

    def enter(self, state):
        self.history.append(state)
        self.state_pub.publish(String(data=state))
        self.get_logger().info(state)

    def fault(self, why):
        if rclpy.ok():
            self.fault_pub.publish(String(data=f'{self.history[-1] if self.history else "-"}: {why}'))
        self.get_logger().warning(why)

    def on_candidates(self, msg):
        self.latest_candidates = msg

    def on_cmd_vel(self, _):
        self.last_cmd_vel = time.monotonic()

    def wait_quiet_cmd_vel(self, timeout=3.0):
        """True once nobody has published /cmd_vel for QUIET s (Nav2's zero tail is over), watched from now on: a
        tail message may still be on its way when the goal has just ended."""
        start = time.monotonic()
        end = start + timeout
        while time.monotonic() - max(self.last_cmd_vel, start) < QUIET:
            if time.monotonic() > end or not rclpy.ok():
                return False
            time.sleep(0.02)
        return True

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
            response.reply = 'stopping: Nav2 goal cancelled, back to INIT'
        else:
            response.reply = 'not an order for me: try "pick up the cans", "clean all", "stop"'
        self.get_logger().info(f'order "{request.text}": {response.reply}')
        return response

    # --- Nav2 -----------------------------------------------------------------------------------------------------
    def nav_start(self, goal):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            self.fault('no navigate_to_pose server')
            return False
        self.distance, self.goal_xy = math.inf, (goal.pose.position.x, goal.pose.position.y)
        handle = self.wait(self.nav.send_goal_async(NavigateToPose.Goal(pose=goal),
                                                    feedback_callback=self.on_nav_feedback), 10.0)
        if handle is None or not handle.accepted:
            self.fault('navigate_to_pose goal rejected')
            return False
        self.nav_goal, self.nav_result = handle, handle.get_result_async()
        return True

    def on_nav_feedback(self, msg):
        # straight line from the robot (current_pose, global frame) to the goal. Not distance_remaining: Nav2 sends 0
        # (Lyrical) or the previous goal's path (Kilted) until its planner has the new path, an instant handoff.
        p = msg.feedback.current_pose.pose.position
        self.distance = math.hypot(self.goal_xy[0] - p.x, self.goal_xy[1] - p.y)

    def drive(self, goal, handoff=0.0):
        """SUCCEEDED, HANDOFF (within handoff m of the goal: the goal was cancelled), or why it failed."""
        if not self.nav_start(goal):
            return 'REJECTED'
        end = time.monotonic() + self.nav_timeout
        while not self.nav_result.done():
            if not rclpy.ok():
                return 'SHUTDOWN'
            if self.stop_requested:
                return 'STOPPED' if self.stop_nav() else 'CANCEL_FAILED'
            if handoff and self.distance < handoff:
                return 'HANDOFF' if self.stop_nav() else 'CANCEL_FAILED'
            if time.monotonic() > end:
                self.stop_nav()
                return 'TIMEOUT'
            time.sleep(0.02)
        self.nav_goal = None
        status = self.nav_result.result().status
        return RESULT.get(status, f'STATUS_{status}')

    def stop_nav(self):
        """End the running navigate_to_pose goal, if any: cancel, then wait for Nav2 to report it ended (its
        controller has stopped and sent a zero twist). True once no goal runs."""
        if self.nav_goal is None or self.nav_result.done():
            self.nav_goal = None
            return True
        self.wait(self.nav_goal.cancel_goal_async(), 5.0)
        if self.wait(self.nav_result, 5.0) is None:
            self.fault('navigate_to_pose still running 5 s after cancel')
            return False
        self.nav_goal = None
        return True

    def move_arm(self, joints):
        """Arm to joints ({name: rad}) in ARM_TIME s; True once the arm_controller reports it reached."""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(v) for v in joints.values()],
                                                       time_from_start=Duration(seconds=ARM_TIME).to_msg())]
        handle = self.wait(self.arm.send_goal_async(goal), 5.0)
        result = self.wait(handle.get_result_async(), ARM_TIME + 10.0) if handle and handle.accepted else None
        return bool(result) and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    # --- states: each returns the next one ------------------------------------------------------------------------
    def init(self):
        if self.initial_pose and not self.initial_sent:  # once: after a stop the robot is not at the start
            # AMCL's /initialpose subscription is volatile: a pose sent before it exists is lost
            end = time.monotonic() + 10.0
            while self.initial_pub.get_subscription_count() == 0 and time.monotonic() < end and rclpy.ok():
                time.sleep(0.1)
            if self.initial_pub.get_subscription_count() == 0:
                self.fault('nobody subscribes /initialpose (AMCL up?)')
            msg = PoseWithCovarianceStamped()
            msg.header = (p := self.pose(*self.initial_pose)).header
            msg.pose.pose = p.pose
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25 ** 2  # rviz 2D Pose Estimate defaults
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
        return 'PATROL'

    def patrol(self):
        if self.arm_pose and self.arm_at != 'patrol':  # standing still: stow is outside the footprint
            if not self.move_arm(self.arm_pose):
                self.fault('arm did not reach the PATROL pose: not driving, back to INIT')
                return 'INIT'
            self.arm_at = 'patrol'
        k = self.leg % len(self.patrol_points)
        x, y, yaw = self.patrol_points[k]
        self.leg += 1
        start = time.monotonic()
        result = self.drive(self.pose(x, y, yaw))
        self.get_logger().info(f'patrol leg {k + 1}/{len(self.patrol_points)} ({x:.2f}, {y:.2f}): {result} '
                               f'in {time.monotonic() - start:.1f} s')
        if result not in ('SUCCEEDED', 'STOPPED'):
            self.fault(f'patrol leg {k + 1} {result}')
        return 'SCAN'

    def scan(self):
        start = self.get_clock().now()
        end = time.monotonic() + self.scan_time
        while time.monotonic() < end and rclpy.ok() and not self.stop_requested:
            msg = self.latest_candidates
            if msg and msg.poses and Time.from_msg(msg.header.stamp) >= start:
                self.candidate = PoseStamped(header=msg.header, pose=msg.poses[0])
                return 'GOTO_OBJECT'
            time.sleep(0.05)
        return 'PATROL'

    def goto_object(self):
        self.reinspected = False
        if self.candidate.header.frame_id != self.frame:
            self.fault(f'candidate in {self.candidate.header.frame_id!r}, not {self.frame!r}')
            return 'PATROL'
        # ponytail: drives to the candidate itself; on the robot this wants a stand-off pose in front of it (Nav2
        # rejects a goal inside the inflated object). Position only: a detector's orientation may be all zeros.
        p = self.candidate.pose.position
        result = self.drive(self.pose(p.x, p.y), self.handoff)
        if result in ('SUCCEEDED', 'HANDOFF'):
            return 'INSPECT'
        if result != 'STOPPED':
            self.fault(f'goto object {result}')
        return 'PATROL'

    def inspect(self):
        if not self.inspector.wait_for_service(timeout_sec=5.0):
            self.fault('no /perception/inspect')
            return 'PATROL'
        reply = self.wait(self.inspector.call_async(Inspect.Request(target=self.candidate)), 10.0)
        if reply and reply.present and reply.category not in self.targets:
            self.get_logger().info(f'{reply.category}: not ordered ({", ".join(self.targets)}), left there')
            return 'PATROL'  # ponytail: no memory of it yet, the next SCAN may find it again
        if reply and reply.present:
            self.category = reply.category
            return 'APPROACH'
        if not self.reinspected:
            self.reinspected = True
            return 'REINSPECT'
        self.fault('nothing at the candidate')
        return 'PATROL'

    def reinspect(self):
        # ponytail: looks again from the same pose; the flowchart's arm "look" preset goes here
        return 'INSPECT'

    def approach(self):
        if not self.stop_nav():
            return 'PATROL'  # Nav2 may still drive: do not add a second driver
        if not self.wait_quiet_cmd_vel():
            self.fault('/cmd_vel not quiet 3 s after Nav2 ended: another driver?')
            return 'PATROL'
        # ponytail: open loop, a few cm straight ahead; servo on /perception/recycling_pose once it exists
        twist = TwistStamped()
        twist.header.frame_id = 'base_link'
        end = time.monotonic() + self.approach_time
        while time.monotonic() < end and rclpy.ok() and not self.stop_requested:
            twist.header.stamp = self.get_clock().now().to_msg()
            twist.twist.linear.x = self.approach_speed
            self.cmd_vel.publish(twist)
            time.sleep(0.05)
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x = 0.0
        self.cmd_vel.publish(twist)
        return 'PICK'

    def pick(self):
        if not self.picker.wait_for_server(timeout_sec=10.0):
            self.fault('no /manipulation/pick')
            return 'PATROL'
        handle = self.wait(self.picker.send_goal_async(Pick.Goal(category=self.category)), 10.0)
        result = self.wait(handle.get_result_async(), 60.0) if handle and handle.accepted else None
        if result and result.result.success:
            return 'BIN'
        self.fault(f'pick failed: {result.result.message if result else "no result"}')
        return 'PATROL'

    def bin(self):
        if self.category not in self.bins:
            self.fault(f'no bin_{self.category} waypoint')
            return 'PATROL'
        result = self.drive(self.pose(*self.bins[self.category]))
        if result == 'SUCCEEDED':
            return 'PLACE'
        if result != 'STOPPED':
            self.fault(f'bin {result}')
        return 'PATROL'

    def place(self):
        traj = JointTrajectory(joint_names=['gripper_left_joint'])
        traj.points.append(JointTrajectoryPoint(positions=[GRIPPER_OPEN],
                                                time_from_start=Duration(seconds=1.0).to_msg()))
        self.gripper.publish(traj)
        time.sleep(1.0)
        self.cycles_left -= 1
        return 'DONE' if self.cycles_left == 0 else 'PATROL'

    def run(self, cycles=0):
        """Run from INIT; stop after cycles PLACEs (0: forever)."""
        self.cycles_left, state = cycles, 'INIT'
        while rclpy.ok() and state != 'DONE':
            if self.stop_requested and state != 'INIT':
                self.get_logger().info('stopped by order')
                self.stop_nav()
                state = 'INIT'
            self.enter(state)
            state = getattr(self, state.lower())()
        self.stop_nav()


def srdf_pose(name):
    """{joint: rad} of an arm group_state in model/waffle.srdf (installed with waffle_bringup), as the bringup reads stow."""
    srdf = minidom.parse(str(Path(get_package_share_directory('waffle_bringup')) / 'config/waffle.srdf'))
    state = next(g for g in srdf.getElementsByTagName('group_state') if g.getAttribute('name') == name)
    return {j.getAttribute('name'): float(j.getAttribute('value')) for j in state.getElementsByTagName('joint')}


def load(path):
    spec = yaml.safe_load(Path(path).read_text())
    point = lambda w: (w['x'], w['y'], w.get('yaw', 0.0))
    bins = {w['name'][4:]: point(w) for w in spec['waypoints'] if w['name'].startswith('bin_')}
    patrol = [point(w) for w in spec['waypoints'] if not w['name'].startswith('bin_')]
    initial = spec.get('initial_pose')
    return spec.get('frame', 'map'), patrol, bins, point(initial) if initial else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('waypoints', help='waffle_navigation config/waypoints.yaml')
    ap.add_argument('--cycles', type=int, default=0, help='stop after N placed objects (0: run on)')
    ap.add_argument('--handoff', type=float, default=0.0, help='GOTO_OBJECT: cancel Nav2 this many m early')
    ap.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'),
                    help='INIT sends this /initialpose instead of the yaml one (e.g. the Isaac spawn)')
    ap.add_argument('--scan-time', type=float, default=5.0, help='SCAN: s to wait for a candidate')
    ap.add_argument('--arm-pose', default='observe', help='SRDF arm group_state for PATROL, "none": leave the arm')
    ap.add_argument('--use-sim-time', action='store_true')
    args, _ = ap.parse_known_args()
    frame, patrol, bins, initial = load(args.waypoints)
    initial = tuple(args.initial_pose) if args.initial_pose else initial
    # Ctrl+C (or SIGTERM) must reach this code while ROS is still up, to cancel a running Nav2 goal before exiting:
    # rclpy's own handler would shut ROS down first and the robot would drive on to the goal.
    # Only the first signal counts: under `ros2 run` a Ctrl+C comes twice (the terminal's, then ros2run forwards it)
    # and the second would cut the cancel short. The cleanup is bounded (stop_nav waits 10 s at most).
    def interrupt(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    arm = None if args.arm_pose == 'none' else srdf_pose(args.arm_pose)
    node = MissionFSM(frame, patrol, bins, initial, handoff=args.handoff, scan_time=args.scan_time, arm_pose=arm)
    if args.use_sim_time:
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run(args.cycles)
    except KeyboardInterrupt:
        node.get_logger().info('stopping: cancel the Nav2 goal, if any')
        if node.stop_nav() and node.history[-1:] == ['APPROACH']:
            stop = TwistStamped()  # stop now, not after diff_drive's cmd_vel_timeout
            stop.header.frame_id, stop.header.stamp = 'base_link', node.get_clock().now().to_msg()
            node.cmd_vel.publish(stop)
            time.sleep(0.1)
    executor.shutdown()  # then join: a spin thread still running when Python exits aborts it (rclpy, exit -6)
    spin.join()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
