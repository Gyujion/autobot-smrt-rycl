#!/usr/bin/env python3
"""Stand-ins for Nav2, the perception and the manipulation, so mission_fsm.py runs without a robot.

    ros2 run waffle_mission fake_servers.py [--no-nav] [--candidate X Y | --no-candidate] [--speed 0.5] [--absent-first]

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/fake_servers.py. Serves what the flowchart gives the FSM:
navigate_to_pose (drives a point at --speed m/s toward the goal, feedback distance_remaining, honours cancel; like
Nav2's velocity_smoother it keeps sending zero /cmd_vel for TAIL s after a goal ends; --no-nav leaves it to the real
Nav2, e.g. in Isaac, and the arm too), /arm_controller/follow_joint_trajectory (reaches in 0.3 s; with the fake Nav2
only: a robot or Isaac has its arm_controller), /perception/inspect (present, category can -> pet -> carton in turn; --absent-first: the
first answer is "nothing there", to walk the REINSPECT branch), /manipulation/pick (succeeds after 0.5 s),
/perception/recycling_candidates (the --candidate point, map, twice a second) and takes /initialpose. Like Nav2
a new goal reports distance_remaining 0 for PLAN s (no path yet); current_pose is the fake robot. It also
watches the rule of the APPROACH state: a /cmd_vel from anyone else while its navigate_to_pose goal runs or its tail
still sends is counted in cmd_vel_while_nav (logged as an error). Tests: fail = {'nav', 'pick', 'inspect'} makes those fail,
candidate = None publishes no candidates.
"""
import argparse
import itertools
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, TwistStamped
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from recycling_interfaces.action import Pick
from recycling_interfaces.srv import Inspect

CANDIDATE = (1.2, 1.0)  # map, m: where the fake perception sees an object (default of --candidate)
TAIL = 0.5  # s of zero /cmd_vel after a goal ends (Nav2: velocity_smoother until velocity_timeout)
TAIL_FRAME = 'fake_nav'
PLAN = 0.2  # s a new goal reports distance_remaining 0 (Nav2 until its planner's first path)  # header.frame_id of the tail, so the watchdog knows its own


class FakeServers(Node):
    def __init__(self, speed=0.5, absent_first=False, nav=True, candidate=CANDIDATE):
        super().__init__('fake_servers')
        group = ReentrantCallbackGroup()
        self.speed, self.absent_first, self.candidate = speed, absent_first, candidate
        self.tail_until = 0.0
        self.position = [0.0, 0.0]
        self.lock = threading.Lock()
        self.active_goals = 0
        self.nav_goals, self.canceled, self.initial_poses = [], 0, 0
        self.cmd_vel_count = self.cmd_vel_while_nav = 0
        self.categories = itertools.cycle(['can', 'pet', 'carton'])
        self.inspections = 0
        self.arm_goals = []  # positions of each arm trajectory goal
        self.fail, self.cancel_left = set(), []  # cancel_left: distance to the goal when each cancel came
        if nav:
            ActionServer(self, NavigateToPose, 'navigate_to_pose', self.navigate, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
            self.tail_pub = self.create_publisher(TwistStamped, '/cmd_vel', QoSProfile(depth=1))
            self.create_timer(0.05, self.publish_tail, callback_group=group)
            ActionServer(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', self.move_arm,
                         callback_group=group)
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=group)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=group)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, QoSProfile(depth=1),
                                 callback_group=group)
        self.candidates = self.create_publisher(PoseArray, '/perception/recycling_candidates', QoSProfile(depth=1))
        self.create_timer(0.5, self.publish_candidate)

    def publish_candidate(self):
        if self.candidate is None:
            return
        msg = PoseArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        pose = Pose()
        pose.position.x, pose.position.y = self.candidate
        msg.poses.append(pose)
        self.candidates.publish(msg)

    def navigate(self, goal_handle):
        target = goal_handle.request.pose.pose.position
        self.nav_goals.append((round(target.x, 3), round(target.y, 3)))
        with self.lock:
            self.active_goals += 1
        try:
            feedback, dt = NavigateToPose.Feedback(), 0.05
            feedback.current_pose.header.frame_id = 'map'
            feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y = self.position
            for _ in range(round(PLAN / dt)):  # Nav2 before its first path: distance_remaining 0
                goal_handle.publish_feedback(feedback)
                time.sleep(dt)
            while True:
                dx, dy = target.x - self.position[0], target.y - self.position[1]
                left = math.hypot(dx, dy)
                if goal_handle.is_cancel_requested:
                    self.canceled += 1
                    self.cancel_left.append(left)
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                if 'nav' in self.fail:
                    goal_handle.abort()
                    return NavigateToPose.Result()
                if left < 1e-3:
                    goal_handle.succeed()
                    return NavigateToPose.Result()
                step = min(left, self.speed * dt)
                self.position[0] += dx / left * step
                self.position[1] += dy / left * step
                feedback.distance_remaining = float(left - step)
                feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y = self.position
                goal_handle.publish_feedback(feedback)
                time.sleep(dt)
        finally:
            with self.lock:
                self.active_goals -= 1
                self.tail_until = time.monotonic() + TAIL

    def move_arm(self, goal_handle):
        self.arm_goals.append([round(p, 4) for p in goal_handle.request.trajectory.points[-1].positions])
        time.sleep(0.3)
        goal_handle.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)

    def publish_tail(self):
        if time.monotonic() < self.tail_until:
            msg = TwistStamped()
            msg.header.frame_id = TAIL_FRAME
            msg.header.stamp = self.get_clock().now().to_msg()
            self.tail_pub.publish(msg)

    def inspect(self, request, response):
        self.inspections += 1
        response.present = not (self.absent_first and self.inspections == 1) and 'inspect' not in self.fail
        if response.present:
            response.category = next(self.categories)
            response.pose = request.target
        return response

    def pick(self, goal_handle):
        feedback = Pick.Feedback()
        for stage in ('reach', 'grasp', 'lift'):
            feedback.stage = stage
            goal_handle.publish_feedback(feedback)
            time.sleep(0.15)
        if 'pick' in self.fail:
            goal_handle.abort()
            return Pick.Result(success=False, message='fake failure')
        goal_handle.succeed()
        return Pick.Result(success=True, message=f'picked {goal_handle.request.category}')

    def on_initial_pose(self, _):
        self.initial_poses += 1

    def on_cmd_vel(self, msg):
        if msg.header.frame_id == TAIL_FRAME:
            return
        self.cmd_vel_count += 1
        with self.lock:
            busy = self.active_goals > 0 or time.monotonic() < self.tail_until
        if busy:
            self.cmd_vel_while_nav += 1
            self.get_logger().error('/cmd_vel while navigate_to_pose still drives (goal or its zero tail)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--speed', type=float, default=0.5, help='fake driving speed, m/s')
    ap.add_argument('--absent-first', action='store_true', help='first inspect finds nothing (REINSPECT)')
    ap.add_argument('--no-nav', action='store_true', help='no navigate_to_pose and arm: the real Nav2 and arm_controller')
    ap.add_argument('--candidate', type=float, nargs=2, default=CANDIDATE, metavar=('X', 'Y'),
                    help='object candidate, map m')
    ap.add_argument('--no-candidate', action='store_true', help='no candidates: PATROL and SCAN only, as with no detector')
    args, _ = ap.parse_known_args()
    rclpy.init()  # takes --ros-args (e.g. -p use_sim_time:=true) from the command line
    node = FakeServers(args.speed, args.absent_first, not args.no_nav, None if args.no_candidate else tuple(args.candidate))
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
