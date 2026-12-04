#!/usr/bin/env python3
"""A small fake world for mission_fsm.py without a robot: Nav2, the robot, the arena, the perception, the arm.

    ros2 run waffle_mission fake_servers.py [--no-nav] [--objects "can 0.95 0.60, pet 1.45 0.95"] [--speed 1.0]
        [--absent-first] [--unsure-first]

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/fake_servers.py. One robot pose (x, y, yaw in the map) that
everything moves and reads:
- navigate_to_pose: drives the pose to the goal at --speed (feedback current_pose; like Nav2, PLAN s of nothing first;
  cancel honoured; a zero /cmd_vel tail of TAIL s after it ends); spin: turns it in place
- /cmd_vel (anyone else's): integrated into the pose when no goal runs (x CMD_SPEEDUP, the FSM's loops are closed);
  a /cmd_vel while a goal or its tail runs is counted in cmd_vel_while_nav (two drivers)
- TF map->odom->base_footprint, /odom, /scan (360 rays at the arena's walls, I1, I2 and the bins' side and back walls,
  0.128 m up so the bins' 2.5 cm front lips are not seen)
- objects: /perception/recycling_candidates (map, those within VIEW m), /perception/recycling_pose (the nearest, in
  base_footprint), /perception/inspect (the object at the target; --absent-first: the first answer says nothing there,
  --unsure-first: the first is 0.5 sure), /manipulation/pick (takes the object within 0.35 m ahead)
- /arm_controller and /gripper_controller follow_joint_trajectory (reached in 0.2 s, goals recorded)
--no-nav: the real Nav2 and robot (Isaac): only the perception and the pick are fake. Tests: fail = {'nav', 'pick'}.
"""
import argparse
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from recycling_interfaces.action import Pick
from recycling_interfaces.srv import Inspect
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

OBJECTS = [('can', 0.95, 0.60), ('pet', 1.45, 0.95), ('carton', 0.90, 1.30)]  # on the patrol loop's legs
TAIL = 0.5          # s of zero /cmd_vel after a goal ends (Nav2: velocity_smoother)
TAIL_FRAME = 'fake_nav'
PLAN = 0.2          # s a new goal reports distance 0 (Nav2 before its planner's first path)
CMD_SPEEDUP = 4.0   # the FSM's own driving goes this much faster here
VIEW = 1.0          # m: objects the wrist camera sees
BIN_X = 1.7         # m: a Nav2 goal past this is a bin staging pose (fail = {'bin'})
LIDAR = (-0.0212, 0.0)  # base_scan in base_footprint
# walls as segments (map, m): arena, I1, I2, bins E1-E3 (side and back walls; the 2.5 cm front lip is under the LiDAR)
WALLS = [((0.075, 0.045), (2.325, 0.045)), ((2.325, 0.045), (2.325, 1.955)), ((2.325, 1.955), (0.075, 1.955)),
         ((0.075, 1.955), (0.075, 0.045)), ((1.575, 0.045), (1.575, 0.46)), ((0.82, 1.955), (0.82, 1.545))]
for y0, y1 in ((0.378, 0.622), (0.878, 1.122), (1.378, 1.622)):
    WALLS += [((2.105, y0), (2.30, y0)), ((2.105, y1), (2.30, y1)), ((2.29, y0), (2.29, y1))]


def ray(px, py, a):
    """Distance from (px, py) along angle a to the nearest wall segment."""
    dx, dy, best = math.cos(a), math.sin(a), math.inf
    for (x1, y1), (x2, y2) in WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        u = ((x1 - px) * dy - (y1 - py) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


class FakeServers(Node):
    def __init__(self, speed=1.0, nav=True, objects=None, absent_first=False, unsure_first=False, start=(0.55, 0.55, 0.0)):
        super().__init__('fake_servers')
        g = ReentrantCallbackGroup()
        self.speed, self.nav = speed, nav
        self.absent_first, self.unsure_first = absent_first, unsure_first
        self.lock = threading.Lock()
        self.start = start
        self.reset_world(objects)
        self.fail, self.cancel_left = set(), []
        self.nav_goals, self.canceled, self.initial_poses, self.inspections = [], 0, 0, 0
        self.active_goals, self.tail_until = 0, 0.0
        self.cmd_vel_count = self.cmd_vel_while_nav = 0
        self.arm_goals, self.gripper_goals, self.picks = [], [], []
        self.twist, self.twist_t = (0.0, 0.0), 0.0
        if nav:
            ActionServer(self, NavigateToPose, 'navigate_to_pose', self.navigate, callback_group=g,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
            ActionServer(self, Spin, 'spin', self.spin, callback_group=g, cancel_callback=lambda _: CancelResponse.ACCEPT)
            ActionServer(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
                         lambda h: self.trajectory(h, self.arm_goals), callback_group=g)
            ActionServer(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                         lambda h: self.trajectory(h, self.gripper_goals), callback_group=g)
            self.tail_pub = self.create_publisher(TwistStamped, '/cmd_vel', QoSProfile(depth=1))
            self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
            self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
            self.tfb = TransformBroadcaster(self)
            self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, QoSProfile(depth=1), callback_group=g)
            self.create_timer(0.05, self.step, callback_group=g)
            self.create_timer(0.1, self.publish_scan, callback_group=g)
        else:  # the real robot: its pose from the TF, for the objects seen from it
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=g)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=g)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
        self.candidates_pub = self.create_publisher(PoseArray, '/perception/recycling_candidates', QoSProfile(depth=1))
        self.object_pub = self.create_publisher(PoseStamped, '/perception/recycling_pose', QoSProfile(depth=1))
        self.create_timer(0.2, self.publish_objects, callback_group=g)

    def reset_world(self, objects=None):
        with self.lock:
            self.x, self.y, self.yaw = self.start
            self.objects = [dict(category=c, x=x, y=y) for c, x, y in (objects if objects is not None else OBJECTS)]
            self.held = None

    # --- the robot ------------------------------------------------------------------------------------------------
    def step(self):
        """20 Hz: integrate anyone's /cmd_vel when no goal runs, publish TF and /odom, the zero tail."""
        now = time.monotonic()
        with self.lock:
            if self.active_goals == 0 and now - self.twist_t < 0.5:
                v, w = self.twist
                self.x += CMD_SPEEDUP * v * 0.05 * math.cos(self.yaw)
                self.y += CMD_SPEEDUP * v * 0.05 * math.sin(self.yaw)
                self.yaw += CMD_SPEEDUP * w * 0.05
            x, y, yaw = self.x, self.y, self.yaw
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for parent, child, tx, ty, tyaw in (('map', 'odom', 0.0, 0.0, 0.0), ('odom', 'base_footprint', x, y, yaw)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.y = tx, ty
            t.transform.rotation.z, t.transform.rotation.w = math.sin(tyaw / 2), math.cos(tyaw / 2)
            tfs.append(t)
        self.tfb.sendTransform(tfs)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.odom_pub.publish(o)
        if now < self.tail_until:
            t = TwistStamped()
            t.header.frame_id, t.header.stamp = TAIL_FRAME, stamp
            self.tail_pub.publish(t)

    def publish_scan(self):
        with self.lock:
            x, y, yaw = self.x, self.y, self.yaw
        lx = x + LIDAR[0] * math.cos(yaw)
        ly = y + LIDAR[0] * math.sin(yaw)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = self.get_clock().now().to_msg(), 'base_scan'
        s.angle_min, s.angle_increment, s.range_min, s.range_max = 0.0, 2 * math.pi / 360, 0.12, 8.0
        s.ranges = [min(ray(lx, ly, yaw + i * s.angle_increment), 8.0) for i in range(360)]
        self.scan_pub.publish(s)

    def on_cmd_vel(self, msg):
        if msg.header.frame_id == TAIL_FRAME:
            return
        self.cmd_vel_count += 1
        with self.lock:
            busy = self.active_goals > 0 or time.monotonic() < self.tail_until
            self.twist, self.twist_t = (msg.twist.linear.x, msg.twist.angular.z), time.monotonic()
        if busy and (msg.twist.linear.x or msg.twist.angular.z):
            self.cmd_vel_while_nav += 1
            self.get_logger().error('/cmd_vel while navigate_to_pose still drives (goal or its zero tail)')

    def on_initial_pose(self, msg):
        self.initial_poses += 1

    def navigate(self, goal_handle):
        target = goal_handle.request.pose.pose
        q = target.orientation
        goal_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.nav_goals.append((round(target.position.x, 3), round(target.position.y, 3)))
        with self.lock:
            self.active_goals += 1
        try:
            fb, dt = NavigateToPose.Feedback(), 0.05
            fb.current_pose.header.frame_id = 'map'
            for _ in range(round(PLAN / dt)):
                fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = self.x, self.y
                goal_handle.publish_feedback(fb)
                time.sleep(dt)
            while True:
                with self.lock:
                    dx, dy = target.position.x - self.x, target.position.y - self.y
                    left = math.hypot(dx, dy)
                if goal_handle.is_cancel_requested:
                    self.canceled += 1
                    self.cancel_left.append(left)
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                if 'nav' in self.fail or ('bin' in self.fail and target.position.x > BIN_X):
                    goal_handle.abort()
                    return NavigateToPose.Result()
                if left < 1e-3:
                    with self.lock:
                        self.yaw = goal_yaw
                    goal_handle.succeed()
                    return NavigateToPose.Result()
                stp = min(left, self.speed * dt)
                with self.lock:
                    self.x += dx / left * stp
                    self.y += dy / left * stp
                    self.yaw = math.atan2(dy, dx)
                fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = self.x, self.y
                fb.distance_remaining = float(left - stp)
                goal_handle.publish_feedback(fb)
                time.sleep(dt)
        finally:
            with self.lock:
                self.active_goals -= 1
                self.tail_until = time.monotonic() + TAIL

    def spin(self, goal_handle):
        with self.lock:
            self.active_goals += 1
        try:
            turned, fb = 0.0, Spin.Feedback()
            while turned < abs(goal_handle.request.target_yaw):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return Spin.Result()
                with self.lock:
                    self.yaw += 0.3
                turned += 0.3
                fb.angular_distance_traveled = turned
                goal_handle.publish_feedback(fb)
                time.sleep(0.05)
            goal_handle.succeed()
            return Spin.Result()
        finally:
            with self.lock:
                self.active_goals -= 1
                self.tail_until = time.monotonic() + TAIL

    def trajectory(self, goal_handle, log):
        log.append([round(p, 4) for p in goal_handle.request.trajectory.points[-1].positions])
        time.sleep(0.2)
        goal_handle.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)

    # --- the objects ----------------------------------------------------------------------------------------------
    def in_robot(self, o):
        """(x, y) of an object in base_footprint."""
        dx, dy = o['x'] - self.x, o['y'] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def publish_objects(self):
        if not self.nav:
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time())
                q = t.transform.rotation
                with self.lock:
                    self.x, self.y = t.transform.translation.x, t.transform.translation.y
                    self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            except Exception:
                return
        with self.lock:
            seen = [o for o in self.objects if math.hypot(o['x'] - self.x, o['y'] - self.y) < VIEW]
            local = [(self.in_robot(o), o) for o in seen]
        arr = PoseArray()
        arr.header.frame_id, arr.header.stamp = 'map', self.get_clock().now().to_msg()
        for o in seen:
            p = Pose()
            p.position.x, p.position.y = o['x'], o['y']
            p.orientation.w = 1.0
            arr.poses.append(p)
        self.candidates_pub.publish(arr)
        ahead = [(xy, o) for xy, o in local if xy[0] > 0.05]
        if ahead:
            (bx, by), _ = min(ahead, key=lambda t: math.hypot(*t[0]))
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = 'base_footprint', arr.header.stamp
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = bx, by, 0.12
            msg.pose.orientation.w = 1.0
            self.object_pub.publish(msg)

    def inspect(self, request, response):
        self.inspections += 1
        t = request.target.pose.position
        with self.lock:
            near = [o for o in self.objects if math.hypot(o['x'] - t.x, o['y'] - t.y) < 0.2]
        response.pose = request.target
        if not near or (self.absent_first and self.inspections == 1):
            return response
        response.present, response.category = True, near[0]['category']
        response.confidence = 0.5 if (self.unsure_first and self.inspections == 1) else 0.9
        return response

    def pick(self, goal_handle):
        fb = Pick.Feedback()
        for stage in ('reach', 'grasp', 'lift', 'check'):
            fb.stage, fb.step = stage, fb.step + 10
            goal_handle.publish_feedback(fb)
            time.sleep(0.05)
        with self.lock:
            ahead = [o for o in self.objects if 0.05 < self.in_robot(o)[0] < 0.35 and abs(self.in_robot(o)[1]) < 0.08]
            if ahead and 'pick' not in self.fail:
                self.objects.remove(ahead[0])
                self.held = ahead[0]['category']
        if 'pick' in self.fail or not ahead:
            goal_handle.abort()
            return Pick.Result(success=False, message='nothing within reach' if not ahead else 'fake failure')
        self.picks.append(self.held)
        goal_handle.succeed()
        return Pick.Result(success=True, message=f'picked the {self.held}')


def parse_objects(text):
    out = []
    for item in text.split(','):
        c, x, y = item.split()
        out.append((c, float(x), float(y)))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--speed', type=float, default=0.5, help='fake Nav2 speed, m/s')
    ap.add_argument('--no-nav', action='store_true', help='the real Nav2, robot and arm (Isaac): only perception and pick')
    ap.add_argument('--objects', default='', help='"category x y, ..." (default: one of each on the patrol loop)')
    ap.add_argument('--absent-first', action='store_true')
    ap.add_argument('--unsure-first', action='store_true')
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = FakeServers(args.speed, not args.no_nav, parse_objects(args.objects) if args.objects else None,
                       args.absent_first, args.unsure_first)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
