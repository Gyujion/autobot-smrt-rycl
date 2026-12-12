#!/usr/bin/env python3
"""로봇 없이 mission_fsm.py를 실행하기 위한 가상 환경: Nav2, 로봇, 경기장, 인지, 팔을 모사.

    ros2 run waffle_mission fake_servers.py [--no-nav] [--objects "can 0.95 0.60, pet 1.45 0.95"] [--speed 1.0]
        [--absent-first] [--unsure-first]

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/fake_servers.py.
모든 기능이 지도상의 로봇 자세 (x, y, yaw) 하나를 공유하여 이동시키거나 읽는다.
- navigate_to_pose: --speed로 목표까지 이동하고 current_pose를 피드백한다. Nav2처럼 처음 PLAN초는 대기한다.
  취소를 처리하며 목표 종료 후 TAIL초간 0 속도 /cmd_vel을 발행한다. spin은 제자리 회전한다.
- 외부 /cmd_vel: 목표가 실행 중이 아닐 때 CMD_SPEEDUP 배속으로 적분하여 FSM의 피드백 제어를 모사한다.
  목표 실행 중 또는 종료 후 0 속도 발행 중 외부 /cmd_vel이 오면 cmd_vel_while_nav에 집계한다(제어 충돌).
- TF map->odom->base_footprint, /odom, /scan: 경기장·I1·I2·수거함 옆벽과 뒷벽(map_6 실측)에 대한 360개 광선.
  센서 높이가 0.128 m이므로 수거함의 2.5 cm 앞 턱은 보이지 않는다.
- 물체: /perception/recycling_candidates(map, VIEW m 이내), /perception/recycling_pose(base_footprint의 최근접 물체),
  /perception/inspect(목표의 물체 판별, --absent-first는 첫 응답이 없음, --unsure-first는 첫 확신도 0.5),
  /manipulation/pick(접근만: 전방 REACH 안 물체), 그리퍼 닫기(trajectory)로 그 물체를 쥠(전류 0.21 A).
- /arm_controller와 /gripper_controller의 follow_joint_trajectory: 0.2초에 도달하며 목표 기록.
--no-nav: 실제 Nav2와 로봇(Isaac)을 사용하고 인지와 집기만 모사. 테스트용 실패 지정: fail = {'nav', 'pick'}.
"""
import argparse
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from recycling_interfaces.action import Pick
from recycling_interfaces.srv import Inspect
from sensor_msgs.msg import JointState, LaserScan
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

OBJECTS = [('can', 0.95, 0.60), ('pet', 1.45, 0.95), ('carton', 0.90, 1.30)]  # 순찰 경로의 구간 위에 배치
ARM_PIVOT = 0.080   # 단위 m: base_footprint 뒤 팔 축(joint1) 거리(mission_fsm ARM_PIVOT)
REACH = 0.35       # 단위 m: 접근 끝(잡기 직전 자세)에서 그리퍼가 닿는 로봇 앞 거리
DROP = 0.20         # 단위 m: PUT_DOWN 에서 물체를 놓는 로봇 앞 거리(drop 자세 손가락 가운데)
TAIL = 0.5          # 목표 종료 후 /cmd_vel에 0 속도가 이어지는 시간(s)(Nav2: velocity_smoother)
TAIL_FRAME = 'fake_nav'
PLAN = 0.2          # 새 목표가 거리 0을 보고하는 시간(s)(Nav2 플래너가 첫 경로를 만들기 전)
CMD_SPEEDUP = 4.0   # 이 가상 환경에서 FSM 직접 주행 속도에 곱하는 배율
BIN_ZONE_X = 1.85  # recycling_localizer bin_zone_x
VIEW = 1.0          # 단위 m: 손목 카메라가 물체를 볼 수 있는 거리
BIN_X = 1.6         # 단위 m: 이 좌표를 넘는 Nav2 목표는 수거함 준비 위치로 판단(fail = {'bin'}); 준비 위치 x 1.65~1.68, 순찰점 x <= 1.55
LIDAR = (-0.0212, 0.0)  # base_footprint 기준 base_scan 위치
# 벽 선분(map 좌표, m), map_6_arena 실측(HANDOFF_2026-12-06 3장): 경기장, I1, I2, 수거함 can · pet · carton
# (옆벽 앞끝 x 2.00, 뒷벽 x 2.23; 높이 2.5 cm 앞 턱은 LiDAR 아래)
WALLS = [((-0.01, -0.01), (2.25, -0.01)), ((2.25, -0.01), (2.25, 1.89)), ((2.25, 1.89), (-0.01, 1.89)),
         ((-0.01, 1.89), (-0.01, -0.01)), ((1.48, -0.01), (1.48, 0.39)), ((0.74, 1.89), (0.74, 1.52))]
for y0, y1 in ((0.38, 0.62), (0.84, 1.08), (1.30, 1.54)):
    WALLS += [((2.00, y0), (2.23, y0)), ((2.00, y1), (2.23, y1)), ((2.23, y0), (2.23, y1))]


def ray(px, py, a):
    """(px, py)에서 각도 a 방향으로 가장 가까운 벽 선분까지의 거리."""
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
        self.arm_j1 = 0.0  # 마지막 팔 목표의 joint1(rad): 그리퍼를 열 때 물체가 떨어지는 방향(12-11 캔 옆 도킹 joint1 +90°)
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
            js = self.create_publisher(JointState, '/joint_states', 10)  # 시작 점검 · 워치독 · 잡기 판정(그리퍼 위치 · 전류)
            self.create_timer(0.1, lambda: js.publish(JointState(
                name=['joint1', 'gripper_left_joint'], position=[0.0, self.grip_pos], velocity=[0.0, 0.0],
                effort=[0.0, 0.21 if self.held else 0.0])), callback_group=g)
        else:  # 실제 로봇: TF로 자세를 받아 보이는 물체를 계산
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=g)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=g)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
        self.candidates_pub = self.create_publisher(PoseArray, '/perception/recycling_candidates', QoSProfile(depth=1))
        if nav:  # 12-10: map_6 를 /map 으로(실제 map_server 처럼 latched) -> mission_fsm 의 안 본 바닥 탐색(explore.py)이 돎
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.publish_map()
        self.object_pub = self.create_publisher(PoseStamped, '/perception/recycling_pose', QoSProfile(depth=1))
        self.create_timer(0.2, self.publish_objects, callback_group=g)

    def publish_map(self):
        from pathlib import Path
        from explore import load_map
        from ament_index_python.packages import get_package_share_directory
        occ, free, res, origin = load_map(str(Path(get_package_share_directory('waffle_navigation')) / 'maps/map_6_arena.yaml'))
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution, m.info.width, m.info.height = float(res), occ.shape[1], occ.shape[0]
        m.info.origin.position.x, m.info.origin.position.y = float(origin[0]), float(origin[1])
        m.info.origin.orientation.w = 1.0
        m.data = [100 if o else (0 if f else -1) for o, f in zip(occ.reshape(-1), free.reshape(-1))]
        self.map_pub.publish(m)

    def reset_world(self, objects=None):
        with self.lock:
            self.x, self.y, self.yaw = self.start
            self.objects = [dict(category=c, x=x, y=y) for c, x, y in (objects if objects is not None else OBJECTS)]
            self.held, self.binned, self.grip_pos = None, [], 0.0225

    # --- 로봇 ------------------------------------------------------------------------------------------------
    def step(self):
        """20 Hz: 목표가 없을 때 외부 /cmd_vel을 적분하고 TF·/odom 및 목표 종료 후 0 속도를 발행."""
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
        if 'nav_now' in self.fail:  # Nav2 이 바로 실패(12-09 실물: Start occupied 로 0.06 s 만에 ABORTED)
            with self.lock:
                self.active_goals -= 1
            goal_handle.abort()
            return NavigateToPose.Result(error_code=206, error_msg='GridBasedplugin failed to plan: "Start occupied"')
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
        names = list(goal_handle.request.trajectory.joint_names)
        if log is self.arm_goals and 'joint1' in names:
            self.arm_j1 = goal_handle.request.trajectory.points[-1].positions[names.index('joint1')]
        if log is self.gripper_goals and log[-1][0] < 0.0:  # 그리퍼 닫기: 손끝 앞(REACH) 물체를 쥠, 없으면 끝까지 닫힘
            with self.lock:
                ahead = [o for o in self.objects if 0.05 < self.in_robot(o)[0] < REACH and abs(self.in_robot(o)[1]) < 0.08]
                if ahead and not self.held and 'grasp' not in self.fail:
                    self.objects.remove(ahead[0])
                    self.held = ahead[0]['category']
                    self.picks.append(self.held)
                self.grip_pos = 0.012 if self.held else -0.010  # 빈손이면 닫기 목표(mission_fsm GRIPPER_CLOSED)까지
        if log is self.gripper_goals and log[-1][0] > 0.02:  # 그리퍼 열기: 든 물체를 놓음
            with self.lock:
                self.grip_pos = 0.0225
                # 12-11: 놓는 점 = 팔 축에서 joint1 방향으로 DROP m. 정면 도킹(x ~1.83, joint1 ~0)과 캔 옆 도킹(x 1.79, -90°,
                # joint1 +90°) 모두 x 1.95~1.99 -> 수거함 안. 그 밖(PUT_DOWN, joint1 0)은 그 점 바닥에
                a = self.yaw + self.arm_j1
                dx = self.x - ARM_PIVOT * math.cos(self.yaw) + DROP * math.cos(a)
                dy = self.y - ARM_PIVOT * math.sin(self.yaw) + DROP * math.sin(a)
                if self.held and dx > BIN_ZONE_X:  # localizer 가 안 보는 칸 쪽 = 수거함 안
                    self.binned.append(self.held)
                elif self.held:
                    self.objects.append(dict(category=self.held, x=dx, y=dy))
                self.held = None
        time.sleep(0.2)
        goal_handle.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)

    # --- 물체 ------------------------------------------------------------------------------------------------
    def in_robot(self, o):
        """base_footprint 좌표계에서 물체의 (x, y)를 반환."""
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
            # 수거함 칸 안(x > BIN_ZONE_X)은 안 보냄: 실물 recycling_localizer 의 bin_zone_x 와 같게(넣은 물체를 다시 집지 않게)
            seen = [o for o in self.objects if math.hypot(o['x'] - self.x, o['y'] - self.y) < VIEW and o['x'] <= BIN_ZONE_X]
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
        if near[0]['category'] == 'nothing':  # 가짜 후보(기둥 받침 등): LoRA 가 nothing 이라 함 -> 물체 없음
            response.detail = 'nothing 0.95; margin 0.90 -> nothing'
            return response
        response.present, response.category = True, near[0]['category']
        response.confidence = 0.5 if (self.unsure_first and self.inspections == 1) else 0.9
        return response

    def pick(self, goal_handle):
        """VLA 접근만(12-08): 손끝 앞 REACH 안에 물체가 있으면 성공. 쥐기는 FSM 이 그리퍼를 닫을 때(trajectory)."""
        fb = Pick.Feedback()
        for step in range(3):
            fb.stage, fb.step = 'reach', step + 1
            goal_handle.publish_feedback(fb)
            time.sleep(0.05)
        with self.lock:
            ahead = [o for o in self.objects if 0.05 < self.in_robot(o)[0] < REACH and abs(self.in_robot(o)[1]) < 0.08]
        if 'pick' in self.fail or not ahead:
            goal_handle.abort()
            return Pick.Result(success=False, message='nothing within reach' if not ahead else 'fake failure')
        goal_handle.succeed()
        return Pick.Result(success=True, message=f'above the {ahead[0]["category"]}')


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
