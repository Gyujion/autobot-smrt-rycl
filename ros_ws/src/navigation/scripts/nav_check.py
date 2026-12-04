#!/usr/bin/env python3
"""Nav2 health check on the running stack: what comes in, how late, what goes out, where it stalls.

    python3 nav_check.py [--time 10]                       # standing still: inputs, TF, lifecycle, costmaps
    python3 nav_check.py --goal 0.85 0.55 0 [--time 30]    # plus one short NavigateToPose: plan, cmd_vel chain, speed

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/nav_check.py. Run on the PC next to nav2.launch.py, in the
same ROS environment (domain, FASTDDS profile, use_sim_time off for the robot). Read only, except --goal, which drives.
Per topic: rate, the longest gap between two messages (a stall: WiFi or an overloaded Pi), and the age of each message
when it arrives (receive time - header stamp). A steady age far from 0 (or negative) is a clock offset between the Pi
and the PC; an age that jumps around is transport delay. TF: how old the newest map->base_footprint and
odom->base_footprint are (Nav2 gives up past transform_tolerance). With --goal: time to the first path, and the velocity
chain cmd_vel_nav (controller) -> cmd_vel_smoothed (velocity_smoother) -> cmd_vel (collision_monitor -> robot)
against the speed /odom reports, so a stage that is slow, stops or clamps shows up.
"""
import argparse
import math
import statistics
import threading
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener

NAV2 = ['map_server', 'amcl', 'planner_server', 'controller_server', 'behavior_server', 'velocity_smoother',
        'collision_monitor', 'bt_navigator']
# topic: (expected Hz or None for "on change", what it is)
INPUTS = {'/scan': (10, 'LiDAR (Pi)'), '/odom': (50, 'wheel odometry (Pi, diff_drive_controller)'),
          '/imu': (50, 'IMU (Pi)'), '/joint_states': (50, 'joints (Pi)'), '/map': (None, 'map_server (latched)'),
          '/amcl_pose': (None, 'AMCL: on movement only'), '/local_costmap/costmap': (2, 'local costmap publish'),
          '/global_costmap/costmap': (1, 'global costmap publish')}
DRIVE = {'/plan': (1, 'planner: global path'), '/cmd_vel_nav': (20, 'controller output'),
         '/cmd_vel_smoothed': (20, 'velocity_smoother output'), '/cmd_vel': (20, 'collision_monitor output -> robot')}
ACTIONS = {0: 'none', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}


class Probe:
    def __init__(self):
        self.t, self.age, self.last = [], [], None


class NavCheck:
    def __init__(self, node):
        self.node, self.lock = node, threading.Lock()
        self.probes, self.subs = {}, []
        self.tf = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.tf, node)
        self.tf_age = {'map->base_footprint': [], 'odom->base_footprint': []}
        self.cm_states = []  # (time, action)

    def watch(self, topic):
        types = dict(self.node.get_topic_names_and_types())
        if topic not in types:
            return False
        msg_type = get_message(types[topic][0])
        pubs = self.node.get_publishers_info_by_topic(topic)
        qos = QoSProfile(depth=10)
        if pubs and all(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs):
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        if pubs and all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs):
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        probe = self.probes.setdefault(topic, Probe())

        def on_msg(msg):
            now = self.node.get_clock().now()
            stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
            with self.lock:
                probe.t.append(time.monotonic())
                if stamp is not None and (stamp.sec or stamp.nanosec):
                    probe.age.append((now - Time.from_msg(stamp)).nanoseconds * 1e-9)
                probe.last = msg
        self.subs.append(self.node.create_subscription(msg_type, topic, on_msg, qos))
        return True

    def sample_tf(self):
        now = self.node.get_clock().now()
        for key in self.tf_age:
            a, b = key.split('->')
            try:
                t = self.tf.lookup_transform(a, b, Time())
                self.tf_age[key].append((now - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9)
            except Exception:
                self.tf_age[key].append(None)

    def lifecycle(self):
        out = {}
        for name in NAV2:
            client = self.node.create_client(GetState, f'/{name}/get_state')
            if not client.wait_for_service(timeout_sec=2.0):
                out[name] = 'not found'
                continue
            future = client.call_async(GetState.Request())
            end = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < end:
                time.sleep(0.02)
            out[name] = future.result().current_state.label if future.done() else 'no reply (busy activating?)'
        return out


def stats(probe, window, expected):
    n = len(probe.t)
    if n == 0:
        return 'WARN', 'nothing received', ['no data']
    hz = (n - 1) / (probe.t[-1] - probe.t[0]) if n > 1 else 0.0
    gap = max((b - a for a, b in zip(probe.t, probe.t[1:])), default=0.0)
    age = ''
    if probe.age:
        a = sorted(probe.age)
        age = f'age med {statistics.median(a) * 1000:+.0f} ms, p95 {a[int(0.95 * (len(a) - 1))] * 1000:+.0f} ms'
    flags = []
    if expected and hz < 0.7 * expected:
        flags.append(f'slow (expected ~{expected} Hz)')
    if expected and gap > max(0.5, 5.0 / expected):
        flags.append(f'stall {gap:.2f} s')
    if expected and probe.age and statistics.median(probe.age) < -0.05:
        flags.append('stamps from the future: clock offset (Pi ahead of PC?)')
    elif expected and probe.age and statistics.median(probe.age) > 0.2:
        flags.append('late: clock offset or delay')
    return ('WARN' if flags else 'OK  '), f'{n} msgs, {hz:5.1f} Hz, max gap {gap:.2f} s, {age}', flags


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--time', type=float, default=10.0, help='seconds to watch (with --goal: at most)')
    ap.add_argument('--goal', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), help='also drive to this map pose')
    ap.add_argument('--use-sim-time', action='store_true')
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('nav_check')
    if args.use_sim_time:
        node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
    check = NavCheck(node)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    print('discovering (8 s: over Wi-Fi the Pi\'s topics take 3-6 s to show) ...', flush=True)
    time.sleep(8.0)

    print('\n== Nav2 lifecycle')
    states = check.lifecycle()
    for name, state in states.items():
        print(f'  {"OK  " if state == "active" else "WARN"} {name:18s} {state}')
    if states.get('amcl') == 'active' and any(v != 'active' for v in states.values()):
        print('  (planner/controller activate only once map->base_footprint exists: AMCL needs /scan and a start pose)')

    topics = dict(INPUTS, **(DRIVE if args.goal else {}))
    missing = [t for t in topics if not check.watch(t)]
    node.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                             lambda m: check.cm_states.append((time.monotonic(), m.action_type)), 10)

    result = {}
    if args.goal:
        x, y, yaw = args.goal
        nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        if not nav.wait_for_server(timeout_sec=5.0):
            print('no navigate_to_pose server')
        else:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            fb = []
            result['sent'] = time.monotonic()
            handle_future = nav.send_goal_async(goal, feedback_callback=lambda m: fb.append(m.feedback))
    end = time.monotonic() + args.time
    while time.monotonic() < end:
        check.sample_tf()
        if args.goal and 'sent' in result and handle_future.done():
            h = handle_future.result()
            if not h.accepted:
                result['status'] = 'REJECTED'
                break
            rf = result.setdefault('rf', h.get_result_async())
            if rf.done():
                result['status'] = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(rf.result().status, rf.result().status)
                result['done'] = time.monotonic()
                time.sleep(1.0)  # the chain's zero tail
                break
        time.sleep(0.1)
    if args.goal and 'rf' in result and 'done' not in result:
        result['status'] = 'TIMEOUT (cancelled)'
        handle_future.result().cancel_goal_async()
        time.sleep(1.0)

    with check.lock:
        print(f'\n== topics ({args.time:.0f} s window)')
        for topic, (expected, what) in topics.items():
            if topic in missing:
                print(f'  {"WARN" if topic not in ("/amcl_pose", "/plan") else "--  "} {topic:26s} no publisher  ({what})')
                continue
            verdict, detail, flags = stats(check.probes[topic], args.time, expected)
            if expected is None:  # latched or on change: only "did it come"
                verdict, flags = ('OK  ' if check.probes[topic].t else '--  '), []
            print(f'  {verdict} {topic:26s} {detail}  ({what})' + (f'  <- {"; ".join(flags)}' if flags else ''))
    print('\n== TF (age of the newest transform)')
    for key, ages in check.tf_age.items():
        ok = [a for a in ages if a is not None]
        if not ok:
            print(f'  WARN {key:22s} not available')
            continue
        med = statistics.median(ok)
        flag = 'OK  ' if -0.05 < med < 0.3 else 'WARN'
        print(f'  {flag} {key:22s} age med {med * 1000:+.0f} ms, max {max(ok) * 1000:+.0f} ms, missing {len(ages) - len(ok)}/{len(ages)}'
              + ('  <- map->odom comes from AMCL (initial pose set?)' if key.startswith('map') and len(ok) < len(ages) else ''))

    if args.goal:
        print('\n== drive')
        print(f"  result: {result.get('status', 'not sent')}"
              + (f", {result['done'] - result['sent']:.1f} s" if 'done' in result else ''))
        plan = check.probes.get('/plan')
        if plan and plan.t:
            print(f"  first path {plan.t[0] - result['sent']:.2f} s after the goal, {len(plan.t)} plans")
        else:
            print('  no /plan seen: planner did not produce a path')
        rows = []
        for topic in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel'):
            p = check.probes.get(topic)
            if not p or not p.t:
                rows.append(f'  {topic:18s} nothing  <- the chain stops here')
                continue
            vx = [getattr(getattr(p.last, 'twist', p.last), 'linear').x]
            gaps = max((b - a for a, b in zip(p.t, p.t[1:])), default=0)
            rows.append(f'  {topic:18s} {len(p.t)} msgs, max gap {gaps:.2f} s, last vx {vx[0]:+.3f}')
        print('\n'.join(rows))
        o = check.probes.get('/odom')
        if o and o.last:
            print(f'  /odom last vx {o.last.twist.twist.linear.x:+.3f} m/s (compare with the commands)')
        acts = [a for _, a in check.cm_states if a]
        print(f"  collision_monitor: {len(acts)} of {len(check.cm_states)} states acting"
              + (f" ({', '.join(sorted({ACTIONS.get(a, str(a)) for a in acts}))})" if acts else ''))
        if fb:
            print(f'  recoveries {fb[-1].number_of_recoveries}, distance left {fb[-1].distance_remaining:.2f} m')
    executor.shutdown()
    spin.join(2.0)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
