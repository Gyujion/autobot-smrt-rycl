#!/usr/bin/env python3
"""Mission dashboard in the terminal: FSM state, the flow, who drives the wheels, Nav2 progress, faults, history.

    ros2 run waffle_mission dashboard.py [--ros-args -p use_sim_time:=true]

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/dashboard.py. Redraws five times a second (plain ANSI, works
over ssh); Ctrl+C quits. Subscribes /mission/state and /mission/fault (latched, docs/qos.md), Nav2's navigate_to_pose
feedback and goal status, /cmd_vel and /amcl_pose. Read only: it publishes nothing.

Localisation quality, twice a second: the scan-map match (share of the LiDAR points, put on the map with the TF at the
scan's time, that fall within MATCH_TOL of a wall: AMCL's pose fits the walls) with AMCL's standard deviations, and the
odometry error (how far AMCL moved map->odom per metre the wheels drove: what it had to correct; jumps over JUMP m,
like a /initialpose, are left out).
"""
import math
import shutil
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FAULTS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
# flowchart order: code, Korean name, what happens, who drives
FLOW = [('INIT', '명령 대기', '시작 위치를 AMCL 에 보내고 영어 명령을 기다린다 (chat.py "clean all")', ''),
        ('PATROL', '순찰', 'Nav2 로 다음 순찰 지점까지 (가는 동안 후보가 보이면 멈춘다)', 'nav'),
        ('SCAN', '탐색', '제자리 한 바퀴 (Nav2 spin), 후보(/perception/recycling_candidates)를 모은다', 'nav'),
        ('GOTO_OBJECT', '물체로 이동', 'Nav2 로 후보 앞 0.45 m 까지', 'nav'),
        ('INSPECT', '확인', 'VLM 에 무엇인지 묻는다 (/perception/inspect)', ''),
        ('CONFIRM', '물어보기', '/mission/ask 로 묻고 chat.py 답을 기다린다', ''),
        ('APPROACH', '접근', 'FSM 이 /cmd_vel 로 직접 천천히 (/perception/recycling_pose)', 'fsm'),
        ('PICK', '집기', 'VLA 로 집는다 (/manipulation/pick)', ''),
        ('NAV_TO_BIN', '수거함으로', 'Nav2 로 종류에 맞는 수거함 앞까지 (carry 자세)', 'nav'),
        ('DOCK', '도킹', 'FSM 이 /cmd_vel 로 수거함 앞 거리까지', 'fsm'),
        ('PLACE', '내려놓기', 'place 자세, 그리퍼 열기', ''),
        ('VERIFY_PLACE', '확인', '들어갔는지 본다', ''),
        ('UNDOCK', '물러나기', 'FSM 이 /cmd_vel 로 0.3 m 후진', 'fsm'),
        ('RETURN_HOME', '복귀', 'Nav2 로 home, stow 자세', 'nav'),
        ('DONE', '끝', '요약 내고 INIT 으로', '')]
EXTRA = {'REINSPECT': ('재확인', 'look 자세로 한 번 더 묻는다'), 'PUT_DOWN': ('내려두기', '수거함에 못 가서 바닥에 둔다')}
INFO = {code: (name, what) for code, name, what, _ in FLOW} | EXTRA
MATCH_TOL = 0.05  # m: a LiDAR point this close to a map wall matches
JUMP = 0.3  # m: a map->odom change this big is a re-initialisation, not a correction


def map_distance(grid):
    """Distance (m) from each cell of an OccupancyGrid to the nearest occupied one; rows = y, as the grid."""
    from scipy.ndimage import distance_transform_edt
    cells = np.asarray(grid.data, np.int16).reshape(grid.info.height, grid.info.width)
    return distance_transform_edt(cells < 65) * grid.info.resolution


def scan_match(dist, origin, res, pose, scan, tol=MATCH_TOL):
    """(% of the scan's points within tol of a wall, their median distance m) for the scan frame at pose
    (x, y, yaw in the map); None with too few points."""
    r = np.asarray(scan.ranges, float)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = np.isfinite(r) & (r > max(scan.range_min, 0.12)) & (r < scan.range_max)
    if ok.sum() < 20:
        return None
    x = pose[0] + r[ok] * np.cos(a[ok] + pose[2])
    y = pose[1] + r[ok] * np.sin(a[ok] + pose[2])
    col, row = ((x - origin[0]) / res).astype(int), ((y - origin[1]) / res).astype(int)
    inside = (col >= 0) & (col < dist.shape[1]) & (row >= 0) & (row < dist.shape[0])
    d = np.full(len(x), 1.0)
    d[inside] = np.minimum(dist[row[inside], col[inside]], 1.0)
    return 100.0 * float(np.mean(d <= tol)), float(np.median(d))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Style:
    def __init__(self, on):
        c = lambda code: (lambda s: f'\x1b[{code}m{s}\x1b[0m') if on else (lambda s: s)
        self.bold, self.dim, self.red, self.green = c('1'), c('2'), c('31'), c('32')
        self.blue, self.amber, self.cur_nav, self.cur_fsm = c('34;1'), c('33;1'), c('1;37;44'), c('1;30;43')


class Dashboard(Node):
    def __init__(self):
        super().__init__('mission_dashboard')
        self.lock = threading.Lock()
        self.transitions, self.faults = [], []  # (wall time, state or text)
        self.nav_active, self.nav, self.nav_start_dist = False, None, 0.0
        self.cmd, self.cmd_t, self.pose = (0.0, 0.0), 0.0, None
        self.create_subscription(String, '/mission/state', self.on_state, LATCHED)
        self.create_subscription(String, '/mission/fault', self.on_fault, FAULTS)
        self.create_subscription(NavigateToPose.Impl.FeedbackMessage, '/navigate_to_pose/_action/feedback',
                                 self.on_nav_feedback, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_nav_status, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, LATCHED)
        # localisation quality
        self.sigma = self.match = self.map_odom = self.last_odom = None
        self.dist = self.grid_info = self.scan = None
        self.odom_m = self.correction_m = 0.0
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(0.5, self.localisation)

    def on_state(self, msg):
        with self.lock:
            self.transitions = (self.transitions + [(time.time(), msg.data)])[-200:]

    def on_fault(self, msg):
        with self.lock:
            self.faults = (self.faults + [(time.time(), msg.data)])[-50:]

    def on_nav_feedback(self, msg):
        f = msg.feedback
        eta = f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec * 1e-9
        with self.lock:
            self.nav = (f.distance_remaining, eta, f.number_of_recoveries)
            self.nav_start_dist = max(self.nav_start_dist, f.distance_remaining)

    def on_nav_status(self, msg):
        active = any(s.status in ACTIVE for s in msg.status_list)
        with self.lock:
            if active and not self.nav_active:
                self.nav, self.nav_start_dist = None, 0.0
            self.nav_active = active

    def on_cmd_vel(self, msg):
        with self.lock:
            self.cmd, self.cmd_t = (msg.twist.linear.x, msg.twist.angular.z), time.time()

    def on_pose(self, msg):
        p, c = msg.pose.pose.position, msg.pose.covariance
        with self.lock:
            self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
            self.sigma = (math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0)))

    def on_map(self, msg):
        dist = map_distance(msg)
        with self.lock:
            self.dist, self.grid_info = dist, msg.info

    def on_odom(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            if self.last_odom:
                self.odom_m += math.hypot(p.x - self.last_odom[0], p.y - self.last_odom[1])
            self.last_odom = (p.x, p.y)

    def track_map_odom(self, x, y):
        """Add AMCL's correction: the change of map->odom since the last look (re-initialisations left out)."""
        with self.lock:
            if self.map_odom:
                step = math.hypot(x - self.map_odom[0], y - self.map_odom[1])
                if step < JUMP:
                    self.correction_m += step
            self.map_odom = (x, y)

    def localisation(self):
        try:
            t = self.tf.lookup_transform('map', 'odom', Time())
            self.track_map_odom(t.transform.translation.x, t.transform.translation.y)
        except Exception:
            pass
        scan, dist, info = self.scan, self.dist, self.grid_info
        if scan is None or dist is None:
            return
        try:  # where the scanner was when it scanned; the newest pose if that is not in the buffer yet
            try:
                t = self.tf.lookup_transform('map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
            except Exception:
                t = self.tf.lookup_transform('map', scan.header.frame_id, Time())
        except Exception:
            return
        pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        match = scan_match(dist, (info.origin.position.x, info.origin.position.y), info.resolution, pose, scan)
        with self.lock:
            self.match = match

    def render(self, width=80, height=30, s=Style(False)):
        """The screen as a list of lines."""
        with self.lock:
            transitions, faults = list(self.transitions), list(self.faults)
            nav_active, nav, start_dist = self.nav_active, self.nav, self.nav_start_dist
            cmd, cmd_t, pose = self.cmd, self.cmd_t, self.pose
            match, sigma, odom_m, correction_m = self.match, self.sigma, self.odom_m, self.correction_m
        now = time.time()
        clock = lambda t: time.strftime('%H:%M:%S', time.localtime(t))
        state = transitions[-1][1] if transitions else None
        cycles = sum(1 for _, st in transitions if st == 'PLACE')
        rule = s.dim('─' * width)
        lines = [f"{s.bold(' 미션 대시보드')}   사이클 {cycles}   "
                 f"오류 {s.red(str(len(faults))) if faults else 0}   {s.dim(time.strftime('%H:%M:%S'))}", rule]

        if state:
            name, what = INFO.get(state, (state, ''))
            lines += [f" 현재  {s.bold(name)}  {s.dim(state)}   {now - transitions[-1][0]:5.1f} s",
                      f"       {s.dim(what)}"]
        else:
            lines += [' 현재  /mission/state 기다리는 중 (mission_fsm.py 가 돌고 있나?)', '']

        # Nav2 sends zero twists for a moment after its goal ends: only a moving command counts as the FSM driving
        fsm_driving = state in ('APPROACH', 'DOCK', 'UNDOCK') and now - cmd_t < 0.5 and cmd != (0.0, 0.0)
        if nav_active and fsm_driving:
            driver = s.red('⚠ Nav2 와 FSM 둘 다')
        elif nav_active:
            driver = s.blue('Nav2')
        elif fsm_driving:
            driver = s.amber('FSM (APPROACH)')
        else:
            driver = '정지'
        v, w = cmd if now - cmd_t < 0.5 else (0.0, 0.0)
        where = f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f}°)' if pose else '—'
        lines.append(f' 바퀴  {driver}   v {v:+.2f} m/s   w {w:+.2f} rad/s   AMCL {where}')
        if match:
            pct = f'{match[0]:3.0f} %'
            pct = s.green(pct) if match[0] >= 85 else s.amber(pct) if match[0] >= 60 else s.red(pct)
            sig = f'   AMCL σ x {sigma[0] * 100:.0f} y {sigma[1] * 100:.0f} cm θ {math.degrees(sigma[2]):.0f}°' if sigma else ''
            lines.append(f' 위치  스캔-지도 일치 {pct} (벽 {MATCH_TOL * 100:.0f} cm 안, 중앙 {match[1] * 100:.1f} cm){sig}')
        else:
            lines.append(f" 위치  {s.dim('스캔-지도 일치: /map · /scan · TF map→base_scan 기다리는 중')}")
        if odom_m >= 0.3:
            err = 100 * correction_m / odom_m
            e = f'{err:.1f} %'
            e = s.green(e) if err < 5 else s.amber(e) if err < 10 else s.red(e)
            lines.append(f' 오돔  오차 {e}  (AMCL 보정 {correction_m * 100:.0f} cm / 주행 {odom_m:.2f} m)')
        else:
            lines.append(f" 오돔  {s.dim(f'오차: 0.3 m 주행 후 (지금 {odom_m:.2f} m)')}")
        if nav_active and nav:
            dist, eta, rec = nav
            done = 1 - dist / start_dist if start_dist else 0
            bar = '█' * round(20 * done) + '░' * (20 - round(20 * done))
            lines.append(f' Nav2  남은 {dist:.2f} m  {s.blue(bar)}  예상 {eta:.0f} s  recovery {rec}')
        else:
            lines.append(f" Nav2  {s.dim('목표 없음')}")
        lines.append(rule)

        # flow: this cycle = since the last INIT or the last UNDOCK
        start = max([i for i in range(len(transitions)) if transitions[i][1] == 'INIT'
                     or (i and transitions[i - 1][1] == 'UNDOCK')], default=0)
        seen = {st for _, st in transitions[start:]}
        chips = []
        for code, *_, drives in FLOW:
            if code == state:
                chips.append((s.cur_fsm if drives == 'fsm' else s.cur_nav)(f' {code} '))
            elif code in seen:
                chips.append(s.green(f'✓{code}'))
            else:
                chips.append(s.dim(code))
            for extra, after in (('REINSPECT', 'INSPECT'), ('PUT_DOWN', 'NAV_TO_BIN')):
                if code == after and extra in seen | {state}:
                    chips[-1] += (s.cur_nav(f' ↻{extra} ') if state == extra else s.green('↻'))
        row, plain = ' 흐름  ', 7
        for i, chip in enumerate(chips):
            text = chip + ('' if i == len(chips) - 1 else s.dim(' › '))
            size = len(FLOW[i][0]) + 4
            if plain + size > width:
                lines.append(row)
                row, plain = '       ', 7
            row, plain = row + text, plain + size
        lines += [row, f"       {s.dim('UNDOCK 다음은 PATROL (다음 물체) · 다 하면 RETURN_HOME · 실패하면 /mission/fault')}", rule]

        lines.append(f" 오류 {s.red(str(len(faults))) if faults else s.dim('없음')}")
        lines += [f'  {s.dim(clock(t))}  {s.red(text)}' for t, text in faults[-3:]]
        lines.append(' 전이 기록 (최근이 위)')
        room = max(1, height - len(lines) - 1)
        recent = transitions[-room:]
        for i in range(len(recent) - 1, -1, -1):
            t, st = recent[i]
            # 8 columns either way (a Korean letter takes two)
            dur = s.dim(f'{recent[i + 1][0] - t:6.1f} s') if i + 1 < len(recent) else s.bold('  진행중')
            lines.append(f'  {s.dim(clock(t))}  {dur}  {INFO.get(st, (st,))[0]} {s.dim(st)}')
        return lines


def main():
    # Ctrl+C: under `ros2 run` it comes twice; only the first counts, the second must not cut the cleanup
    def interrupt(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        raise KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    node = Dashboard()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    tty = sys.stdout.isatty()
    style = Style(tty)
    out = sys.stdout
    out.write('\x1b[?25l\x1b[2J' if tty else '')  # hide the cursor, clear once
    try:
        while rclpy.ok():
            size = shutil.get_terminal_size((100, 30))
            lines = node.render(size.columns, size.lines, style)
            if tty:  # redraw in place: home, each line then clear its rest, clear below
                out.write('\x1b[H' + ''.join(f'{line}\x1b[K\n' for line in lines[:size.lines - 1]) + '\x1b[J')
            else:
                out.write('\n'.join(lines) + '\n\n')
            out.flush()
            time.sleep(0.2 if tty else 2.0)
    except KeyboardInterrupt:
        pass
    finally:
        out.write('\x1b[?25h' if tty else '')  # cursor back
        out.flush()
        executor.shutdown()  # then join: a spin thread still running when Python exits aborts it (rclpy, exit -6)
        spin.join()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
