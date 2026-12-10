"""Parallel mode: the virtual robot gets the real robot's commands as they happen and the two are compared live.

Two ROS domains in one process: the real robot's (the Pi bringup, ~/autobot_env) and the sim's (Isaac with the
virtual OpenCR plus robot.launch.py mode:=virtual on this PC, use_sim_time). Relayed real -> sim:
  /cmd_vel                         restamped on the sim clock (diff_drive_controller checks the command's age)
  arm and gripper                  the real controllers' /<controller>/controller_state reference, positions only, as
                                   one-point trajectories one control cycle ahead: whatever moves the real arm (MoveIt, run.py,
                                   teleop) moves the sim arm the same way. With the reference velocities too, each new
                                   trajectory restarted a spline the next one replaced before it moved: the sim arm
                                   stood still until the real one stopped (2026-11-30)
  /profile_controller/commands     servo profile (run.py turns it off for raw steps); the sim starts on the defaults
--fanout relays none of these: the commanders send each command to both robots (twin/fanout.py,
measure/scripts/run.py --twin), so the sim starts from the original command instead of the real reference one hop
later (the relayed arm trails by 40-80 ms: the reference's way here, the one-point trajectory's control cycle and the
sim's --command-delay counted a second time).
At the start the sim arm and gripper go to the real pose, so both start alike. The sim is never corrected after that:
this mode measures how far the model drifts from the real robot (correcting the sim would hide exactly that).

Compared every SAMPLE_S, both sides as measured at the same moment EVAL_DELAY_S ago (header stamps, see EVAL_DELAY_S;
check: twin/test_parallel_align.py):
  arm joints, gripper, wheel speeds     errors stay bounded (the controllers pull both to the same command)
  base speed (odom twist)               bounded too
  base motion over WINDOW_S windows     odom poses integrate speed errors without bound, so the drift is measured per
                                        window from re-zeroed starts (mm and deg per window), not since the start
  gyro_z (IMU yaw rate)                 the body's turn without the wheel odometry: on the floor the real odom is
                                        corrected by the bringup's wheel multipliers and the sim odom cannot see a
                                        slipping sim wheel, so both base_turn values follow the command; the gyros
                                        show how each body really turns
On the floor the real wheel speeds read above the sim ones by the multipliers (mode:=hardware: radius 0.95,
separation 1.06): the real controller turns its wheels 1 / 0.95 = 1.05 x faster going straight and 1.06 / 0.95 =
1.12 x in place for the same cmd_vel. That is the floor correction, not a model error; compare base speed and gyro_z.
A moment one side has no data for (lost messages, a gap over GAP_S) is lost: it is skipped and counted.
The sim's real-time factor is checked: below 0.95 the sim falls behind and the errors grow for that reason alone.

Into the real domain, for Foxglove / RViz (twin/view.launch.py): /twin/joint_states, /twin/imu and /twin/odom (the
sim's, restamped on arrival; odom frames twin/odom -> twin/base_odom, not drawn), TF odom -> twin/base_footprint (the
sim's base motion from the real robot's start pose), /twin/error (sensor_msgs/JointState, names ERRORS: sim - real).

  source ~/autobot_env
  python3 twin/parallel.py [--sim-domain 30] [--log twin/logs] [--no-arm] [--fanout]
Output: a status line every second, twin/logs/<time>_parallel.csv (every sample, both robots), and on Ctrl-C a summary:
rms / max per quantity, the delay that best aligns them (and the rms then), the per-window base drift, time lost.
"""
import argparse
import csv
import math
import os
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER = 'gripper_left_joint'
WHEELS = ['wheel_left_joint', 'wheel_right_joint']
SAMPLE_S = 0.02  # 50 Hz: fine enough to see the relay delay (a few control cycles)
STALE_S = 0.5
# Both robots are compared at the same moment of measurement, not at arrival: the real messages cross Wi-Fi in bursts
# (2026-12-01: /joint_states gaps up to 342 ms, stamp to arrival p99 413 ms), so the newest real value was often
# hundreds of ms old next to a fresh sim one. Each message is placed on this PC's wall clock by its header stamp plus
# the side's clock offset (the smallest arrival - stamp over OFFSET_S: Pi vs PC clock, or sim time vs wall, plus the
# fastest transit), and both sides are interpolated EVAL_DELAY_S in the past, once the late real messages are in.
EVAL_DELAY_S = 0.6
OFFSET_S = 5.0
HISTORY_S = 3.0
GAP_S = 0.1  # stamps further apart than this (lost messages) count as lost time
WINDOW_S = 10.0
# time_from_start of each relayed reference point: one control cycle (20 ms: the sim arm trailed the real one by 100-140
# ms instead of 40-80 ms, replayed arm bag 2026-12-01)
LEAD_S = 0.01
SYNC_S = 3.0  # sim arm to the real pose at the start
# Per sample, real and sim: (name, scale to the unit shown, unit)
QUANTITIES = [*((n, math.degrees(1), 'deg') for n in ARM), (GRIPPER, 1e3, 'mm'),
              *((f'{n}_speed', 1.0, 'rad/s') for n in WHEELS), ('base_speed', 1e3, 'mm/s'), ('base_turn', math.degrees(1), 'deg/s'),
              ('gyro_z', math.degrees(1), 'deg/s')]
# /twin/error: the windows keep indices 9 and 10 (twin/foxglove_layout.json), gyro_z after them
ERRORS = ([f'{n}_{u.replace("/", "_")}' for n, _, u in QUANTITIES[:-1]] + ['window_base_mm', 'window_yaw_deg']
          + ['gyro_z_deg_s'])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def relative(pose, start):
    """Base motion since start, in start's heading: (forward, left, yaw)."""
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(pose[2] - start[2]), math.cos(pose[2] - start[2]))


class Side:
    """One robot's /joint_states and /odom: the newest values (sync, the twin view) and a history on this PC's wall
    clock (the comparison, see EVAL_DELAY_S)."""

    def __init__(self, node):
        self.joints, self.vel, self.pose, self.forward = {}, {}, None, None
        self.t_joints = self.t_odom = 0.0
        self.js, self.od, self.im = deque(), deque(), deque()  # (header stamp, values)
        self.delays, self.offset = deque(), None  # sliding minimum of arrival - stamp: (arrival, delay), increasing
        node.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        node.create_subscription(Odometry, '/odom', self.on_odom, 10)
        node.create_subscription(Imu, '/imu', self.on_imu, 10)

    def stamp(self, header):
        """The header stamp (s), and the side's clock offset updated with this message's delay."""
        now, t = time.time(), header.stamp.sec + header.stamp.nanosec * 1e-9
        while self.delays and self.delays[-1][1] >= now - t:
            self.delays.pop()
        self.delays.append((now, now - t))
        while self.delays[0][0] < now - OFFSET_S:
            self.delays.popleft()
        self.offset = self.delays[0][1]
        return t

    @staticmethod
    def keep(buf, t, values):
        buf.append((t, values))
        while buf[0][0] < t - HISTORY_S:
            buf.popleft()

    def on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        self.vel.update(zip(m.name, m.velocity))
        self.t_joints = time.monotonic()
        if all(n in self.joints for n in ARM + [GRIPPER] + WHEELS):
            self.keep(self.js, self.stamp(m.header),
                      [self.joints[n] for n in ARM] + [self.joints[GRIPPER]] + [self.vel[n] for n in WHEELS])
        if self.forward is not None:
            self.forward(m)

    def on_odom(self, m):
        p, t = m.pose.pose.position, m.twist.twist
        self.pose = (p.x, p.y, yaw_of(m.pose.pose.orientation))
        self.t_odom = time.monotonic()
        self.keep(self.od, self.stamp(m.header), [*self.pose, t.linear.x, t.angular.z])

    def on_imu(self, m):
        self.keep(self.im, self.stamp(m.header), [m.angular_velocity.z])

    def fresh(self, now):
        return now - self.t_joints < STALE_S and now - self.t_odom < STALE_S and self.pose is not None

    @staticmethod
    def interp(buf, t, wrap=None):
        """Values at stamp t, linear between the two stamps around it; None outside the history or across a gap."""
        if len(buf) < 2 or not buf[0][0] <= t <= buf[-1][0]:
            return None
        ts = np.array([b[0] for b in buf])
        i = int(np.searchsorted(ts, t))
        if i == 0:
            return np.array(buf[0][1])
        (t0, v0), (t1, v1) = buf[i - 1], buf[i]
        if t1 - t0 > GAP_S:
            return None
        v0, v1 = np.array(v0), np.array(v1)
        d = v1 - v0
        if wrap is not None:  # an angle across +-pi
            d[wrap] = math.atan2(math.sin(d[wrap]), math.cos(d[wrap]))
        return v0 + d * ((t - t0) / (t1 - t0) if t1 > t0 else 0.0)

    def at(self, t):
        """(sample in QUANTITIES order, odom pose) at wall time t (stamp t - offset), or None."""
        if self.offset is None:
            return None
        j, o = self.interp(self.js, t - self.offset), self.interp(self.od, t - self.offset, wrap=2)
        if j is None or o is None:
            return None
        g = self.interp(self.im, t - self.offset)  # no IMU (imu_broadcaster off): nan, the rest is still compared
        return np.concatenate([j, o[3:5], g if g is not None else [np.nan]]), (o[0], o[1], o[2])


def node_in(domain, name, sim_time=False):
    """A node in its own context and domain, spun on its own thread; node.stop() ends the spin first."""
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node(name, context=ctx, parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    node.stop = lambda: (executor.shutdown(), thread.join(timeout=2), node.destroy_node(), rclpy.shutdown(context=ctx))
    return node


class Relay:
    """Real -> sim commands, off until on.set()."""

    def __init__(self, real_n, sim_n, arm, fanout=False):
        self.sim_n, self.arm, self.on = sim_n, arm, threading.Event()
        self.counts = {'cmd_vel': 0, 'arm': 0, 'gripper': 0, 'profile': 0}
        self.cmd = sim_n.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.traj = {c: sim_n.create_publisher(JointTrajectory, f'/{c}_controller/joint_trajectory', 10) for c in ('arm', 'gripper')}
        self.profile = sim_n.create_publisher(Float64MultiArray, '/profile_controller/commands', 10)
        # Topics are the original commands whoever publishes them (run.py, teleop): relayed as they are. Action goals
        # cannot be seen from outside: with --fanout their sender sends them to the sim too (twin/fanout.py), without
        # it the real arm's reference is relayed instead, one hop later.
        real_n.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        real_n.create_subscription(Float64MultiArray, '/profile_controller/commands', self.on_profile, 10)
        for c in ('arm', 'gripper'):
            if fanout:
                real_n.create_subscription(JointTrajectory, f'/{c}_controller/joint_trajectory',
                                           lambda m, c=c: self.on_trajectory(c, m), 10)
            else:
                real_n.create_subscription(JointTrajectoryControllerState, f'/{c}_controller/controller_state',
                                           lambda m, c=c: self.on_reference(c, m), 10)

    def on_cmd(self, m):
        if self.on.is_set():
            m.header.stamp = self.sim_n.get_clock().now().to_msg()
            self.cmd.publish(m)
            self.counts['cmd_vel'] += 1

    def on_profile(self, m):
        if self.on.is_set():
            self.profile.publish(m)
            self.counts['profile'] += 1

    def on_trajectory(self, controller, m):
        if self.on.is_set() and self.arm:
            m.header.stamp = Time()  # a stamp means "start then" on the receiver's clock: the sim's is another one
            self.traj[controller].publish(m)
            self.counts[controller] += 1

    def on_reference(self, controller, m):
        if self.on.is_set() and self.arm and len(m.reference.positions):
            self.traj[controller].publish(JointTrajectory(joint_names=list(m.joint_names), points=[JointTrajectoryPoint(
                positions=list(m.reference.positions), time_from_start=Duration(nanosec=int(LEAD_S * 1e9)))]))
            self.counts[controller] += 1

    def sync_arm(self, real):
        """The sim arm and gripper to the real pose, the sim servo profile to its defaults."""
        wait_for(lambda: all(p.get_subscription_count() for p in self.traj.values()), 10, 'sim arm controllers')
        self.profile.publish(Float64MultiArray(data=[-1.0, -1.0]))  # below 0: the plugin's joints_profile_* defaults
        for c, names in (('arm', ARM), ('gripper', [GRIPPER])):
            self.traj[c].publish(JointTrajectory(joint_names=names, points=[JointTrajectoryPoint(
                positions=[real.joints[n] for n in names], time_from_start=Duration(sec=int(SYNC_S)))]))
        time.sleep(SYNC_S + 1.0)


class TwinView:
    """The sim robot into the real domain for Foxglove / RViz."""

    def __init__(self, real_n):
        self.real_n = real_n
        self.joints = real_n.create_publisher(JointState, '/twin/joint_states', 10)
        self.error = real_n.create_publisher(JointState, '/twin/error', 10)
        self.imu = real_n.create_publisher(Imu, '/twin/imu', 10)
        self.odom = real_n.create_publisher(Odometry, '/twin/odom', 10)
        self.tf = TransformBroadcaster(real_n)
        self.starts = None  # (real start pose, sim start pose)

    def on_sim_joints(self, m, sim):
        m.header.stamp = self.real_n.get_clock().now().to_msg()
        self.joints.publish(m)
        if self.starts is not None and sim.pose is not None:  # the sim base from the real start pose
            (x0, y0, a0), (fwd, left, yaw) = self.starts[0], relative(sim.pose, self.starts[1])
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = m.header.stamp, 'odom', 'twin/base_footprint'
            t.transform.translation.x = x0 + math.cos(a0) * fwd - math.sin(a0) * left
            t.transform.translation.y = y0 + math.sin(a0) * fwd + math.cos(a0) * left
            t.transform.rotation.z, t.transform.rotation.w = math.sin((a0 + yaw) / 2), math.cos((a0 + yaw) / 2)
            self.tf.sendTransform(t)

    def on_sim_odom(self, m):
        m.header.stamp, m.header.frame_id, m.child_frame_id = self.real_n.get_clock().now().to_msg(), 'twin/odom', 'twin/base_odom'
        self.odom.publish(m)

    def on_sim_imu(self, m):
        m.header.stamp = self.real_n.get_clock().now().to_msg()
        self.imu.publish(m)

    def publish_error(self, values):
        m = JointState(name=ERRORS, position=[float(v) for v in values])
        m.header.stamp = self.real_n.get_clock().now().to_msg()
        self.error.publish(m)


def wait_for(ok, seconds, what):
    end = time.monotonic() + seconds
    while not ok():
        if time.monotonic() > end:
            raise SystemExit(f'no {what} after {seconds} s')
        time.sleep(0.1)


def best_lag(real, sim, max_lag=round(0.5 / SAMPLE_S)):
    """Samples by which the sim trails the real robot (negative: the sim is ahead, e.g. a real command late over
    Wi-Fi), within +-0.5 s, and the rms then."""
    n = len(real)
    lags = range(-min(max_lag, n - 2), min(max_lag, n - 2) + 1)
    rms = [np.sqrt(np.nanmean((real[:n - k] - sim[k:]) ** 2 if k >= 0 else (real[-k:] - sim[:n + k]) ** 2)) for k in lags]
    i = int(np.nanargmin(rms))
    return lags[i], rms[i]


def summary(rows, windows, lost, path):
    v = np.array(rows)
    real, sim = v[:, :len(QUANTITIES)], v[:, len(QUANTITIES):]
    print(f'\n{len(v) * SAMPLE_S:.0f} s compared, {lost:.1f} s lost; {path}')
    for i, (name, scale, unit) in enumerate(QUANTITIES):
        e = (sim[:, i] - real[:, i]) * scale
        if np.isnan(e).all():
            print(f'  {name:24s} no data')
            continue
        k, rms_k = best_lag(real[:, i], sim[:, i])
        print(f'  {name:24s} rms {np.sqrt(np.nanmean(e ** 2)):8.3f} {unit:5s} max {np.nanmax(np.abs(e)):8.3f};'
              f'  sim {abs(k) * SAMPLE_S * 1e3:3.0f} ms {"behind" if k >= 0 else "ahead "}: rms {rms_k * scale:.3f}')
    if windows:
        w = np.array(windows)
        print(f'  base drift per {WINDOW_S:.0f} s window ({len(w)}): median {np.median(w[:, 0]):.0f} mm '
              f'{np.median(np.abs(w[:, 1])):.1f} deg, worst {w[:, 0].max():.0f} mm {np.abs(w[:, 1]).max():.1f} deg')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--real-domain', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', 8)))
    ap.add_argument('--sim-domain', type=int, default=30)
    ap.add_argument('--log', type=Path, default=Path(__file__).resolve().parent / 'logs')
    ap.add_argument('--no-arm', action='store_true', help='relay /cmd_vel only (the arms keep their own commands)')
    ap.add_argument('--fanout', action='store_true',
                    help='relay the original commands: topics (cmd_vel, joint_trajectory: teleop) as they are, '
                         'action goals by their sender (twin/fanout.py, run.py --twin), not the real reference')
    args = ap.parse_args()
    if args.real_domain == args.sim_domain:
        raise SystemExit('the real and the sim robot need different ROS domains')
    real_n = node_in(args.real_domain, 'twin_parallel_real')
    sim_n = node_in(args.sim_domain, 'twin_parallel_sim', sim_time=True)
    real, sim = Side(real_n), Side(sim_n)
    relay, view = Relay(real_n, sim_n, not args.no_arm, fanout=args.fanout), TwinView(real_n)
    sim.forward = lambda m: view.on_sim_joints(m, sim)
    sim_n.create_subscription(Imu, '/imu', view.on_sim_imu, 10)
    sim_n.create_subscription(Odometry, '/odom', view.on_sim_odom, 10)

    try:
        print(f'real domain {args.real_domain}, sim domain {args.sim_domain}: waiting for both robots (Ctrl-C ends)',
              flush=True)
        t_wait = time.monotonic()
        while not (real.fresh(now := time.monotonic()) and sim.fresh(now)):  # as long as it takes: the sim stays up
            if now - t_wait >= 10.0:
                t_wait = now
                print(f'  still waiting: real {"ok" if real.fresh(now) else "no joint_states/odom"}, '
                      f'sim {"ok" if sim.fresh(now) else "no joint_states/odom"}', flush=True)
            time.sleep(0.1)
        if not args.no_arm:
            print(f'sim arm -> the real pose over {SYNC_S:.0f} s, sim servo profile -> defaults', flush=True)
            relay.sync_arm(real)
        view.starts = (real.pose, sim.pose)
        relay.on.set()
        print('relaying and comparing (Ctrl-C ends)', flush=True)

        args.log.mkdir(parents=True, exist_ok=True)
        path = args.log / f'{datetime.now():%Y-%m-%d_%H%M%S}_parallel.csv'
        rows, windows, lost, t0, t_print = [], [], 0.0, time.time(), 0.0
        clock, rtf = (time.monotonic(), sim_n.get_clock().now().nanoseconds * 1e-9), float('nan')
        window = None  # (wall time, real pose, sim pose) at the start of the current drift window
        prev, alone, t_warn = None, 0.0, -1e9  # last samples; time the real arm moved while the sim one did not
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'state'] + [f'{s}_{n}' for s in ('real', 'sim') for n, _, _ in QUANTITIES])
            try:
                while True:
                    time.sleep(SAMPLE_S)
                    now = time.monotonic()
                    if now - clock[0] >= 5.0:  # sim seconds per wall second
                        s_now = sim_n.get_clock().now().nanoseconds * 1e-9
                        rtf, clock = (s_now - clock[1]) / (now - clock[0]), (now, s_now)
                    t = time.time() - EVAL_DELAY_S  # the moment compared: both sides measured then
                    ra, sa = real.at(t), sim.at(t)
                    if ra is None or sa is None:
                        lost += SAMPLE_S
                        w.writerow([f'{t - t0:.2f}', 'lost'])
                        window = None  # a window does not span a gap
                        if now - t_print >= 1.0:
                            t_print = now
                            print(f'{t - t0:6.1f} s  LOST: real {"ok" if ra is not None else "no data"}, '
                                  f'sim {"ok" if sa is not None else "no data"}', flush=True)
                        continue
                    (r, rpose), (s, spose) = ra, sa
                    if args.fanout and prev is not None:  # a commander that does not send to the sim (no --twin)
                        real_moves = np.abs(r[:4] - prev[0][:4]).max() > 0.2 * SAMPLE_S  # 0.2 rad/s
                        sim_still = np.abs(s[:4] - prev[1][:4]).max() < 0.02 * SAMPLE_S
                        alone = alone + SAMPLE_S if real_moves and sim_still else 0.0
                        if alone > 1.0 and now - t_warn > 30.0:
                            t_warn = now
                            print('  WARNING: the real arm moves, the sim arm does not: is the commander sending to '
                                  'the sim (run.py --twin)? Action goals from elsewhere (MoveIt): '
                                  'parallel_on_box.sh --relay', flush=True)
                    prev = (r, s)
                    rows.append(np.concatenate([r, s]))
                    w.writerow([f'{t - t0:.2f}', 'sync'] + [f'{x:.5f}' for x in np.concatenate([r, s])])
                    if window is None:
                        window = (t, rpose, spose)
                    rr, sr = relative(rpose, window[1]), relative(spose, window[2])
                    drift = (math.hypot(sr[0] - rr[0], sr[1] - rr[1]) * 1e3, math.degrees(sr[2] - rr[2]))
                    if t - window[0] >= WINDOW_S:
                        windows.append(drift)
                        window = (t, rpose, spose)
                    err = (s - r) * np.array([q[1] for q in QUANTITIES])
                    view.publish_error(list(err[:-1]) + list(drift) + [err[-1]])
                    if now - t_print >= 1.0:
                        t_print = now
                        print(f'{t - t0:6.1f} s  arm {np.round(err[:4], 2).tolist()} deg  gripper {err[4]:+.1f} mm  '
                              f'wheels {np.round(err[5:7], 2).tolist()} rad/s  base {err[7]:+.0f} mm/s {err[8]:+.1f} deg/s  gyro {err[9]:+.1f} deg/s  '
                              f'window {drift[0]:.0f} mm {drift[1]:+.1f} deg  sim RTF {rtf:.2f}  relayed {relay.counts}'
                              + ('  (sim slower than real: errors grow from that alone)' if rtf < 0.95 else ''), flush=True)
            except KeyboardInterrupt:
                pass
        relay.on.clear()
        if rows:
            summary(rows, windows, lost, path)
    except KeyboardInterrupt:  # before the comparison started
        pass
    finally:  # the executors end before the contexts, or rclpy aborts on exit
        real_n.stop()
        sim_n.stop()


if __name__ == '__main__':
    main()
