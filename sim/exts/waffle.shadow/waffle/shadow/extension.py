"""Kit extension: digital shadow of the real robot. The robot asset takes the real robot's /joint_states (arm,
gripper, wheels) and /odom (base pose from where it started), written into the physics state with zero velocities, so
the stage shows the real robot's state and the sensor prims render from it (waffle.sensors with the /twin
namespace: /twin/scan beside the real /scan). The shadow mirrors, it does not simulate: the real robot's state
overwrites the sim's (twin/README.md: shadow vs parallel).

Cost: every write moves the articulation and Kit then propagates the moved links, ~7 ms per app update when it was
done at every 200 Hz physics step (uncapped real-time factor 3.7 -> 1.0, 2026-12-01). The sensors look at most 30
times a second, so the state is written at RATE_HZ (setting exts."waffle.shadow".rate_hz) and only when a new
message came; the ROS callbacks run on their own executor thread, not in the physics step.
Messages older than STALE_S count as lost: the shadow holds the last state and says so; it follows again when they
come back. Status every LOG_S on stdout.
Start Isaac in the real robot's ROS domain (source ~/autobot_env), without waffle.vopencr: sim/run_virtual.py --shadow.
"""
import math
import threading
import time

import carb
import numpy as np
import omni.ext
import omni.physx
import omni.timeline
import omni.usd
from pxr import UsdPhysics

FOLLOW = ['wheel_left_joint', 'wheel_right_joint', 'joint1', 'joint2', 'joint3', 'joint4',
          'gripper_left_joint', 'gripper_right_joint']
STALE_S = 0.5  # a stream older than this is lost (the shadow freezes)
LOG_S = 5.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Latest:
    """Newest /joint_states and /odom, written by the executor thread, read by the physics step."""

    def __init__(self):
        self.lock = threading.Lock()
        self.joints, self.odom = {}, None
        self.t_joints = self.t_odom = 0.0
        self.seq = 0  # bumps on every message: the physics step writes only when it moved
        self.counts = [0, 0]

    def on_joints(self, m):
        with self.lock:
            self.joints.update(zip(m.name, m.position))
            self.t_joints, self.seq, self.counts[0] = time.monotonic(), self.seq + 1, self.counts[0] + 1

    def on_odom(self, m):
        p = m.pose.pose.position
        with self.lock:
            self.odom = (p.x, p.y, yaw_of(m.pose.pose.orientation))
            self.t_odom, self.seq, self.counts[1] = time.monotonic(), self.seq + 1, self.counts[1] + 1

    def snapshot(self):
        with self.lock:
            return dict(self.joints), self.odom, self.t_joints, self.t_odom, self.seq, list(self.counts)


class ShadowExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.node = self.executor = self.body = None
        self.latest, self.stale, self.t_log = Latest(), set(), 0.0
        self.period = 1.0 / float(carb.settings.get_settings().get('/exts/waffle.shadow/rate_hz') or 50.0)
        try:
            import rclpy
            import rclpy.signals
            from nav_msgs.msg import Odometry
            from rclpy.executors import SingleThreadedExecutor
            from sensor_msgs.msg import JointState
        except ImportError as e:
            carb.log_error(f'[waffle.shadow] no rclpy ({e}): start Isaac from a shell that sourced ROS 2 Lyrical')
            return
        if not rclpy.ok():  # Kit owns SIGINT/SIGTERM
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.node = rclpy.create_node('isaac_shadow')
        self.node.create_subscription(JointState, '/joint_states', self.latest.on_joints, 10)
        self.node.create_subscription(Odometry, '/odom', self.latest.on_odom, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True, name='shadow_ros')
        self.thread.start()
        self.timeline = omni.timeline.get_timeline_interface()
        self.reset()
        self.sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self.on_step)
        print(f'[waffle.shadow] following /joint_states and /odom, writing at most {1 / self.period:.0f} Hz', flush=True)

    def reset(self):
        """A new run (Play from Stop): find the robot again, take a new start pose."""
        self.body, self.start, self.odom0, self.written, self.since, self.last_time = None, None, None, -1, 0.0, -1.0

    def find(self):
        from isaacsim.core.experimental.prims import Articulation
        stage = omni.usd.get_context().get_stage()
        for prim in stage.Traverse() if stage else []:
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                body = Articulation(str(prim.GetPath()))
                if all(n in body.dof_names for n in FOLLOW[:6]):
                    return body
        return None

    def attach(self):
        self.body = self.find()
        if self.body is None:
            return False
        names = list(self.body.dof_names)
        self.follow = [n for n in FOLLOW if n in names]
        self.dofs = self.body.get_dof_indices(self.follow)
        self.wheels = np.array([n.startswith('wheel') for n in self.follow])
        p, q = (a.numpy()[0] for a in self.body.get_world_poses())
        self.start = (p.copy(), 2 * math.atan2(q[3], q[0]))  # wxyz: yaw of an upright base
        return True

    def base_pose(self, odom):
        """The real base's motion since the first odom, applied to the asset's start pose."""
        if self.odom0 is None:
            self.odom0 = odom
        (x0, y0, a0), (x, y, a) = self.odom0, odom
        c, s = math.cos(-a0), math.sin(-a0)
        fx, fy = c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0)
        p0, yaw0 = self.start
        c, s = math.cos(yaw0), math.sin(yaw0)
        yaw = yaw0 + a - a0
        pos = np.array([[p0[0] + c * fx - s * fy, p0[1] + s * fx + c * fy, p0[2]]], np.float32)
        return pos, np.array([[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]], np.float32)

    def on_step(self, dt):  # runs before the step
        try:
            now = self.timeline.get_current_time()
            if now < self.last_time:
                self.reset()
            self.last_time = now
            if self.body is None and not self.attach():
                return
            self.since += dt
            joints, odom, t_joints, t_odom, seq, counts = self.latest.snapshot()
            wall = time.monotonic()
            fresh = {'joint_states': wall - t_joints < STALE_S, 'odom': wall - t_odom < STALE_S}
            for name, ok in fresh.items():
                if ok == (name in self.stale):
                    (self.stale.discard if ok else self.stale.add)(name)
                    print(f'[waffle.shadow] {name} ' + ('back: following' if ok else
                          f'lost (> {STALE_S} s): holding the last state'), flush=True)
            if self.since >= self.period and seq != self.written:
                self.since, self.written = 0.0, seq
                if fresh['joint_states'] and all(n in joints for n in self.follow):
                    q = np.array([joints[n] for n in self.follow])
                    q[self.wheels] = (q[self.wheels] + np.pi) % (2 * np.pi) - np.pi  # multi-turn -> Isaac's +-pi
                    q = q.astype(np.float32)
                    self.body.set_dof_positions(q, dof_indices=self.dofs)
                    self.body.set_dof_position_targets(q, dof_indices=self.dofs)  # the drives hold it till the next write
                    self.body.set_dof_velocities(np.zeros_like(q), dof_indices=self.dofs)
                if fresh['odom'] and odom is not None:
                    self.body.set_world_poses(*self.base_pose(odom))
                    self.body.set_velocities(np.zeros((1, 3), np.float32), np.zeros((1, 3), np.float32))
            if wall - self.t_log > LOG_S:
                self.t_log = wall
                print(f'[waffle.shadow] {counts[0]} joint_states, {counts[1]} odom so far; age '
                      f'{(wall - t_joints) * 1e3:.0f} / {(wall - t_odom) * 1e3:.0f} ms', flush=True)
        except Exception as e:  # never break the physics loop
            carb.log_error(f'[waffle.shadow] {e}')
            self.body = None

    def on_shutdown(self):
        self.sub = None
        if self.executor is not None:
            self.executor.shutdown()
            self.thread.join(timeout=2)
        if self.node is not None:
            self.node.destroy_node()
        self.node = self.executor = None
