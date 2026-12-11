"""Ground + turtlebot + SO-101 leader puppet (sim/scene.usda). Drag /World/LeaderTarget with the gizmo: the leader follows by IK and its
joint angles go out on /leader/joint_states, exactly as leader_real.py publishes the real leader's encoders. teleop.py
turns those into turtlebot arm commands, so the same chain runs on the real robot with only the leader swapped.

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/run_sim.py

The turtlebot side is unchanged: its extensions (virtual OpenCR, sensors) load from the repo sim/exts/, and the
SBC-side bringup runs as usual. Window "SO-101 leader": gripper slider, reset to stow.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'scripts'))
WAFFLE_EXTS = HERE.parents[1] / 'sim' / 'exts'
LEADER, TARGET = '/World/Leader', '/World/LeaderTarget'
NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
# --sweep waypoints: (label, leader q for the target pose (None = stow shape), extra target shift m in the leader base
# frame, gripper 0..1). The target follows FK of the joint-space blend, so every pose but 'beyond' is reachable.
SWEEP = [('forward', [0.0, 0.3, 0.3, 0.6], (0, 0, 0), 0.0),
         ('forward open', [0.0, 0.3, 0.3, 0.6], (0, 0, 0), 1.0),
         ('far', [0.0, 1.2, -1.2, 0.2], (0, 0, 0), 1.0),
         ('beyond reach', [0.0, 1.2, -1.2, 0.2], (0.15, 0, 0), 0.0),
         ('floor', [0.0, 1.5, -0.4, 1.2], (0, 0, 0), 0.0),
         ('pan left', [1.2, 0.3, 0.3, 0.6], (0, 0, 0), 0.5),
         ('pan right', [-1.2, 0.3, 0.3, 0.6], (0, 0, 0), 0.5),
         ('up', [0.0, -0.3, -1.2, 0.0], (0, 0, 0), 0.0),
         ('over the camera', [0.0, 1.0, 0.6, 0.6], (0, 0, 0), 0.0),
         ('stow', None, (0, 0, 0), 0.0)]
SEGMENT = 4.0  # s per waypoint (blend 3 s, hold 1 s)
LEADER_VEL = 3.0  # rad/s, sim leader joint speed limit (a hand moves a leader joint at ~1-3 rad/s)

parser = argparse.ArgumentParser()
parser.add_argument('--scene', type=Path, default=HERE / 'scene.usda')
parser.add_argument('--headless', action='store_true', help='smoke test only: no gizmo, no slider')
parser.add_argument('--steps', type=int, default=0, help='stop after this many frames (0 = run until closed)')
parser.add_argument('--port', default='/tmp/vopencr', help='virtual OpenCR PTY (another one to run beside a sim)')
parser.add_argument('--sweep', type=float, default=None, metavar='DELAY',
                    help='test: hold stow DELAY s, then drive the target through SWEEP (one segment per SEGMENT s)')
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless})
import carb  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

import kin  # noqa: E402
import mapping  # noqa: E402


def world(prim):
    """4x4 local-to-world of a prim, column-vector convention."""
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T


class Leader:
    def __init__(self, stage, ui=True):
        import rclpy
        import rclpy.executors
        import rclpy.signals
        from sensor_msgs.msg import JointState
        self.stage, self.JointState = stage, JointState
        self.base, self.target = stage.GetPrimAtPath(LEADER), stage.GetPrimAtPath(TARGET)
        self.chain = kin.Chain(mapping.SO_URDF, 'base_link', 'gripper_frame_link')
        self.chain.lower[4] = self.chain.upper[4] = 0.0  # wrist_roll locked: the RMX52 has no roll joint
        # puppet: collisions and gravity are off in the asset (sim/build_leader.py)
        if not rclpy.ok():  # Kit owns SIGINT/SIGTERM (same as waffle.sensors)
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.node = rclpy.create_node('so101_leader_sim')
        self.pub = self.node.create_publisher(JointState, 'leader/joint_states', 10)
        self.node.create_subscription(JointState, 'joint_states', self.on_arm, 10)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.body, self.slider, self.sweep_grip, self.arm = None, None, None, None
        self.reset()
        if ui:
            import omni.ui
            self.window = omni.ui.Window('SO-101 leader', width=320, height=120)
            with self.window.frame:
                with omni.ui.VStack(spacing=6):
                    omni.ui.Label('gripper: 0 = closed, 1 = open')
                    self.slider = omni.ui.FloatSlider(min=0.0, max=1.0)
                    omni.ui.Button('Reset: align leader to the arm', clicked_fn=self.reset)

    def stow_shape(self):
        return np.append(np.clip(mapping.arm_to_leader(mapping.STOW), self.chain.lower[:4], self.chain.upper[:4]), 0)

    def on_arm(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(n in q for n in mapping.ARM + [mapping.ARM_GRIPPER]):
            first = self.arm is None
            self.arm = np.array([q[n] for n in mapping.ARM + [mapping.ARM_GRIPPER]])
            if first and self.sweep_grip is None:
                self.reset()  # bringup just came up: align the puppet to the arm once (teleop.py follows the change from there)

    def reset(self):
        """Align the leader to the turtlebot arm: its /joint_states shape (the stow shape until the bringup is up),
        clipped to the SO-101 limits; gripper slider to the arm's opening; target onto the leader's jaw tip."""
        if self.arm is None:
            self.q, s = self.stow_shape(), 0.0
        else:
            q4 = np.clip(mapping.arm_to_leader(self.arm[:4]), self.chain.lower[:4], self.chain.upper[:4])
            self.q = np.append(q4, 0.0)
            a0, a1 = mapping.ARM_GRIPPER_RANGE
            s = float(np.clip((self.arm[4] - a0) / (a1 - a0), 0.0, 1.0))
        self.q_ik = self.q.copy()
        self.place(self.q)
        if self.slider is not None:
            self.slider.model.set_value(s)

    def place(self, q, shift=(0, 0, 0)):
        """Target onto the jaw tip of leader pose q, moved by shift (m, leader base frame)."""
        T = self.chain.fk(q)
        T[:3, 3] += shift
        M = Gf.Matrix4d((world(self.base) @ T).T.tolist())
        self.target.GetAttribute('xformOp:translate').Set(M.ExtractTranslation())
        self.target.GetAttribute('xformOp:orient').Set(Gf.Quatd(M.ExtractRotationQuat()))

    def sweep(self, t):
        """--sweep: target and gripper at time t (s) after the hold. Returns the waypoint label (None when done)."""
        i = int(t // SEGMENT)
        if i >= len(SWEEP):
            return None
        pose = lambda k: (self.stow_shape() if k < 0 or SWEEP[k][1] is None else np.append(SWEEP[k][1], 0),  # noqa: E731
                          np.array(SWEEP[k][2] if k >= 0 else (0, 0, 0), float), SWEEP[k][3] if k >= 0 else 0.0)
        (q0, s0, g0), (q1, s1, g1) = pose(i - 1), pose(i)
        a = min((t - i * SEGMENT) / (SEGMENT - 1.0), 1.0)
        self.place(q0 + a * (q1 - q0), s0 + a * (s1 - s0))
        self.sweep_grip = g0 + a * (g1 - g0)
        return SWEEP[i][0]

    def attach(self):
        from isaacsim.core.experimental.prims import Articulation
        root = next(p for p in Usd.PrimRange(self.base) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        body = Articulation(str(root.GetPath()))
        self.idx = body.get_dof_indices(NAMES)
        self.body = body

    def step(self):
        self.executor.spin_once(timeout_sec=0)
        rel = np.linalg.inv(world(self.base)) @ world(self.target)
        # IK warm-starts from its own last solution, not from the rate-limited pose: from a half-way pose it can fall
        # back into the branch it just escaped
        self.q_ik = q = self.chain.ik(self.q_ik, rel[:3, 3], rel[:3, 2], axis=2)  # +Z of target = jaw pointing (tip z)
        # A real leader cannot teleport; the IK can (branch switch after the target left the reach). Move at most
        # LEADER_VEL so teleop.py sees a continuous arm, as from the real encoders.
        dq = LEADER_VEL / omni.usd.get_context().get_stage().GetTimeCodesPerSecond()
        self.q = self.q + np.clip(q - self.q, -dq, dq)
        g0, g1 = mapping.LEADER_GRIPPER_RANGE
        s = self.sweep_grip if self.sweep_grip is not None else (
            self.slider.model.get_value_as_float() if self.slider else 0.0)
        grip = g0 + s * (g1 - g0)
        q = self.q.tolist() + [grip]
        if self.body is None:
            self.attach()  # raises until the physics view exists after Play
        self.body.set_dof_positions(q, dof_indices=self.idx)
        self.body.set_dof_position_targets(q, dof_indices=self.idx)
        self.body.set_dof_velocities([0.0] * len(q), dof_indices=self.idx)
        msg = self.JointState(name=NAMES, position=q)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(msg)
        return q


manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(WAFFLE_EXTS))
carb.settings.get_settings().set('/exts/waffle.vopencr/port', args.port)
for ext in ('waffle.vopencr', 'waffle.sensors'):
    manager.set_extension_enabled_immediate(ext, True)
try:
    if not omni.usd.get_context().open_stage(str(args.scene)):
        raise RuntimeError(f'cannot open {args.scene}')
    omni.usd.get_context().set_pickable('/World/Environment/GroundPlane', False)
    omni.usd.get_context().set_pickable(TARGET + '/Pointer', False)  # a click on the cone selects nothing, not the child
    omni.usd.get_context().set_pickable(LEADER, False)  # the puppet is driven by the target; clicking it would grab its links
    stage = omni.usd.get_context().get_stage()
    from isaacsim.core.rendering_manager import RenderingManager
    RenderingManager.set_dt(1.0 / stage.GetTimeCodesPerSecond())
    leader = Leader(stage, ui=not args.headless)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t_wall, frame, errors, q, label = time.monotonic(), 0, 0, None, None
    while app.is_running() and (not args.steps or frame < args.steps):
        app.update()
        frame += 1
        if args.sweep is not None and time.monotonic() - t_wall > args.sweep:
            now = leader.sweep(time.monotonic() - t_wall - args.sweep)
            if now != label:
                print(f'[rmx52-IL] sweep: {now or "done"} (t {time.monotonic():.2f})', flush=True)
                label = now
            if now is None:
                break
        if timeline.is_playing():
            try:
                q = leader.step()
            except Exception as e:  # physics view not ready right after Play, or gone after Stop: retry next frame
                leader.body = None
                errors += 1
                if errors % 300 == 1:
                    carb.log_warn(f'[rmx52-IL] leader not driven yet: {e}')
        else:
            leader.body = None
        ahead = timeline.get_current_time() - (time.monotonic() - t_wall)
        if ahead > 0:
            time.sleep(ahead)
    if args.steps:
        print(f'[rmx52-IL] {frame} frames, step errors {errors}, last leader q {np.round(q, 4) if q else None}',
              flush=True)
finally:
    app.close()
