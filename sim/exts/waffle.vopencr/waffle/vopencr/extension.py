"""Kit extension: the virtual OpenCR's hardware is the Isaac articulation.

Power on at the first physics step after Play (the servos start where the joints are), then every physics step:
servo setpoints (firmware + XM430 profiles in libvopencr.so) -> joint drive targets, joint state -> servos,
the asset's IsaacImuSensor -> the ICM-20648 chip.
Stop leaves the board powered like the real one; the next Play re-syncs the servos to the reset pose.
The SBC side: ros2 launch waffle_bringup robot.launch.py mode:=virtual (port: the setting
exts."waffle.vopencr".port, default /tmp/vopencr = the launch default for mode:=virtual).
"""
import math
from collections import deque

import carb
import numpy as np
import omni.ext
import omni.physx
import omni.timeline
import omni.usd
from pxr import Usd, UsdPhysics

from .native import Board

WHEELS = ['wheel_left_joint', 'wheel_right_joint']
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
# Gripper servo angle -> finger travel (one finger) and the finger position at servo angle 0, as the plugin has them:
# caliper gaps between the pads (measure/, 2026-11-30) are the URDF's (2 (joint + 9.8 mm)) less 6.6 mm from 0.010 to
# 0.025 m. ponytail: one offset; the real gap stays wider below joint 0.002 (15 mm at the closed stop).
GRIPPER_M_PER_RAD, GRIPPER_ZERO_M = -0.015, -0.0033
G = 9.80665
GRIPPER_N_PER_A = 73.5  # finger force per servo current, grip test 2026-10-28 (see build_robot.py)
# Play between the gripper servo's crank and the fingers (it rattles by hand, ~2 mm a finger): holding an object at the
# current cap the real servo reads each finger 2.4 mm further in than the pads are (virtual-waffle-rmx52
# grasp_compare.py, 2026-12-05: a 30 mm block 2.84 / 2.77 mm, the sim's rigid fingers on a 30 mm cube 5.6 mm). The pads
# here stop on the object as the real ones do; only the reported finger moves in by the play as the current climbs from
# the empty closed stop's ~0.10 A to the cap. ponytail: a current ramp, not a backlash state; the closed stop's
# 0.09-0.10 A keeps it off there, where the URDF lower limit already is the real reading.
GRIPPER_PLAY_M, GRIPPER_PLAY_A = 0.0024, (0.10, 0.20)
KT = 4.1 / 2.3  # Nm/A at the output shaft, XM430-W350 stall torque / stall current at 12 V (e-Manual)
# Wheel servo velocity PI: the asset's velocity drive is the P term (sim/build_robot.py WHEEL_DAMPING); this is the I
# term, a torque on the lag of the wheel's multi-turn angle behind the integral of the command. It keeps the commanded
# speed under load and the robot still when the arm swings (sim/checks/wheels.py: 2.5 mm of travel while the arm
# reaches out and back; without it the robot rolled). An effort, not a drive position target: Isaac wraps the wheel
# angle to +-pi, and a target across the wrap kicked the wheel to 1.8 x its speed once a turn.
# Conditional integration: the reference follows the command only while the wheel is within WHEEL_I_BAND of it. In a
# speed step it follows the wheel instead, so the lag built while accelerating is not won back afterwards: with the
# plain integral the lifted sim wheel ran 1-2 % over the command for seconds after every step (lag / (I / damping),
# a 2 s time constant), the real one does not (parallel mode on the box, 2026-12-01: 3.2 deg more turn after
# wheel_full). Under load (the floor, the arm swinging) the wheel stays inside the band and the integral holds speed.
# 0.1 Nm/rad (0.02 before, held down by the windup): the floor run reaches the goal in 1.1 s (0.02: 0.97 of it after
# 3 s); lifted, every wheel_full step settles on the servo's goal units with at most 1 unit over, and the wheels match
# the real ones' position rate within 0.3 % (2026-12-01).
# 0.5 Nm/rad since 2026-12-06: with 0.1 the floor turns fell short. A Nav2 run on the floor (bag /cmd_vel replayed into
# virtual-waffle-rmx52 sim/floor.usda, 246 s) turned the real body 0.983 of the command (gyro), the sim 0.912 (0.1), 0.957 (0.3), 0.970
# (0.5); steady turns 0.983 / 0.923 / 0.971 / 0.986, forward 0.983 / 0.961 / 0.976 / 0.979. The tyres scrub in a
# turn and the weak integral did not win the lag back within a Nav2 turn. Cost: the lifted 0.1 m/s step
# (sim/checks/wheels.py LIFT=1) peaks at 1.029 of the target at 220 ms (0.1: 1.005, 0.3: 1.021; real none), the same
# half-speed time (50 ms after the write) and the same last-second mean (0.997).
WHEEL_I_STIFFNESS = 0.5  # Nm/rad
WHEEL_I_BAND = 0.3  # rad/s, ~10 % of the 0.1 m/s wheel speed; the floor's 4 % speed loss without the integral is inside
WHEEL_MAX_EFFORT = 3.0  # Nm, the drive's cap (XM430-W210 stall)
# Arm gear friction as an explicit effort (joint1-4). PhysX joint friction cannot stand in for it: it acts against the
# drive, not the motion, so on a gravity-loaded joint it adds to gravity and the arm sags more (friction probe,
# 2026-11-29). The real gears' friction is directional (the "directional" model of Duclusaud et al. 2024,
# arXiv 2410.08650) and scales with the gravity load: when gravity back-drives the joint the gears hold 0.73-1.0 x the
# gravity torque at rest and ~0.48 x while moving; when the servo lifts there is little (0.17 x at rest, 0.04 x moving;
# means over joint2-4). From the real creeps and sweeps (Present Current x Kt 1.78) against the URDF gravity with the
# moved link5 COM (reports/2026-11-30 arm gear friction.md). With the wrist D435 (+81 g) the static friction turned
# more symmetric: lift 0.38-0.61 x, back-drive 0.69-0.77 x (creeps 2026-12-02, the same with the USB cable held up, so
# it is the load, not the cable); sliding (sweeps at 0.2 / 0.5 rad/s) lift 0.13-0.15 x (0.04-0.13 before), back-drive
# 0.38-0.59 x (unchanged). The stow sag when lifting in ends where the drive meets the sliding limit, so the lift
# sliding value sets it (real 2.06-2.28 deg).
# Lift sliding 0.14 -> 0 (2026-12-09, run.py arm and joint3, the bringup on the Pi against the same runs sim-only):
# with it the sim stopped every lift at the sliding balance (1 + 0.14) x gravity / stiffness, 0.3-0.7 deg below the
# real joint2 and joint3 (the real step stops at gravity / stiffness, a fast raw step above it); without it the lift
# stops are 0.2-0.4 deg closer and the lifting sweep current is the real one (joint2 -0.288 / real -0.277 A, was
# -0.329; joint3 -0.30 / -0.32, was -0.34). Why the 12-02 sweeps read 0.13-0.15 is not known.
# (static, sliding) x |gravity torque|, plus a constant (joint1 has no load):
ARM_FRICTION_BACK = (0.75, 0.48)
ARM_FRICTION_LIFT = (0.4, 0.0)
ARM_FRICTION_C = (0.015, 0.01)  # Nm
ARM_STICK_VEL = 0.01  # rad/s: a slipping joint slower than this sticks again
# The stick spring: stiff against the servo's 18.9 Nm/rad (0.1 deg at the limit) and inside the explicit-step limits of
# the lightest joint (armature 0.0055 kg m^2 at 200 Hz: stiffness < 880, damping < 2.2)
ARM_STICK_STIFFNESS = 100.0  # Nm/rad
ARM_STICK_DAMPING = 0.3  # Nm s/rad
# Extra delay of the servo setpoints, s (setting exts."waffle.vopencr".command_delay_s, run_virtual.py
# --command-delay): the link the board itself does not have here. With the bringup on the Pi the real wheels reach
# half speed 87-106 ms after the cmd_vel stamp, the sim with the bringup on this PC 60-80 ms (lifted, 2026-11-30):
# Wi-Fi and the Pi's control loop. 0 by default (the bringup on the same PC as on the real robot with the OpenCR on
# the PC).
COMMAND_DELAY = '/exts/waffle.vopencr/command_delay_s'
# Hidden arm sag (setting exts."waffle.vopencr".arm_sag_rad_per_nm, "joint2 joint3", run_virtual.py --arm-sag): the
# real joint2 and joint3 bend under gravity behind their encoders (gear play, link flex), so the real arm sits below
# the pose its servos read, by gain x gravity torque (a tape at 12 poses, 2026-12-04: 0.0548 0.0513 rad per N m on
# our robot; every robot needs its own). Here the links go below the servo setpoints and the servos read the links
# above, the inverse of ros_ws hardware opencr_system.cpp (arm_sag), with its gravity torque: the bringup's
# arm_sag_rad_per_nm at the same gains then cancels it as on the real robot. Default ARM_SAG_DEFAULT, the bringup's
# mode:=virtual default too, so the sim is the real robot unless both are set; "0 0" = no hidden sag (sim/checks).
# ponytail: the empty arm's torque like the driver; a held object's sag is left out on both sides.
ARM_SAG = '/exts/waffle.vopencr/arm_sag_rad_per_nm'
ARM_SAG_DEFAULT = '0.0548 0.0513'  # pa09 (2026-12-04 tape, 2026-12-08 D435 floor check)
SAG_G = 9.81
SAG_M3, SAG_C3X, SAG_C3Z = 0.1116, 0.00958, 0.11128  # link3 in its frame (joint2)
SAG_L3X, SAG_L3Z = 0.024, 0.128  # joint3 in the link3 frame
SAG_M4, SAG_C4X, SAG_C4Z = 0.1043, 0.09924, 0.0  # link4 in its frame (joint3)
SAG_L4X, SAG_L4Z = 0.124, 0.0  # joint4 in the link4 frame
SAG_M5, SAG_C5X, SAG_C5Z = 0.3044, 0.03937, 0.02306  # link5, fingers, wrist bracket, D435 (joint4)


def gravity_torque(q2, q3, q4):
    """Gravity torque on joint2 and joint3 (N m, + pulls the arm down in front), opencr_system.cpp gravity_torque."""
    x = lambda px, pz, a: px * math.cos(a) + pz * math.sin(a)  # noqa: E731
    a3, a4 = q2 + q3, q2 + q3 + q4
    j3x = x(SAG_L3X, SAG_L3Z, q2)
    x3 = x(SAG_C3X, SAG_C3Z, q2)
    x4 = j3x + x(SAG_C4X, SAG_C4Z, a3)
    x5 = j3x + x(SAG_L4X, SAG_L4Z, a3) + x(SAG_C5X, SAG_C5Z, a4)
    return (SAG_G * (SAG_M3 * x3 + SAG_M4 * x4 + SAG_M5 * x5),
            SAG_G * (SAG_M4 * (x4 - j3x) + SAG_M5 * (x5 - j3x)))


def arm_sag(q, gain):
    """Hidden sag of joint1-4 and the gripper (rad) at arm pose q (joint1-4 first)."""
    if not any(gain):
        return np.zeros(5)
    t2, t3 = gravity_torque(q[1], q[2], q[3])
    return np.array([0.0, gain[0] * t2, gain[1] * t3, 0.0, 0.0])


BOARD_READY = '/waffle/board_ready'  # carb setting: the firmware has booted (SIM READY), read by run_virtual.py
SIM_TIME = '/waffle/sim_time'  # carb setting: physics time after the step in progress, read by waffle.sensors


class Joints:
    """The robot's joints through omni.physics.tensors (numpy frontend): whole-robot arrays, one backend call per
    quantity and step. The isaacsim.core.experimental Articulation wrapper costs 15-80 us per call in Python (index
    resolution, broadcasting, warp conversion) against 0.5-5 us here; at ~10 calls per 200 Hz step it was ~0.9 ms a
    step, a fifth of a headless run (uncapped 1.09 x real time, 2026-12-01). Built at the first physics step of a run
    (the views need a running simulation) and rebuilt after Stop -> Play."""

    def __init__(self, path):
        import omni.physics.tensors as tensors
        self.sim = tensors.create_simulation_view('numpy', omni.usd.get_context().get_stage_id())
        self.view = self.sim.create_articulation_view(path)
        self.names = list(self.view.shared_metatype.dof_names)
        self.one = np.array([0], np.uint32)
        # Full-robot command arrays: each step overwrites its entries and sends the whole array (the API is dense)
        self.position_targets = np.array(self.view.get_dof_position_targets(), np.float32)
        self.velocity_targets = np.array(self.view.get_dof_velocity_targets(), np.float32)
        self.forces = np.zeros((1, len(self.names)), np.float32)
        self.stiffness = np.array(self.view.get_dof_stiffnesses(), np.float32)
        self.damping = np.array(self.view.get_dof_dampings(), np.float32)

    def index(self, names):
        return np.array([self.names.index(n) for n in names])

    def send(self, gains=False):
        self.view.set_dof_position_targets(self.position_targets, self.one)
        self.view.set_dof_velocity_targets(self.velocity_targets, self.one)
        self.view.set_dof_actuation_forces(self.forces, self.one)
        if gains:
            self.view.set_dof_stiffnesses(self.stiffness, self.one)
            self.view.set_dof_dampings(self.damping, self.one)


class Plant:
    """Isaac access for the servos and the IMU chip (the only part of the board that is not firmware).
    The IMU chip reads the robot asset's IsaacImuSensor prim (imu_link/imu, payloads/sensors.usda)."""

    def __init__(self, path, imu_path):
        from isaacsim.sensors.experimental.physics import IMUSensor
        self.j, self.imu = Joints(path), IMUSensor(imu_path)
        self.sag_gain = [float(v) for v in (carb.settings.get_settings().get(ARM_SAG) or ARM_SAG_DEFAULT).split()]
        # ICM-20648 noise from the prim's noise:* attributes (payloads/sensors.usda): white noise every sample, a bias per
        # board power-on (set by the extension through draw_bias, so it survives Stop/Play like the real chip's)
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(imu_path)
        get = lambda name: float(prim.GetAttribute(name).Get() or 0.0) if prim.HasAttribute(name) else 0.0  # noqa: E731
        self.gyro_std, self.acc_std = math.radians(get('noise:gyro_std_dps')), get('noise:accel_std_g') * G
        self.gyro_bias_std, self.acc_bias_std = math.radians(get('noise:gyro_bias_dps')), get('noise:accel_bias_g') * G
        self.rng = np.random.default_rng()
        self.bias = (np.zeros(3), np.zeros(3))
        j = self.j
        self.wi, self.ai = j.index(WHEELS), j.index(ARM)
        self.wheel_raw, self.wheel_turns = None, None  # multi-turn wheel encoder (Isaac wraps the angle)
        self.wheel_qd = [0.0, 0.0]  # wheel speeds at the last step (WHEEL_I_BAND)
        # Servo Present Current = the implicit PD drive's effort / KT, recomputed from the gains (the tensor API only
        # reports applied efforts, not drive forces). ponytail: wheels report 0 A (the HAL takes arm currents only).
        self.kp, self.kd = j.stiffness[0, self.ai].copy(), j.damping[0, self.ai].copy()
        self.max_effort = np.array(j.view.get_dof_max_forces())[0, self.ai]
        self.arm_target = self.step_target = None  # step_target: the target the last physics step ran on
        self.arm_q = self.arm_qd = None  # arm joint positions at the previous step, for the velocity
        self.anchor = self.slipping = None  # gear friction state (arm_friction)
        # Gravity compensation forces: a floating base puts the 6 root-wrench columns first
        width = np.array(j.view.get_gravity_compensation_forces()).shape[1]
        self.gravity_cols = self.ai[:4] + width - len(j.names)
        self.torque = [1] * 7  # Torque Enable of the 7 servos as the drives have it (the asset starts holding)
        self.wheel_kd = j.damping[0, self.wi].copy()
        self.wheel_ref = None  # integral of the wheel velocity commands [rad, multi-turn]: the servo's I-term target

    def draw_bias(self):
        return self.rng.normal(0, self.gyro_bias_std, 3), self.rng.normal(0, self.acc_bias_std, 3)

    def servo_angles(self, pos):
        return [float(pos[i]) for i in self.ai[:4]] + [(float(pos[self.ai[4]]) - GRIPPER_ZERO_M) / GRIPPER_M_PER_RAD]

    def apply(self, wheel_vel, servo_pos, torque, dt):
        if list(torque) != self.torque:  # Torque Enable 0: no position hold, the arm sags
            self.torque = list(torque)
            on = np.array(self.torque, dtype=float) > 0
            # The damping stays: it stands in for the 353:1 gear train, which a powered-off arm has to back-drive
            # (without it joint1 swung to its limit). The wheels coast.
            self.j.stiffness[0, self.wi], self.j.damping[0, self.wi] = 0.0, self.wheel_kd * on[:2]
            self.j.stiffness[0, self.ai], self.j.damping[0, self.ai] = self.kp * on[2:], self.kd
            gains = True
        else:
            gains = False
        self.step_target = self.arm_target  # this callback runs before the step: measure() sees the previous one
        self.arm_target = np.array(list(servo_pos[:4]) + [servo_pos[4] * GRIPPER_M_PER_RAD + GRIPPER_ZERO_M])
        # The links go below the servo goals by the sag at the links' own pose (one fixed-point step: the sag
        # moves by ~0.01 deg after it)
        self.arm_target += arm_sag(self.arm_target + arm_sag(self.arm_target, self.sag_gain), self.sag_gain)
        # Wheel servo velocity PI: the drive's velocity target (P) plus the I term on the multi-turn count. Torque
        # off (or before the first state) the integral starts again from where the wheel is.
        if self.wheel_ref is None or not all(self.torque[:2]):
            self.wheel_ref = list(self.wheel_turns) if self.wheel_turns is not None else None
        if self.wheel_ref is not None:
            self.wheel_ref = [r + (v if abs(v - w) < WHEEL_I_BAND else w) * dt
                              for r, v, w in zip(self.wheel_ref, wheel_vel, self.wheel_qd)]
            on = [bool(t) for t in self.torque[:2]]
            self.j.forces[0, self.wi] = [float(np.clip(WHEEL_I_STIFFNESS * (r - t), -WHEEL_MAX_EFFORT, WHEEL_MAX_EFFORT)) * o
                                         for r, t, o in zip(self.wheel_ref, self.wheel_turns, on)]
        self.j.velocity_targets[0, self.wi] = wheel_vel
        self.j.position_targets[0, self.ai] = self.arm_target
        if self.arm_q is not None:
            self.j.forces[0, self.ai[:4]] = self.arm_friction()
        self.j.send(gains)

    def arm_friction(self):
        """Gear friction on joint1-4, an elasto-plastic (stick anchor) model: the gears hold the joint at an anchor
        through a stiff spring capped at the static limit; past it the joint slips and the anchor trails it at the
        sliding limit until the joint stops again. A sign(velocity) switch chattered at 0.1 rad/s here (low inertia,
        explicit effort at 200 Hz) around the frictionless sag. The limit on the side that holds the joint up against
        gravity is the back-drive one, on the other side the lift one. Also with the torque off: the gears are still
        there. The gears hold the servo side, which the encoders read, not the link behind the hidden sag: when the
        gravity torque changes (another joint moves) the stuck servo stays and the link bends by gain x the change, as
        the real joint2 reading did (2026-12-09 parallel: +1.73 -> +0.90 deg as joint3 went 1 -> -46 deg, 0.72 deg from
        the sag gain; anchored at the link the sim read a constant)."""
        q = self.arm_q[:4] - arm_sag(self.arm_q, self.sag_gain)[:4]
        qd = self.arm_qd[:4]
        gravity = np.array(self.j.view.get_gravity_compensation_forces())[0, self.gravity_cols]
        if self.anchor is None:
            self.anchor, self.slipping = q.copy(), np.zeros(4, bool)
        self.slipping &= np.abs(qd) >= ARM_STICK_VEL
        spring = ARM_STICK_STIFFNESS * (self.anchor - q) - ARM_STICK_DAMPING * qd

        def limit(slipping):
            back = np.where(slipping, ARM_FRICTION_BACK[1], ARM_FRICTION_BACK[0])
            lift = np.where(slipping, ARM_FRICTION_LIFT[1], ARM_FRICTION_LIFT[0])
            c = np.where(slipping, ARM_FRICTION_C[1], ARM_FRICTION_C[0])
            holding = np.sign(spring) == np.sign(gravity)  # friction pushing the way the servo holds gravity
            return c + np.where(holding, back, lift) * np.abs(gravity)

        self.slipping |= np.abs(spring) > limit(self.slipping)
        cap = limit(self.slipping)
        friction = np.clip(spring, -cap, cap)
        self.anchor = np.where(np.abs(spring) > cap, q + (friction + ARM_STICK_DAMPING * qd) / ARM_STICK_STIFFNESS,
                               self.anchor)
        return friction

    def measure(self, dt):
        pos = np.array(self.j.view.get_dof_positions())[0]
        vel = np.array(self.j.view.get_dof_velocities())[0]
        imu = self.imu.get_data()  # specific force (+g up at rest) and angular velocity in imu_link
        gyro = imu['angular_velocity'].astype(float) + self.bias[0] + self.rng.normal(0, self.gyro_std, 3)
        acc = imu['linear_acceleration'].astype(float) + self.bias[1] + self.rng.normal(0, self.acc_std, 3)
        raw = [float(pos[i]) for i in self.wi]
        if self.wheel_turns is None:
            self.wheel_turns = raw
        else:  # the servo counts every turn: add the step change, wrapped to (-pi, pi]
            self.wheel_turns = [t + (r - p0 + math.pi) % (2 * math.pi) - math.pi
                                for t, r, p0 in zip(self.wheel_turns, raw, self.wheel_raw)]
        self.wheel_raw = raw
        self.wheel_qd = [float(vel[i]) for i in self.wi]
        # Arm velocity from the position change over the step, as the servo's encoder gives it: PhysX reports a
        # velocity on a gravity-loaded joint at rest (joint3 at stow -0.12 rad/s, position constant; 2026-11-29),
        # which would show in /joint_states and, through the damping term, cut the current by 25 %.
        q = pos[self.ai].astype(float)
        qd = np.zeros_like(q) if self.arm_q is None or dt <= 0 else (q - self.arm_q) / dt
        self.arm_q, self.arm_qd = q, qd
        jv = [float(v) for v in qd]
        target = q if self.step_target is None else self.step_target
        effort = np.clip(self.kp * (target - q) - self.kd * qd, -self.max_effort, self.max_effort)
        effort = effort * (np.array(self.torque[2:]) > 0)  # torque off: no current
        current = effort / KT
        # Gripper: same N/A as the asset's force cap (build_robot.py GRIPPER_MAX_FORCE), so the cap reads as Goal Current
        current[4] = effort[4] * math.copysign(1.0, GRIPPER_M_PER_RAD) / GRIPPER_N_PER_A
        angles = self.servo_angles(pos)
        angles = list(np.array(angles) - arm_sag(q, self.sag_gain))  # the encoders read above the links
        take_up = np.clip((current[4] - GRIPPER_PLAY_A[0]) / (GRIPPER_PLAY_A[1] - GRIPPER_PLAY_A[0]), 0.0, 1.0)
        angles[4] += -GRIPPER_PLAY_M * take_up / GRIPPER_M_PER_RAD  # the finger reads further closed by the play taken up
        return dict(current=list(current), wheel_pos=list(self.wheel_turns), wheel_vel=[float(vel[i]) for i in self.wi],
                    joint_pos=angles, joint_vel=jv[:4] + [jv[4] / GRIPPER_M_PER_RAD],
                    gyro=list(gyro), acc=list(acc))


def find_robot():
    """(articulation root path, IMU prim path) of the first articulation with the robot's joints, or None."""
    from isaacsim.core.experimental.prims import Articulation
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return None
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            body = Articulation(str(prim.GetPath()))
            if all(n in body.dof_names for n in WHEELS + ARM):
                imu = next((p for p in Usd.PrimRange(prim) if p.GetTypeName() == 'IsaacImuSensor'), None)
                if imu is None:
                    carb.log_error(f'[waffle.vopencr] no IsaacImuSensor under {prim.GetPath()}: rebuild the asset')
                    return None
                return str(prim.GetPath()), str(imu.GetPath())
    return None


class VirtualOpenCRExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.port = carb.settings.get_settings().get('/exts/waffle.vopencr/port') or '/tmp/vopencr'
        self.board, self.plant, self.last_time, self.imu_bias = None, None, -1.0, None
        # The stage is searched once per run (Play from Stop) and stage, not every physics step: a scene without the
        # robot costs nothing after the first step.
        self.run, self.searched, self.not_ready, self.plant_turns = 0, None, 0, None
        # Physics time since the extension started, never reset (Stop -> Play keeps counting): the board's clock, so
        # the firmware runs on sim time like the SBC with use_sim_time (waffle.sensors publishes it as /clock).
        self.sim_time = 0.0
        self.delay = float(carb.settings.get_settings().get(COMMAND_DELAY) or 0.0)
        self.pending = deque()  # (physics time, setpoints) not yet due
        carb.settings.get_settings().set_float(SIM_TIME, 0.0)
        self.ready = False
        carb.settings.get_settings().set_bool(BOARD_READY, False)
        self.timeline = omni.timeline.get_timeline_interface()
        self.sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self.on_step)
        carb.log_info(f'[waffle.vopencr] waiting for Play, then powering the board on {self.port}')

    def on_step(self, dt):
        t, self.sim_time = self.sim_time, self.sim_time + dt  # this callback runs before the step: state at t
        carb.settings.get_settings().set_float(SIM_TIME, self.sim_time)
        try:
            now = self.timeline.get_current_time()
            if now < self.last_time:  # Stop -> Play reset the stage: a new run
                self.run += 1
                self.plant_turns = self.plant.wheel_turns if self.plant is not None else self.plant_turns
                self.plant = None
            self.last_time = now
            if self.plant is None:
                key = (omni.usd.get_context().get_stage_id(), self.run)
                if key != self.searched:
                    self.attach(key)
                return
            wheels, servos, torque = self.delayed(t, self.board.targets())
            self.plant.apply(wheels, servos, torque, dt)
            self.board.set_state(**self.plant.measure(dt))
            self.board.set_time(t)
            if not self.ready and self.board.ready():
                self.ready = True
                carb.settings.get_settings().set_bool(BOARD_READY, True)
        except Exception as e:  # never break the physics loop
            carb.log_error(f'[waffle.vopencr] {e}')
            self.plant = None

    def delayed(self, t, targets):
        """The setpoints self.delay ago (the newest until then: the board starts holding where it powered on)."""
        if self.delay <= 0:
            return targets
        self.pending.append((t, targets))
        while len(self.pending) > 1 and self.pending[1][0] <= t - self.delay:
            self.pending.popleft()
        return self.pending[0][1]

    def attach(self, key):
        try:
            found = find_robot()
            plant = Plant(*found) if found is not None else None
            if plant is not None:  # the chip's bias is fixed at power-on: draw it with the board, keep it across runs
                self.imu_bias = self.imu_bias if self.board is not None else plant.draw_bias()
                plant.bias = self.imu_bias
            state = plant.measure(0.0) if plant is not None else None
        except Exception:  # right after Play the physics view is not ready yet: try again next step (bounded)
            self.not_ready += 1
            if self.not_ready > 60:
                self.searched, self.not_ready = key, 0
            return
        self.searched, self.not_ready = key, 0
        if plant is None:  # no robot in this stage: nothing to do until the next run or stage
            return
        if self.plant_turns is not None:  # Stop -> Play: the servos' multi-turn counts do not jump back
            plant.wheel_turns = state['wheel_pos'] = list(self.plant_turns)
        self.plant = plant
        if self.board is None:
            self.board = Board(self.port, state['joint_pos'])
            print(f'[waffle.vopencr] board powered on: {self.port} (firmware boots in ~8 s)', flush=True)
        self.board.set_state(**state)
        self.board.resync()

    def on_shutdown(self):
        self.sub = None
        if self.board is not None:
            self.board.stop()
            self.board = None
