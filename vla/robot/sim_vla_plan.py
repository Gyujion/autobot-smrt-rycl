#!/usr/bin/env python3
"""sim_vla_plan.py : placements and teacher trajectories for the sim SmolVLA approach dataset (no Isaac, no ROS).

One episode = the arm starts at READY (team START_POSE), moves the open gripper horizontally onto the target and stops
there (the grasp itself is done later by an algorithm). Upright objects: the finger top edge level with the object top.
Lying objects: the body, long axis about radial (the wrist cannot roll, so the fingers close across the radial line).

Everything is in the robot frame (base_footprint) unless named world. Used by sim_vla_collect.py; run alone it samples
placements and prints statistics:
  python3 sim_vla_plan.py --n 300 --seed 0
"""
import argparse, math, os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1'); os.environ.setdefault('OMP_NUM_THREADS', '1')   # --jobs: no thread pile-up
import numpy as np
import sim_teacher as T

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, '..', '..', 'model', 'waffle.urdf')
ARM = T.ARM
READY = np.array([0.0, -0.446, -1.072, 1.985])          # = model/waffle.srdf ready = logicat-teleop START_POSE
# URDF limits less 0.01 rad (sim_teacher kept older, tighter ones). joint3 -1.83, joint4 -1.53..2.18: the teleop data range.
# Lying objects need joint2 near its 1.5708 stop: the fingers go down to the floor in front of the robot
T.LIM.update(joint2=(-2.09, 1.56), joint3=(-1.82, 1.352), joint4=(-1.52, 2.17))
LIM = np.array([T.LIM[j] for j in ARM])
GRIP_OPEN = 0.0225                                        # SRDF open
PAD_GAP = 2 * (GRIP_OPEN + 0.0098) - 0.0066               # 58.0 mm between the open pads (sim_teacher.MAX_WIDTH note)
PAD_HALF_X, PAD_TOP = 0.0208, 0.012                       # pad half length along the tool axis, half height
FINGER_TOP = 0.013                                        # finger top edge above the tool axis (end_effector_link)
J1_X = -0.08                                              # joint1 axis in base_footprint (URDF base_fixed + joint1)
FPS = 10
# D435 colour at 640x480 (sensors.usda d435: focal 19.851, aperture 20.955 x 15.726, offsets)
CAM_K = (606.3, 606.3, 323.4, 240.7)
IMG_W, IMG_H, IMG_MARGIN = 640, 480, 0.05   # was 0.10: with the fitted camera (27.9 deg, 2026-12-07) no lying bottle in reach fit 10 %

# target assets: name -> (class, usd under sim/assets, shape, local half extents x y z, lying allowed)
A = {
    'coke_0': ('can', 'coke/coke_0.usda', 'cyl', (0.0265, 0.0265, 0.0665), True),
    'coke_1': ('can', 'coke/coke_1.usda', 'cyl', (0.0266, 0.0266, 0.0665), True),
    'coke_2': ('can', 'coke/coke_2.usda', 'cyl', (0.0267, 0.0267, 0.0608), True),
    'coke_3': ('can', 'coke/coke_3.usda', 'box', (0.0288, 0.024, 0.0557), False),     # crushed
    'bottle': ('bottle', 'pokemon_bottle/bottle.usda', 'cyl', (0.0265, 0.0265, 0.085), True),
    'bottle_nolabel': ('bottle', 'pokemon_bottle/bottle_nolabel.usda', 'cyl', (0.0265, 0.0265, 0.085), True),
    'choco': ('carton', 'chocoemon/carton.usda', 'box', (0.024, 0.0175, 0.0575), True),
    'matcha': ('carton', 'matchaemon/carton.usda', 'box', (0.024, 0.0175, 0.0575), True),
}
CLASSES = {c: [n for n, v in A.items() if v[0] == c] for c in ('can', 'bottle', 'carton')}


def task(cls, mode):
    """the real teleop task string, letter for letter"""
    return f'pick up the {"standing" if mode == "up" else "lying"} {cls}'


# Hidden sag (sim/exts/waffle.vopencr, ros_ws hardware opencr_system.cpp arm_sag): true = enc + sag(enc), gravity
# torque of the empty arm times the pa09 gains. The deployed robot runs sag_fit:=false, so the dataset is saved in the
# encoder frame; the sim arm does not sag, so its joints are the true angles.
SAG_GAIN = (0.0548, 0.0513)
_L3X, _L3Z, _L4X = 0.024, 0.128, 0.124
_M3, _C3X, _C3Z, _M4, _C4X, _M5, _C5X, _C5Z = 0.1116, 0.00958, 0.11128, 0.1043, 0.09924, 0.3044, 0.03937, 0.02306


def sag(q):
    q = np.asarray(q, float); q2, q3, q4 = q[..., 1], q[..., 2], q[..., 3]; a3, a4 = q2 + q3, q2 + q3 + q4
    hx = lambda px, pz, a: px * np.cos(a) + pz * np.sin(a)
    j3x = hx(_L3X, _L3Z, q2); x3 = hx(_C3X, _C3Z, q2); x4 = j3x + hx(_C4X, 0, a3); x5 = j3x + hx(_L4X, 0, a3) + hx(_C5X, _C5Z, a4)
    out = np.zeros_like(q)
    out[..., 1] = SAG_GAIN[0] * 9.81 * (_M3 * x3 + _M4 * x4 + _M5 * x5)
    out[..., 2] = SAG_GAIN[1] * 9.81 * (_M4 * (x4 - j3x) + _M5 * (x5 - j3x))
    return out


def to_encoder(q_true):
    """solve true = enc + sag(enc) for enc (fixed point; the sag changes by < 0.1 deg over the correction)"""
    q_true = np.asarray(q_true, float); enc = q_true.copy()
    for _ in range(4):
        enc = q_true - sag(enc)
    return enc


# start pose in the encoder frame, from the real recordings (sim_vla_real_base.json): joint2-4 sit against one side
# (the leader's rest), so a half normal off that edge; spreads 1.5 x the real p5-p95
START_EDGE = np.array([0.0, -0.440, -1.069, 1.994])
START_SIDE = np.array([0, -1, 1, -1])
START_SIGMA = np.array([0.007, 0.011, 0.020, 0.013])


def start_pose(rng):
    """(true) start pose: real-like encoder start + sag"""
    n = rng.standard_normal(4)
    enc = START_EDGE + np.where(START_SIDE == 0, n, START_SIDE * np.abs(n)) * START_SIGMA
    return enc + sag(enc)


def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def R_to_quat(R):
    w = math.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z]); return q / np.linalg.norm(q)


class Obj:
    """A target or distractor: centre c (3), rotation R (local -> frame), shape and local half extents."""

    def __init__(self, name, c, R):
        self.name, self.c, self.R = name, np.asarray(c, float), R
        self.cls, self.usd, self.shape, h, _ = A[name] if name in A else DISTRACT[name]
        self.h = np.array(h)

    def inside(self, P, pad=0.0):
        """which points P (n, 3) are inside the object grown by pad"""
        L = (P - self.c) @ self.R
        if self.shape == 'cyl':
            return (np.hypot(L[:, 0], L[:, 1]) < self.h[0] + pad) & (np.abs(L[:, 2]) < self.h[2] + pad)
        return (np.abs(L) < self.h + pad).all(1)

    def points(self, n=9):
        """surface-ish sample of the solid (grid in the local box, cylinder trimmed)"""
        g = np.stack(np.meshgrid(*[np.linspace(-1, 1, n)] * 3, indexing='ij'), -1).reshape(-1, 3) * self.h
        if self.shape == 'cyl':
            g = g[np.hypot(g[:, 0], g[:, 1]) <= self.h[0] + 1e-9]
        return g @ self.R.T + self.c

    def corners(self):
        return np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * self.h @ self.R.T + self.c


# distractors may also be these (not targets)
DISTRACT = {'coke_4': ('can', 'coke/coke_4.usda', 'box', (0.0341, 0.0295, 0.0525), False),
            'coke_5': ('can', 'coke/coke_5.usda', 'cyl', (0.0264, 0.0264, 0.0352), False)}


# lying can rolls (deg about its axis) that stay put in Isaac: 24 rolls x 3 cans dropped, kept where the can moved
# < 1 mm while recorded and < 6 mm while settling (2026-12-09; e.g. coke_0 at 45 deg rolled 15 mm)
STABLE_ROLL = {'coke_0': (0, 15, 30, 75, 105, 135, 180, 210, 225, 240, 270, 300, 330, 345),   # 150, 315 rolled 4-10 deg in v5
               'coke_1': (0, 30, 60, 75, 105, 120, 135, 165, 195, 225, 240, 255, 270, 285, 300, 315, 345),
               'coke_2': (0, 15, 60, 90, 150, 180, 195, 225, 255, 285, 300, 315, 330)}


def rest_pose(name, mode, yaw, facet=0):
    """rotation and centre height of an object resting on the floor. mode: up | lie (cylinder) | flat | side (carton)"""
    h = (A.get(name) or DISTRACT[name])[3]
    if mode == 'up':
        return Rz(yaw), h[2]
    if mode == 'lie' and name.startswith('bottle'):
        # the PET body collision is a 24-sided convex hull (vertices every 15 deg from local +x): lie it on a face,
        # rolled 7.5 + 15 k deg, or it rolls a few mm onto one after the start (12-06: 20 of 40 lying PETs failed)
        return Rz(yaw) @ Rx(math.pi / 2) @ Rz(math.radians(7.5 + 15 * facet)), h[1] * math.cos(math.radians(7.5))
    if mode == 'lie':                     # a can rolled about its own axis (v4 had none: every lying can showed the same
        # plain red side up, real ones show any side). The cooked hulls are not round: only these rolls stay put
        roll = STABLE_ROLL[name][facet % len(STABLE_ROLL[name])]
        return Rz(yaw) @ Rx(math.pi / 2) @ Rz(math.radians(roll)), h[1]
    if mode == 'flat':                    # local y vertical (flat carton: the 48 x 115 face on the floor)
        return Rz(yaw) @ Rx(math.pi / 2), h[1]
    if mode == 'side':                    # local x vertical (the 35 x 115 face on the floor)
        return Rz(yaw) @ Ry(math.pi / 2), h[0]
    raise ValueError(mode)


def dense_box(c, s, n=4):
    g = np.stack(np.meshgrid(*[np.linspace(-0.5, 0.5, n)] * 3, indexing='ij'), -1).reshape(-1, 3)
    return list(np.array(c) + g * np.array(s))


# hand collision shapes (URDF boxes) filled with points, so a thin object between box corners is still seen
PADS = {'gripper_left_link': dense_box((0.0441, -0.0058, 0), (0.0416, 0.0108, 0.024)),
        'gripper_right_link': dense_box((0.0441, 0.0058, 0), (0.0416, 0.0108, 0.024))}
HAND = {'gripper_left_link': dense_box((0.01, -0.0004, 0), (0.01, 0.013, 0.038)) + dense_box((0.01915, -0.0011, 0), (0.0083, 0.0228, 0.0346)),
        'gripper_right_link': dense_box((0.01, 0.0004, 0), (0.01, 0.013, 0.038)) + dense_box((0.01915, 0.0011, 0), (0.0083, 0.0228, 0.0346)),
        'camera_link': dense_box((-0.008225, -0.0175, 0), (0.02505, 0.09, 0.025)),
        'link5': dense_box((0.04, 0, 0), (0.08, 0.045, 0.04))}
# finger roots as Isaac collides them (sim/waffle finger_hull_collision, mesh vertices with x < 23 mm in the finger
# frame, 2 mm grid; finger_root_points.npz): they curl ~10 mm further in toward the other finger than the URDF root
# boxes, so at low pitch along a lying object the root hit it (user watching the v5 failures, 2026-12-09)
_FR = np.load(os.path.join(HERE, 'finger_root_points.npz'))
FINGER_ROOT = {k: list(_FR[k]) for k in _FR.files}
ROOT_CLEAR = 0.007                                        # failures had 2-6 mm to the mesh vertices, successes 5-15
# arm bodies (URDF collision mesh bounding boxes) and the robot parts they can hit when the hand goes low and near:
# the joint4 servo meets the chassis front at joint2 ~1.4 (sim, 2026-12-06), so only these are checked against them
def bbox(lo, hi, n=5):
    lo, hi = np.array(lo), np.array(hi)
    return dense_box((lo + hi) / 2, hi - lo, n)
BODY = {'link3': bbox((-0.0125, -0.021, -0.0025), (0.0352, 0.0234, 0.1422)),
        'link4': bbox((-0.0025, -0.021, -0.0143), (0.1352, 0.0234, 0.0143)),
        'link5': bbox((-0.0025, -0.0643, -0.029), (0.0871, 0.0643, 0.0398)),
        'wrist_bracket': bbox((0.016, -0.041, 0.0378), (0.0465, 0.041, 0.087))}
OBSTACLES = [((-0.197, -0.133, 0.01), (0.069, 0.133, 0.104)),      # chassis collision box (base_link)
             ((0.048, -0.017, 0.061), (0.0773, 0.017, 0.088))]       # Pi camera under the plate front
OBST_PAD = 0.008


class FastArm(T.Arm):
    """sim_teacher.Arm with the joint chain parsed once per link (fk is called ~10^5 times per placement search)"""

    def __init__(self, xml):
        super().__init__(xml)
        self.chains = {}

    def chain(self, link):
        if link not in self.chains:
            out, l = [], link
            while l in self.joints:
                j = self.joints[l]; o, A = j.find('origin'), np.eye(4)
                if o is not None:
                    A[:3, :3] = T.rpy(*map(float, o.get('rpy', '0 0 0').split()))
                    A[:3, 3] = list(map(float, o.get('xyz', '0 0 0').split()))
                ax = j.find('axis')
                out.append((A, j.get('name'), j.get('type'), None if ax is None else np.array(list(map(float, ax.get('xyz').split())))))
                l = j.find('parent').get('link')
            self.chains[link] = out[::-1]
        return self.chains[link]

    def fk(self, q, link='end_effector_link', grip=GRIP_OPEN):
        q = dict(zip(ARM, q), gripper_left_joint=grip, gripper_right_joint=grip)
        M = np.eye(4)
        for A, name, typ, ax in self.chain(link):
            M = M @ A
            if name in q:
                B, t = np.eye(4), q[name]
                if typ == 'prismatic':
                    B[:3, 3] = ax * t
                else:
                    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                    B[:3, :3] = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K
                M = M @ B
        return M

    def points(self, q, groups):
        return np.vstack([np.asarray(P) @ (M := self.fk(q, l))[:3, :3].T + M[:3, 3] for l, P in groups.items()])


class Planner:
    def __init__(self, urdf=URDF):
        self.arm = FastArm(open(urdf).read())
        self.cam = self.arm.fk(READY, 'camera_color_optical_frame')
        self.dead = {}                                         # (asset, pose) -> {floor cell: misses in a row}

    def ik(self, p, pitch, seed=None):
        """closed-form IK (joint2-4 all turn about y: a planar 2-link arm + the wrist angle): eef position p and pitch
        (deg down, = q2 + q3 + q4). Of the two elbows the one inside LIM nearest seed (default: elbow up, as READY).
        ~1000 x faster than sim_teacher.Arm.ik (numeric least squares), which spent 94 % of the plan time."""
        if not hasattr(self, 'j2'):
            M = self.arm.fk(np.zeros(4), 'link3'); self.j1xy, self.j2z = M[:2, 3], M[2, 3]
            self.l1, self.d1 = math.hypot(0.024, 0.128), math.atan2(0.128, 0.024); self.l2, self.tcp = 0.124, 0.126
            self.j2 = True
        dx, dy = p[0] - self.j1xy[0], p[1] - self.j1xy[1]
        j1, f = math.atan2(dy, dx), math.radians(pitch)
        rw, zw = math.hypot(dx, dy) - self.tcp * math.cos(f), p[2] - self.j2z + self.tcp * math.sin(f)
        d2 = rw * rw + zw * zw
        c = (d2 - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        if abs(c) > 1.02:                                    # out of reach (a hair over: clipped, checked below)
            return None
        near = abs(c) > 1                                    # at full reach: the numeric IK may still get within 2 mm
        c = min(max(c, -1.0), 1.0)
        best, ref = None, np.array(seed if seed is not None else [j1, 0.6, -0.6, 1.0], float)
        for beta in (math.acos(c), -math.acos(c)):
            t1 = math.atan2(zw, rw) - math.atan2(self.l2 * math.sin(beta), self.l1 + self.l2 * math.cos(beta))
            t2 = t1 + beta                                       # link angles from horizontal (up +)
            q2 = self.d1 - t1; q3 = -t2 - q2; q4 = f + t2
            raw = (np.array([j1, q2, q3, q4]) + math.pi) % (2 * math.pi) - math.pi
            q = np.clip(raw, LIM[:, 0], LIM[:, 1])
            near |= bool(np.abs(raw - q).max() < 0.15)
            M = self.arm.fk(q)        # the numeric IK's acceptance: within 2 mm and 1 deg (clipped at a stop or full reach)
            if np.linalg.norm(M[:3, 3] - p) > 0.002 or abs(T.Arm.pitch_of(M) - pitch) > 1.0:
                continue
            if best is None or np.abs(q - ref).sum() < np.abs(best - ref).sum():
                best = q
        if best is None and near:     # just past a stop or full reach: other joints can make up for it (rare)
            return self.arm.ik(p, pitch, np.clip(ref, LIM[:, 0], LIM[:, 1]))
        return best

    def robot_hit(self, q, floor=0.003):
        """arm bodies, hand and pads in the floor or in the chassis / Pi camera (no object). None if clear"""
        pts = np.vstack([self.arm.points(q, BODY), self.arm.points(q, HAND), self.arm.points(q, PADS)])
        if pts[:, 2].min() < floor:
            return f'floor (z {pts[:, 2].min() * 1000:.0f} mm)'
        for name, (lo, hi) in zip(('chassis', 'pi camera'), OBSTACLES):
            if ((pts > np.array(lo) - OBST_PAD) & (pts < np.array(hi) + OBST_PAD)).all(1).any():
                return name
        return None

    def visible(self, o, full=True):
        """full: every bbox corner inside the READY wrist image with an IMG_MARGIN (5 %) margin. Else partly in view
        (a non-target object may hang over the image edge, as in the real combo scenes): centre or a corner inside"""
        P = np.vstack([o.corners(), o.c]); P = (P - self.cam[:3, 3]) @ self.cam[:3, :3]
        fx, fy, cx, cy = CAM_K
        z = np.maximum(P[:, 2], 1e-6)
        u, v = fx * P[:, 0] / z + cx, fy * P[:, 1] / z + cy
        if not full:
            return bool(((P[:, 2] > 0.1) & (u > 0) & (u < IMG_W) & (v > 0) & (v < IMG_H)).any())
        if (P[:, 2] < 0.1).any():
            return False
        mu, mv = IMG_W * IMG_MARGIN, IMG_H * IMG_MARGIN
        return bool((u > mu).all() and (u < IMG_W - mu).all() and (v > mv).all() and (v < IMG_H - mv).all())

    def collides(self, q, o, grasp=False):
        """hand in the floor or the object. At the grasp the pads straddle the object, so pads only need to be clear"""
        pad, hand = self.arm.points(q, PADS), self.arm.points(q, HAND)
        if min(pad[:, 2].min(), hand[:, 2].min()) < 0.004:
            return 'floor'
        if o.inside(hand, 0.003).any():
            return 'hand'
        if o.inside(pad, 0.002).any():
            return 'pad'
        if o.inside(self.arm.points(q, FINGER_ROOT), ROOT_CLEAR).any():
            return 'finger root'
        arm_body = self.arm.points(q, BODY)
        body = np.vstack([arm_body, hand])
        if body[:, 2].min() < 0.004:
            return 'floor'
        for lo, hi in OBSTACLES:
            if ((body > np.array(lo) - OBST_PAD) & (body < np.array(hi) + OBST_PAD)).all(1).any():
                return 'body'
        return None

    UP_TILTS = (0, 10, 20, 30, 40)                            # upright end pitch, tried in this order (deg down)
    # finger top edge relative to the object top, tried in order. v3 (real teleop team rule, 2026-12-07): can and carton
    # with the finger top level with the object top. v4 (team rule, 2026-12-08): a standing PET by its red cap first
    # (finger top level with the cap top, the pads on the cap and neck), on its thick body (65 mm under the top) only
    # where the cap grip finds no path.
    UP_ABOVE = {'can': (0.0,), 'carton': (0.0,), 'bottle': (0.0, -0.065)}
    UP_DROPS = (0.0, 0.02, 0.04)                              # level first; where no tilt works, any grip lower down

    # lying end pitch (deg down) per class, real teleop quantiles p10/p25/p50/p75/p90 (grid + combo, 2026-12-09): people
    # take a lying carton half the time at 45 deg or less, nearly from the side; v4 drew 77-83 for all
    LIE_Q = (0.10, 0.25, 0.50, 0.75, 0.90)
    LIE_PITCH = {'can': (43, 63, 76, 82, 86), 'bottle': (50, 61, 69, 77, 83), 'carton': (27, 45, 59, 73, 82)}
    # drawn this much higher: the pitches that find a path come out lower for cans and bottles (plan check: medians
    # 67 / 62 from the real quantiles, 76 / 69 real)
    LIE_SHIFT = {'can': 9, 'bottle': 8, 'carton': 0}

    def grasp_target(self, o, mode, rng, tilt=0.0, drop=0.0, above=0.0, pitch=None, shift=0.0):
        """(eef position, pitch deg) for the end pose, or None"""
        rad = o.c[:2] - [J1_X, 0]; rad /= np.linalg.norm(rad)
        if mode == 'up':
            # fingers round the object's top part, the finger top edge above (UP_ABOVE) the object top. Level when
            # the arm can; tilted down (tilt) where a level hand would put the wrist into the chassis (close cans and cartons)
            top = o.c[2] + o.h[2] + above - drop
            return np.r_[o.c[:2] + rad * rng.uniform(-0.003, 0.003),
                         top - FINGER_TOP * math.cos(math.radians(tilt)) + rng.uniform(-0.002, 0.002)], tilt + rng.uniform(0, 3)
        # lying: down onto the body (gripper ~80 deg down, its underside along the object top), fingers either side.
        # v3: pad tips 4-10 mm above the floor (real teleop median 5 mm; v2 10-16, v1 4); the pads still reach
        # >= 8 mm below the object top (width_ok)
        u = o.R[:, 2][:2] / np.linalg.norm(o.R[:, 2][:2])       # long axis
        if pitch is None:
            pitch = float(np.interp(rng.uniform(0.05, 0.95), self.LIE_Q, self.LIE_PITCH[o.cls]))
        p = math.radians(pitch)
        z = rng.uniform(0.004, 0.010) + PAD_TOP * math.cos(p) + PAD_HALF_X * math.sin(p)
        toward = 1.0 if u @ (np.array([J1_X, 0.0]) - o.c[:2]) > 0 else -1.0   # along the long axis, toward the arm
        return np.r_[o.c[:2] + u * (toward * shift + rng.uniform(-0.003, 0.003)), z], pitch

    @staticmethod
    def lie_shifts(o):
        """grasp points along a lying object's long axis toward the arm (m): at low pitch the finger roots behind the
        pads then come off the object's near end (v5 failures: the roots hit the object). Pads stay 5 mm inside the end; a bottle whose cap
        points at the arm is not shifted (it would be held by the neck)"""
        lim = o.h[2] - PAD_HALF_X - 0.005
        if o.cls == 'bottle':
            u = o.R[:, 2][:2] / np.linalg.norm(o.R[:, 2][:2])            # local +z = cap end
            if u @ (np.array([J1_X, 0.0]) - o.c[:2]) > 0:
                return (0.0,)
        return tuple(s for s in (0.0, 0.015, 0.03) if s <= lim)

    def width_ok(self, q, o):
        """the object part between the pads fits the open gap with 1 mm a side"""
        M = self.arm.fk(q)
        L = (o.points(13) - M[:3, 3]) @ M[:3, :3]               # tool frame: x forward, y across, z up
        band = (np.abs(L[:, 0]) <= PAD_HALF_X) & (np.abs(L[:, 2]) <= PAD_TOP)
        if band.sum() < 3:
            return False, 0.0
        overlap = min(PAD_TOP, L[band, 2].max()) - max(-PAD_TOP, L[band, 2].min())
        return bool(np.abs(L[band, 1]).max() <= PAD_GAP / 2 - 0.001 and overlap >= 0.008), float(np.abs(L[band, 1]).max() * 2)

    def wrapped(self, q, o):
        """policy success, looser than width_ok (which the teacher's end pose meets): the object reaches 8 mm into the
        pad height band and its centre lies between the open pads. Deeper is fine (an upright object's widest part may
        sit between the pads). Returns (ok, centre offset across the pads in m)"""
        M = self.arm.fk(q)
        L = (o.points(13) - M[:3, 3]) @ M[:3, :3]
        band = (np.abs(L[:, 0]) <= PAD_HALF_X) & (np.abs(L[:, 2]) <= PAD_TOP)
        if band.sum() < 3:
            return False, float('nan')
        overlap = min(PAD_TOP, L[band, 2].max()) - max(-PAD_TOP, L[band, 2].min())
        y = float(((o.c - M[:3, 3]) @ M[:3, :3])[1])
        return bool(overlap >= 0.008 and abs(y) < PAD_GAP / 2), y

    def touches(self, q, x, pad=0.008):
        """any arm part (body, hand, pads) within pad of a second object x"""
        P = np.vstack([self.arm.points(q, PADS), self.arm.points(q, HAND), self.arm.points(q, BODY)])
        return bool(x.inside(P, pad).any())

    def trajectory(self, o, mode, rng, **kw):
        """teacher path for one placement. Upright: the first of UP_DROPS x UP_TILTS that works (level and at UP_ABOVE
        if it can), so the same scene always gets the same end pose. Returns (dict, None) or (None, reason)."""
        if mode != 'up':
            # the drawn real-like pitch first; where it finds no path, step toward the top-down 80 deg
            want = min(88.0, float(np.interp(rng.uniform(0.05, 0.95), self.LIE_Q, self.LIE_PITCH[o.cls])) + self.LIE_SHIFT[o.cls])
            why = None
            for pitch in dict.fromkeys([want] + [want + d * (80 - want) for d in (0.33, 0.66, 1.0)]):
                for shift in self.lie_shifts(o):
                    tr, why = self._trajectory(o, mode, rng, pitch=pitch, shift=shift, **kw)
                    if tr is not None:
                        tr['info']['shift'] = shift
                        return tr, None
            return None, why
        why = None
        for above in self.UP_ABOVE[o.cls]:
            for drop in self.UP_DROPS:
                for tilt in self.UP_TILTS:
                    tr, why = self._trajectory(o, mode, rng, tilt, drop, above=above, **kw)
                    if tr is not None:
                        tr['info']['above'] = above
                        return tr, None
        return None, why

    MAX_SPEED = 1.6                                           # rad/s, peak of any joint (real p95 per frame ~1)

    def _trajectory(self, o, mode, rng, tilt=0.0, drop=0.0, q0=None, speed=1.0, pause=0.0, others=(), above=0.0, pitch=None, shift=0.0):
        """teacher: q0 -> pre (behind and above the end pose) -> [pause, lying only] -> straight slide in -> end.
        q0: true start pose (start_pose), speed: tempo factor (real operators 0.7-1.4), pause: s held at the pre pose
        before going down, others: second objects the arm must keep clear of. Returns (dict, None) or (None, reason)."""
        p_end, pitch = self.grasp_target(o, mode, rng, tilt, drop, above, pitch, shift)
        rad = p_end[:2] - [J1_X, 0]; rad /= np.linalg.norm(rad)
        q_end = self.ik(p_end, pitch)
        if q_end is None:
            return None, 'ik'
        ok, width = self.width_ok(q_end, o)
        if not ok:
            return None, 'width'
        if self.collides(q_end, o):
            return None, 'end ' + self.collides(q_end, o)
        if any(self.touches(q_end, x) for x in others):
            return None, 'end other'
        q0 = start_pose(rng) if q0 is None else np.asarray(q0, float)
        why = 'pre'
        # v2 (12-06): the same scene gives the same path. v1 bent 60 % of the paths through a random detour and drew the
        # pre pose and the timing at random: none of it can be seen in the image, and a policy trained on it never fit
        # (stayed 0.13-0.19 rad off even on 50 memorised episodes). v4: the tempo (speed) and the lying pause vary per
        # episode as the real operators' do; both show in the frames (the arm's progress), so they are learnable.
        pres = [(0.05, 0.05), (0.04, 0.07), (0.07, 0.04), (0.03, 0.09)] if mode == 'up' else [(0.0, 0.08), (0.02, 0.06), (0.0, 0.11)]
        for back, rise in pres:
            back, rise = back + rng.uniform(-0.005, 0.005), rise + rng.uniform(-0.005, 0.005)
            # slide: points on the straight line pre -> end at the end pitch, solved from the end back (each seeded by its neighbour)
            line = [p_end + np.r_[-rad * back, rise] * (1 - s) for s in np.linspace(0, 1, 6)]
            qs, prev = [], q_end
            for p in line[::-1]:
                qq = self.ik(p, pitch, prev)
                if qq is None:
                    break
                qs.append(qq); prev = qq
            if len(qs) < len(line):
                why = 'pre ik'; continue
            qs = qs[::-1]
            # timing from the distance (0.55 rad/s on the largest joint move, 35 mm/s on the slide) / speed, +- 10 %
            t_move = float(np.clip(np.abs(qs[0] - q0).max() / 0.55, 1.8, 4.5)) / speed * rng.uniform(0.9, 1.1)
            t_slide = float(np.clip(math.hypot(back, rise) / 0.035, 1.0, 2.5)) / speed * rng.uniform(0.9, 1.1)
            for _ in range(3):                                   # stretch the timing until the peak speed is <= MAX_SPEED
                segs = self.segments(q0, qs, t_move, t_slide, pause)
                tr = Traj(segs)
                ts = np.arange(0, tr.T + 1e-9, 0.01)
                k = np.abs(tr(ts, 1)).max() / self.MAX_SPEED
                if k <= 1:
                    break
                t_move, t_slide = t_move * k * 1.05, t_slide * k * 1.05
            if tr.T > 11.0:                                       # real episodes run 4-11 s
                why = 'slow'; continue
            Q = tr(ts)
            if (Q < LIM[:, 0]).any() or (Q > LIM[:, 1]).any():
                why = 'limits'; continue
            hit = next((h for h in (self.collides(q, o) for q in Q[:-20:5]) if h), None)
            if hit:
                why = 'path ' + hit; continue
            if any(self.touches(q, x) for q in Q[::5] for x in others):
                why = 'path other'; continue
            info = dict(mode=mode, pitch=round(float(pitch), 1), eef=np.round(p_end, 4).tolist(), back=round(back, 3),
                        rise=round(rise, 3), t_move=round(t_move, 2), t_slide=round(t_slide, 2), pause=round(pause, 2),
                        speed=round(speed, 3), width_mm=round(width * 1000, 1))
            return dict(t=ts, q=Q, spline=tr, segs=segs, T=tr.T, q_end=q_end, info=info), None
        return None, why

    @staticmethod
    def segments(q0, qs, t_move, t_slide, pause):
        """knot lists of the clamped cubic pieces: one spline q0 -> slide (no pause), or move, hold, slide"""
        slide = list(t_move + pause + t_slide * np.linspace(0, 1, len(qs)))
        if pause < 0.05:
            return [([0.0] + slide, [q0, *qs])]
        return [([0.0, t_move], [q0, qs[0]]), ([t_move, t_move + pause], [qs[0], qs[0]]), (slide, list(qs))]

    CELL = (0.03, 0.06)                                       # floor cells for stratified positions (x, y in m)

    def sample_target(self, rng, cls, lying, tries=4000, cell_tries=150, per_cell=40, avoid=(), gap=0.005, reach=True, **kw):
        """one target placement in the robot frame: (Obj, mode, traj). The asset and its pose are drawn once, then the
        position uniform over the floor area the READY camera sees and the arm reaches (rejection). avoid: objects
        already placed (kept gap apart, the arm path must clear them); reach=False: only in view (a third object, its
        clearance checked by the caller; partly in view is enough); kw go to trajectory (q0, speed, pause)."""
        names = [n for n in CLASSES[cls] if A[n][4] or not lying]
        name = names[int(rng.integers(len(names)))]
        mode = ('flat' if rng.random() < 0.5 else 'side') if lying and A[name][2] == 'box' else ('lie' if lying else 'up')
        why = {}
        # v2: pick a floor cell (uniform over the cells this asset + pose has not given up on) and stay in it for up to
        # per_cell points; a cell that misses cell_tries times in all is dropped for this group. Staying in the cell
        # keeps hard cells as likely as easy ones: v1 drew points directly and kept 65 % of the upright ones in the far
        # third, where paths were easy
        box = (0.05, 0.40, -0.30, 0.30) if mode == 'up' else (0.12, 0.30, -0.24, 0.24)
        cells = [(x, y) for x in np.arange(box[0], box[1], self.CELL[0]) for y in np.arange(box[2], box[3], self.CELL[1])]
        dead = self.dead.setdefault((name, mode), {})
        c, left = None, 0
        for _ in range(tries):
            if left == 0 or dead.get(c, 0) >= cell_tries:
                live = [x for x in cells if dead.get(x, 0) < cell_tries]
                if not live:
                    break
                c, left = live[int(rng.integers(len(live)))], per_cell
            left -= 1
            xy = np.array([c[0] + rng.uniform(0, self.CELL[0]), c[1] + rng.uniform(0, self.CELL[1])])
            rad = xy - [J1_X, 0]; th = math.atan2(rad[1], rad[0])
            if mode == 'up':
                yaw = rng.uniform(-math.pi, math.pi)
            else:                                   # long axis about radial: the fingers close across it (no wrist roll)
                base = th - math.pi / 2 if mode in ('lie', 'flat') else th
                dev = 15
                yaw = base + math.radians(rng.uniform(-dev, dev)) + (math.pi if rng.random() < 0.5 else 0)
            R, z = rest_pose(name, mode, yaw, int(rng.integers(24)))
            o = Obj(name, np.r_[xy, z], R)
            # real combo scenes (combo_20261208_1231) put the objects 0-5 cm apart, often touching
            if any(math.dist(xy, x.c[:2]) < foot(name, mode) + foot(x.name, x.mode) + gap for x in avoid):
                why['near'] = why.get('near', 0) + 1; continue
            if not self.visible(o, full=reach):
                why['view'] = why.get('view', 0) + 1; dead[c] = dead.get(c, 0) + 1; continue
            if not reach:
                if o.corners()[:, 0].min() < 0.085:          # into the chassis front (x 0.069) or the Pi camera
                    continue
                o.mode = mode
                return o, mode, None
            tr, w = self.trajectory(o, mode, rng, others=avoid, **kw)
            if tr is None:
                why[w] = why.get(w, 0) + 1
                if not avoid:                       # a miss next to another object says nothing about the cell
                    dead[c] = dead.get(c, 0) + 1
                continue
            dead[c] = -10 ** 9                                   # worked once: never drop it
            o.mode = mode
            return o, mode, tr
        raise RuntimeError(f'no placement for {name} {mode}: {why}')


def still_span(actions, states=None, move=0.005, keep_head=1, keep_tail=5):
    """logicat-teleop leader_follower.still_span (same rule as the real recordings): frame range [lo, hi) to keep"""
    a = np.asarray(actions, float)
    if len(a) < 2:
        return 0, len(a)
    step = np.max(np.abs(np.diff(a, axis=0)), axis=1)
    if states is not None:
        step = np.maximum(step, np.max(np.abs(np.diff(np.asarray(states, float), axis=0)), axis=1))
    moving = np.flatnonzero(step >= move) + 1
    if moving.size == 0:
        return 0, 0
    return max(0, moving[0] - keep_head), min(len(a), moving[-1] + 1 + keep_tail)


# small_maze (env frame, sim/scene.usda): inside of the outer wall, two wall stubs, the three bins
INNER = (0.10, 0.07, 2.30, 1.93)
WALLS = [(0.79, 1.51, 0.87, 1.95), (1.54, 0.05, 1.61, 0.49)]
BINS = [(2.08, 0.39, 2.35, 0.61), (2.08, 0.89, 2.35, 1.11), (2.08, 1.39, 2.35, 1.61)]
BOX_R = 0.147                                             # box_0N footprint circle (0.205 m cube)
POOL = 2                                                  # copies of each asset per env in the stage (target + distractors)


def rect_dist(p, r):
    return math.hypot(max(r[0] - p[0], 0, p[0] - r[2]), max(r[1] - p[1], 0, p[1] - r[3]))


def free(c, rad, circles):
    if not (INNER[0] + rad <= c[0] <= INNER[2] - rad and INNER[1] + rad <= c[1] <= INNER[3] - rad):
        return False
    if any(rect_dist(c, w) < rad + 0.02 for w in WALLS + BINS):
        return False
    return all(math.dist(c, q) >= rad + r2 + 0.03 for q, r2 in circles)


def foot(name, mode):
    h = (A.get(name) or DISTRACT[name])[3]
    return max(h[0], h[1]) if mode == 'up' else math.hypot(h[2], max(h[0], h[1]))


def layout(rng, objs):
    """robot pose, 3 boxes and the remaining objects in one maze (env frame) around the scene objects objs (robot
    frame, each with .mode; one to three, all in the work zone). The map holds exactly one can, one bottle and one
    carton (objs included); the ones not in objs stay out of the arm's work zone. Returns dict or None (no room)."""
    for _ in range(2000):
        p, h = np.array([rng.uniform(0.3, 2.0), rng.uniform(0.3, 1.7)]), rng.uniform(-math.pi, math.pi)
        Rh = Rz(h)[:2, :2]
        body = (p + Rh @ [-0.064, 0.0], 0.19)
        work = (p + Rh @ [0.17, 0.0], 0.26)
        if free(*body, []) and free(*work, []) and all(free(p + Rh @ o.c[:2], foot(o.name, o.mode), []) for o in objs):
            break
    else:
        return None
    circles = [body, work]
    boxes = []
    while len(boxes) < 3:
        c = np.array([rng.uniform(*INNER[0::2]), rng.uniform(*INNER[1::2])])
        if free(c, BOX_R, circles):
            boxes.append([*c.round(4), round(rng.uniform(0, math.pi / 2), 4)]); circles.append((c, BOX_R))
    # the arena always holds exactly one can, one bottle and one carton (team rule, 2026-12-08): the classes not in
    # the work zone go somewhere else in the maze (crushed cans coke_4 / coke_5 count as the can)
    need = [c for c in ('can', 'bottle', 'carton') if c not in {o.cls for o in objs}]
    pool = {**CLASSES, 'can': CLASSES['can'] + list(DISTRACT)}
    picks = [pool[c][int(rng.integers(len(pool[c])))] for c in need]
    used = {}
    for o in objs:
        used[o.name] = used.get(o.name, 0) + 1
    out = []
    for n in picks:
        if used.get(n, 0) >= POOL:
            continue
        lie = (A.get(n) or DISTRACT[n])[4] and rng.random() < 0.4
        m = ('flat' if rng.random() < 0.5 else 'side') if lie and (A.get(n) or DISTRACT[n])[2] == 'box' else ('lie' if lie else 'up')
        R, z = rest_pose(n, m, rng.uniform(-math.pi, math.pi), int(rng.integers(24)))
        rad = foot(n, m)
        for _ in range(500):
            c = np.array([rng.uniform(*INNER[0::2]), rng.uniform(*INNER[1::2])])
            if free(c, rad, circles):
                break
        else:
            return None
        circles.append((c, rad)); used[n] = used.get(n, 0) + 1
        out.append(dict(name=n, mode=m, pos=[*c.round(4), round(z, 4)], quat=R_to_quat(R).round(6).tolist()))
    world = [dict(name=o.name, mode=o.mode, cls=o.cls, usd=o.usd, robot=[*o.c.round(4)], quat_robot=R_to_quat(o.R).round(6).tolist(),
                  pos=[*(p + Rh @ o.c[:2]).round(4), round(float(o.c[2]), 4)], quat=R_to_quat(Rz(h) @ o.R).round(6).tolist())
             for o in objs]
    return dict(robot=[*p.round(4), round(h, 5)], boxes=boxes, distractors=out, objects=world)


SHARE_TWO, LYING = 0.5, 0.4                               # two-object scenes, lying share
THIRD = 0.1                                               # two-object scenes with the third class in view too
STOP_SHARE, LYING_TEMPO = 0.17, 0.72                      # short mid-motion stop share; lying targets' speed factor


def schedule(n, rng):
    """scene kinds for n episodes: half one-object; the two-object ones (always two classes: one object per class in
    the map) half paired (one layout recorded twice, once per object: 'pair' = 2 episodes) and half unpaired"""
    n_two = int(round(n * SHARE_TWO))
    n_pair = n_two // 4
    kinds = ['one'] * (n - n_two) + ['diff'] * (n_two - 2 * n_pair) + ['pair'] * n_pair
    rng.shuffle(kinds)
    return kinds


def scene(pl, rng, kind, cls, lying, cls2=None, lying2=None):
    """one scene: (objects, {object index: teacher traj} for the recorded targets, q0, speed). kind one | diff | pair.
    The targets are fully in view and reachable, every recorded path clear of the other objects."""
    q0, speed = start_pose(rng), float(rng.uniform(0.65, 1.8))   # real lengths 4.5-11 s, median 6.1 (trial 2026-12-08)
    # real teleop (grid + combo, 2026-12-09): a stop >= 0.3 s mid-motion in 19 % of the standing and 14 % of the lying
    # episodes, at most ~0.4 s (p90), no extra hesitation before lying objects; lying ones are just slower (6.1 s like
    # the standing ones although their paths are shorter). v5 paused 0-1.5 s before every lying object (86 %, 0.8 s).
    pause = lambda ly: float(rng.uniform(0.2, 0.5)) if rng.random() < STOP_SHARE else 0.0
    tempo = lambda ly: speed * (LYING_TEMPO if ly else 1.0)
    for _ in range(40):
        a, ma, ta = pl.sample_target(rng, cls, lying, q0=q0, speed=tempo(lying), pause=pause(lying))
        if kind == 'one':
            return [a], {0: ta}, q0, speed
        try:     # unpaired different class: b is never a target, so partly in view and out of reach are fine
            b, mb, tb = pl.sample_target(rng, cls2, lying2, tries=400, avoid=[a], reach=kind != 'diff', q0=q0, speed=tempo(lying2),
                                         pause=pause(lying2))
        except RuntimeError:
            continue
        objs = [a, b]
        if rng.random() < THIRD:                  # the third class in view too, never a target
            third = next(x for x in CLASSES if x not in (cls, cls2))
            try:
                objs.append(pl.sample_target(rng, third, bool(rng.random() < LYING), tries=600,
                                             avoid=objs, reach=False)[0])
            except RuntimeError:
                pass
        pa, pb = pause(lying), pause(lying2)
        ta, _ = pl.trajectory(a, ma, rng, q0=q0, speed=tempo(lying), pause=pa, others=objs[1:])       # clear of the others
        if ta is None:
            continue
        if len(objs) == 3 and kind == 'pair':     # b's path again, now clear of the third object too
            tb, _ = pl.trajectory(b, mb, rng, q0=q0, speed=tempo(lying2), pause=pb, others=[objs[0]] + objs[2:])
            if tb is None:
                continue
        if kind == 'pair':
            return objs, {0: ta, 1: tb}, q0, speed
        return objs, {0: ta}, q0, speed
    raise RuntimeError(f'no {kind} scene for {cls} {cls2}')


def plan_part(path, seed, kinds):
    """one --jobs worker: make_plan on its share of the schedule, kept in path (a rerun reuses a finished part)"""
    import json
    if os.path.exists(path):
        return json.load(open(path))
    eps = make_plan(0, seed, kinds=kinds)
    json.dump(eps, open(path + '.tmp', 'w')); os.replace(path + '.tmp', path)
    return eps


def make_plan(n, seed, cls=None, lying=None, ep0=0, kinds=None):
    """n episodes (scene kinds by schedule, target classes in turn, LYING of them lying; or all one-object cls / lying
    as given). JSON-ready list. Every episode lists the other scene objects (others) besides its target."""
    rng, pl, eps = np.random.default_rng(seed), Planner(), []
    CL = list(CLASSES)
    kinds = kinds or (['one'] * n if cls else schedule(n, rng))
    c = 0
    for sc, kind in enumerate(kinds):
        ca = cls or CL[c % 3]; la = lying if lying is not None else bool(rng.random() < LYING)
        cb = CL[(c + 1) % 3] if kind == 'pair' else [x for x in CL if x != ca][int(rng.integers(2))]
        lb = bool(rng.random() < LYING)
        c += 2 if kind == 'pair' else 1
        for attempt in range(6):
            try:
                objs, trs, q0, speed = scene(pl, rng, kind, ca, la, cb, lb)
            except RuntimeError as err:       # hard pose pair: draw the poses again, then fall back to diff
                print(f'scene {sc}: {err}, retry', flush=True)
                la, lb = bool(rng.random() < LYING), bool(rng.random() < LYING)
                if attempt >= 3 and kind == 'pair':
                    kind, cb = 'diff', [x for x in CL if x != ca][int(rng.integers(2))]
                continue
            lay = layout(rng, objs)
            if lay:
                break
        else:
            raise RuntimeError(f'scene {sc} ({kind} {ca} {cb}) failed')
        for k, tr in trs.items():
            o = objs[k]; w = lay['objects'][k]
            others = [x for i, x in enumerate(lay['objects']) if i != k]
            eps.append(dict(ep=ep0 + len(eps), scene=sc, kind=kind, cls=o.cls, task=task(o.cls, o.mode), name=o.name,
                            mode=o.mode, usd=o.usd, target=k, target_robot=w['robot'], target_quat_robot=w['quat_robot'],
                            target_world=w['pos'], target_quat_world=w['quat'], others=others,
                            segs=[[list(map(float, kn)), np.round(q, 5).tolist()] for kn, q in tr['segs']],
                            q_end=np.round(tr['q_end'], 5).tolist(), T=round(tr['T'], 3), info=tr['info'],
                            **{x: lay[x] for x in ('robot', 'boxes', 'distractors')}))
        if (sc + 1) % 50 == 0:
            print(f'{len(eps)} episodes', flush=True)
    return eps


class Traj:
    """clamped cubic pieces back to back (sim_vla_plan segments), held at both ends outside [0, T]"""

    def __init__(self, segs):
        from scipy.interpolate import CubicSpline   # here: the robot-side adapter (vla/.venv) has no scipy
        self.sp = [CubicSpline(k, q, bc_type='clamped') for k, q in segs]
        self.t0 = np.array([s.x[0] for s in self.sp]); self.T = float(self.sp[-1].x[-1])

    def __call__(self, t, nu=0):
        t = np.clip(np.asarray(t, float), 0.0, self.T)
        i = np.clip(np.searchsorted(self.t0, t, side='right') - 1, 0, len(self.sp) - 1)
        if t.ndim == 0:
            return self.sp[int(i)](t, nu)
        out = np.empty(t.shape + (4,))
        for k, s in enumerate(self.sp):
            if (i == k).any():
                out[i == k] = s(t[i == k], nu)
        return out


def spline(ep):
    """the teacher joint trajectory of a plan episode (true angles, rad, t from 0 to ep['T'], held outside)"""
    if 'segs' in ep:
        return Traj(ep['segs'])
    from scipy.interpolate import CubicSpline
    return CubicSpline(ep['knots'], ep['q_knots'], bc_type='clamped')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=60)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', help='write the plan json here (else statistics only)')
    ap.add_argument('--add', help='add --n episodes of --cls (lying with --lying) to this plan json, numbered after it')
    ap.add_argument('--cls', choices=list(CLASSES))
    ap.add_argument('--lying', action='store_true')
    ap.add_argument('--jobs', type=int, default=1, help='processes for --out')
    a = ap.parse_args()
    # self-checks: encoder <-> true round trip, pieces join without a jump
    q = np.array([[0.1, 0.9, -0.3, 0.8], list(READY)]); assert np.abs(to_encoder(q) + sag(to_encoder(q)) - q).max() < 1e-6
    tr = Traj(Planner.segments(np.zeros(4), [np.ones(4) * 0.2, np.ones(4) * 0.3], 2.0, 1.0, 0.3))
    assert abs(tr.T - 3.3) < 1e-9 and np.allclose(tr(2.15), 0.2) and np.allclose(tr(99.0), 0.3) and tr(np.r_[0.0, 2.0, 3.3]).shape == (3, 4)
    if a.add:
        import json
        path = os.path.expanduser(a.add); d = json.load(open(path))
        new = make_plan(a.n, a.seed, cls=a.cls, lying=a.lying if a.cls else None, ep0=max(e['ep'] for e in d['episodes']) + 1)
        d['episodes'] += new; d.setdefault('added', []).append(dict(seed=a.seed, n=a.n, cls=a.cls, lying=a.lying))
        json.dump(d, open(path, 'w'), indent=0)
        print(f'added {len(new)} episodes ({new[0]["ep"]}-{new[-1]["ep"]}) -> {path}')
        return
    if a.out:
        import json
        if a.jobs > 1:                            # chunks with their own seeds, then numbered through
            from multiprocessing import Pool
            kinds = schedule(a.n, np.random.default_rng(a.seed))   # one schedule, dealt out (pairs stay whole)
            out = os.path.expanduser(a.out)
            with Pool(a.jobs) as p:
                parts = p.starmap(plan_part, [(f'{out}.part{k}', a.seed * 1000 + k, kinds[k::a.jobs]) for k in range(a.jobs)])
            eps, sc0 = [], 0
            for part in parts:
                for e in part:
                    e['ep'], e['scene'] = len(eps), e['scene'] + sc0
                    eps.append(e)
                sc0 = eps[-1]['scene'] + 1
        else:
            eps = make_plan(a.n, a.seed)
        json.dump(dict(seed=a.seed, episodes=eps), open(os.path.expanduser(a.out), 'w'), indent=0)
        print(f'{len(eps)} episodes -> {a.out}')
        return
    rng, pl = np.random.default_rng(a.seed), Planner()
    rows = []
    for i in range(a.n):
        o, mode, tr = pl.sample_target(rng, cls=list(CLASSES)[i % 3], lying=(i // 3) % 5 < 2)   # 40 % lying
        r = np.hypot(o.c[0] - J1_X, o.c[1]); phi = math.degrees(math.atan2(o.c[1], o.c[0] - J1_X))
        rows.append((o.cls, mode, r, phi, tr['T']))
    import collections
    print(collections.Counter((c, m) for c, m, *_ in rows))
    R = np.array([[r, p, t] for *_, r, p, t in rows])
    print('r %.3f-%.3f  phi %+.0f..%+.0f deg  T %.1f-%.1f s' % (R[:, 0].min(), R[:, 0].max(), R[:, 1].min(), R[:, 1].max(), R[:, 2].min(), R[:, 2].max()))
    # self-check: still_span keeps 1 head and 5 tail still frames
    a_ = np.r_[np.zeros((3, 4)), np.linspace(0, 1, 10)[:, None] * np.ones(4), np.ones((9, 4))]
    assert still_span(a_) == (3, 18), still_span(a_)


if __name__ == '__main__':
    main()
