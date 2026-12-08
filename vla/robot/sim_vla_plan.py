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
TASK = {'can': 'approach the can', 'bottle': 'approach the bottle', 'carton': 'approach the carton'}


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


def rest_pose(name, mode, yaw, facet=0):
    """rotation and centre height of an object resting on the floor. mode: up | lie (cylinder) | flat | side (carton)"""
    h = (A.get(name) or DISTRACT[name])[3]
    if mode == 'up':
        return Rz(yaw), h[2]
    if mode == 'lie' and name.startswith('bottle'):
        # the PET body collision is a 24-sided convex hull (vertices every 15 deg from local +x): lie it on a face,
        # rolled 7.5 + 15 k deg, or it rolls a few mm onto one after the start (12-06: 20 of 40 lying PETs failed)
        return Rz(yaw) @ Rx(math.pi / 2) @ Rz(math.radians(7.5 + 15 * facet)), h[1] * math.cos(math.radians(7.5))
    if mode in ('lie', 'flat'):           # local y vertical (flat carton: the 48 x 115 face on the floor)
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
        j1 = math.atan2(p[1], p[0] - J1_X)
        for s in ([seed] if seed is not None else []) + [[j1, 0.6, 0.0, -0.6], [j1, 1.2, 0.2, -1.2], [j1, 1.4, -0.5, -0.9], [j1, 0.9, -0.5, -0.4]]:
            q = self.arm.ik(p, pitch, np.array(s, float))
            if q is not None:
                return q
        return None

    def robot_hit(self, q, floor=0.003):
        """arm bodies, hand and pads in the floor or in the chassis / Pi camera (no object). None if clear"""
        pts = np.vstack([self.arm.points(q, BODY), self.arm.points(q, HAND), self.arm.points(q, PADS)])
        if pts[:, 2].min() < floor:
            return f'floor (z {pts[:, 2].min() * 1000:.0f} mm)'
        for name, (lo, hi) in zip(('chassis', 'pi camera'), OBSTACLES):
            if ((pts > np.array(lo) - OBST_PAD) & (pts < np.array(hi) + OBST_PAD)).all(1).any():
                return name
        return None

    def visible(self, o):
        """every bbox corner inside the READY wrist image with an IMG_MARGIN (5 %) margin"""
        P = (o.corners() - self.cam[:3, 3]) @ self.cam[:3, :3]
        if (P[:, 2] < 0.1).any():
            return False
        fx, fy, cx, cy = CAM_K
        u, v = fx * P[:, 0] / P[:, 2] + cx, fy * P[:, 1] / P[:, 2] + cy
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
        body = np.vstack([self.arm.points(q, BODY), hand])
        if body[:, 2].min() < 0.004:
            return 'floor'
        for lo, hi in OBSTACLES:
            if ((body > np.array(lo) - OBST_PAD) & (body < np.array(hi) + OBST_PAD)).all(1).any():
                return 'body'
        return None

    UP_TILTS = (0, 10, 20, 30, 40)                            # upright end pitch, tried in this order (deg down)
    # v3: finger top edge relative to the object top, per the real teleop team's rule (2026-12-07): can and carton with
    # the finger top level with the object top; PET on its thick body (cap r 11, neck/shoulder r 16-19 mm down to ~55 mm
    # under the top, body r 27 below 60), so the finger top 65 mm under the top. v2 had 0 for all.
    UP_ABOVE = {'can': 0.0, 'carton': 0.0, 'bottle': -0.065}
    UP_DROPS = (0.0, 0.02, 0.04)                              # level first; where no tilt works, any grip lower down

    def grasp_target(self, o, mode, rng, tilt=0.0, drop=0.0):
        """(eef position, pitch deg) for the end pose, or None"""
        rad = o.c[:2] - [J1_X, 0]; rad /= np.linalg.norm(rad)
        if mode == 'up':
            # fingers round the object's top part, the finger top edge UP_ABOVE[cls] above the object top. Level when
            # the arm can; tilted down (tilt) where a level hand would put the wrist into the chassis (close cans and cartons)
            top = o.c[2] + o.h[2] + self.UP_ABOVE[o.cls] - drop
            return np.r_[o.c[:2] + rad * rng.uniform(-0.003, 0.003),
                         top - FINGER_TOP * math.cos(math.radians(tilt)) + rng.uniform(-0.002, 0.002)], tilt + rng.uniform(0, 3)
        # lying: down onto the body (gripper ~80 deg down, its underside along the object top), fingers either side.
        # v3: pad tips 4-10 mm above the floor (real teleop median 5 mm; v2 10-16, v1 4); the pads still reach
        # >= 8 mm below the object top (width_ok)
        u = o.R[:, 2][:2] / np.linalg.norm(o.R[:, 2][:2])       # long axis
        pitch = rng.uniform(77, 83); p = math.radians(pitch)
        z = rng.uniform(0.004, 0.010) + PAD_TOP * math.cos(p) + PAD_HALF_X * math.sin(p)
        return np.r_[o.c[:2] + u * rng.uniform(-0.003, 0.003), z], pitch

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

    def trajectory(self, o, mode, rng):
        """teacher path for one placement. Upright: the first of UP_DROPS x UP_TILTS that works (level and at UP_ABOVE
        if it can), so the same scene always gets the same end pose. Returns (dict, None) or (None, reason)."""
        if mode != 'up':
            return self._trajectory(o, mode, rng)
        why = None
        for drop in self.UP_DROPS:
            for tilt in self.UP_TILTS:
                tr, why = self._trajectory(o, mode, rng, tilt, drop)
                if tr is not None:
                    return tr, None
        return None, why

    def _trajectory(self, o, mode, rng, tilt=0.0, drop=0.0):
        """teacher: READY -> pre (behind and above the end pose) -> straight slide in -> end.
        Returns dict(t, q) sampled at 200 Hz-friendly 0.01 s plus info, or (None, reason)."""
        p_end, pitch = self.grasp_target(o, mode, rng, tilt, drop)
        rad = p_end[:2] - [J1_X, 0]; rad /= np.linalg.norm(rad)
        q_end = self.ik(p_end, pitch)
        if q_end is None:
            return None, 'ik'
        ok, width = self.width_ok(q_end, o)
        if not ok:
            return None, 'width'
        if self.collides(q_end, o):
            return None, 'end ' + self.collides(q_end, o)
        why = 'pre'
        # v2 (12-06): the same scene gives the same path. v1 bent 60 % of the paths through a random detour and drew the
        # pre pose and the timing at random: none of it can be seen in the image, and a policy trained on it never fit
        # (stayed 0.13-0.19 rad off even on 50 memorised episodes). Variety now comes from the scene and the start pose.
        pres = [(0.05, 0.05), (0.04, 0.07), (0.07, 0.04), (0.03, 0.09)] if mode == 'up' else [(0.0, 0.08), (0.02, 0.06), (0.0, 0.11)]
        for back, rise in pres:
            back, rise = back + rng.uniform(-0.005, 0.005), rise + rng.uniform(-0.005, 0.005)
            # slide: points on the straight line pre -> end at the end pitch, solved from the end back (each seeded by its neighbour)
            line = [p_end + np.r_[-rad * back, rise] * (1 - s) for s in np.linspace(0, 1, 6)]
            qs, prev = [], q_end
            for p in line[::-1]:
                qq = self.arm.ik(p, pitch, prev)
                if qq is None:
                    break
                qs.append(qq); prev = qq
            if len(qs) < len(line):
                why = 'pre ik'; continue
            qs = qs[::-1]
            # start: START_POSE +- 0.08 rad (joint3 only upward: its stop -1.08 is 8 mrad below START_POSE)
            q0 = READY + rng.uniform(-1, 1, 4) * [0.08, 0.08, 0.0, 0.08] + [0, 0, rng.uniform(0.0, 0.08), 0]
            # timing from the distance (0.55 rad/s on the largest joint move, 35 mm/s on the slide) +- 10 %
            t_move = float(np.clip(np.abs(qs[0] - q0).max() / 0.55, 1.8, 4.5)) * rng.uniform(0.9, 1.1)
            t_slide = float(np.clip(math.hypot(back, rise) / 0.035, 1.0, 2.5)) * rng.uniform(0.9, 1.1)
            for _ in range(3):                                   # stretch the timing until the peak speed is <= 1 rad/s
                knots = np.r_[0.0, t_move + t_slide * np.linspace(0, 1, len(qs))]
                from scipy.interpolate import CubicSpline   # here: the robot-side adapter (vla/.venv) has no scipy
                sp = CubicSpline(knots, np.vstack([q0, *qs]), bc_type='clamped')
                ts = np.arange(0, knots[-1] + 1e-9, 0.01)
                k = np.abs(sp(ts, 1)).max() / 1.0
                if k <= 1:
                    break
                t_move, t_slide = t_move * k * 1.05, t_slide * k * 1.05
            if knots[-1] > 10.0:                                  # real episodes run 6-8 s
                why = 'slow'; continue
            Q = sp(ts)
            if (Q < LIM[:, 0]).any() or (Q > LIM[:, 1]).any():
                why = 'limits'; continue
            hit = next((h for h in (self.collides(q, o) for q in Q[:-20:5]) if h), None)
            if hit:
                why = 'path ' + hit; continue
            info = dict(mode=mode, pitch=round(float(pitch), 1), eef=np.round(p_end, 4).tolist(), back=round(back, 3),
                        rise=round(rise, 3), t_move=round(t_move, 2), t_slide=round(t_slide, 2), width_mm=round(width * 1000, 1))
            return dict(t=ts, q=Q, spline=sp, T=float(knots[-1]), q_end=q_end, info=info), None
        return None, why

    CELL = (0.03, 0.06)                                       # floor cells for stratified positions (x, y in m)

    def sample_target(self, rng, cls, lying, tries=4000, cell_tries=150, per_cell=40):
        """one target placement in the robot frame: (Obj, mode, traj). The asset and its pose are drawn once, then the
        position uniform over the floor area the READY camera sees and the arm reaches (rejection)."""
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
            if not self.visible(o):
                why['view'] = why.get('view', 0) + 1; dead[c] = dead.get(c, 0) + 1; continue
            tr, w = self.trajectory(o, mode, rng)
            if tr is None:
                why[w] = why.get(w, 0) + 1; dead[c] = dead.get(c, 0) + 1; continue
            dead[c] = -10 ** 9                                   # worked once: never drop it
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


def layout(rng, target, mode):
    """robot pose, 3 boxes and 2-5 distractors in one maze (env frame). The map always holds a can, a bottle and a
    carton (target included). Distractors stay out of the arm's work zone. Returns dict or None (no room)."""
    for _ in range(2000):
        p, h = np.array([rng.uniform(0.3, 2.0), rng.uniform(0.3, 1.7)]), rng.uniform(-math.pi, math.pi)
        Rh = Rz(h)[:2, :2]
        body = (p + Rh @ [-0.064, 0.0], 0.19)
        work = (p + Rh @ [0.17, 0.0], 0.26)
        tc = p + Rh @ target.c[:2]
        if free(*body, []) and free(*work, []) and free(tc, foot(target.name, mode), []):
            break
    else:
        return None
    circles = [body, work]
    boxes = []
    while len(boxes) < 3:
        c = np.array([rng.uniform(*INNER[0::2]), rng.uniform(*INNER[1::2])])
        if free(c, BOX_R, circles):
            boxes.append([*c.round(4), round(rng.uniform(0, math.pi / 2), 4)]); circles.append((c, BOX_R))
    names = list(A) + list(DISTRACT)
    need = [c for c in ('can', 'bottle', 'carton') if c != target.cls]
    picks = [CLASSES[c][int(rng.integers(len(CLASSES[c])))] for c in need]
    picks += [names[int(rng.integers(len(names)))] for _ in range(int(rng.integers(0, 4)))]
    used = {target.name: 1}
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
    Rw = Rz(h) @ target.R
    return dict(robot=[*p.round(4), round(h, 5)], boxes=boxes, distractors=out,
                target_world=[*tc.round(4), round(float(target.c[2]), 4)], target_quat_world=R_to_quat(Rw).round(6).tolist())


def make_plan(n, seed, lying_share=0.4, cls=None, lying=None, ep0=0):
    """n episodes: classes in turn, lying_share of each class lying (or all cls / lying as given). JSON-ready list"""
    rng, pl, eps, cls_, lying_ = np.random.default_rng(seed), Planner(), [], cls, lying
    for i in range(n):
        cls = cls_ or list(CLASSES)[i % 3]
        lying = lying_ if lying_ is not None else bool(lying_share) and (i // 3) % 5 < round(5 * lying_share)
        while True:
            o, mode, tr = pl.sample_target(rng, cls, lying)
            lay = layout(rng, o, mode)
            if lay:
                break
        sp = tr['spline']
        eps.append(dict(ep=ep0 + i, cls=cls, task=TASK[cls], name=o.name, mode=mode, usd=o.usd,
                        target_robot=[*o.c.round(4)], target_quat_robot=R_to_quat(o.R).round(6).tolist(),
                        knots=sp.x.round(4).tolist(), q_knots=np.asarray(sp(sp.x)).round(5).tolist(),
                        q_end=np.round(tr['q_end'], 5).tolist(), T=round(tr['T'], 3), info=tr['info'], **lay))
    return eps


def spline(ep):
    """the teacher joint trajectory of a plan episode (rad, t from 0 to ep['T'])"""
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
    a = ap.parse_args()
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
