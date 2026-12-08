"""SO-101 leader joint angles -> OpenMANIPULATOR-X (RMX52) joint targets, plus the keep-out check.

Shape copy: each RMX52 link points the same way, in the arm plane, as the matching SO-101 link. Both arms are a pan
joint plus three pitch joints; the SO-101 wrist_roll has no RMX52 joint and is dropped. The two zero poses are both an
"L" (upper arm up, forearm and tool forward) but not exactly, so the offsets below come from the two URDFs:

  absolute pitch of link k = sum of pitch joints up to k + zero-pose pitch of link k   (same on both arms)

Link lengths differ (SO-101 0.116 / 0.135 / 0.160 m to the jaw tip, RMX52 0.130 / 0.124 / 0.126 m), so the hand ends
up at a slightly different place; the operator closes that gap by looking at the follower. Self-check: python3 mapping.py
"""
from pathlib import Path

import numpy as np

from kin import Chain

HERE = Path(__file__).resolve().parent
SO_URDF = HERE.parent / 'model' / 'so101.urdf'
RX_URDF = HERE.parents[1] / 'model' / 'waffle.urdf'

LEADER = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex']  # wrist_roll: no RMX52 joint
LEADER_GRIPPER = 'gripper'
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
ARM_GRIPPER = 'gripper_left_joint'

# Calibration knobs. TRIM (rad, added on the RMX52 side) absorbs what the URDFs do not know: leader encoder zero vs its
# URDF zero, servo horn mounting. Measure on the real pair: same shape by eye, read both /joint_states, put the residual
# here. ponytail: the gripper is a two-point linear map; measure the leader trigger's closed/open angles and replace.
TRIM = np.zeros(4)
LEADER_GRIPPER_RANGE = (0.0, 1.5)       # rad, leader jaw closed / open
ARM_GRIPPER_RANGE = (-0.0063, 0.0225)   # m, turtlebot URDF gripper range: the closed stop / srdf open (finger
                                        # position since 2026-11-30; the old -0.010 / 0.0262 shifted by -3.3 mm)
STOW = np.array([0.0, -1.7191, 1.2303, 0.7583])  # rad, waffle.srdf group_state stow

# Keep-out, in base_link (m): any arm frame from joint2 on, or the tool tip, inside a box or below the floor = unsafe.
# Boxes: chassis (base_link collision box 0.266 x 0.266 x 0.094 at x -0.064, to x 0.15 for the front), LiDAR, and the
# Pi camera on the front plate (mesh x 0.048-0.077, |y| < 0.017, top z 0.109, 5 mm margin). The D435 sits on the wrist
# since 2026-12-02 and moves with the arm, so no box covers it.
# ponytail: frame points only, not link volumes (neither the wrist D435 nor the bracket); use the MoveIt planning scene
# if a link body can still hit.
FLOOR_Z = -0.005                        # base_link sits 0.010 above the ground
KEEP_OUT = [((-0.21, -0.145, -1.0), (0.15, 0.145, 0.105)),
            ((-0.05, -0.03, -1.0), (0.01, 0.03, 0.145)),
            ((0.043, -0.022, -1.0), (0.082, 0.022, 0.114))]

_so = Chain(SO_URDF, 'base_link', 'gripper_frame_link')
_rx = Chain(RX_URDF, 'link1', 'end_effector_link')
_rx_body = Chain(RX_URDF, 'base_link', 'end_effector_link')


def _zero_geometry(chain):
    """World axis of each revolute joint and the zero-pose pitch (about +y, + = down) of each pitch-joint link."""
    T, frames = chain.fk(np.zeros(len(chain.names)), all_frames=True)
    axes = [F[:3, :3] @ s[1] for F, s in zip(frames, [s for s in chain.steps if s[1] is not None])]
    pts = [F[:3, 3] for F in frames[1:4]] + [T[:3, 3]]  # pitch joints 2, 3, 4, then the tool tip
    pitch = [np.arctan2(-(b - a)[2], (b - a)[0]) for a, b in zip(pts, pts[1:])]
    return axes, np.array(pitch)


def _derive():
    so_axes, so_pitch = _zero_geometry(_so)
    rx_axes, rx_pitch = _zero_geometry(_rx)
    sign = np.array([np.sign(so_axes[i] @ rx_axes[i]) for i in range(4)])
    assert all(abs(abs(so_axes[i] @ rx_axes[i]) - 1) < 1e-6 for i in range(4)), 'joint axes not parallel'
    assert all(abs(a[1] - 1) < 1e-6 for a in so_axes[1:4] + rx_axes[1:4]), 'pitch joints must turn about +y'
    d = so_pitch - rx_pitch                           # absolute pitch difference per link at zero
    offset = np.concatenate([[0.0], np.diff(d, prepend=0.0)])
    return sign, offset


SIGN, OFFSET = _derive()  # rmx = SIGN * leader + OFFSET + TRIM
ARM_LOW, ARM_HIGH = _rx.lower, _rx.upper


def leader_to_arm(leader):
    """leader: {joint name: rad} with LEADER + LEADER_GRIPPER. Returns (4 arm targets in rad, clipped to the RMX52
    limits; gripper target in m)."""
    q = SIGN * np.array([leader[n] for n in LEADER]) + OFFSET + TRIM
    (g0, g1), (a0, a1) = LEADER_GRIPPER_RANGE, ARM_GRIPPER_RANGE
    s = np.clip((leader[LEADER_GRIPPER] - g0) / (g1 - g0), 0.0, 1.0)
    return np.clip(q, ARM_LOW, ARM_HIGH), a0 + s * (a1 - a0)


def arm_to_leader(arm):
    """Inverse of the arm part (for the sim leader's start pose): RMX52 4 joints -> leader 4 joints, unclipped."""
    return SIGN * (np.asarray(arm) - OFFSET - TRIM)


def leader_pose(arm, margin=0.05):
    """Leader 4 joints to send the real leader to so it looks like the arm at `arm`, kept `margin` rad inside the SO-101
    limits (the SRDF ready wrist, 1.985, maps past the leader's wrist_flex limit). Delta following needs no exact match."""
    return np.clip(arm_to_leader(arm), _so.lower[:4] + margin, _so.upper[:4] - margin)


def is_safe(arm):
    """True if no arm frame from joint2 on, nor the tool tip, is in KEEP_OUT or below FLOOR_Z."""
    T, frames = _rx_body.fk(arm, all_frames=True)
    for p in [F[:3, 3] for F in frames[1:]] + [T[:3, 3]]:
        if p[2] < FLOOR_Z:
            return False
        if any(all(lo[i] <= p[i] <= hi[i] for i in range(3)) for lo, hi in KEEP_OUT):
            return False
    return True


if __name__ == '__main__':
    np.set_printoptions(precision=4, suppress=True)
    print('SIGN', SIGN, 'OFFSET deg', np.degrees(OFFSET))
    rng = np.random.default_rng(0)
    for _ in range(200):  # same link directions and same pan heading on both arms
        ql = rng.uniform(_so.lower[:4], _so.upper[:4])
        qr = SIGN * ql + OFFSET
        _, fs = _so.fk(np.append(ql, 0.0), all_frames=True)
        _, fr = _rx.fk(qr, all_frames=True)
        for a, b in [(1, 2), (2, 3)]:
            u, v = fs[b][:3, 3] - fs[a][:3, 3], fr[b][:3, 3] - fr[a][:3, 3]
            assert np.allclose(u / np.linalg.norm(u), v / np.linalg.norm(v), atol=1e-4)  # URDF rpy 1.5708 rounding
        assert np.allclose(arm_to_leader(qr), ql)
    assert is_safe(STOW), 'stow must pass the keep-out check'
    assert not is_safe([0.0, 1.2, 0.6, 0.6]), 'reaching down into the camera mount must fail'
    assert np.all(np.abs(leader_pose([0.0, -0.446, -1.072, 1.985]) - arm_to_leader([0.0, -0.446, -1.072, 1.985]))[:3] < 1e-9)
    print('stow as leader angles (rad):', arm_to_leader(STOW), '| SO-101 limits', _so.lower[:4], _so.upper[:4])
    print('ok')
