"""Serial-chain kinematics from a URDF (numpy only): forward kinematics and damped least-squares IK.

Used by the sim leader (gizmo target -> SO-101 joint angles) and by the offset check in mapping.py.
"""
import xml.etree.ElementTree as ET

import numpy as np


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, q):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k @ k


class Chain:
    """Joints from base_link to tip_link. Fixed joints are folded in; only revolute joints are variables."""

    def __init__(self, urdf_path, base_link, tip_link):
        joints = {j.find('child').get('link'): j for j in ET.parse(urdf_path).getroot().findall('joint')}
        path, link = [], tip_link
        while link != base_link:
            j = joints[link]
            path.append(j)
            link = j.find('parent').get('link')
        self.steps = []  # (origin 4x4, axis or None, name, lower, upper)
        for j in reversed(path):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            if j.get('type') == 'revolute':
                lim = j.find('limit')
                axis = np.array([float(v) for v in j.find('axis').get('xyz').split()])
                self.steps.append((T, axis / np.linalg.norm(axis), j.get('name'),
                                   float(lim.get('lower')), float(lim.get('upper'))))
            else:
                self.steps.append((T, None, j.get('name'), 0.0, 0.0))
        self.names = [s[2] for s in self.steps if s[1] is not None]
        self.lower = np.array([s[3] for s in self.steps if s[1] is not None])
        self.upper = np.array([s[4] for s in self.steps if s[1] is not None])

    def fk(self, q, all_frames=False):
        """Tip pose (4x4) in base_link; all_frames=True returns the pose after each revolute joint too."""
        T, i, frames = np.eye(4), 0, []
        for origin, axis, *_ in self.steps:
            T = T @ origin
            if axis is not None:
                R = np.eye(4)
                R[:3, :3] = _axis_angle(axis, q[i])
                T = T @ R
                i += 1
                frames.append(T.copy())
        return (T, frames) if all_frames else T

    def ik(self, q0, target_pos, target_dir=None, axis=0, iters=50, damping=0.05, w_rot=0.1):
        """Damped least squares toward target_pos (3,), and optionally toward target_dir (3,) for the tip frame's
        column `axis` (the tool pointing axis).

        5-DOF arms cannot reach every 6-D pose, so orientation is only the pointing direction, weighted low.
        Joint limits are enforced by clipping each step. Clipping can trap the solve in a wrong branch (e.g. after the
        target went out of reach with two joints on their limits), so if the warm start leaves a position error above
        1 cm, the solve is repeated from the middle of the joint ranges and the better result is kept.
        """
        q = self._dls(q0, target_pos, target_dir, axis, iters, damping, w_rot)
        if np.linalg.norm(self.fk(q)[:3, 3] - target_pos) > 0.01:
            q2 = self._dls((self.lower + self.upper) / 2, target_pos, target_dir, axis, 2 * iters, damping, w_rot)
            cost = lambda x: np.linalg.norm(self.fk(x)[:3, 3] - target_pos)  # noqa: E731
            if cost(q2) < cost(q) - 1e-3:
                q = q2
        return q

    def _dls(self, q0, target_pos, target_dir, axis, iters, damping, w_rot):
        q = np.array(q0, dtype=float)
        for _ in range(iters):
            T = self.fk(q)
            err = [target_pos - T[:3, 3]]
            if target_dir is not None:
                err.append(w_rot * np.cross(T[:3, axis], target_dir))
            e = np.concatenate(err)
            if np.linalg.norm(e) < 1e-5:
                break
            J = self.jacobian(q, target_dir is not None, axis, w_rot)
            q += J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(len(e)), e)
            q = np.clip(q, self.lower, self.upper)
        return q

    def jacobian(self, q, with_rot=False, axis=0, w_rot=0.1):
        T, frames = self.fk(q, all_frames=True)
        p = T[:3, 3]
        cols = []
        axes = [s[1] for s in self.steps if s[1] is not None]
        for F, a in zip(frames, axes):
            w = F[:3, :3] @ a
            c = [np.cross(w, p - F[:3, 3])]
            if with_rot:
                c.append(w_rot * np.cross(w, T[:3, axis]))  # d(tool axis)/dq = w x axis
            cols.append(np.concatenate(c))
        return np.array(cols).T
