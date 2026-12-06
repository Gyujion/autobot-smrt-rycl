"""Check of parallel.py's stamp alignment: a real side whose messages arrive in 0.3 s Wi-Fi bursts and a sim side on its
own clock (1000 s off) carry the same joint1 ramp; compared at the same moments the error must stay ~0.
    source /opt/ros/lyrical/setup.bash && python3 twin/test_parallel_align.py
"""
import math
import time
from collections import deque
from types import SimpleNamespace as NS

import numpy as np
from builtin_interfaces.msg import Time

import parallel as P

NAMES = P.ARM + [P.GRIPPER] + P.WHEELS


def side():
    s = P.Side.__new__(P.Side)  # no node: messages are fed by hand
    s.joints, s.vel, s.pose, s.forward, s.t_joints, s.t_odom = {}, {}, None, None, 0.0, 0.0
    s.js, s.od, s.im, s.delays, s.offset = deque(), deque(), deque(), deque(), None
    return s


def feed(s, stamp, q, yaw):
    h = NS(stamp=Time(sec=int(stamp), nanosec=int(stamp % 1 * 1e9)))
    s.on_joints(NS(name=NAMES, position=[q, 0, 0, 0, 0, 0, 0], velocity=[0] * 7, header=h))
    s.on_odom(NS(header=h, pose=NS(pose=NS(position=NS(x=q, y=0.0),
                                           orientation=NS(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))),
                 twist=NS(twist=NS(linear=NS(x=0.5), angular=NS(z=0.0)))))


real, sim = side(), side()
start, n = time.time(), 150
pending = [(start + k * 0.01 + 0.29 - (k % 30) * 0.01, k) for k in range(n)]  # real: 0.3 s bursts, fastest 0 ms
k_sim = 0
while pending or k_sim < n:
    now = time.time()
    for item in [p for p in pending if p[0] <= now]:
        pending.remove(item)
        k = item[1]
        feed(real, start + k * 0.01, 0.5 * k * 0.01, 3.1)
    while k_sim < n and start + k_sim * 0.01 <= now:
        feed(sim, start + k_sim * 0.01 - 1000.0, 0.5 * k_sim * 0.01, -3.1)
        k_sim += 1
    time.sleep(0.002)

err = []
for t in np.arange(start + 0.05, start + (n - 5) * 0.01, 0.02):
    a, b = real.at(t), sim.at(t)
    assert a is not None and b is not None, t - start
    err.append(math.degrees(b[0][0] - a[0][0]))
err = np.array(err)
print(f'real offset {real.offset * 1e3:.1f} ms, sim offset {sim.offset - 1000:.4f} s + 1000; '
      f'{len(err)} compared, joint1 error max {np.abs(err).max():.3f} deg')
assert np.abs(err).max() < 0.2, 'stamp alignment broken'
print('ok')
