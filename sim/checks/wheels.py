"""Wheel check of the Isaac virtual robot, headless, without the ROS stack (dynamixel_sdk on the virtual OpenCR's PTY).
The arm reaches out and back (the robot should stand still), then a 0.1 m/s twist for 3 s: the left wheel's speed
every 10 ms after the write, its peak, and the distance driven. LIFT=1 holds the robot 5 cm up with a fixed joint,
as the real wheel runs were done (measure/: half speed 66-81 ms after the cmd_vel stamp, ~35 ms of it before the
board; no overshoot).

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/checks/wheels.py
  LIFT=1 ~/IsaacSim_venv/bin/python sim/checks/wheels.py
  SCENE=sim/on_the_box.usda ~/IsaacSim_venv/bin/python sim/checks/wheels.py
"""
import math
import os
import struct
import sys
import time
from pathlib import Path

from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'disable_viewport_updates': True})
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.physx  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

R = str(Path(__file__).resolve().parents[2])
LIFT = os.environ.get('LIFT') == '1'
m = omni.kit.app.get_app().get_extension_manager()
m.add_path(f'{R}/sim/exts')
import carb.settings  # noqa: E402
carb.settings.get_settings().set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0 0')  # baselines without the hidden sag
for e in ('waffle.vopencr', 'waffle.sensors'):
    m.set_extension_enabled_immediate(e, True)
SCENE = os.environ.get('SCENE', f'{R}/sim/scene.usda')
omni.usd.get_context().open_stage(SCENE)
stage = omni.usd.get_context().get_stage()
RenderingManager.set_dt(0.01)
base = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))  # base_footprint
if LIFT:
    robot = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Robot'))
    op = next(o for o in robot.GetOrderedXformOps() if o.GetOpName() == 'xformOp:translate')
    op.Set(op.Get() + Gf.Vec3d(0, 0, 0.05))
    fj = UsdPhysics.FixedJoint.Define(stage, '/World/lift_joint')
    fj.CreateBody1Rel().SetTargets([base.GetPath()])
    p0 = UsdGeom.XformCache().GetLocalToWorldTransform(base).ExtractTranslation()
    fj.CreateLocalPos0Attr(Gf.Vec3f(*p0))
tl = omni.timeline.get_timeline_interface()
tl.play()
px = omni.physx.get_physx_interface()


def com():
    return np.array(px.get_rigidbody_transformation(str(base.GetPath()))['position'], dtype=float)


def run(n):
    for _ in range(n):
        app.update()


run(300)
sys.path.append('/usr/lib/python3/dist-packages')
from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402
port, ph = PortHandler('/tmp/vopencr'), PacketHandler(2.0)
assert port.openPort() and port.setBaudRate(1000000)
t0 = time.monotonic()
while ph.ping(port, 200)[1] != COMM_SUCCESS:
    assert time.monotonic() - t0 < 90, 'no board'
    run(20)
    port.clearPort()
while True:
    run(30)
    if not port.readPort(4096):
        break
hb = 0


def write(addr, fmt, *v):
    data = list(struct.pack('<' + fmt, *v))
    res, _ = ph.writeTxRx(port, 200, addr, len(data), data)
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)


def read(addr, fmt):
    data, res, _ = ph.readTxRx(port, 200, addr, struct.calcsize('<' + fmt))
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)
    return struct.unpack('<' + fmt, bytes(data))


def beat(n, trace=None):
    global hb
    for i in range(n):
        if i % 10 == 0:
            hb = (hb + 1) % 256
            write(19, 'B', hb)
        run(1)
        if trace is not None:
            trace.append(read(128, '2i')[0] * 0.229 * 2 * math.pi / 60)


TICK = 2 * math.pi / 4096
beat(50)
goal = list(read(224, '5i'))
c_start, w_start = com(), read(136, '2i')
for q in ([0.0, 0.4428, 0.6461, -1.0888], [0.0, -1.7191, 1.2303, 0.7583]):  # reach out and back to stow
    goal[:4] = [int(round(v / TICK + 2048)) for v in q]
    write(200, '5i2B', *goal, 1, 0)
    beat(500)
c_arm, w_arm = com(), read(136, '2i')
print(f"{Path(SCENE).name} {'lifted' if LIFT else ''}: arm out and back: body moved {np.round((c_arm - c_start) * 1e3, 1)} mm, "
      f"wheel ticks {np.subtract(w_arm, w_start)}", flush=True)
trace = []
write(150, '6i', 10, 0, 0, 0, 0, 0)  # 0.1 m/s
beat(300, trace)
write(150, '6i', 0, 0, 0, 0, 0, 0)
beat(200)
c_end = com()
target = 0.1 / 0.033
v = np.array(trace)
half = int(np.argmax(np.abs(v) > 0.5 * target)) * 10
print(f"step 0.1 m/s: wheel speed every 10 ms {np.round(v[:14], 2).tolist()} (target {target:.2f}), half at {half} ms "
      f"after the write, mean of the last second {np.abs(v[-100:]).mean() / target:.3f} of the target; "
      f"body travel {np.linalg.norm((c_end - c_arm)[:2]) * 1e3:.0f} mm (3 s at 0.1 m/s = 300); peak {np.abs(v).max() / target:.3f} of the target at {int(np.argmax(np.abs(v))) * 10} ms", flush=True)
port.closePort()
os._exit(0)
