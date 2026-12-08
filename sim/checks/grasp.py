"""Grasp check of the Isaac virtual robot, headless, without ROS: the virtual OpenCR is driven over its PTY as the
plugin drives it (heartbeat, goals + write flags, gripper Goal Current 80). The arm reaches out level with the gripper
open, a 3 cm, 30 g cube is placed between the fingers on a thin pedestal, the gripper closes and the arm lifts 50 mm.
Reports the finger stop, the gripper current, the lift and how much the cube slips and shakes while held.

  source /opt/ros/lyrical/setup.bash          # dynamixel_sdk (and rclpy for waffle.sensors)
  ~/IsaacSim_venv/bin/python sim/checks/grasp.py
  CUBE_FRICTION=0.3 ~/IsaacSim_venv/bin/python sim/checks/grasp.py

Result 2026-11-30 (friction 0.5): fingers stop at 5.2 mm (contact), current 80 (the cap), lifted 46 mm, drift 0.15 mm
and velocity sd < 0.1 mm/s over 5 s.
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
from isaacsim.core.experimental.prims import XformPrim  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

R = Path(__file__).resolve().parents[2]
CUBE, MASS = 0.03, 0.03  # m, kg
FRICTION = float(os.environ.get('CUBE_FRICTION', '0.5'))
TICK = 2 * math.pi / 4096
# Joint goals from planar IK on the URDF for the gripper centre level at (x, z) in base_footprint: PRE (0.18, 0.173),
# GRASP (0.245, 0.173), LIFT (0.245, 0.223). 23 mm above the intended height: the level reach sags that much.
PRE, GRASP, LIFT = [0.0, 0.4428, 0.6461, -1.0888], [0.0, 0.7559, -0.0422, -0.7137], [0.0, 0.5401, -0.1079, -0.4322]

manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(R / 'sim' / 'exts'))
import carb.settings  # noqa: E402
carb.settings.get_settings().set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0 0')  # baselines without the hidden sag
for ext in ('waffle.vopencr', 'waffle.sensors'):
    manager.set_extension_enabled_immediate(ext, True)
omni.usd.get_context().open_stage(str(R / 'sim/scene.usda'))
stage = omni.usd.get_context().get_stage()
RenderingManager.set_dt(0.01)
LINK5 = str(next(p for p in Usd.PrimRange(stage.GetPrimAtPath('/World/Robot')) if p.GetName() == 'link5').GetPath())
omni.timeline.get_timeline_interface().play()
px = omni.physx.get_physx_interface()


def gripper_centre():
    """World position of the point between the finger pads (link5 frame + 0.126 m; PhysX's rigid body transform is the
    centre of mass, so the frame comes from XformPrim)."""
    p, q = (a.numpy()[0] for a in XformPrim(LINK5).get_world_poses())
    frame = Gf.Matrix4d().SetTransform(Gf.Rotation(Gf.Quatd(*map(float, q))), Gf.Vec3d(*map(float, p)))
    return np.array(frame.Transform(Gf.Vec3d(0.126, 0, 0)))


def place_cube(at):
    mat = UsdShade.Material.Define(stage, '/World/GraspTest/cube_material')
    friction = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    friction.CreateStaticFrictionAttr(FRICTION)
    friction.CreateDynamicFrictionAttr(FRICTION)
    pedestal = UsdGeom.Cube.Define(stage, '/World/GraspTest/pedestal')
    pedestal.CreateSizeAttr(1.0)  # USD's default cube is 2 m: scaled below to the pedestal's size
    top = at[2] - CUBE / 2 - 0.0005
    pedestal.AddTranslateOp().Set(Gf.Vec3d(at[0], at[1], top / 2))
    pedestal.AddScaleOp().Set(Gf.Vec3f(0.025, 0.025, top))  # thin: clear of the fingers
    UsdPhysics.CollisionAPI.Apply(pedestal.GetPrim())
    cube = UsdGeom.Cube.Define(stage, '/World/GraspTest/cube')
    cube.CreateSizeAttr(CUBE)
    cube.AddTranslateOp().Set(Gf.Vec3d(*at))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(MASS)
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')


def cube_pos():
    return np.array(px.get_rigidbody_transformation('/World/GraspTest/cube')['position'], dtype=float)


def run(updates, log=None):
    for _ in range(updates):
        app.update()
        if log is not None:
            log.append(cube_pos())


run(300)  # board power-on and boot
sys.path.append('/usr/lib/python3/dist-packages')  # pyserial, which the Isaac venv lacks, for dynamixel_sdk
from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402
port, ph = PortHandler('/tmp/vopencr'), PacketHandler(2.0)
assert port.openPort() and port.setBaudRate(1000000)
t0 = time.monotonic()
while ph.ping(port, 200)[1] != COMM_SUCCESS:
    assert time.monotonic() - t0 < 90, 'no answer from the virtual OpenCR'
    run(20)
    port.clearPort()
while True:  # drop the answers to the pings queued during boot
    run(30)
    if not port.readPort(4096):
        break
heartbeat = 0


def write(addr, fmt, *values):
    data = list(struct.pack('<' + fmt, *values))
    res, _ = ph.writeTxRx(port, 200, addr, len(data), data)
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)


def read(addr, fmt):
    data, res, _ = ph.readTxRx(port, 200, addr, struct.calcsize('<' + fmt))
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)
    return struct.unpack('<' + fmt, bytes(data))


def beat(updates, log=None):
    """Let the sim run with the SBC's heartbeat (the firmware takes goals only while it is live)."""
    global heartbeat
    for _ in range(max(1, updates // 10)):
        heartbeat = (heartbeat + 1) % 256
        write(19, 'B', heartbeat)
        run(10, log)


goal = []


def arm(q):
    goal[:4] = [int(round(v / TICK + 2048)) for v in q]
    write(200, '5i2B', *goal, 1, 0)


def gripper(opening):
    goal[4] = int(round((opening + 0.0033) / -0.015 / TICK + 2048))  # the plugin's mapping
    write(200, '5i2B', *goal, 0, 1)


def finger():
    return (read(224, '5i')[4] - 2048) * TICK * -0.015 - 0.0033


beat(50)
goal[:] = list(read(224, '5i'))  # start from where the servos are
write(340, 'h', 80)  # gripper Goal Current, as the plugin writes it
write(343, 'B', 1)
write(300, 'i', 20)  # gripper profile acceleration and velocity, as the plugin writes them (an instant close
write(305, 'B', 1)  # knocks the cube askew: one finger lands first and turns it ~26 deg)
write(324, 'i', 200)
write(329, 'B', 1)
gripper(0.015)
arm(PRE)
beat(500)
arm(GRASP)
beat(400)
place_cube(gripper_centre())  # one pose source for the gripper and the cube
beat(100)
c0 = cube_pos()
gripper(-0.0063)
beat(200)
print(f'closed: finger {finger() * 1e3:.1f} mm (contact at {(CUBE / 2 - 0.0098) * 1e3:.1f}), gripper current '
      f'{read(264, "5h")[4]} units (Goal Current 80)', flush=True)
arm(LIFT)
beat(400)
c_lift = cube_pos()
hold = []
beat(500, hold)
hold = np.array(hold)
print(f'friction {FRICTION}: lifted {(c_lift[2] - c0[2]) * 1e3:.1f} mm (arm +50 mm); held 5 s: drift '
      f'{np.round((hold[-1] - hold[0]) * 1e3, 2)} mm, velocity sd {np.round(np.std(np.diff(hold, axis=0) / 0.01, axis=0) * 1e3, 2)} '
      f'mm/s; finger {finger() * 1e3:.1f} mm, current {read(264, "5h")[4]}', flush=True)
port.closePort()
os._exit(0)  # app.close() can hang after the run
