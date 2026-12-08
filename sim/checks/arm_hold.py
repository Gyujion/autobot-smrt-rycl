"""Arm hold check of the Isaac virtual robot, headless, without ROS: over the virtual OpenCR's PTY (as in grasp.py) the
arm goes to stow and to a level reach, from above and from below, and holds; reports each joint's error (target -
present) and Present Current there. The real robot at stow: joint3 +0.43 deg, -80 mA (measure/, 2026-11-29).

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/checks/arm_hold.py
"""
import math
import os
import struct
import sys
import time
from pathlib import Path

from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'disable_viewport_updates': True})
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402

R = Path(__file__).resolve().parents[2]
TICK = 2 * math.pi / 4096
MA = 2.69  # mA per Present Current unit (XM430)
STOW = [0.0, -1.7191, 1.2303, 0.7583]
REACH = [0.0, 0.7559, -0.0422, -0.7137]  # grasp.py GRASP: the gripper level and out

manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(R / 'sim' / 'exts'))
import carb.settings  # noqa: E402
carb.settings.get_settings().set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0 0')  # baselines without the hidden sag
manager.set_extension_enabled_immediate('waffle.vopencr', True)
omni.usd.get_context().open_stage(str(R / 'sim/scene.usda'))
RenderingManager.set_dt(0.01)
omni.timeline.get_timeline_interface().play()


def run(updates):
    for _ in range(updates):
        app.update()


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


def beat(updates):
    global heartbeat
    for _ in range(max(1, updates // 10)):
        heartbeat = (heartbeat + 1) % 256
        write(19, 'B', heartbeat)
        run(10)


beat(50)
goal = list(read(224, '5i'))


def hold(name, q, offset):
    """Approach q from offset rad away on every joint, hold 3 s, print error and current."""
    for p in ([v + offset for v in q], q):
        goal[:4] = [int(round(v / TICK + 2048)) for v in p]
        write(200, '5i2B', *goal, 1, 0)
        beat(400)
    pos, cur = read(224, '5i'), read(264, '5h')
    err = [(g - p) * math.degrees(TICK) for g, p in zip(goal[:4], pos[:4])]
    print(f'{name:12s} error deg {[round(e, 2) for e in err]}  current mA {[round(c * MA) for c in cur[:4]]}', flush=True)


for name, q in (('stow', STOW), ('reach', REACH)):
    hold(f'{name} from +', q, +0.1)
    hold(f'{name} from -', q, -0.1)
port.closePort()
os._exit(0)  # app.close() can hang after the run
