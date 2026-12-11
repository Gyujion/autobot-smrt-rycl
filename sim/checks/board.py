"""Board check of the Isaac virtual robot, headless, without the ROS stack (dynamixel_sdk on the virtual OpenCR's PTY):
Stop -> Play keeps the goals ros2_control sent and the wheels' multi-turn counts; joint torque off (control item 199)
frees the arm and zeroes the current, torque on holds again.

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/checks/board.py

Result 2026-11-30: after Play the arm returns to the goal [0.5, -1.0, 0.8, 0.3] (0.5, -0.994, 0.828, 0.308), wheel
ticks within 2 (0.18 deg); torque off: currents 0, joint3 sags to its limit in 3 s, joint1 stays.
"""
import math
from pathlib import Path
import struct
import time

import os
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'disable_viewport_updates': True})
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402

R = str(Path(__file__).resolve().parents[2])
m = omni.kit.app.get_app().get_extension_manager()
m.add_path(f'{R}/sim/exts')
import carb.settings  # noqa: E402
carb.settings.get_settings().set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0 0')  # baselines without the hidden sag
for e in ('waffle.vopencr', 'waffle.sensors'):
    m.set_extension_enabled_immediate(e, True)
omni.usd.get_context().open_stage(f'{R}/sim/scene.usda')
RenderingManager.set_dt(0.01)
tl = omni.timeline.get_timeline_interface()
tl.play()

def run(updates):
    for _ in range(updates):
        app.update()


run(300)  # board power-on and firmware boot (boot runs on the steady clock until the first physics time)
import sys  # noqa: E402
sys.path.append('/usr/lib/python3/dist-packages')  # pyserial for dynamixel_sdk
from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402
port, ph = PortHandler('/tmp/vopencr'), PacketHandler(2.0)
assert port.openPort() and port.setBaudRate(1000000)
t0 = time.monotonic()
while ph.ping(port, 200)[1] != COMM_SUCCESS:
    assert time.monotonic() - t0 < 60, 'no board'
    run(20)
    port.clearPort()
while True:
    run(30)
    if not port.readPort(4096):
        break
hb = 0


def write(addr, fmt, *v):
    global hb
    data = list(struct.pack('<' + fmt, *v))
    res, err = ph.writeTxRx(port, 200, addr, len(data), data)
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)


def read(addr, fmt):
    n = struct.calcsize('<' + fmt)
    data, res, err = ph.readTxRx(port, 200, addr, n)
    assert res == COMM_SUCCESS, ph.getTxRxResult(res)
    return struct.unpack('<' + fmt, bytes(data))


def beat(updates):
    global hb
    for _ in range(updates // 10):
        hb = (hb + 1) % 256
        write(19, 'B', hb)
        run(10)


def joints():
    return [round((t - 2048) * 2 * math.pi / 4096, 3) for t in read(224, '5i')[:4]]


P = [0.5, -1.0, 0.8, 0.3]
goal = [int(round(q / (2 * math.pi / 4096) + 2048)) for q in P] + [read(224, '5i')[4]]
beat(50)  # the firmware takes goals only while the SBC's heartbeat is live
write(200, '5i2B', *goal, 1, 0)
beat(500)
print('A2 before Stop: joints', joints(), 'goal', P, flush=True)
write(150, '6i', 10, 0, 0, 0, 0, 0)  # 0.1 m/s
beat(200)
write(150, '6i', 0, 0, 0, 0, 0, 0)
beat(100)
w1 = read(136, '2i')
tl.stop()
run(5)
tl.play()
run(20)
print('A2 right after Play: joints', joints(), flush=True)
beat(500)
w2 = read(136, '2i')
print('A2 after Play + 5 s: joints', joints(), '| wheel ticks before', w1, 'after', w2, flush=True)

write(199, 'B', 0)  # joint torque off
beat(300)
print('A1 torque off 3 s: joints', joints(), 'current', read(264, '5h')[:4], flush=True)
write(199, 'B', 1)
beat(100)
j_on = joints()
beat(300)
print('A1 torque on again: joints', j_on, '-> 3 s later', joints(), flush=True)
port.closePort()
os._exit(0)  # app.close() can hang here; the run is over
