"""Contract check: the official DynamixelSDK (the packet handler the ROS plugin uses) against the virtual OpenCR,
i.e. the unmodified turtlebot3_manipulation firmware on the host HAL, servos in kinematic mode (no simulator).

  native/build.sh
  pip install dynamixel-sdk   # or any ROS dynamixel_sdk package on PYTHONPATH
  python3 tests/test_contract.py
"""
import math
import struct
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from waffle.vopencr.native import Board  # noqa: E402
from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402

ID = 200
RAD_PER_TICK = 2 * math.pi / 4096
START = [0.0, -1.57, 1.37, 0.26, 0.0]
link = str(Path(tempfile.mkdtemp()) / 'vopencr')
board = Board(link, START, kinematic=True)
port, ph = PortHandler(link), PacketHandler(2.0)
assert port.openPort() and port.setBaudRate(1000000)

# boot: setup() initialises the servos and calibrates the gyro (512 samples at 200 Hz) before it answers
t0 = time.monotonic()
while ph.ping(port, ID)[1] != COMM_SUCCESS:
    assert time.monotonic() - t0 < 15, 'no answer after 15 s'
    time.sleep(0.2)  # each ping waits in the USB buffer until the firmware boots and answers it: few, not a flood
    port.clearPort()
print(f'boot {time.monotonic() - t0:.2f} s')
while True:  # the board also answers the pings queued while it booted: drop them until the line is quiet
    time.sleep(0.3)
    if not port.readPort(4096):
        break


def read(addr, n):
    data, res, err = ph.readTxRx(port, ID, addr, n)
    assert res == COMM_SUCCESS and err == 0, ph.getTxRxResult(res)
    return bytes(data)


def write(addr, fmt, *values):
    data = list(struct.pack('<' + fmt, *values))
    res, err = ph.writeTxRx(port, ID, addr, len(data), data)
    assert res == COMM_SUCCESS and err == 0, ph.getTxRxResult(res)


def i32(addr):
    return struct.unpack('<i', read(addr, 4))[0]


hb = 0


def beat(seconds):
    """Plugin write(): heartbeat every controller cycle (50 Hz)."""
    global hb
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        hb = (hb + 1) & 0xFF
        write(19, 'B', hb)
        time.sleep(0.02)


model, res, _ = ph.ping(port, ID)
assert res == COMM_SUCCESS and model == 0x5000, (res, model)
table = read(0, 344)
assert struct.unpack_from('<H', table, 0)[0] == 0x5000 and struct.unpack_from('<I', table, 2)[0] == 3
assert table[16] == 1 and table[148] == 1 and table[15] == 0  # manipulator, wheels found; ROS not connected
assert i32(228) == round(-1.57 / RAD_PER_TICK) + 2048  # joint2 present ticks = power-on pose

# goal writes are ignored until the heartbeat starts changing (on_activate's first set_joint_positions)
write(200, 'i', 2048 + 400)
write(220, 'B', 1)
time.sleep(0.1)
assert i32(224) == 2048 and read(220, 1)[0] == 0
beat(0.1)
assert read(15, 1)[0] == 1

# joint1 0 -> +400 ticks with the plugin's profile (velocity 500, acceleration 100)
write(308, 'IIII', 500, 500, 500, 500)
write(328, 'B', 1)
write(284, 'IIII', 100, 100, 100, 100)
write(304, 'B', 1)
write(200, 'i', 2048 + 400)
write(220, 'B', 1)
beat(0.1)
mid = i32(224)
assert 2048 < mid < 2048 + 400, mid  # still on the way: acceleration-limited
beat(1.0)
assert abs(i32(224) - (2048 + 400)) <= 1, i32(224)

# cmd_vel 0.1 m/s -> goal velocity 0.1 * 1263.63 = 126 units -> present velocity of both wheels
write(150, 'iiiiii', 10, 0, 0, 0, 0, 0)
beat(0.1)
assert struct.unpack('<ii', read(128, 8)) == (126, 126), struct.unpack('<ii', read(128, 8))
gz = struct.unpack('<f', read(68, 4))[0]
assert abs(gz) < 0.01, gz  # straight: no yaw rate through the real IMU path (chip registers -> cIMU -> table)
# heartbeat stops -> after 500 ms the firmware drops the connection and zeroes the wheels
time.sleep(0.6)
assert read(15, 1)[0] == 0 and struct.unpack('<ii', read(128, 8)) == (0, 0)

# byte stuffing both ways: FF FF FD inside the data
write(204, 'BBBB', 0xFF, 0xFF, 0xFD, 0x00)
assert read(204, 4) == b'\xff\xff\xfd\x00'

# IMU re-calibration blocks loop() longer than the SDK waits, then the board answers again
res, _ = ph.write1ByteTxRx(port, ID, 59, 1)
assert res != COMM_SUCCESS
t0 = time.monotonic()
while ph.ping(port, ID)[1] != COMM_SUCCESS:
    assert time.monotonic() - t0 < 10
    port.clearPort()
print(f'IMU re-calibration {time.monotonic() - t0:.2f} s after the timeout')

port.closePort()
board.stop()
print('OK virtual OpenCR contract (unmodified firmware)')
