"""Real SO-101 leader -> /leader/joint_states (the topic sim/run_sim.py publishes in Isaac). Torque off, hand-moved.

Talks to the STS3215 servos with scservo_sdk (pip ftservo-python-sdk) directly: torque off, present position only, so no
calibration file is needed. Angle convention is the one the SO-101 URDF limits were measured with:
rad = (raw - 2048) * 2 pi / 4096.

  source /opt/ros/lyrical/setup.bash
  python3 leader_real.py [--port /dev/ws-servo-board-leader]
"""
import argparse
import sys
import time

import numpy as np
import rclpy
from scservo_sdk import PortHandler, sms_sts
from sensor_msgs.msg import JointState

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']  # servo ID 1..6
# Per-servo direction knob: -1 if a leader joint reads opposite to the SO-101 URDF (check against sim/run_sim.py: same
# shape, same sign). Same build as the follower, so all +1 until measured otherwise.
SIGN = {1: +1, 2: +1, 3: +1, 4: +1, 5: +1, 6: +1}
RATE = 50.0  # Hz
IDS = [1, 2, 3, 4, 5, 6]
ADDR_TORQUE_ENABLE = 40  # STS3215 control table
POSITION_MIN, POSITION_MAX = 0, 4095

parser = argparse.ArgumentParser()
parser.add_argument('--port', default='/dev/ws-servo-board-leader')
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node('so101_leader')
pub = node.create_publisher(JointState, 'leader/joint_states', 10)
last = {}
port = PortHandler(args.port)
if not port.openPort():  # scservo_sdk default 1 Mbps = STS3215 default
    sys.exit(f'cannot open {args.port}')
servo = sms_sts(port)
for i in IDS:
    servo.write1ByteTxRx(i, ADDR_TORQUE_ENABLE, 0)
print('leader torque off: move it by hand. Ctrl-C to stop.')
try:
    while rclpy.ok():
        t0 = time.monotonic()
        for i in IDS:
            raw = servo.ReadPos(i)[0]
            if POSITION_MIN <= raw <= POSITION_MAX:  # a silent servo returns out-of-range: keep the last value
                last[i] = SIGN[i] * float((raw - 2048) * 2 * np.pi / 4096)
        if len(last) == len(IDS):
            msg = JointState(name=NAMES, position=[last[i] for i in IDS])
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
        time.sleep(max(0.0, 1.0 / RATE - (time.monotonic() - t0)))
except KeyboardInterrupt:
    pass
finally:
    port.closePort()
node.destroy_node()
rclpy.try_shutdown()
