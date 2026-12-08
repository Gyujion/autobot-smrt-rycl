"""Real SO-101 leader -> /leader/joint_states (the topic sim/run_sim.py publishes in Isaac). Torque off, hand-moved.

Can also be sent to a pose: /leader/goto (JointState, leader joint names, rad) turns those servos' torque on and moves
them slowly there (vla/robot/teleop_episode.py sends the SRDF ready pose); /leader/free (std_msgs/Empty) turns all
torque off again. Hold the leader before freeing it, or it falls under gravity.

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
from std_msgs.msg import Empty

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']  # servo ID 1..6
# Per-servo direction knob: -1 if a leader joint reads opposite to the SO-101 URDF (check against sim/run_sim.py: same
# shape, same sign). Same build as the follower, so all +1 until measured otherwise.
SIGN = {1: +1, 2: +1, 3: +1, 4: +1, 5: +1, 6: +1}
RATE = 50.0  # Hz
IDS = [1, 2, 3, 4, 5, 6]
ADDR_TORQUE_ENABLE = 40  # STS3215 control table
GOTO_SPEED, GOTO_ACC = 400, 20  # steps/s (~0.6 rad/s), x100 steps/s^2; ready from anywhere in ~3 s
POSITION_MIN, POSITION_MAX = 0, 4095

parser = argparse.ArgumentParser()
parser.add_argument('--port', default='/dev/ws-servo-board-leader')
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node('so101_leader')
pub = node.create_publisher(JointState, 'leader/joint_states', 10)
last = {}
todo = []   # goto/free requests, run in the read loop so only one thread talks to the bus
node.create_subscription(JointState, 'leader/goto', lambda m: todo.append(('goto', dict(zip(m.name, m.position)))), 10)
node.create_subscription(Empty, 'leader/free', lambda m: todo.append(('free', None)), 10)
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
        rclpy.spin_once(node, timeout_sec=0)
        while todo:
            kind, goal = todo.pop(0)
            for i, n in zip(IDS, NAMES):
                if kind == 'free':
                    servo.write1ByteTxRx(i, ADDR_TORQUE_ENABLE, 0)
                elif n in goal and i in last:
                    raw = int(round(SIGN[i] * goal[n] * 4096 / (2 * np.pi) + 2048))
                    here = int(round(SIGN[i] * last[i] * 4096 / (2 * np.pi) + 2048))
                    servo.WritePosEx(i, here, GOTO_SPEED, GOTO_ACC)   # goal = here first: torque on must not jump
                    servo.write1ByteTxRx(i, ADDR_TORQUE_ENABLE, 1)
                    servo.WritePosEx(i, min(max(raw, POSITION_MIN), POSITION_MAX), GOTO_SPEED, GOTO_ACC)
            print('leader torque off: move it by hand.' if kind == 'free' else f'leader going to {goal}', flush=True)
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
    for i in IDS:   # never leave the leader stiff
        servo.write1ByteTxRx(i, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
node.destroy_node()
rclpy.try_shutdown()
