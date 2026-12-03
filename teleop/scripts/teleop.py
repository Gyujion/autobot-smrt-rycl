"""Leader -> turtlebot arm teleop. Same node for the Isaac leader (sim/run_sim.py) and the real one (leader_real.py):
both publish the SO-101 angles on /leader/joint_states.

  source /opt/ros/lyrical/setup.bash
  python3 teleop.py [--tol 0.1] [--max-vel 1.0] [--record]

Engage gate: the arm stays where it is (stow at start) and gets no command until every mapped leader joint is within
--tol of the arm's /joint_states. Until then the per-joint gap is printed; move the leader until it closes. The arm is
never interpolated toward the leader (the straight joint path can hit the D435 mount). Once engaged the arm follows,
rate-limited to --max-vel; joints whose step would enter the keep-out (mapping.is_safe) hold, the others go on.
Leader silent for 0.5 s, or jumping more than 0.3 rad between two messages -> disengage and hold; to go on, align
again (now against wherever the arm is). The sim leader's Reset button does that alignment.

--record: ros2 bag (mcap) of the topics an imitation-learning dataset needs, in bags/teleop_<time>/, for the whole
run. The arm commands are published only while engaged, so the engaged spans are the demonstrations.
"""
import argparse
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import mapping

parser = argparse.ArgumentParser()
parser.add_argument('--tol', type=float, default=0.1, help='rad, engage when every arm joint gap is below this')
parser.add_argument('--max-vel', type=float, default=1.0, help='rad/s per arm joint')
parser.add_argument('--grip-vel', type=float, default=0.05, help='m/s, gripper finger')
parser.add_argument('--record', action='store_true', help='ros2 bag the learning topics into bags/teleop_<time>/')
args = parser.parse_args()

LOST = 0.5          # s without a leader message -> disengage
JUMP = 0.3          # rad, mapped leader change between two messages -> disengage (sim Reset, IK branch switch, glitch)
HORIZON = 0.1       # s, time_from_start of each one-point trajectory (a few leader periods: smooth, still responsive)
# Observation (camera, follower state), action (arm/gripper commands) and the leader itself. Color JPEG only (the
# robot encodes it, compressed_image_transport): raw images over the robot's Wi-Fi starve /joint_states.
RECORD_TOPICS = ['/joint_states', '/leader/joint_states', '/arm_controller/joint_trajectory',
                 '/gripper_controller/joint_trajectory', '/camera/wrist/color/image_raw/compressed', '/camera/wrist/color/camera_info',
                 '/tf', '/tf_static']


class Teleop:
    def __init__(self, node):
        self.node, self.log = node, node.get_logger()
        self.arm_pub = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
        self.grip_pub = node.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 1)
        node.create_subscription(JointState, 'joint_states', self.on_arm, 10)
        node.create_subscription(JointState, 'leader/joint_states', self.on_leader, 10)
        node.create_timer(0.1, self.watchdog)
        self.arm = None                       # follower arm + gripper from /joint_states
        self.cmd = None                       # last sent (4 arm, gripper); None = not engaged
        self.t_leader, self.t_print, self.t_unsafe = 0.0, 0.0, 0.0
        self.prev = None                      # previous mapped leader arm target

    def on_arm(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(n in q for n in mapping.ARM + [mapping.ARM_GRIPPER]):
            self.arm = np.array([q[n] for n in mapping.ARM + [mapping.ARM_GRIPPER]])

    def on_leader(self, msg):
        q = dict(zip(msg.name, msg.position))
        if not all(n in q for n in mapping.LEADER + [mapping.LEADER_GRIPPER]):
            return
        now = time.monotonic()
        dt, self.t_leader = min(now - self.t_leader, 0.1), now
        arm, grip = mapping.leader_to_arm(q)
        jump, self.prev = self.prev is not None and np.abs(arm - self.prev).max() > JUMP, arm
        if self.cmd is not None and jump:  # never chase a leader that teleported: the arm would cut straight across
            self.cmd = None
            self.log.warning('leader jumped: disengaged, arm holds. Align again to continue.')
        if self.cmd is None:
            self.align(arm, grip, now)
            return
        step = args.max_vel * dt
        new_arm = self.cmd[:4] + np.clip(arm - self.cmd[:4], -step, step)
        new_grip = self.cmd[4] + np.clip(grip - self.cmd[4], -args.grip_vel * dt, args.grip_vel * dt)
        if not mapping.is_safe(new_arm):
            # Slide along the keep-out boundary instead of freezing: keep each joint's step only if it stays safe
            # (e.g. pan can still swing the hand out sideways while the reach toward the camera is refused).
            # ponytail: greedy, joint order 1..4; a planner would find more ways out.
            new_arm = self.cmd[:4].copy()
            for i in range(4):
                trial = new_arm.copy()
                trial[i] = self.cmd[i] + np.clip(arm[i] - self.cmd[i], -step, step)
                if mapping.is_safe(trial):
                    new_arm = trial
            if now - self.t_unsafe > 1.0:
                self.t_unsafe = now
                self.log.warning('target in keep-out (chassis / camera / floor): holding the blocked joints')
        self.cmd = np.append(new_arm, new_grip)
        self.send()

    def align(self, arm, grip, now):
        if self.arm is None:
            if now - self.t_print > 2.0:
                self.t_print = now
                self.log.info('waiting for /joint_states with joint1-4 (is the bringup up?)')
            return
        gap = arm - self.arm[:4]
        if np.all(np.abs(gap) < args.tol) and mapping.is_safe(arm):
            self.cmd = self.arm.copy()       # start from where the arm is; the rate limit closes the rest
            self.log.info('engaged: arm follows the leader')
        elif now - self.t_print > 0.5:
            self.t_print = now
            cells = '  '.join(f'{n} {g:+.2f}' for n, g in zip(mapping.ARM, gap))
            self.log.info(f'align leader to arm (gap rad, tol {args.tol}): {cells}')

    def send(self):
        t = Duration(sec=0, nanosec=int(HORIZON * 1e9))
        self.arm_pub.publish(JointTrajectory(joint_names=mapping.ARM, points=[
            JointTrajectoryPoint(positions=self.cmd[:4].tolist(), time_from_start=t)]))
        self.grip_pub.publish(JointTrajectory(joint_names=[mapping.ARM_GRIPPER], points=[
            JointTrajectoryPoint(positions=[float(self.cmd[4])], time_from_start=t)]))

    def watchdog(self):
        if self.cmd is not None and time.monotonic() - self.t_leader > LOST:
            self.cmd = None
            self.log.warning('leader lost: disengaged, arm holds. Align again to continue.')


bag = None
if args.record:
    out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('teleop_%Y%m%d_%H%M%S')
    out.parent.mkdir(exist_ok=True)
    # own process group: the terminal's Ctrl-C does not reach it, so it is stopped below and closes the bag cleanly
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(out), '--topics', *RECORD_TOPICS],
                           start_new_session=True)

rclpy.init()
node = rclpy.create_node('leader_teleop')
Teleop(node)
if bag is not None:
    node.get_logger().info(f'recording {len(RECORD_TOPICS)} topics to {out}')
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    if bag is not None:
        bag.send_signal(signal.SIGINT)
        bag.wait(timeout=10)
    node.destroy_node()
    rclpy.try_shutdown()
