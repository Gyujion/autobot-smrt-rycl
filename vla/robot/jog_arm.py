#!/usr/bin/env python3
"""jog_arm.py : 키보드 관절 조그 + 자세 저장 (TurtleBot3 + OpenMANIPULATOR-X)
- teleop과 달리 '측정값'이 아니라 '내부 목표값'에 더해서 절대 목표를 보냄 → 처짐이 쌓이지 않음
- 시작할 때 한 번만 /joint_states로 목표값 초기화
실행(로봇, bringup 켜진 상태): python3 ~/jog_arm.py
키: q/a joint1 +/-  w/s joint2  e/d joint3  r/f joint4  t/g 그리퍼(+열림 추정)
    z/x 스텝 작게/크게   o 현재 목표 자세 저장(이름 입력)   p 출력   Ctrl+C 종료
"""
import os, sys, time, select, termios, tty, threading, yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
M = 0.03  # URDF 한계 안쪽 여유(rad)
# 12/1 로봇 URDF와 develop(f48b5ca) URDF·joint_limits.yaml의 교집합. joint4 하한 -1.5, 그리퍼 -0.0063(닫힘)
LIM = {'joint1': (-2.827 + M, 2.827 - M), 'joint2': (-1.791 + M, 1.571 - M),
       'joint3': (-1.080 + M, 1.382 - M), 'joint4': (-1.500 + M, 2.042 - M),
       GRIP: (-0.0063, 0.019)}
KEYS = {'q': ('joint1', +1), 'a': ('joint1', -1), 'w': ('joint2', +1), 's': ('joint2', -1),
        'e': ('joint3', +1), 'd': ('joint3', -1), 'r': ('joint4', +1), 'f': ('joint4', -1),
        't': (GRIP, +1), 'g': (GRIP, -1)}
STEPS = [0.01, 0.03, 0.08]   # rad
GRIP_STEP = 0.002            # m
POSE_FILE = os.path.expanduser('~/autobot_poses.yaml')


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class Jog(Node):
    def __init__(self):
        super().__init__('jog_arm')
        self.meas = {}
        self.create_subscription(JointState, '/joint_states', self.cb, 10)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')

    def cb(self, m):
        for n, p in zip(m.name, m.position):
            self.meas[n] = p

    def send(self, client, names, pos, sec):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in pos]
        pt.time_from_start = dur(sec)
        g.trajectory.points = [pt]
        client.send_goal_async(g)


def getkey(timeout=0.1):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if r else None


def save_pose(tgt):
    name = input('\n저장할 자세 이름 (예: ready, p1_pre_grasp, p1_grasp, p1_lift): ').strip()
    if not name:
        print('취소'); return
    data = {}
    if os.path.exists(POSE_FILE):
        with open(POSE_FILE) as f:
            data = yaml.safe_load(f) or {}
    data[name] = {k: round(float(v), 4) for k, v in tgt.items()}
    with open(POSE_FILE, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f'저장: {name} → {POSE_FILE}')


def main():
    rclpy.init()
    node = Jog()
    ex = MultiThreadedExecutor(); ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    t0 = time.time()
    while not all(k in node.meas for k in ARM + [GRIP]):
        if time.time() - t0 > 10:
            print('/joint_states 없음: bringup, ROS_DOMAIN_ID 확인'); return
        time.sleep(0.1)
    for c, n in ((node.arm, 'arm'), (node.grip, 'gripper')):
        if not c.wait_for_server(timeout_sec=5):
            print(f'{n} 액션 서버 없음'); return

    tgt = {k: node.meas[k] for k in ARM + [GRIP]}   # 초기화는 1회만
    si = 1
    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            k = getkey()
            if k is None:
                continue
            if k in KEYS:
                j, s = KEYS[k]
                step = GRIP_STEP if j == GRIP else STEPS[si]
                lo, hi = LIM[j]
                new = tgt[j] + s * step
                if not lo <= new <= hi:
                    print(f'\n거부: {j} {new:+.3f} 범위({lo:+.3f}~{hi:+.3f}) 밖'); continue
                tgt[j] = new
                if j == GRIP:
                    node.send(node.grip, [GRIP], [tgt[GRIP]], 0.5)
                else:
                    node.send(node.arm, ARM, [tgt[a] for a in ARM], 0.3)
            elif k == 'z':
                si = max(0, si - 1)
            elif k == 'x':
                si = min(len(STEPS) - 1, si + 1)
            elif k == 'o':
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
                save_pose(tgt)
                tty.setcbreak(sys.stdin.fileno())
            elif k == 'p':
                print()
            line = ' '.join(f'{j[-1] if j != GRIP else "g"}:{tgt[j]:+.3f}({node.meas.get(j, 0):+.3f})'
                            for j in ARM + [GRIP])
            print(f'\rstep {STEPS[si]:.2f} | 목표(측정) {line}   ', end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print('\n종료(팔은 마지막 목표 자세 유지)')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
