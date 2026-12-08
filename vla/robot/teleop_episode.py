#!/usr/bin/env python3
"""teleop_episode.py : 실물 SO-101 리더 teleop으로 SmolVLA 시범을 회차 단위로 녹화한다. 출력은 demo_pick 과 같은
<out>/meta.jsonl + <out>/<episode>/ (bag) 이라 bag2lerobot.py 가 시뮬 시범과 함께 변환한다(--demos 시뮬 teleop).

시작 조건을 미션 실행과 같게 맞춘다: 팔 SRDF ready, 그리퍼 열림(0.0225), 종이팩은 base 앞 x 0.20~0.24 m.
그래서 리더 → teleop.py 사이에 문(gate)을 둔다. teleop.py 는 /leader_gated/joint_states 를 듣게 띄우고,
이 스크립트가 /leader/joint_states 를 회차 중에만 넘긴다. 문을 닫으면 teleop.py 는 0.5 s 뒤 연결을 끊고(leader lost),
그동안 이 스크립트가 팔을 ready 로 옮기고 그리퍼를 연다.

teleop.py 는 변화량 추종이라 리더와 팔 모양이 같을 필요가 없다. 그래도 리더도 ready 모양으로 보내(/leader/goto,
leader_real.py 가 torque 를 켜고 옮김) 사람이 같은 감각으로 시작하게 한다.

한 회차:
  Enter  → 문 닫힘, 팔 ready·그리퍼 열기, 리더도 ready 모양으로 (팔을 먼저 리더로 종이팩 위쪽 빈 곳에 두면 안전)
         → 종이팩을 표시한 자리에 놓고 리더를 손으로 잡음 → Enter → 리더 torque off, 문 열림, 녹화 시작
         → 문이 열리면 teleop 이 바로 연결(engaged) = 에피소드 시작(/autobot/episode)
         → 잡고 들어 1~2 s 유지 → s(성공) 또는 f(실패) + Enter = 녹화 끝
         → 리더로 종이팩을 내려놓음 → 다음 회차 Enter. q + Enter = 끝
10 s 넘거나 끝에 그리퍼 전류가 0.1 A 미만(vla_node 가 빈손으로 판정)이면 s 를 눌러도 fail 로 기록해 학습에서 빠진다.

터미널 (모두 로봇과 같은 ROS_DOMAIN_ID, 같은 Fast DDS profile):
  1) Pi : bringup (팀이 띄움)
  2) PC : teleop/.venv/bin/python teleop/scripts/leader_real.py
  3) PC : python3 teleop/scripts/teleop.py --max-vel 0.5 --ros-args -r leader/joint_states:=leader_gated/joint_states
  4) PC : python3 vla/robot/teleop_episode.py --pose upright --out ~/autobot_data/teleop_carton
"""
import argparse, datetime, json, os, shutil, signal, subprocess, sys, threading, time, xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(REPO, 'teleop', 'scripts'))
import mapping   # noqa: E402  관절 이름, 충돌 금지 영역(is_safe)

ARM, GRIP = mapping.ARM, mapping.ARM_GRIPPER
READY = [float(ET.parse(os.path.join(REPO, 'model', 'waffle.srdf')).find(
    f"group_state[@name='ready']/joint[@name='{j}']").get('value')) for j in ARM]
GRIP_OPEN = 0.0225   # 상한 0.0229 바로 아래: 실물 그리퍼가 0.022908로 읽혀 controller 가 한계 초과 에러를 계속 냄(12-05)
MAX_S = 10.0         # vla_node --steps 150(15 Hz) 안에 끝나야 실행 때 따라 할 수 있음
HELD_A = 0.1         # vla_node 성공 판정과 같음: 쥔 뒤 그리퍼 전류 ≥ 0.1 A(물체에 막혀 멈춤)
TOPICS = ['/joint_states', '/tf',
          '/tf_static', '/autobot/episode', '/leader/joint_states', '/leader_gated/joint_states', '/arm_controller/joint_trajectory',
          '/gripper_controller/joint_trajectory']   # depth·raw 영상은 빼: Pi Wi-Fi 로 받으면 /joint_states 가 밀림


class Gate(Node):
    def __init__(self):
        super().__init__('teleop_episode')
        self.open, self.joints, self.engaged_t = False, {}, None
        self.fwd = self.create_publisher(JointState, '/leader_gated/joint_states', 10)
        self.create_subscription(JointState, '/leader/joint_states', lambda m: self.open and self.fwd.publish(m), 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.current = None
        self.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', self.on_cmd, 10)
        self.pub_ep = self.create_publisher(String, '/autobot/episode',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.meta = None
        self.leader_goto = self.create_publisher(JointState, '/leader/goto', 10)
        self.leader_free = self.create_publisher(Empty, '/leader/free', 10)

    def on_js(self, m):
        self.joints.update(zip(m.name, m.position))
        if GRIP in m.name and len(m.effort) == len(m.name):
            self.current = m.effort[m.name.index(GRIP)]

    def on_cmd(self, _):   # teleop.py 는 연결(engaged)된 동안에만 명령을 보냄 → 문을 연 뒤 첫 명령 = 시작
        if self.open and self.engaged_t is None and self.meta is not None:
            self.engaged_t = time.monotonic()
            self.pub_ep.publish(String(data=json.dumps(self.meta, ensure_ascii=False)))
            print('  engaged: 에피소드 시작. 잡고 들어 유지한 뒤 s 또는 f + Enter', flush=True)

    def q(self):
        return [self.joints.get(j) for j in ARM]

    def move(self, client, names, pos, sec):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = names
        g.trajectory.points = [JointTrajectoryPoint(positions=pos, time_from_start=Duration(sec=int(sec), nanosec=int(sec % 1 * 1e9)))]
        h = client.send_goal_async(g)
        while not h.done(): time.sleep(0.02)
        if not h.result().accepted:
            return False
        r = h.result().get_result_async()
        while not r.done(): time.sleep(0.02)
        return r.result().result.error_code == 0


def die(msg):
    print(msg, flush=True); os._exit(1)   # rclpy 스레드가 돌고 있어 sys.exit 은 abort 로 끝남


def path_safe(a, b, n=20):
    """관절 공간 직선 a→b 위 자세가 모두 충돌 금지 영역 밖인지(teleop.py 와 같은 검사)"""
    return all(mapping.is_safe(np.asarray(a) + s * (np.asarray(b) - np.asarray(a))) for s in np.linspace(0, 1, n))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='~/autobot_data/teleop_carton')
    ap.add_argument('--item', default='carton', help='명령문 "pick up the {item}" (vla_node 와 같은 이름)')
    ap.add_argument('--pose', choices=['upright', 'lying'], default='upright')
    ap.add_argument('--cond', default='normal', help='조명·배경 등 조건 메모')
    ap.add_argument('--camera', default='/camera/wrist', help='D435 topic 앞부분. feat/integration 이전 Pi bringup 은 /camera')
    a = ap.parse_args()
    out = os.path.expanduser(a.out); os.makedirs(out, exist_ok=True)
    meta_path = os.path.join(out, 'meta.jsonl')

    rclpy.init(); node = Gate()
    ex = SingleThreadedExecutor(); ex.add_node(node)   # MultiThreaded 는 CPU 50 %·중계가 수백 ms 밀려 팔이 툭툭 끊김(12-05)
    threading.Thread(target=ex.spin, daemon=True).start()
    for c in (node.arm, node.grip):
        if not c.wait_for_server(timeout_sec=10):
            die('arm/gripper action 서버 없음: bringup·ROS_DOMAIN_ID 확인')
    print(f'ready {READY}, 그리퍼 열림 {GRIP_OPEN}. 출력 {out}')

    while True:
        if input('\n[Enter] 팔 ready 로 (q = 끝) ').strip() == 'q':
            break
        node.open = False; time.sleep(0.8)                   # teleop.py 가 leader lost 로 연결을 끊을 때까지
        q = node.q()
        if None in q:
            print('/joint_states 없음'); continue
        if not path_safe(q, READY):
            print('지금 자세에서 ready 로 곧게 가면 차체·카메라에 닿음: 리더로 팔을 위쪽으로 옮긴 뒤 다시'); node.open = True; continue
        node.leader_goto.publish(JointState(name=mapping.LEADER, position=mapping.leader_pose(READY).tolist()))
        if not (node.move(node.arm, ARM, READY, 3.0) and node.move(node.grip, [GRIP], [GRIP_OPEN], 1.0)):
            print('ready·그리퍼 이동 실패'); continue
        if input('종이팩을 표시한 자리에 놓고 리더를 손으로 잡은 채 [Enter] (r = 다시) ').strip() == 'r':
            continue

        n = sum(1 for _ in open(meta_path)) if os.path.exists(meta_path) else 0
        ep = f"{datetime.date.today():%m%d}_{a.item}_{a.pose}_{a.cond}_teleop_{n:03d}"
        bag_dir = os.path.join(out, ep)
        if os.path.exists(bag_dir):
            die(f'{bag_dir} 가 이미 있음(meta 기록 없는 회차): 옮기거나 지우고 다시')
        meta = dict(episode=ep, mode='train', source='teleop', item=a.item, pose=a.pose, cond=a.cond, pos=0,
                    task=f'pick up the {a.item}', cmd_ready=READY, grip_open=GRIP_OPEN, bag=bag_dir,
                    start=datetime.datetime.now().isoformat(timespec='seconds'))
        log = open(bag_dir + '.bag.log', 'w')
        # stdin 을 주지 않음: ros2 bag record 의 키보드 조작(space = 일시정지)이 터미널 입력을 가져가 input()이 EOF 로 끝남(12-05)
        color = f'{a.camera}/color/image_raw/compressed'
        bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag_dir, '--topics', color,
                                f'{a.camera}/color/camera_info', *TOPICS],
                               stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        t0 = time.time()
        while time.time() - t0 < 10 and bag.poll() is None and 'All requested topics are subscribed' not in open(log.name).read():
            time.sleep(0.1)
        if bag.poll() is not None:
            die(f'녹화기 종료, 로그 {log.name}')
        if f"Subscribed to topic '{color}'" not in open(log.name).read():   # 영상 없는 bag 은 학습에 못 씀(12-05 실수: 000~019 전부)
            os.killpg(bag.pid, signal.SIGINT); bag.wait(timeout=30); shutil.rmtree(bag_dir, ignore_errors=True)
            die(f'{color} 없음: Pi 카메라 topic 이름 확인(옛 bringup 이면 --camera /camera)')
        node.meta, node.engaged_t = meta, None
        node.leader_free.publish(Empty())
        node.open = True
        print('녹화 중: 리더 torque off, 바로 연결됨')
        ans = ''
        try:
            while ans not in ('s', 'f'):
                ans = input('s = 성공, f = 실패 + Enter ').strip()
        finally:                                             # 입력 중 끝나도 녹화기를 남기지 않음(meta 없는 bag 폴더는 지움)
            dur = None if node.engaged_t is None else round(time.monotonic() - node.engaged_t, 2)
            os.killpg(bag.pid, signal.SIGINT); bag.wait(timeout=30)
            if ans not in ('s', 'f'):
                shutil.rmtree(bag_dir, ignore_errors=True)
        grip, cur = node.joints.get(GRIP), node.current
        why = [w for w, bad in (('연결 전에 끝남', dur is None), (f'{dur} s > {MAX_S:.0f} s', dur and dur > MAX_S),
                                (f'그리퍼 전류 {cur} A < {HELD_A} (안 쥠)', cur is None or cur < HELD_A)) if bad]
        meta.update(result='success' if ans == 's' and not why else 'fail', duration_s=dur,
                    grip_end=None if grip is None else round(grip, 4), grip_current=cur, end=datetime.datetime.now().isoformat(timespec='seconds'))
        if ans == 's' and why:
            meta['note'] = ', '.join(why)
        node.meta = None
        with open(meta_path, 'a') as f:
            f.write(json.dumps(meta, ensure_ascii=False) + '\n')
        print(f"  {ep}: {'사용' if meta['result'] == 'success' else '제외'}, {dur} s" + (f"  ({', '.join(why)})" if why else ''))
        print('리더로 종이팩을 내려놓은 뒤 다음 회차')
    node.open = True
    sys.stdout.flush()
    os._exit(0)                                              # rclpy 스레드가 남은 채 정상 종료하면 abort


if __name__ == '__main__':
    main()
