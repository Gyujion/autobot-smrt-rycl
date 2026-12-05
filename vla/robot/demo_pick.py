#!/usr/bin/env python3
"""demo_pick.py : waypoint 자동 시범 1회 = 에피소드 1개 (+ 선택: ros2 bag 녹화)
자세는 jog_arm.py로 저장한 ~/autobot_poses.yaml 사용
필요 자세: ready, p<N>_grasp, p<N>_lift (+ 선택: p<N>_pre_grasp, 없으면 ready에서 바로 grasp)   (N = 위치 번호)
시뮬 자동 교사(sim_teacher.py): --sim --moveit --auto 로 이 파일을 회차마다 실행
순서: 열기 → ready → pre_grasp → grasp → 닫기 → lift → 2초 유지 [녹화 끝] → 내려놓기 → 열기 → ready
예)  동작만:  python3 ~/demo_pick.py --pos 1 --item can --dry
     녹화  :  python3 ~/demo_pick.py --pos 1 --item can --pose upright --cond normal --record
     누움  :  python3 ~/demo_pick.py --pos 11 --item can --pose lying --cond normal --record
"""
import argparse, os, sys, json, time, random, signal, subprocess, datetime, threading, yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.parameter import Parameter
from rclpy.duration import Duration as RDuration
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
M = 0.03
# 12/1 로봇 URDF와 develop(f48b5ca) URDF·joint_limits.yaml의 교집합. joint4 하한 -1.5, 그리퍼 -0.0063(닫힘)
LIM = {'joint1': (-2.827 + M, 2.827 - M), 'joint2': (-1.791 + M, 1.571 - M),
       'joint3': (-0.942 + M, 1.382 - M), 'joint4': (-1.500 + M, 2.042 - M),
       GRIP: (-0.0063, 0.019)}
TASKS = {'can': 'pick up the can', 'pet': 'pick up the plastic bottle', 'paper': 'pick up the paper',
         'carton': 'pick up the carton'}   # carton = 미션 vla_node 명령문(시뮬 종이팩), paper = 이전 녹화
# 내일 카메라 위치가 바뀌면 --topics 로 바꿔서 실행
DEFAULT_TOPICS = ['/camera/wrist/color/image_raw/compressed', '/camera/wrist/color/camera_info',
                  '/camera/wrist/aligned_depth_to_color/image_raw/compressedDepth',
                  '/camera/wrist/aligned_depth_to_color/camera_info',
                  '/joint_states', '/tf', '/tf_static', '/autobot/cmd', '/autobot/episode']
POSE_FILE = '~/autobot_poses.yaml'
OUT = '~/demos'


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class Demo(Node):
    def __init__(self, sim=False, moveit=0.0):
        # sim: Isaac /clock 기준으로 대기·시간 계산(실시간보다 느려도 동작 시간이 실물과 같게)
        super().__init__('demo_pick', parameter_overrides=[Parameter('use_sim_time', value=sim)])
        self.meas = {}
        self.warn = []
        self.create_subscription(JointState, '/joint_states', self.cb, 10)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.moveit = moveit                     # > 0: 팔은 MoveIt(Pilz PTP)으로, 값 = 속도·가속도 배율
        if moveit:
            from moveit_msgs.action import MoveGroup
            self.mg = ActionClient(self, MoveGroup, '/move_action')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # TRANSIENT_LOCAL: 녹화기 연결이 늦어도 보낸 명령이 bag에 빠지지 않게(12/3 023 회차 4개 중 3개만 기록)
        self.pub_cmd = self.create_publisher(JointState, '/autobot/cmd',
                                             QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_ep = self.create_publisher(String, '/autobot/episode', latched)

    def cb(self, m):
        for n, p in zip(m.name, m.position):
            self.meas[n] = p

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, sec):
        self.get_clock().sleep_for(RDuration(seconds=sec))

    def plan_exec(self, names, pos):
        """MoveIt move_group에 관절 목표를 보내 계획(Pilz PTP: 매번 같은 궤적)·실행. 충돌하는 목표는 계획 단계에서 거부"""
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.msg import Constraints, JointConstraint
        g = MoveGroup.Goal(); r = g.request
        r.group_name, r.pipeline_id, r.planner_id = 'arm', 'pilz_industrial_motion_planner', 'PTP'
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = self.moveit
        r.allowed_planning_time, r.num_planning_attempts = 5.0, 1
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(p), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for n, p in zip(names, pos)])]
        g.planning_options.plan_only = False
        f = self.mg.send_goal_async(g)
        deadline = self.now() + 30
        while not f.done():
            if self.now() > deadline: raise RuntimeError('MoveIt 응답 없음')
            time.sleep(0.01)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부됨(move_group)')
        rf = gh.get_result_async()
        while not rf.done():
            if self.now() > deadline: raise RuntimeError('MoveIt 시간 초과')
            time.sleep(0.01)
        code = rf.result().result.error_code.val
        if code != 1:                             # 1 = SUCCESS. 계획 실패·충돌은 회차 중단(aborted)
            raise RuntimeError(f'MoveIt 실패 error_code={code}')
        return 0

    def snap(self):
        """현재 측정값(팔 4 + 그리퍼). 실패 분석용"""
        return {k: round(self.meas[k], 4) for k in ARM + [GRIP] if k in self.meas}

    def traj(self, seg, name):
        """미리 계산한 촘촘한 관절 궤적(sim_teacher --style smooth)을 팔에 한 goal로 보냄: seg = {t: [s], q: [[4]], qd: [[4]]}"""
        for q in seg['q']:
            for n, p in zip(ARM, q):
                lo, hi = LIM[n]
                if not lo <= p <= hi:
                    raise RuntimeError(f'거부: {name} {n}={p:+.3f} 범위 밖, 미전송')
        js = JointState(); js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(ARM); js.position = [float(p) for p in seg['q'][-1]]
        self.pub_cmd.publish(js)
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(ARM)
        for t, q, qd in zip(seg['t'], seg['q'], seg['qd']):
            g.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in q], velocities=[float(v) for v in qd],
                                                            time_from_start=dur(t)))
        f = self.arm.send_goal_async(g)
        deadline = self.now() + seg['t'][-1] + 10
        while not f.done():
            if self.now() > deadline: raise RuntimeError('goal 응답 없음')
            time.sleep(0.01)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부됨(컨트롤러)')
        rf = gh.get_result_async()
        while not rf.done():
            if self.now() > deadline: raise RuntimeError('goal 시간 초과')
            time.sleep(0.01)
        return rf.result().result.error_code

    def go(self, names, pos, sec, client, wait=True, settle=False):
        """wait=False: goal 전송 후 sec초만 기다리고 결과는 기다리지 않음(그리퍼 닫기용:
        물체에 막혀 목표까지 못 가도 시간 초과로 중단되지 않게)"""
        for n, p in zip(names, pos):            # 범위 검사: 밖이면 전송 안 함
            lo, hi = LIM[n]
            if not lo <= p <= hi:
                raise RuntimeError(f'거부: {n}={p:+.3f} 범위({lo:+.3f}~{hi:+.3f}) 밖, 미전송')
        js = JointState(); js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(names); js.position = [float(p) for p in pos]
        self.pub_cmd.publish(js)                 # 보낸 명령을 bag에 남김
        if self.moveit and client is self.arm:
            return self.plan_exec(names, pos)
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        pt = JointTrajectoryPoint(); pt.positions = [float(p) for p in pos]; pt.time_from_start = dur(sec)
        g.trajectory.points = [pt]
        f = client.send_goal_async(g)
        deadline = self.now() + sec + 5
        while not f.done():
            if self.now() > deadline: raise RuntimeError('goal 응답 없음')
            time.sleep(0.01)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부됨(컨트롤러)')
        if not wait:
            if not settle:
                self.wait(sec)
                return None
            # settle: 그리퍼가 멈추면(물체에 닿거나 목표 도달) sec 전이라도 바로 다음 동작으로. 사람이 쥐자마자 드는 것처럼
            end, last = self.now() + sec, None
            self.wait(0.2)
            while self.now() < end:
                g = self.meas.get(GRIP)
                if last is not None and g is not None and abs(g - last) < 2e-4:   # 50 ms에 0.2 mm 미만 = 멈춤
                    break
                last = g
                self.wait(0.05)
            return None
        rf = gh.get_result_async()
        while not rf.done():
            if self.now() > deadline: raise RuntimeError('goal 시간 초과')
            time.sleep(0.01)
        r = rf.result().result
        if r.error_code != 0:                     # 중단하지 않고 경고만(meta에 남김)
            self.warn.append(f'error_code={r.error_code} {r.error_string}')
            print(f'[경고] error_code={r.error_code} {r.error_string}')
        return r.error_code


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pos', type=int, required=True, help='위치 번호(자세 이름 p<N>_...)')
    ap.add_argument('--item', choices=list(TASKS), default='can')
    ap.add_argument('--pose', choices=['upright', 'lying'], default='upright',
                    help='물체 자세(세움/누움). 변환기 --task-template 의 {pose}. 누움은 위치 번호를 따로(예: p11~) 저장')
    ap.add_argument('--cond', choices=['normal', 'crushed'], default='normal')
    ap.add_argument('--mode', choices=['practice', 'train', 'eval_unit', 'eval_full'], default='train')
    ap.add_argument('--record', action='store_true')
    ap.add_argument('--dry', action='store_true', help='녹화 없이 동작만 확인')
    ap.add_argument('--speed', type=float, default=1.0, help='1.0=기본, 0.5=두 배 느리게')
    ap.add_argument('--jitter', type=float, default=0.03, help='ready·pre_grasp 관절1·2 무작위 흔들기(rad)')
    ap.add_argument('--grip-open', type=float, default=0.0189)
    ap.add_argument('--grip-close', type=float, default=-0.001,
                    help='캔 쥐었을 때 약 0.0009. 완전 닫힘(-0.0063)은 모터에 계속 힘이 걸림')
    ap.add_argument('--held-gap', type=float, default=0.002,
                    help='유지 끝 그리퍼 측정값 > grip_close + 이 값 이면 held(쥠). 12/3 캔: 쥠 0.0023~0.0026, 빈손 -0.001')
    ap.add_argument('--t-grasp', type=float, default=2.5,
                    help='pre_grasp→grasp 내려가는 시간(초, speed 적용 전). 12/3 이전 1.5')
    ap.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS)
    ap.add_argument('--pose-file', default=POSE_FILE, help='자세 파일(시뮬·실물 분리용)')
    ap.add_argument('--out', default=OUT, help='bag·meta.jsonl 저장 폴더')
    ap.add_argument('--sim', action='store_true', help='Isaac Sim: use_sim_time + bag --use-sim-time')
    ap.add_argument('--moveit', type=float, default=0.0, metavar='SCALE',
                    help='팔을 MoveIt Pilz PTP로 이동(속도·가속도 배율, 예 0.3). 0 = 기존 직접 명령')
    ap.add_argument('--smooth', action='store_true',
                    help='닫기 1초를 다 기다리지 않고 그리퍼가 멈추는 즉시 lift(쥐자마자 드는 사람 손처럼)')
    ap.add_argument('--traj', help='sim_teacher --style smooth 의 궤적 JSON(ready, approach, pause, lift). 주면 pre_grasp·grasp·lift 대신 실행')
    ap.add_argument('--auto', action='store_true', help='결과를 묻지 않고 grip_judge로 기록(held=success, 그 외 fail)')
    a = ap.parse_args()
    if a.sim:  # 시뮬은 URDF 상한까지 열 수 있음(0.0229 = 예전 0.0262 열림 명령, 패드 간격 58.8 mm). 실물 한계는 그대로 0.019
        LIM[GRIP] = (-0.0063, 0.0229)
    pose_file, out = os.path.expanduser(a.pose_file), os.path.expanduser(a.out)
    if a.record and a.dry:
        sys.exit('--record 와 --dry 는 같이 쓸 수 없음')

    poses = yaml.safe_load(open(pose_file))
    need = ['ready', f'p{a.pos}_grasp', f'p{a.pos}_lift']
    miss = [n for n in need if n not in poses]
    if miss: sys.exit(f'{pose_file}에 자세 없음: {miss}')

    def P(name, jit=0.0):
        p = poses[name]; v = [p[j] for j in ARM]
        if jit:
            v[0] += random.uniform(-jit, jit); v[1] += random.uniform(-jit, jit)
        return v

    os.makedirs(out, exist_ok=True)
    meta_path = os.path.join(out, 'meta.jsonl')
    n = sum(1 for _ in open(meta_path)) if os.path.exists(meta_path) else 0
    ep_id = f"{datetime.date.today():%m%d}_{a.item}_{a.pose}_{a.cond}_p{a.pos}_{n:03d}"
    if os.path.exists(os.path.join(out, ep_id)):    # 앞 회차가 meta 줄 없이 bag 폴더만 남긴 경우: ros2 bag 이 시작을 거부함
        sys.exit(f'{os.path.join(out, ep_id)} 가 이미 있음(meta.jsonl 에 기록 없는 회차). 폴더를 옮기거나 지우고 다시')
    meta = dict(episode=ep_id, mode=a.mode, item=a.item, pose=a.pose, cond=a.cond, pos=a.pos,
                task=TASKS[a.item], speed=a.speed, jitter=a.jitter, record=a.record, sim=a.sim, moveit=a.moveit, smooth=a.smooth, traj=bool(a.traj),
                t_grasp=a.t_grasp, grip_open=a.grip_open, grip_close=a.grip_close,
                start=datetime.datetime.now().isoformat(timespec='seconds'))

    rclpy.init(); node = Demo(a.sim, a.moveit)
    ex = MultiThreadedExecutor(); ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()                                         # sim: 첫 /clock 전 now()=0 → deadline 계산이 틀어짐
    while a.sim and node.now() == 0:
        if time.time() - t0 > 10: sys.exit('/clock 없음: Isaac Play·run_virtual 확인')
        time.sleep(0.1)
    for c in (node.arm, node.grip) + ((node.mg,) if a.moveit else ()):
        if not c.wait_for_server(timeout_sec=15):
            # 서버 대기 실패도 aborted로 기록(분모 포함). try 블록 밖이라 여기서 직접 기록
            meta.update(result='aborted', reason='액션 서버 없음(15초)', fail_step='wait_server',
                        end=datetime.datetime.now().isoformat(timespec='seconds'))
            with open(meta_path, 'a') as f:
                f.write(json.dumps(meta, ensure_ascii=False) + '\n')
            rclpy.shutdown(); sys.exit('액션 서버 없음: bringup·move_group 확인 (aborted 기록함)')

    s = 1.0 / a.speed
    step = {'now': 'init'}

    def arm(v, t, name):
        step['now'] = name
        print(f'[{name}]', ' '.join(f'{x:+.3f}' for x in v))
        return node.go(ARM, v, t * s, node.arm)

    def grip(x, t=1.0, name='grip', wait=True, settle=False):
        step['now'] = name
        return node.go([GRIP], [x], t * s, node.grip, wait=wait, settle=settle)

    bag = None
    try:
        # 녹화 전 준비 자세
        grip(a.grip_open, name='open')
        TJ = json.load(open(a.traj)) if a.traj else None
        v_ready = list(TJ['ready']) if TJ else P('ready', a.jitter); meta['cmd_ready'] = [round(x, 4) for x in v_ready]
        arm(v_ready, 2.0, 'ready')
        if a.record:
            bag_dir = os.path.join(out, ep_id)
            # Jazzy: 토픽은 위치 인자가 아니라 --topics 로 넘겨야 함(12/3 녹화 실패 원인)
            # 녹화기 로그는 ~/demos/<ep>.bag.log 에 남김(오류가 숨지 않게)
            bag_log = open(os.path.join(out, f'{ep_id}.bag.log'), 'w')
            bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag_dir]
                                   + (['--use-sim-time'] if a.sim else []) + ['--topics'] + a.topics,
                                   stdout=bag_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
                                   env=dict(os.environ, RCUTILS_LOGGING_BUFFERED_STREAM='0'))   # 로그 즉시 기록(구독 확인용)
            meta['bag'] = bag_dir
            t0 = time.time()                                 # 녹화 폴더 생성 대기(최대 5초)
            while not os.path.isdir(bag_dir) and bag.poll() is None and time.time() - t0 < 5:
                time.sleep(0.1)
            if bag.poll() is not None or not os.path.isdir(bag_dir):
                rc = bag.poll()
                if rc is None: os.killpg(bag.pid, signal.SIGINT); bag.wait(timeout=15)   # 살아 있으면 정리
                bag = None
                raise RuntimeError(f'bag 시작 실패(exit={rc}), 로그: {bag_log.name}')
            # 모든 토픽 구독 완료까지 대기(최대 10초). 12/3: 고정 1.5초 대기로는 /joint_states가 약 1.4초 늦게 붙음
            t0 = time.time(); ready = False
            while time.time() - t0 < 10 and bag.poll() is None:
                bag_log.flush()
                with open(bag_log.name) as lf:
                    if 'All requested topics are subscribed' in lf.read():
                        ready = True; break
                time.sleep(0.1)
            if not ready and bag.poll() is not None:        # 녹화기가 먼저 끝남: 원인은 토픽이 아니라 로그에 있음
                err = [l.strip() for l in open(bag_log.name) if 'ERROR' in l or 'rror' in l][:1]
                raise RuntimeError(f'녹화기 종료(exit {bag.poll()}): {err[0] if err else "로그 확인"}, 로그: {bag_log.name}')
            if not ready:
                with open(bag_log.name) as lf:
                    subs = [l.split("'")[1] for l in lf if 'Subscribed to topic' in l and "'" in l]
                missing = [t for t in a.topics if t not in subs]
                raise RuntimeError(f'구독 안 된 토픽: {missing} (카메라 실행 확인), 로그: {bag_log.name}')
            meta['bag_wait_s'] = round(time.time() - t0, 2)
            time.sleep(0.3)
        node.pub_ep.publish(String(data=json.dumps(meta, ensure_ascii=False)))
        t_start = node.now()
        if TJ:                                               # 한 번에 이어지는 접근 곡선(경유점에서 멈추지 않음)
            step['now'] = 'approach'; node.traj(TJ['approach'], 'approach')
        else:
            if f'p{a.pos}_pre_grasp' in poses:
                v_pre = P(f'p{a.pos}_pre_grasp', a.jitter); meta['cmd_pre'] = [round(x, 4) for x in v_pre]
                arm(v_pre, 2.0, 'pre_grasp')
            arm(P(f'p{a.pos}_grasp'), a.t_grasp, 'grasp')
        meta['meas_grasp'] = node.snap()                     # 내려간 뒤 실제 위치(처짐·접촉 확인)
        grip(a.grip_close, 1.0, name='close', wait=False, settle=a.smooth)   # 물체에 막혀도 중단 안 함
        if not a.smooth:
            node.wait(0.3)
        if TJ:
            node.wait(TJ['pause'])                           # 쥔 뒤 짧게 멈춤(사람이 쥐었는지 확인하는 순간)
        meta['grip_close_meas'] = node.snap().get(GRIP)
        if TJ:
            step['now'] = 'lift'; node.traj(TJ['lift'], 'lift')
        else:
            arm(P(f'p{a.pos}_lift'), 2.0, 'lift')
        node.wait(2.0)                                       # 성공 판정 구간(2초 유지)
        step['now'] = 'hold'
        meta['grip_hold_meas'] = node.snap().get(GRIP)
        gh_ = meta['grip_hold_meas']
        meta['grip_judge'] = 'unknown' if gh_ is None else ('held' if gh_ > a.grip_close + a.held_gap else 'empty')
        print(f"[grip] 명령 {a.grip_close:+.4f} / 닫은 직후 {meta['grip_close_meas']} / 유지 끝 {gh_}"
              f"  → 위치 판정: {meta['grip_judge']}")
        meta['duration_s'] = round(node.now() - t_start, 2)
        if bag:
            os.killpg(bag.pid, signal.SIGINT); bag.wait(timeout=15); bag = None
            meta['bag_ok'] = os.path.exists(os.path.join(bag_dir, 'metadata.yaml'))
            print(f"[record] {bag_dir}  bag_ok={meta['bag_ok']}")
        # 이전에 남은 키 입력(엔터 두 번 등)을 버리고, y/n/u 중 하나를 입력할 때까지 다시 물음
        # (12/3 030 회차: 앞 회차에서 남은 엔터가 먹혀 unknown으로 기록됨)
        try:
            import termios; termios.tcflush(sys.stdin, termios.TCIFLUSH)
        except Exception:
            pass
        ok = ('y' if meta['grip_judge'] == 'held' else 'n') if a.auto else ''
        while ok not in ('y', 'n', 'u'):
            ok = input('\n성공? (y=들어올린 채 유지 / n=실패 / u=미확인): ').strip().lower()
        meta['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[ok]
        # 원위치(녹화 밖)
        arm(P(f'p{a.pos}_grasp'), 2.0, 'return_down'); grip(a.grip_open, name='release')
        arm(P('ready'), 2.0, 'return_ready')
    except (RuntimeError, KeyboardInterrupt) as e:
        meta['result'] = 'aborted'; meta['reason'] = str(e) or 'Ctrl+C'
        meta['fail_step'] = step['now']; meta['meas_at_fail'] = node.snap()
        print(f'\n중단: [{step["now"]}] {meta["reason"]}  측정값 {meta["meas_at_fail"]}')
    finally:
        if bag and bag.poll() is None:                   # 이미 끝난 녹화기는 다시 끄지 않음(ProcessLookupError)
            os.killpg(bag.pid, signal.SIGINT); bag.wait(timeout=15)
        if node.warn: meta['warn'] = node.warn
        meta['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(meta_path, 'a') as f:
            f.write(json.dumps(meta, ensure_ascii=False) + '\n')   # 실패·중단도 기록(분모 포함)
        print(json.dumps(meta, ensure_ascii=False, indent=1))
        rclpy.shutdown()


if __name__ == '__main__':
    main()
