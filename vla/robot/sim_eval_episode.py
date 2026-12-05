#!/usr/bin/env python3
"""sim_eval_episode.py : Isaac Sim에서 SmolVLA 정책 실행 1회 + 자동 판정 (vla_run.py의 추론·전송 방식, 사람 입력 없음).

흐름: 열기 → ready(저장 자세, 정책 아님) → 반복{ 최신 손목 영상·관절 → 추론 chunk[50×5] → 앞 exec_steps만
      시뮬 어댑터 검사 → 통과 시 궤적 전송·완료 대기 / 거부 시 중단 } → 2초 유지 → 판정
판정: 시뮬 정답(/sim/carton_pose) 종이팩이 처음보다 50 mm 이상 들렸고, 끝에도 30 mm 이상 떠 있으면 success.
시뮬 어댑터: 관절 한계(demo_pick과 같음, 그리퍼 상한 0.0229), 1스텝 이동 ≤ 0.1 rad. 실물 어댑터의 손끝 높이 하한
      (0.152 m, 서 있는 캔 기준)은 종이팩·누움에는 맞지 않아 쓰지 않는다. 그리퍼는 2값(원출력 < 0.018 → 닫기).
기록: <out>/runs.jsonl 에 1줄(결과·높이·chunk별 거부 사유·지연).

실행: ROS 2 Lyrical + 레포 ros_ws source, vla/.venv 의 python. sim_eval.py 가 배치마다 부른다.
"""
import argparse, datetime, io, json, os, threading, time
import numpy as np
import torch
from PIL import Image
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

FPS = 15
ARM = ['joint1', 'joint2', 'joint3', 'joint4']; GRIP = 'gripper_left_joint'; NAMES = ARM + [GRIP]
M = 0.03
LIM = {'joint1': (-2.827 + M, 2.827 - M), 'joint2': (-1.791 + M, 1.571 - M),
       'joint3': (-0.942 + M, 1.382 - M), 'joint4': (-1.500 + M, 2.042 - M), GRIP: (-0.0063, 0.0229)}
GRIP_TOL, GRIP_THR, GRIP_OPEN, GRIP_CLOSE, MAX_STEP = 0.0015, 0.018, 0.0229, -0.001, 0.1
READY = [0.0, -0.62, -0.58, 1.9]   # 시작(look) 자세: 손목 카메라가 전방 ±30°·r 0.22~0.35 m를 내려다봄(12-05, 이전 ready는 범위의 30 %만 보임)


def adapt(raw, state):
    cmd, reasons, prev = np.array(raw, dtype=np.float64).copy(), [], state
    for t, a in enumerate(raw):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN'); break
        for i, n in enumerate(ARM):
            lo, hi = LIM[n]
            if not lo <= a[i] <= hi: reasons.append(f't{t} {n}={a[i]:+.3f} 범위 밖')
            if abs(a[i] - prev[i]) > MAX_STEP: reasons.append(f't{t} {n} 이동 {abs(a[i] - prev[i]):.3f}')
        if not LIM[GRIP][0] - GRIP_TOL <= a[4] <= LIM[GRIP][1] + GRIP_TOL: reasons.append(f't{t} 그리퍼 {a[4]:+.4f}')
        cmd[t, 4] = GRIP_CLOSE if a[4] < GRIP_THR else GRIP_OPEN
        prev = a
    return cmd, not reasons, reasons


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class Runner(Node):
    def __init__(self):
        super().__init__('sim_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock(); self.meas, self.img, self.carton, self.zmax = {}, None, None, -np.inf
        self.create_subscription(JointState, '/joint_states', self.cb_js, 10)
        self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed', self.cb_img,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(PoseStamped, '/sim/carton_pose', self.cb_carton, 1)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')

    def cb_js(self, m):
        with self.lock: self.meas.update(zip(m.name, m.position))

    def cb_img(self, m):
        with self.lock: self.img = bytes(m.data)

    def cb_carton(self, m):
        with self.lock: self.carton = m.pose.position.z; self.zmax = max(self.zmax, self.carton)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def sleep(self, sec):
        self.get_clock().sleep_for(rclpy.duration.Duration(seconds=sec))

    def obs(self):
        with self.lock: img, meas = self.img, dict(self.meas)
        pil = Image.open(io.BytesIO(img)).convert('RGB')
        x = torch.from_numpy(np.asarray(pil).copy()).permute(2, 0, 1).float() / 255.0
        return x, np.array([meas[n] for n in NAMES], dtype=np.float32)

    def go(self, client, names, pts, dt, wait=True):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
        for k, p in enumerate(pts, 1):
            g.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in p], time_from_start=dur(k * dt)))
        f = client.send_goal_async(g)
        while not f.done(): time.sleep(0.01)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부됨')
        if wait:
            rf = gh.get_result_async()
            while not rf.done(): time.sleep(0.01)
        return gh


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--task', required=True)
    ap.add_argument('--exec-steps', type=int, default=15, help='chunk 50 중 실행할 스텝(15 = 1 s, 다시 보고 추론)')
    ap.add_argument('--max-chunks', type=int, default=12, help='12 × 1 s: 시범(약 9 s)보다 넉넉히')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--out', required=True)
    ap.add_argument('--info', default='{}', help='배치 정보 JSON(기록에 그대로 넣음)')
    a = ap.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(a.ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)

    def infer(x, state, seed):
        torch.manual_seed(seed); policy.reset()
        batch = pre({'observation.state': torch.from_numpy(state), 'observation.images.camera1': x, 'task': a.task})
        t0 = time.perf_counter()
        with torch.inference_mode():
            out = policy.predict_action_chunk(batch)
        out = post(out)
        if isinstance(out, dict): out = out['action']
        return out.squeeze(0).float().cpu().numpy(), (time.perf_counter() - t0) * 1000

    rclpy.init(); node = Runner()
    ex = MultiThreadedExecutor(); ex.add_node(node); threading.Thread(target=ex.spin, daemon=True).start()
    run = dict(time=datetime.datetime.now().isoformat(timespec='seconds'), model=a.ckpt, task=a.task,
               exec_steps=a.exec_steps, max_chunks=a.max_chunks, seed=a.seed, info=json.loads(a.info), chunks=[])
    try:
        t0 = time.time()
        while node.img is None or node.carton is None or any(n not in node.meas for n in NAMES) or node.now() == 0:
            if time.time() - t0 > 30: raise RuntimeError('입력 없음(영상·관절·종이팩 위치)')
            time.sleep(0.1)
        for c in (node.arm, node.grip): c.wait_for_server(timeout_sec=15)
        node.go(node.grip, [GRIP], [[GRIP_OPEN]], 1.0)
        node.go(node.arm, ARM, [READY], 2.0)
        node.sleep(0.5)
        z0 = node.carton; node.zmax = z0
        x, s = node.obs(); infer(x, s, a.seed)                  # 예열
        dt = 1.0 / FPS
        for c in range(a.max_chunks):
            x, state = node.obs()
            raw, lat = infer(x, state, a.seed + c)
            k = min(a.exec_steps, len(raw))
            cmd, ok, reasons = adapt(raw[:k], state)
            run['chunks'].append(dict(c=c, ok=ok, lat_ms=round(lat), reasons=reasons[:3], grip=float(cmd[-1, 4]),
                                      last=np.round(cmd[-1], 3).tolist()))
            if not ok: raise RuntimeError(f'어댑터 거부(chunk {c}): {reasons[0]}')
            node.go(node.grip, [GRIP], cmd[:, 4:5], dt, wait=False)
            node.go(node.arm, ARM, cmd[:, :4], dt)
        node.sleep(2.0)                                          # 유지
        run['lift_max_mm'] = round((node.zmax - z0) * 1000, 1); run['lift_end_mm'] = round((node.carton - z0) * 1000, 1)
        run['result'] = 'success' if run['lift_max_mm'] >= 50 and run['lift_end_mm'] >= 30 else 'fail'
    except Exception as e:
        run['result'] = 'aborted'; run['reason'] = str(e)
        if node.carton is not None and 'z0' in dir():
            run['lift_max_mm'] = round((node.zmax - z0) * 1000, 1)
    finally:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, 'runs.jsonl'), 'a') as f:
            f.write(json.dumps(run, ensure_ascii=False) + '\n')
        print(f"[eval] {run['result']} lift_max {run.get('lift_max_mm')} mm  {run.get('reason', '')}", flush=True)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
