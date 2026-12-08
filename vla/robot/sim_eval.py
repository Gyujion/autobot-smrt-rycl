#!/usr/bin/env python3
"""sim_eval.py : 학습한 SmolVLA를 Isaac Sim에서 일괄 평가. 수집(sim_collect.py)과 같은 분포에서 다른 seed로 배치를 뽑아
(학습에 없던 위치) 배치마다 Isaac → bringup → sim_eval_episode.py 1회 → 종료. 결과는 <out>/runs.jsonl, 요약은 끝에 출력.

ROS 2 Lyrical + 레포의 ros_ws/install source, ROS_DOMAIN_ID 실물과 다르게. move_group은 쓰지 않음(정책이 직접 궤적).
--fsm: feat/integration 배포 경로 그대로 평가. 배치는 sim_collect --style smooth와 같은 FSM 정지 자리(sample_fsm),
      정책은 vla_node.py(15 Hz, 100 step, "pick up the carton")가 돌리고 sim_eval_pick.py가 Pick 목표를 보냄.
예)  python3 sim_eval.py --ckpt ~/autobot_data/train/paper_sim_v1/checkpoints/last/pretrained_model --poses 30
     python3 sim_eval.py --fsm --ckpt ~/autobot_data/train/carton_integ_v1/checkpoints/last/pretrained_model --poses 30
"""
import argparse, collections, json, os, subprocess, sys, time
import numpy as np
import sim_collect as C
import sim_teacher as T

VENV_PY = os.path.join(os.path.dirname(T.HERE), '.venv', 'bin', 'python')


def run_one(k, c, R, info, a, logdir):
    w = np.array(T.ROBOT_XY + (0,)) + c
    if os.path.exists('/tmp/vopencr'):
        os.remove('/tmp/vopencr')
    L = {n: os.path.join(logdir, f'{k:03d}_{n}.log') for n in ('isaac', 'bringup', 'policy')}
    procs = []
    try:
        procs.append(subprocess.Popen([C.ISAAC_PY, 'sim/run_virtual.py', 'sim/pick_paper.usda', '--headless', '--carton',
                                       *map(str, [*w, *C.R_to_quat(R)])], cwd=C.SIM, stdout=open(L['isaac'], 'w'),
                                      stderr=subprocess.STDOUT, start_new_session=True))
        if C.wait_log(L['isaac'], ['SIM READY'], 300, procs[-1]) != 'SIM READY':
            return 'isaac'
        procs.append(subprocess.Popen(['ros2', 'launch', 'waffle_bringup', 'robot.launch.py', 'mode:=virtual'],
                                      stdout=open(L['bringup'], 'w'), stderr=subprocess.STDOUT, start_new_session=True))
        if C.wait_log(L['bringup'], ['BRINGUP READY', 'FAIL'], 180, procs[-1]) != 'BRINGUP READY':
            return 'bringup'
        if a.fsm:
            procs.append(subprocess.Popen(['ros2', 'run', 'recycling_manipulation', 'vla_node.py', '--python', VENV_PY,
                                           '--policy', a.ckpt], stdout=open(L['policy'] + '.node', 'w'),
                                          stderr=subprocess.STDOUT, start_new_session=True))
            rc = subprocess.run([sys.executable, os.path.join(T.HERE, 'sim_eval_pick.py'), '--out', a.out,
                                 '--info', json.dumps(dict(info, k=k))],
                                stdout=open(L['policy'], 'w'), stderr=subprocess.STDOUT).returncode
            return 'ok' if rc == 0 else f'pick rc={rc}'
        task = f"pick up the {info['pose']} paper pack"
        rc = subprocess.run([VENV_PY, os.path.join(T.HERE, 'sim_eval_episode.py'), '--ckpt', a.ckpt, '--task', task,
                             '--out', a.out, '--seed', str(a.seed + k), '--info', json.dumps(dict(info, k=k))],
                            stdout=open(L['policy'], 'w'), stderr=subprocess.STDOUT).returncode
        return 'ok' if rc == 0 else f'policy rc={rc}'
    finally:
        C.stop(procs)


def summary(path):
    runs = [json.loads(l) for l in open(path)] if os.path.exists(path) else []
    by = collections.defaultdict(collections.Counter)
    for r in runs:
        i = r.get('info', {}); face = i.get('face', '?')
        cls = 'upright' if face == 'z' else 'lying flat' if 'y' in face else 'lying side'
        by[cls][r['result']] += 1; by['all'][r['result']] += 1
    for k, v in by.items():
        n = sum(v.values()); print(f'{k:11s} success {v["success"]}/{n} ({100 * v["success"] / max(n, 1):.0f} %)  {dict(v)}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--poses', type=int, default=30)
    ap.add_argument('--seed', type=int, default=777, help='수집 seed와 다르게(학습에 없던 위치)')
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/sim_eval/run'))
    ap.add_argument('--urdf', default=os.path.join(C.SIM, 'model/waffle.urdf'))
    ap.add_argument('--fsm', action='store_true', help='vla_node + FSM 정지 자리 배치(feat/integration 배포 경로)')
    a = ap.parse_args()
    if subprocess.run(['pgrep', '-f', 'sim/run_virtual.py'], capture_output=True).stdout.strip():
        sys.exit('이미 run_virtual 실행 중: 끄고 다시')
    a.out = os.path.expanduser(a.out); a.ckpt = os.path.expanduser(a.ckpt)
    logdir = os.path.join(a.out, 'logs'); os.makedirs(logdir, exist_ok=True)
    rng = np.random.default_rng(a.seed); arm = T.Arm(open(a.urdf).read()); axis_x = arm.fk([0, 0, 0, 0], 'link2')[0, 3]
    for k, (face, phi_bin) in enumerate(C.schedule(a.poses)):
        try:
            c, R, info = C.sample_fsm(rng, arm) if a.fsm else C.sample(rng, arm, face, axis_x, phi_bin)
        except RuntimeError as e:
            print(f'[{k}] 건너뜀: {e}', flush=True); continue
        t0 = time.time(); res = run_one(k, c, R, info, a, logdir)
        print(f'[{k}] {info} → {res} ({time.time() - t0:.0f} s)', flush=True)
    summary(os.path.join(a.out, 'runs.jsonl'))


if __name__ == '__main__':
    main()
