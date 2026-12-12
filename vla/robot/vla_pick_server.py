#!/usr/bin/env python3
"""vla_pick_server.py : /manipulation/pick 액션 서버(팀 Pick.action) — 평가 설정 v1과 같은 방식으로 VLA 팔 접근만 수행.

팀 vla_node.py(develop)를 대신해 실행한다(둘을 동시에 띄우지 말 것: 같은 액션 이름).
FSM(mission_fsm.py)이 PICK에서 이 서버를 부르고, 성공이 오면 FSM이 그리퍼 닫기 → 잡기 판정 → carry로 들기를 한다.

평가 설정 v1(docs/experiments.md, 12/9 19:50 고정)과 같은 점:
  모델 teleop_v4_0_s20k/020000, 어댑터 v1.2-4d(이동평균 5, OFFSET, 범위·속도·손끝 높이 검사 → 범위 밖이면 전송 안 하고 거부),
  seed 1000(+chunk 번호), 0.5배속, chunk 50 중 앞 20스텝, 접근 끝 = 그리퍼 끝 이동 < 1.5 cm(2번째 chunk부터), 최대 6 chunk,
  선 병(pick up the standing bottle)만 접근 끝에서 2 cm 후퇴. 명령문 = "pick up the {standing|lying} {can|bottle|carton}"(명세 v1.2)
팀 vla_node와 다른 점: 지시문 "approach the …" 대신 학습 명령문 v1.2, 스텝마다 1점 발행 대신 chunk 20점 궤적(FollowJointTrajectory)

실행(노트북, VLA venv + ROS):
  source /opt/ros/lyrical/setup.bash && source <팀 ros_ws>/install/setup.bash   # recycling_interfaces
  cd vla && source .venv/bin/activate && cd robot
  python vla_pick_server.py [--mode practice|eval_full] [--robot pa24] [--no-send]
기록: ~/autobot_data/vla_runs/<회차 ID>/ (chunks.jsonl, c*.jpg) + runs.jsonl 한 줄. 회차 ID = 접두어 + MMDD_HHMMSS
bag: /autobot/vla_log(std_msgs/String JSON) = chunk 기록(원출력 raw_chunk · 변환값 cmd_exec · 거부 사유 reasons · 전송 sent) + 회차 요약(kind=run_summary)
"""
import argparse
import datetime
import json
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from recycling_interfaces.action import Pick

from adapter_v4 import (ARM, DATA_REF, START_POSE_ROS, TASK_RE, adapt, adapter_name, fk, make_limits, retract_path,
                        smooth_chunk, to_model_state, urdf_limits)
from vla_run_v4 import DEFAULT_CKPT, FPS, GRIP, GRIP_OPEN, RETRACT_M, Runner, ckpt_name

ITEM = {'can': 'can', 'pet': 'bottle', 'bottle': 'bottle', 'carton': 'carton'}   # Pick.action category → 명령문 단어
UPRIGHT_M = 0.10            # 팀 vla_node --upright-m: 물체 꼭대기 높이 > 0.10 m 이면 standing(0 = 모름 → standing)
START_TOL = 0.05            # 시작 자세 허용 차이(rad). 넘으면 시작 자세로 옮긴 뒤 접근(팀 observe와 최대 0.055 차이)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--ckpt', default=DEFAULT_CKPT)
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--robot', default='pa24', help='기록용 로봇 이름')
    ap.add_argument('--prefix', default=None, help='회차 ID 앞부분(기본 fsm_ / 평가 전체면 E_)')
    ap.add_argument('--no-send', action='store_true', help='팔에 아무 명령도 안 보냄(계산·기록만, 결과는 실패로 반환)')
    ap.add_argument('--return-start', action='store_true',
                    help='단독 시험용: 접근 끝나면 시작 자세로 복귀(FSM 연결 때는 끔: FSM이 바로 닫고 듦). 접근 자세 유지 시 모터 토크 큼')
    ap.add_argument('--img-topic', default='/camera/wrist/color/image_raw/compressed')
    ap.add_argument('--speed', type=float, default=0.5)
    ap.add_argument('--exec-steps', type=int, default=20)
    ap.add_argument('--max-chunks', type=int, default=6)
    ap.add_argument('--still-cm', type=float, default=1.5)
    ap.add_argument('--smooth', type=int, default=5)
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--max-age', type=float, default=0.5)
    ap.add_argument('--wait', type=float, default=10.0, help='목표를 받은 뒤 영상·관절·URDF 대기 한계(s)')
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a, _ = ap.parse_known_args()

    import torch
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

    ckpt = os.path.expanduser(a.ckpt)
    dt = 1.0 / FPS / a.speed
    adapter = adapter_name(a.smooth)
    prefix = a.prefix or ('E_' if a.mode == 'eval_full' else 'fsm_')
    os.makedirs(a.out, exist_ok=True)
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=ckpt)

    def infer(x, state_model, seed, task):
        torch.manual_seed(seed); policy.reset()
        batch = pre({'observation.state': torch.from_numpy(state_model.astype(np.float32)),
                     'observation.images.camera1': x, 'task': task})
        t0 = time.perf_counter()
        with torch.inference_mode():
            out = policy.predict_action_chunk(batch)
        if dev == 'cuda': torch.cuda.synchronize()
        lat = (time.perf_counter() - t0) * 1000
        out = post(out)
        if isinstance(out, dict): out = out['action']
        return out.squeeze(0).float().cpu().numpy(), lat

    rclpy.init()
    node = Runner(a.img_topic, name='vla_pick_server')
    busy = threading.Lock()

    def wait_inputs():
        t0 = time.time()
        while True:
            try:
                node.obs(a.max_age)
                if node.urdf is None: raise RuntimeError('/robot_description 없음')
                return round(time.time() - t0, 1)
            except RuntimeError as e:
                if time.time() - t0 > a.wait: raise RuntimeError(f'입력 대기 실패({a.wait:.0f} s): {e}')
                time.sleep(0.2)

    def execute(gh):
        req = gh.request
        top = float(req.target.pose.position.z)
        pose = 'lying' if 0.0 < top <= UPRIGHT_M else 'standing'
        task = f'pick up the {pose} {ITEM.get(req.category, req.category)}'
        trial = prefix + datetime.datetime.now().strftime('%m%d_%H%M%S')
        tdir = os.path.join(a.out, trial); os.makedirs(tdir)
        run = dict(trial_id=trial, mode=a.mode, env='real', robot=a.robot, source='fsm_pick_action', send=not a.no_send,
                   category=req.category, object_top_m=round(top, 3), task=task, model=ckpt_name(ckpt), model_path=ckpt,
                   data=DATA_REF, adapter=adapter, smooth=a.smooth, offset=True, speed=a.speed, dt_exec=round(dt, 3),
                   exec_steps=a.exec_steps, max_chunks=a.max_chunks, still_cm=a.still_cm, seed=a.seed,
                   retract_m=RETRACT_M.get(task, 0.0), img_topic=a.img_topic,
                   dds_profile=os.environ.get('FASTDDS_DEFAULT_PROFILES_FILE', ''),
                   static_peers=os.environ.get('ROS_STATIC_PEERS', ''),
                   start=datetime.datetime.now().isoformat(timespec='seconds'))
        f = open(os.path.join(tdir, 'chunks.jsonl'), 'a')
        fb = Pick.Feedback()

        def log(rec):
            f.write(json.dumps(rec, ensure_ascii=False) + '\n'); f.flush()
            node.pub_log.publish(String(data=json.dumps(rec, ensure_ascii=False)))

        def finish(ok, msg):
            run.update(result='approach_done' if ok else 'fail', message=msg,
                       end=datetime.datetime.now().isoformat(timespec='seconds'))
            f.close()
            with open(os.path.join(a.out, 'runs.jsonl'), 'a') as r:
                r.write(json.dumps(run, ensure_ascii=False) + '\n')
            # 12/11: 회차 요약도 /autobot/vla_log 로 발행(kind=run_summary) -> bag 에 회차 결과 · 거부 사유 · 모델 버전이 남음
            # (chunk 기록은 log() 로 이미 발행. 명령문 · 시작 자세 거부처럼 chunk 전에 끝난 회차는 이 줄만 남음)
            node.pub_log.publish(String(data=json.dumps(dict(run, kind='run_summary'), ensure_ascii=False)))
            node.get_logger().info(f'[{trial}] {"성공" if ok else "실패"}: {msg}')
            return ok, msg

        def outcome():
            if not TASK_RE.match(task):
                return finish(False, f'명령문이 명세 v1.2 밖: {task!r}')
            run['wait_s'] = wait_inputs()
            lim = make_limits(urdf_limits(node.urdf))
            # 1) 시작 자세(학습 분포 안에서 시작). 팀 observe와 조금 달라 대개 짧게 옮김
            _, s, _, _ = node.obs(a.max_age)
            run['start_dev_before'] = round(float(np.max(np.abs(s - START_POSE_ROS))), 3)
            if not a.no_send:
                node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
                if run['start_dev_before'] > START_TOL:
                    node.wait(node.send(node.arm, ARM, [START_POSE_ROS], 3.0 / a.speed), 10 / a.speed)
                    time.sleep(0.5)
            _, s, _, _ = node.obs(a.max_age)
            run['start_dev'] = round(float(np.max(np.abs(s - START_POSE_ROS))), 3)
            run['start_state'] = s.round(3).tolist()
            if run['start_dev'] > START_TOL:
                return finish(False, f"시작 자세 아님(최대 차이 {run['start_dev']} rad, 현재 {run['start_state']}, "
                                     f"목표 {START_POSE_ROS.tolist()})")
            x, s, _, _ = node.obs(a.max_age); infer(x, to_model_state(s), a.seed, task)   # 예열
            # 2) VLA 접근(평가 설정 v1과 같은 반복)
            run['t_start'] = time.time()
            end, n_sent, c = 'max_chunks', 0, 0
            for c in range(a.max_chunks):
                if gh.is_cancel_requested:
                    node.cancel_all(); end = 'cancelled'; break
                x, state, jpg, src = node.obs(a.max_age)
                with open(os.path.join(tdir, f'c{c:02d}.jpg'), 'wb') as im:
                    im.write(jpg)
                sm = to_model_state(state)
                raw, lat = infer(x, sm, a.seed + c, task)
                k = min(a.exec_steps, len(raw))
                cmd, ok, reasons, notes = adapt(smooth_chunk(raw, sm, a.smooth)[:k], state, dt, lim, True)
                d_ee_cm = float(np.linalg.norm(fk(cmd[-1]) - fk(cmd[0])) * 100) if ok else None
                rec = dict(trial_id=trial, chunk=c, time=datetime.datetime.now().isoformat(timespec='milliseconds'),
                           mode=a.mode, env='real', input_source=dict(src, topic=a.img_topic, jpg=f'c{c:02d}.jpg'),
                           model=ckpt_name(ckpt), adapter=adapter, task=task, state_ros=state.round(5).tolist(),
                           state_model=sm.round(5).tolist(), latency_ms=round(lat, 1), raw_chunk=raw.round(5).tolist(),
                           cmd_exec=cmd.round(5).tolist(), ee_move_cm=d_ee_cm, ok=ok, reasons=reasons[:10],
                           n_reasons=len(reasons), notes=notes, sent=False)
                if not ok:   # 범위·속도·높이 밖 → 전송 없이 거부, 사유 기록
                    log(rec); run.update(approach_end='rejected', n_chunks=c + 1, n_sent=n_sent)
                    return finish(False, f'어댑터 거부(chunk {c}): {reasons[0]}')
                if not a.no_send:
                    rec['arm_result'] = list(node.wait(node.send(node.arm, ARM, cmd, dt), k * dt + 5))
                    rec['sent'] = True; n_sent += 1
                else:
                    time.sleep(k * dt)
                log(rec)
                fb.stage, fb.step = 'reach', n_sent * k
                gh.publish_feedback(fb)
                if c >= 1 and d_ee_cm < a.still_cm:
                    end = 'still'; break
            run.update(approach_end=end, n_chunks=c + 1, n_sent=n_sent, approach_s=round(time.time() - run['t_start'], 2))
            if end == 'cancelled':
                return finish(False, 'cancelled')
            # 3) 선 병만 후퇴(평가 설정 v1)
            if run['retract_m'] > 0 and not a.no_send:
                _, s_end, _, _ = node.obs(a.max_age)
                path, err = retract_path(s_end, run['retract_m'], lim=lim)
                run.update(retract_from=s_end.round(4).tolist(), retract_to=path[-1].round(4).tolist())
                node.wait(node.send(node.arm, ARM, path, 2.0 / a.speed / len(path)), 10 / a.speed)
                time.sleep(0.3)
            if a.no_send:
                return finish(False, f'no-send 드라이런 끝({end}, chunk {c + 1})')
            if a.return_start:   # 12/10 단독 시험: 접근 자세로 두면 joint2·3 토크가 커서 복귀
                node.wait(node.send(node.arm, ARM, [START_POSE_ROS], 3.0 / a.speed), 10 / a.speed)
                run['returned_start'] = True
            return finish(True, f'approach done: {end}, chunk {c + 1}, {run["approach_s"]} s, trial {trial}')

        with busy:
            try:
                ok, msg = outcome()
            except Exception as e:   # 통신·시간 초과 등: 팔 멈추고 실패 반환(기록 남김)
                node.cancel_all()
                ok, msg = finish(False, f'{type(e).__name__}: {e}')
        if gh.is_cancel_requested and msg == 'cancelled':
            gh.canceled()
        elif ok:
            gh.succeed()
        else:
            gh.abort()
        return Pick.Result(success=ok, message=msg)

    ActionServer(node, Pick, '/manipulation/pick', execute_callback=execute, callback_group=ReentrantCallbackGroup(),
                 goal_callback=lambda _: GoalResponse.REJECT if busy.locked() else GoalResponse.ACCEPT,
                 cancel_callback=lambda _: CancelResponse.ACCEPT)
    node.get_logger().info(f'/manipulation/pick 대기: {ckpt_name(ckpt)} {adapter} on {dev}, send={not a.no_send}, mode={a.mode}')
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        node.cancel_all()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
