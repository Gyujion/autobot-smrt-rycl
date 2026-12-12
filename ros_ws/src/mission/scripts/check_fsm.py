#!/usr/bin/env python3
"""자가 검증: 로봇 없이 한 프로세스에서 fake_servers.py의 가상 환경으로 mission_fsm.py 전체 미션 실행.

    source ros_ws/install/setup.bash && ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
        python3 ros_ws/src/mission/scripts/check_fsm.py

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/check_fsm.py. 실제 waypoints.yaml과 SRDF 프리셋 사용.
1. "clean all", 자동 확인: 본 물체(can, pet, carton)마다 가서 INSPECT 하고 바로(12-10) 접근·집기·운반·도킹·놓기·후진한다(첫 INSPECT 는 확신 부족으로 REINSPECT). CHECK_BINS 없음,
   셋을 다 넣었으면 SCAN 없이 바로 RETURN_HOME.
   RETURN_HOME, DONE까지 진행하며 Nav2 주행 중 /cmd_vel 발행이 없고 모든 팔 프리셋이 사용되어야 한다.
2. "pick up the cans", /mission/answer로 응답: 캔은 "yes"로 확인하여 수거하고 나머지는 건너뛴다.
3. 잡담과 "stop"(도중 정지 명령 없음)을 거절하고 INIT에서 계속 대기한다.
4. 수거함 도달 불가: 한 번 재시도 후 PUT_DOWN, PATROL(k) 재개.
5. 집기 실패: 재시도 1회 뒤 blacklisted, 3개에 안 세므로 순찰을 끝까지 돈 뒤 RETURN_HOME.
6. 접근은 되고 그리퍼가 헛잡음(FSM 잡기 판정): 그리퍼 열고 재시도, 두 번이면 blacklisted, 수거함으로 안 감.
7. 장애물 상자(VLM box): obstacle 로 기억하고 안 집음, 캔은 집음.
8. Nav2 가 매번 바로 실패(Start occupied): 빈 반복 없이 기다리다 NAV_STUCK 으로 INIT.
9. 가짜 후보를 VLM 이 nothing 이라 함: ignored 로 지우고 캔만 수거.
10. 안 본 바닥 탐색: home 에서 먼 물체 셋을 다음 시점으로 가서 찾고 수거.
11. 물체가 둘뿐: 끝까지 탐색한 뒤 '찾은 것만 집을까?'에 yes -> 둘 다 수거.
독립 ROS domain에서 실행해야 한다. 같은 domain의 다른 노드는 검증에 영향을 준다.
"""
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import MultiThreadedExecutor

from fake_servers import FakeServers
from mission_fsm import ARM_PRESETS, MissionFSM, load, srdf_pose
from recycling_interfaces.srv import Command

WAYPOINTS = Path(__file__).resolve().parents[2] / 'navigation/config/waypoints.yaml'


def call(fsm, client, text):
    reply = fsm.wait(client.call_async(Command.Request(text=text)), 15.0)
    assert reply is not None, f'no reply to "{text}"'
    print(f'  "{text}": {"OK" if reply.accepted else "NO"} {reply.reply}', flush=True)
    return reply


def run_episode(fsm):
    t = threading.Thread(target=fsm.run, kwargs={'episodes': 1}, daemon=True)
    t.start()
    while not fsm.waiting:
        time.sleep(0.05)
    return t


def main():
    rclpy.init()
    frame, patrol, bins, initial, _ = load(WAYPOINTS)
    fake = FakeServers(speed=1.0, unsure_first=True)
    arm = {n: srdf_pose(n) for n in ARM_PRESETS}
    fsm = MissionFSM(frame, patrol, bins, initial, objects=3, laps=1, scan_time=1.0, auto_confirm=True, arm_poses=arm,
                     cmd_vel='/cmd_vel')  # fake_servers 는 /cmd_vel 을 적분(collision_monitor 없음)
    chat = rclpy.create_node('chat')
    orders = chat.create_client(Command, '/mission/command')
    answers = chat.create_client(Command, '/mission/answer')
    executor = MultiThreadedExecutor()
    for n in (fake, fsm, chat):
        executor.add_node(n)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    assert orders.wait_for_service(timeout_sec=10.0)

    # 1. 전체 미션
    t0 = time.monotonic()
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    t.join(300.0)
    assert not t.is_alive(), fsm.history[-10:]
    h = fsm.history
    status = sorted((o['category'], o['status']) for o in fsm.summary)
    assert status == [('can', 'picked'), ('carton', 'picked'), ('pet', 'picked')], fsm.summary
    # SCAN 은 없을 수 있음: 순찰 경로(12-05 전체 경기장)에서는 물체가 주행 중에 먼저 보여 PATROL -> GOTO_OBJECT
    for state in ('INIT', 'PATROL', 'GOTO_OBJECT', 'INSPECT', 'REINSPECT', 'CONFIRM', 'APPROACH', 'PICK',
                  'NAV_TO_BIN', 'DOCK', 'PLACE', 'VERIFY_PLACE', 'UNDOCK', 'RETURN_HOME', 'DONE'):
        assert state in h, (state, h)
    # 12-10: 보면 바로 집기 = INSPECT 3 번(+ REINSPECT), 첫 집기는 첫 INSPECT 바로 뒤(둘째 INSPECT 전), CHECK_BINS 없음,
    # 셋 다 넣었으면 SCAN 없이 바로 집으로
    ins = [i for i, x in enumerate(h) if x == 'INSPECT']
    assert len(ins) == 3 and ins[0] < h.index('APPROACH') < ins[1], h
    assert 'CHECK_BINS' not in h and 'SCAN' not in h and h[-4:] == ['UNDOCK', 'PATROL', 'RETURN_HOME', 'DONE'], h
    assert sorted(fake.picks) == ['can', 'carton', 'pet'], fake.picks
    assert fake.cmd_vel_while_nav == 0 and fake.cmd_vel_count > 0, (fake.cmd_vel_while_nav, fake.cmd_vel_count)
    used = {name for name, j in arm.items() if [round(v, 4) for v in j.values()] in fake.arm_goals}
    assert used >= set(ARM_PRESETS) - {'look', 'drop'}, used  # drop 은 PUT_DOWN 에서만(4 번), look 은 이제 안 씀(REINSPECT 는 observe)
    assert {bins[c][:2] for c in bins} <= set(fake.nav_goals), fake.nav_goals
    first = f'mission: {len(h)} states in {time.monotonic() - t0:.0f} s, 3 picked'

    # 2. 캔만 수거하며 /mission/answer로 질문에 응답
    fake.reset_world()
    fake.unsure_first, fsm.auto_confirm, fsm.history = False, False, []
    t = run_episode(fsm)
    call(fsm, orders, 'pick up the cans')
    asked = []
    while t.is_alive():
        if fsm.question:
            asked.append(fsm.question)
            call(fsm, answers, 'yes')
            while fsm.question:
                time.sleep(0.05)
        time.sleep(0.05)
    status = sorted((o['category'], o['status']) for o in fsm.summary)
    assert status == [('can', 'picked'), ('carton', 'skipped'), ('pet', 'skipped')], fsm.summary
    assert asked == ['can'] and 'CONFIRM' in fsm.history, (asked, fsm.history)

    # 3. 잡담과 stop 은 명령이 아님: INIT 에서 계속 대기
    fake.reset_world()
    fsm.history = []
    t = run_episode(fsm)
    for text in ('what is the weather today?', 'stop'):
        assert not call(fsm, orders, text).accepted
    assert fsm.waiting and fsm.history == ['INIT'], fsm.history

    # 4. 수거함에 도달 불가: 한 번 재시도 후 PUT_DOWN, PATROL(k) 재개(플로우차트), 미션은 끝까지 종료
    fake.reset_world()
    fake.fail, fsm.auto_confirm, fsm.history = {'bin'}, True, []  # 3의 실행이 INIT에서 대기 중
    call(fsm, orders, 'pick up the cans')
    t.join(300.0)
    h = fsm.history
    assert not t.is_alive() and h.count('NAV_TO_BIN') == 2 and h[h.index('PUT_DOWN') + 1] == 'PATROL', h
    assert ('can', 'place_failed') in [(o['category'], o['status']) for o in fsm.summary], fsm.summary
    fake.fail = set()

    # 5. 집기는 늘 실패: blacklisted 는 종료 판정(picked + skipped)에 안 들어감 -> 순찰 끝까지
    fake.reset_world()
    fake.fail, fsm.history = {'pick'}, []
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    t.join(300.0)
    h = fsm.history
    assert not t.is_alive() and {o['status'] for o in fsm.summary} == {'blacklisted'}, fsm.summary
    assert h.count('PICK') == 6 and h[-2:] == ['RETURN_HOME', 'DONE'] and h.count('PATROL') >= 2, h
    fake.fail = set()

    # 6. VLA 접근 성공, 그리퍼 닫았는데 빈손(FSM 잡기 판정)
    fake.reset_world([('can', 0.95, 0.60)])
    fake.fail, fsm.history, fsm.n_objects = {'grasp'}, [], 1  # 물체 하나만: 하나 찾으면 탐색 끝
    t = run_episode(fsm)
    call(fsm, orders, 'pick up the cans')
    t.join(300.0)
    h = fsm.history
    assert not t.is_alive() and h.count('PICK') == 2 and 'NAV_TO_BIN' not in h, h
    assert [(o['category'], o['status']) for o in fsm.summary] == [('can', 'blacklisted')] and fake.grip_pos > 0.02, \
        (fsm.summary, fake.grip_pos)
    fake.fail = set()

    # 7. 장애물 상자: VLM 이 box -> obstacle(안 집음), 캔만 수거
    fake.reset_world([('can', 0.95, 0.60), ('box', 0.90, 1.30)])
    # 12-11(4407e22): 종류를 다 처리하면 미확인 자리(상자)를 안 보고 집으로 -> n_objects 1 이면 상자를 INSPECT 안 함.
    # 상자 판정을 보려고 2 로: 캔을 넣어도 끝이 아니므로 상자를 보러 감, 그 뒤 탐색 끝(11 번처럼 묻지 않음)
    fake.picks, fsm.history, fsm.n_objects = [], [], 2  # 재활용품은 캔 하나(box 는 안 셈)
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    t.join(300.0)
    status = sorted((o['category'], o['status']) for o in fsm.summary)
    assert not t.is_alive() and status == [('box', 'obstacle'), ('can', 'picked')], fsm.summary
    assert fake.picks == ['can'], fake.picks

    # 9. 가짜 후보(VLM nothing): ignored 로 기억하고 장애물에서 지움, 캔만 수거
    fake.reset_world([('can', 0.95, 0.60), ('nothing', 0.90, 1.30)])
    fake.picks, fsm.history, fsm.n_objects = [], [], 2  # 7 번과 같은 이유(12-11)
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    t.join(300.0)
    status = sorted((o['category'], o['status']) for o in fsm.summary)
    assert not t.is_alive() and ('can', 'picked') in status and ('', 'ignored') in status, fsm.summary
    assert fake.picks == ['can'], fake.picks

    # 10. 안 본 바닥 탐색(12-10): home 에서 1 m 넘게 떨어진 물체 -> home 둘러보기로는 못 찾고 다음 시점으로 가서 찾음
    fake.reset_world([('can', 1.60, 1.50), ('pet', 0.40, 1.65), ('carton', 1.55, 0.45)])
    fake.picks, fsm.history, fsm.n_objects = [], [], 3
    legs = fsm.explore_legs
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    t.join(300.0)
    picked = {o['category'] for o in fsm.summary if o['status'] == 'picked'}
    assert not t.is_alive() and picked == {'can', 'carton', 'pet'}, fsm.summary  # 가짜 잡기 재시도로 놓았다 다시 집으면 기록이 하나 더
    assert fsm.explorer is not None and fsm.explore_legs > legs, (fsm.explore_legs, legs)
    explored = fsm.explore_legs - legs

    # 11. 물체가 둘뿐: 보이는 대로 둘 다 넣고 끝까지 탐색(본 바닥 95 % 또는 갈 자리 없음) -> 묻지 않고 끝 보고(못 찾은 carton)
    fake.reset_world([('can', 0.95, 0.60), ('pet', 1.45, 0.95)])
    fake.picks, fsm.history, fsm.n_objects, fsm.auto_confirm = [], [], 3, False
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    asked = []
    while t.is_alive():
        if fsm.question:
            asked.append(fsm.question)
            call(fsm, answers, 'yes')
            while fsm.question:
                time.sleep(0.05)
        time.sleep(0.05)
    picked = {o['category'] for o in fsm.summary if o['status'] == 'picked'}
    assert 'partial' not in asked and picked == {'can', 'pet'}, (asked, fsm.summary)
    fsm.auto_confirm = True

    # 8. Nav2 가 매번 바로 실패(Start occupied): 빈 반복 없이 뒤로 빠지고 기다리다 STUCK_N 번이면 NAV_STUCK 으로 INIT
    fake.reset_world()
    fake.fail, fsm.history, fsm.n_objects = {'nav_now'}, [], 3
    t0 = time.monotonic()
    t = run_episode(fsm)
    call(fsm, orders, 'clean all')
    while time.monotonic() - t0 < 120 and not (fsm.waiting and fsm.history.count('INIT') >= 2):
        time.sleep(0.1)
    h, took = fsm.history, time.monotonic() - t0
    assert fsm.waiting and h.count('INIT') >= 2 and h.count('PATROL') <= 8 and took > 5, (round(took, 1), h)
    fake.fail = set()

    print(f'check_fsm: OK ({first}; cans only: 1 picked after "yes", 2 skipped; small talk and stop refused; '
          f'bin unreachable: PUT_DOWN, patrol on; pick fails: blacklisted, not counted; empty grasp: opened, blacklisted; '
          f'box: obstacle, not picked; VLM nothing: ignored; far objects: {explored} explore views, 3 picked; only 2 objects: asked, 2 picked; Nav2 failing at once: NAV_STUCK after {h.count("PATROL")} tries in {took:.0f} s)')
    executor.shutdown()
    spin.join(2.0)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
