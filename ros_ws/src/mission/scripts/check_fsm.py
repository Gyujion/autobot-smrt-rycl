#!/usr/bin/env python3
"""자가 검증: 로봇 없이 한 프로세스에서 fake_servers.py의 가상 환경으로 mission_fsm.py 전체 미션 실행.

    source ros_ws/install/setup.bash && ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
        python3 ros_ws/src/mission/scripts/check_fsm.py

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/check_fsm.py. 실제 waypoints.yaml과 SRDF 프리셋 사용.
1. "clean all", 자동 확인: 순찰 또는 SCAN으로 세 물체(can, pet, carton)를 발견하고 판별한다.
   첫 물체는 확신 부족으로 REINSPECT를 거친 뒤 접근·집기·운반·도킹·놓기·후진한다.
   RETURN_HOME, DONE까지 진행하며 Nav2 주행 중 /cmd_vel 발행이 없고 모든 팔 프리셋이 사용되어야 한다.
2. "pick up the cans", /mission/answer로 응답: 캔은 "yes"로 확인하여 수거하고 나머지는 건너뛴다.
3. 잡담을 거절한 뒤 Nav2 주행(GOTO_OBJECT) 중 정지 명령: Nav2를 취소하고 INIT으로 돌아간다.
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
    frame, patrol, bins, initial = load(WAYPOINTS)
    fake = FakeServers(speed=1.0, unsure_first=True)
    arm = {n: srdf_pose(n) for n in ARM_PRESETS}
    fsm = MissionFSM(frame, patrol, bins, initial, objects=3, laps=1, scan_time=1.0, auto_confirm=True, arm_poses=arm)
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
    for state in ('INIT', 'PATROL', 'SCAN', 'GOTO_OBJECT', 'INSPECT', 'REINSPECT', 'CONFIRM', 'APPROACH', 'PICK',
                  'NAV_TO_BIN', 'DOCK', 'PLACE', 'VERIFY_PLACE', 'UNDOCK', 'RETURN_HOME', 'DONE'):
        assert state in h, (state, h)
    assert sorted(fake.picks) == ['can', 'carton', 'pet'], fake.picks
    assert fake.cmd_vel_while_nav == 0 and fake.cmd_vel_count > 0, (fake.cmd_vel_while_nav, fake.cmd_vel_count)
    used = {name for name, j in arm.items() if [round(v, 4) for v in j.values()] in fake.arm_goals}
    assert used == set(ARM_PRESETS), used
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

    # 3. 잡담을 거절한 뒤 Nav2 주행 중 정지
    fake.reset_world()
    fsm.history = []
    t = run_episode(fsm)
    assert not call(fsm, orders, 'what is the weather today?').accepted
    call(fsm, orders, 'clean all')
    while not (fsm.history[-1:] == ['GOTO_OBJECT'] and fake.active_goals):  # Nav2 주행 중
        time.sleep(0.02)
    assert call(fsm, orders, 'stop').accepted
    end = time.monotonic() + 10.0
    while not fsm.waiting and time.monotonic() < end:
        time.sleep(0.05)
    assert fsm.waiting and fsm.history[-1] == 'INIT' and fake.active_goals == 0, (fsm.history, fake.active_goals)

    # 4. 수거함에 도달 불가: 한 번 재시도 후 PUT_DOWN, PATROL(k) 재개(플로우차트), 미션은 끝까지 종료
    fake.reset_world()
    fake.fail, fsm.auto_confirm, fsm.history = {'bin'}, True, []  # 에피소드 3의 실행은 아직 INIT에서 대기 중
    call(fsm, orders, 'pick up the cans')
    t.join(300.0)
    h = fsm.history
    assert not t.is_alive() and h.count('NAV_TO_BIN') == 2 and h[h.index('PUT_DOWN') + 1] == 'PATROL', h
    assert ('can', 'place_failed') in [(o['category'], o['status']) for o in fsm.summary], fsm.summary
    fake.fail = set()

    print(f'check_fsm: OK ({first}; cans only: 1 picked after "yes", 2 skipped; small talk refused; stop while driving; '
          f'bin unreachable: PUT_DOWN, patrol on)')
    executor.shutdown()
    spin.join(2.0)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
