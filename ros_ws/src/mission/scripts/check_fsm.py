#!/usr/bin/env python3
"""Self-check: the whole mission of mission_fsm.py in fake_servers.py's small world, one process, no robot.

    source ros_ws/install/setup.bash && ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
        python3 ros_ws/src/mission/scripts/check_fsm.py

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/check_fsm.py. Uses the real waypoints.yaml and the SRDF presets.
1. "clean all", auto-confirm: all three objects (can, pet, carton on the patrol loop) found while patrolling or by
   SCAN, inspected (the first one unsure -> REINSPECT), approached, picked, carried, docked, placed, undocked;
   RETURN_HOME, DONE; no /cmd_vel while Nav2 drove; every arm preset used
2. "pick up the cans", answers through /mission/answer: the can confirmed "yes" and picked, the others skipped
3. small talk refused, then a stop order while Nav2 drives (GOTO_OBJECT): Nav2 cancelled, back to INIT
Run it on its own ROS domain: anything else on the domain mixes in.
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

    # 1. the whole mission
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

    # 2. only the cans, the question answered on /mission/answer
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

    # 3. small talk, then stop while Nav2 drives
    fake.reset_world()
    fsm.history = []
    t = run_episode(fsm)
    assert not call(fsm, orders, 'what is the weather today?').accepted
    call(fsm, orders, 'clean all')
    while not (fsm.history[-1:] == ['GOTO_OBJECT'] and fake.active_goals):  # Nav2 driving
        time.sleep(0.02)
    assert call(fsm, orders, 'stop').accepted
    end = time.monotonic() + 10.0
    while not fsm.waiting and time.monotonic() < end:
        time.sleep(0.05)
    assert fsm.waiting and fsm.history[-1] == 'INIT' and fake.active_goals == 0, (fsm.history, fake.active_goals)

    # 4. the bin unreachable: one retry, PUT_DOWN, then PATROL(k) goes on (flowchart), the run still ends
    fake.reset_world()
    fake.fail, fsm.auto_confirm, fsm.history = {'bin'}, True, []  # episode 3's run still waits in INIT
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
