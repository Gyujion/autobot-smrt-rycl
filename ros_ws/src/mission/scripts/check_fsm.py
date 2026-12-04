#!/usr/bin/env python3
"""Self-check: mission_fsm.py against fake_servers.py in one process, no robot.

    source ros_ws/install/setup.bash && python3 ros_ws/src/mission/scripts/check_fsm.py

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/check_fsm.py. Checks that the fake /cmd_vel watchdog catches a
second driver, that stop_nav() ends a running goal, and three full cycles (the first one through REINSPECT, every
GOTO_OBJECT left by handoff, near the object although the fake Nav2's first feedback says 0 m left like the real
one) with no /cmd_vel while a navigate_to_pose goal runs, then that each failure faults and falls back to PATROL.
Orders go through /mission/command as chat.py sends them (keywords, command.py): INIT ignores small talk,
starts on "clean all"; a "stop" ends a running Nav2 goal; INSPECT leaves a category that was not ordered.
Run it on its own ROS domain if anything else is up: ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.executors import MultiThreadedExecutor

from fake_servers import CANDIDATE, FakeServers
from mission_fsm import MissionFSM, srdf_pose
from recycling_interfaces.srv import Command

BINS = {'can': (2.0, 0.5, 0.0), 'pet': (2.0, 1.0, 0.0), 'carton': (2.0, 1.5, 0.0)}


def order(fsm, client, text):
    """chat.py's call: (accepted, reply)."""
    reply = fsm.wait(client.call_async(Command.Request(text=text)), 15.0)
    assert reply is not None, f'no reply to "{text}"'
    print(f'  order "{text}": {"OK" if reply.accepted else "NO"} {reply.reply}')
    return reply.accepted, reply.reply


def main():
    rclpy.init()
    fake = FakeServers(speed=1.0, absent_first=True)
    observe = srdf_pose('observe')
    fsm = MissionFSM('map', patrol=[(0.5, 0.5, 0.0)], bins=BINS, initial_pose=(0.5, 0.5, 0.0), handoff=0.3,
                     scan_time=2.0, approach_time=0.3, arm_pose=observe)
    executor = MultiThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(fsm)
    chat = rclpy.create_node('chat')
    client = chat.create_client(Command, '/mission/command')
    executor.add_node(chat)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    time.sleep(1.0)  # discovery

    # the watchdog sees a second driver: /cmd_vel while a goal runs
    assert fsm.nav_start(fsm.pose(5.0, 5.0))
    time.sleep(0.3)
    fsm.cmd_vel.publish(TwistStamped())
    time.sleep(0.3)
    assert fake.cmd_vel_while_nav == 1, fake.cmd_vel_while_nav
    # stop_nav() ends it before returning
    assert fsm.stop_nav() and fake.active_goals == 0 and fake.canceled == 1
    fake.cmd_vel_while_nav = fake.canceled = fake.cmd_vel_count = 0
    fake.cancel_left.clear()
    fsm.fault('self-check')  # the fault path logs and publishes (no state yet)

    # INIT waits for an order: small talk and a stop leave it waiting, "clean all" starts the three cycles
    run = threading.Thread(target=fsm.run, kwargs={'cycles': 3})
    run.start()
    assert client.wait_for_service(timeout_sec=5.0)
    time.sleep(0.5)
    assert order(fsm, client, 'What is the weather today?')[0] is False
    accepted, reply = order(fsm, client, 'stop')
    assert accepted and reply.startswith('not running'), reply
    time.sleep(0.5)
    assert fsm.history == ['INIT'] and fsm.waiting, fsm.history
    accepted, reply = order(fsm, client, 'Could you clean up all the trash?')
    assert accepted and reply.startswith('start collecting can, pet, carton'), reply
    run.join(120.0)
    assert not run.is_alive()
    h = fsm.history
    first = ['INIT', 'PATROL', 'SCAN', 'GOTO_OBJECT', 'INSPECT', 'REINSPECT', 'INSPECT', 'APPROACH', 'PICK', 'BIN',
             'PLACE']
    later = ['PATROL', 'SCAN', 'GOTO_OBJECT', 'INSPECT', 'APPROACH', 'PICK', 'BIN', 'PLACE']
    assert h == first + later + later, h
    assert fake.initial_poses == 1
    assert fake.arm_goals == [list(observe.values())], fake.arm_goals  # PATROL: arm to observe once, before driving
    assert fake.cmd_vel_count > 0 and fake.cmd_vel_while_nav == 0, (fake.cmd_vel_count, fake.cmd_vel_while_nav)
    assert fake.canceled == 3, fake.canceled  # every GOTO_OBJECT handed off
    assert all(0.15 < left < 0.3 for left in fake.cancel_left), fake.cancel_left  # ... at --handoff, not at once
    assert {BINS[c][:2] for c in BINS} <= set(fake.nav_goals), fake.nav_goals
    assert CANDIDATE in fake.nav_goals
    handoffs = f'{fake.canceled} goals cancelled before APPROACH at {min(fake.cancel_left):.2f}-{max(fake.cancel_left):.2f} m'

    # failures: a fault each, back to PATROL
    faults, fault = [], fsm.fault
    fsm.fault = lambda why: (faults.append(why), fault(why))
    fake.fail = {'pick'}
    assert fsm.pick() == 'PATROL' and faults[-1] == 'pick failed: fake failure', faults
    fake.fail = {'nav'}
    assert fsm.bin() == 'PATROL' and faults[-1] == 'bin ABORTED', faults
    fake.fail = {'inspect'}
    fsm.reinspected = False
    assert fsm.inspect() == 'REINSPECT' and fsm.inspect() == 'PATROL' and faults[-1] == 'nothing at the candidate'
    fake.fail = set()
    fsm.category = 'glass'
    assert fsm.bin() == 'PATROL' and faults[-1] == 'no bin_glass waypoint', faults
    fsm.candidate = PoseStamped()
    fsm.candidate.header.frame_id = 'odom'
    assert fsm.goto_object() == 'PATROL' and faults[-1].startswith("candidate in 'odom'"), faults
    fake.candidate = None
    time.sleep(0.6)
    assert fsm.scan() == 'PATROL'  # nothing seen in scan_time: no fault, patrol on
    assert len(faults) == 5, faults

    # a stop order ends a running Nav2 goal (here: in the middle of a long drive)
    result = []
    drive = threading.Thread(target=lambda: result.append(fsm.drive(fsm.pose(9.0, 9.0))))
    drive.start()
    time.sleep(0.5)
    accepted, reply = order(fsm, client, 'Halt the robot now.')
    drive.join(10.0)
    assert accepted and result == ['STOPPED'] and fake.active_goals == 0, (reply, result, fake.active_goals)
    fsm.stop_requested = False
    # an order for cans only: INSPECT leaves a PET bottle where it is
    order(fsm, client, 'pick up the cans')
    assert fsm.targets == ['can'], fsm.targets
    fake.categories = iter(['pet'])
    fsm.candidate, fsm.reinspected = fsm.pose(1.0, 1.0), False
    assert fsm.inspect() == 'PATROL' and len(faults) == 5

    print(f'check_fsm: OK ({len(h)} states, {fake.cmd_vel_count} /cmd_vel in APPROACH, none while Nav2 drove, '
          f'{handoffs}, 6 failure paths, orders: start, stop, '
          f'small talk, category filter)')
    executor.shutdown()  # then join: a spin thread still running when Python exits aborts it (rclpy, exit -6)
    spin.join()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
