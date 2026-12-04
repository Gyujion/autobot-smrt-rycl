#!/usr/bin/env python3
"""Give the robot an order in English: /mission/command of mission_fsm.py, prints its reply.

    ros2 run waffle_mission chat.py "pick up the cans"     # one order
    ros2 run waffle_mission chat.py                        # a prompt: one order per line, Ctrl+D or Ctrl+C ends

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/chat.py. Orders: "clean all", "pick up the cans and the
bottles", "stop", ... (command.py); the FSM starts on one in INIT and stops on "stop" in any state.
"""
import sys

import rclpy
from recycling_interfaces.srv import Command


def main():
    rclpy.init()
    node = rclpy.create_node('chat')
    client = node.create_client(Command, '/mission/command')
    if not client.wait_for_service(timeout_sec=5.0):
        print('no /mission/command: is mission_fsm.py running (same ROS_DOMAIN_ID)?', file=sys.stderr)
        sys.exit(1)
    orders = sys.argv[1:] and [' '.join(a for a in sys.argv[1:] if not a.startswith('--'))]
    try:
        while True:
            text = orders.pop() if orders else (None if len(sys.argv) > 1 else input('order> ').strip())
            if text is None:
                break
            if not text:
                continue
            future = client.call_async(Command.Request(text=text))
            rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
            reply = future.result()
            print(('OK   ' if reply.accepted else 'NO   ') + reply.reply if reply else 'no reply in 15 s', flush=True)
    except (EOFError, KeyboardInterrupt):
        print()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
