#!/usr/bin/env python3
"""GTA-style drive: RT = throttle, LT = brake/reverse, left stick X = steer. /joy -> /cmd_vel (TwistStamped)."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import TwistStamped


class GtaJoy(Node):
    def __init__(self):
        super().__init__('gta_joy')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.ax_steer, self.ax_lt, self.ax_rt = p('axis_steer', 0), p('axis_lt', 4), p('axis_rt', 5)
        self.rest = p('trigger_rest', 0.0)    # trigger value when released (game_controller_node, Xbox One S: 0.0 measured)
        self.press = p('trigger_press', -1.0)  # trigger value when fully pressed
        self.v_max, self.w_max = p('max_linear', 0.26), p('max_angular', 1.82)  # = diff_drive_controller limits
        self.armed = set()  # triggers seen at rest once; some drivers report 0 until first touch
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(Joy, '/joy', self.cb, 10)

    def trig(self, axes, i):
        v = axes[i]
        if abs(v - self.rest) < 0.05:
            self.armed.add(i)
        if i not in self.armed:
            return 0.0
        return min(max((v - self.rest) / (self.press - self.rest), 0.0), 1.0)

    def cb(self, msg):
        a = msg.axes
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.twist.linear.x = self.v_max * (self.trig(a, self.ax_rt) - self.trig(a, self.ax_lt))
        s = a[self.ax_steer]
        t.twist.angular.z = self.w_max * s * abs(s)  # squared, sign kept: fine control near center; stick left = +1 = turn left (CCW)
        self.pub.publish(t)


def main():
    rclpy.init()
    rclpy.spin(GtaJoy())


if __name__ == '__main__':
    main()
