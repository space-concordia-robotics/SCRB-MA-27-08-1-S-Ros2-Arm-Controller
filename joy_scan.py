#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class JoyScan(Node):
    def __init__(self):
        super().__init__('joy_scan')
        self.last_axes = None
        self.last_buttons = None
        self.sub = self.create_subscription(Joy, '/joy', self.callback, 10)
        self.get_logger().info(
            'Scanning... move ONE control at a time and watch the output.')

    def callback(self, msg: Joy):
        if self.last_axes is None:
            self.last_axes = list(msg.axes)
            self.last_buttons = list(msg.buttons)
            return

        for i, (old, new) in enumerate(zip(self.last_axes, msg.axes)):
            if abs(old - new) > 0.05:
                print(f"AXIS  {i:2d}  changed:  {old:+.2f} -> {new:+.2f}")

        for i, (old, new) in enumerate(zip(self.last_buttons, msg.buttons)):
            if old != new:
                state = "PRESSED" if new == 1 else "released"
                print(f"BUTTON {i:2d}  {state}")

        self.last_axes = list(msg.axes)
        self.last_buttons = list(msg.buttons)


def main():
    rclpy.init()
    node = JoyScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
