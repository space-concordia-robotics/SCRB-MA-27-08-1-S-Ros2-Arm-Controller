#!/usr/bin/env python3
import sys, select, termios, tty
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

AXIS_COUNT = 6
BUTTON_COUNT = 29
STICK_X, STICK_Y, STICK_Z = 0, 1, 5
B2, D1 = 3, 4
STEP = 0.2

HELP = """
IK Keyboard Teleop (real keypresses -> /joy)
---------------------------------------------
  m        toggle Wheels <-> Arm mode (only press if NOT already in Servo mode)
  w / s    forward / back
  a / d    left / right
  q / e    up / down
  space    stop (zero all axes)
  x        quit
Deadman (D1) is held automatically the whole time this runs.
---------------------------------------------
"""

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('ik_keyboard_teleop')
        self.pub = self.create_publisher(Joy, '/joy', 10)
        self.axes = [0.0] * AXIS_COUNT
        self.pending_toggle = False
        self.create_timer(0.1, self.tick)

    def tick(self):
        msg = Joy()
        msg.header.frame_id = 'joy'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = list(self.axes)
        buttons = [0] * BUTTON_COUNT
        buttons[D1] = 1
        if self.pending_toggle:
            buttons[B2] = 1
            self.pending_toggle = False
        msg.buttons = buttons
        self.pub.publish(msg)

def get_key(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = KeyboardTeleop()
    print(HELP)
    try:
        while rclpy.ok():
            key = get_key(settings, 0.1)
            if key == 'm':
                node.pending_toggle = True
                print("Sent mode toggle (B2)")
            elif key == 'w': node.axes[STICK_Y] = STEP
            elif key == 's': node.axes[STICK_Y] = -STEP
            elif key == 'a': node.axes[STICK_X] = -STEP
            elif key == 'd': node.axes[STICK_X] = STEP
            elif key == 'q': node.axes[STICK_Z] = STEP
            elif key == 'e': node.axes[STICK_Z] = -STEP
            elif key == ' ':
                node.axes = [0.0] * AXIS_COUNT
                print("Stopped")
            elif key == 'x':
                break
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        node.axes = [0.0] * AXIS_COUNT
        node.tick()
        rclpy.spin_once(node, timeout_sec=0.1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
