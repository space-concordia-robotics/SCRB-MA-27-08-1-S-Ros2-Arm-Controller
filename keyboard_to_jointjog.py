#!/usr/bin/env python3
"""
Keyboard -> MoveIt Servo JOINT JOG bridge (diagnostic test).
This moves individual joints directly through Servo, WITHOUT using
inverse kinematics -- so it should never hit a "singularity" warning.

  1 / 2   -> shoulder_yaw   + / -
  3 / 4   -> shoulder_pitch + / -
  5 / 6   -> elbow_pitch    + / -
  7 / 8   -> elbow_roll     + / -
  9 / 0   -> wrist_pitch    + / -
  SPACE   -> stop
  z       -> quit
"""

import sys
import termios
import tty
import threading

import rclpy
from rclpy.node import Node
from control_msgs.msg import JointJog

STEP = 0.5

KEY_MAP = {
    '1': ('shoulder_yaw', STEP),
    '2': ('shoulder_yaw', -STEP),
    '3': ('shoulder_pitch', STEP),
    '4': ('shoulder_pitch', -STEP),
    '5': ('elbow_pitch', STEP),
    '6': ('elbow_pitch', -STEP),
    '7': ('elbow_roll', STEP),
    '8': ('elbow_roll', -STEP),
    '9': ('wrist_pitch', STEP),
    '0': ('wrist_pitch', -STEP),
}

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
    return key

class KeyboardToJointJog(Node):
    def __init__(self):
        super().__init__('keyboard_to_jointjog')
        self.pub = self.create_publisher(JointJog, '/servo_node/delta_joint_cmds', 10)
        self.current_joint = None
        self.current_vel = 0.0
        self.timer = self.create_timer(0.05, self.publish_current)

    def publish_current(self):
        if self.current_joint is None:
            return
        msg = JointJog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = [self.current_joint]
        msg.velocities = [self.current_vel]
        msg.duration = 0.0
        self.pub.publish(msg)

def main():
    settings = termios.tcgetattr(sys.stdin.fileno())
    rclpy.init()
    node = KeyboardToJointJog()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    print(__doc__)
    try:
        while rclpy.ok():
            key = get_key(settings)
            if key == 'z':
                node.current_joint = None
                break
            elif key == ' ':
                node.current_joint = None
                print("Stopped")
            elif key in KEY_MAP:
                joint, vel = KEY_MAP[key]
                node.current_joint = joint
                node.current_vel = vel
                print(f"Jogging: {joint} at {vel}")
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
