#!/usr/bin/env python3
"""
Keyboard -> arm joint teleop bridge.
Press keys in THIS terminal window (must be the active/focused window)
to nudge each joint up or down. Watch the arm move in RViz.

Controls:
  q / a   -> shoulder_yaw   + / -
  w / s   -> shoulder_pitch + / -
  e / d   -> elbow_pitch    + / -
  r / f   -> elbow_roll     + / -
  t / g   -> wrist_pitch    + / -
  y / h   -> wrist_roll     + / -
  z       -> reset all joints to 0
  x       -> quit
"""

import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

JOINT_NAMES = [
    "shoulder_yaw",
    "shoulder_pitch",
    "elbow_pitch",
    "elbow_roll",
    "wrist_pitch",
    "wrist_roll",
]

STEP_SIZE = 0.05      # radians per key press
JOINT_LIMIT = 1.5     # safety clamp

# key -> (joint_index, direction)
KEY_MAP = {
    'q': (0, +1), 'a': (0, -1),   # shoulder_yaw
    'w': (1, +1), 's': (1, -1),   # shoulder_pitch
    'e': (2, +1), 'd': (2, -1),   # elbow_pitch
    'r': (3, +1), 'f': (3, -1),   # elbow_roll
    't': (4, +1), 'g': (4, -1),   # wrist_pitch
    'y': (5, +1), 'h': (5, -1),   # wrist_roll
}


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
    return key


class KeyboardToArm(Node):
    def __init__(self):
        super().__init__('keyboard_to_arm')
        self.positions = [0.0] * len(JOINT_NAMES)
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_trajectory_controller/joint_trajectory', 10)

    def publish_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = list(self.positions)
        point.time_from_start = Duration(sec=0, nanosec=200_000_000)
        msg.points = [point]
        self.pub.publish(msg)


def main():
    settings = termios.tcgetattr(sys.stdin.fileno())

    rclpy.init()
    node = KeyboardToArm()

    print(__doc__)

    try:
        while rclpy.ok():
            key = get_key(settings)

            if key == 'x':
                break
            elif key == 'z':
                node.positions = [0.0] * len(JOINT_NAMES)
                print("Reset all joints to 0")
            elif key in KEY_MAP:
                joint_index, direction = KEY_MAP[key]
                node.positions[joint_index] += direction * STEP_SIZE
                node.positions[joint_index] = max(
                    -JOINT_LIMIT, min(JOINT_LIMIT, node.positions[joint_index]))
                print(f"{JOINT_NAMES[joint_index]}: {node.positions[joint_index]:+.2f} rad")
            else:
                continue

            node.publish_trajectory()

    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
