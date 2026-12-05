#!/usr/bin/env python3
"""
Keyboard -> MoveIt Servo Twist bridge (v3: status warnings + auto-home escape).

Move (linear):
  w / s   -> move +X / -X (forward/back)
  a / d   -> move +Y / -Y (left/right)
  q / e   -> move +Z / -Z (up/down)

Rotate (angular):
  i / k   -> pitch up / down
  j / l   -> yaw left / right
  u / o   -> roll left / right

  SPACE   -> stop moving
  h       -> AUTO-HOME: leave Servo, drive arm to the safe bent pose
  z       -> quit
"""

import sys
import termios
import tty
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from moveit_msgs.msg import ServoStatus

STEP = 0.5  # unitless scale, -1 to 1 range

# key -> (linear_x, linear_y, linear_z, angular_x, angular_y, angular_z)
KEY_MAP = {
    'w': (STEP, 0.0, 0.0, 0.0, 0.0, 0.0),
    's': (-STEP, 0.0, 0.0, 0.0, 0.0, 0.0),
    'a': (0.0, STEP, 0.0, 0.0, 0.0, 0.0),
    'd': (0.0, -STEP, 0.0, 0.0, 0.0, 0.0),
    'q': (0.0, 0.0, STEP, 0.0, 0.0, 0.0),
    'e': (0.0, 0.0, -STEP, 0.0, 0.0, 0.0),
    'u': (0.0, 0.0, 0.0, STEP, 0.0, 0.0),
    'o': (0.0, 0.0, 0.0, -STEP, 0.0, 0.0),
    'i': (0.0, 0.0, 0.0, 0.0, STEP, 0.0),
    'k': (0.0, 0.0, 0.0, 0.0, -STEP, 0.0),
    'j': (0.0, 0.0, 0.0, 0.0, 0.0, STEP),
    'l': (0.0, 0.0, 0.0, 0.0, 0.0, -STEP),
}

JOINT_NAMES = [
    "shoulder_yaw",
    "shoulder_pitch",
    "elbow_pitch",
    "elbow_roll",
    "wrist_pitch",
    "wrist_roll",
]

# Same safe, bent "home" pose we set in initial_positions.yaml -- known to be
# well away from the wrist_pitch~0 singularity.
HOME_POSITIONS = {
    "shoulder_yaw": 0.5,
    "shoulder_pitch": -0.1,
    "elbow_pitch": 0.5,
    "elbow_roll": -0.33,
    "wrist_pitch": 0.68,
    "wrist_roll": 0.57,
}


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
    return key


class KeyboardToServo(Node):
    def __init__(self):
        super().__init__('keyboard_to_servo')
        self.twist_pub = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_trajectory_controller/joint_trajectory', 10)
        self.current = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.timer = self.create_timer(0.05, self.publish_current)

        self.status_sub = self.create_subscription(
            ServoStatus, '/servo_node/status', self.on_status, 10)
        self._last_status_print = 0.0
        self._halted = False

    def publish_current(self):
        # Don't stream twist commands while auto-homing.
        if self._halted:
            return
        lx, ly, lz, ax, ay, az = self.current
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = lx
        msg.twist.linear.y = ly
        msg.twist.linear.z = lz
        msg.twist.angular.x = ax
        msg.twist.angular.y = ay
        msg.twist.angular.z = az
        self.twist_pub.publish(msg)

    def on_status(self, msg: ServoStatus):
        now = time.monotonic()
        if now - self._last_status_print < 1.0:
            return  # throttle so it doesn't spam the terminal
        if msg.code == ServoStatus.HALT_FOR_SINGULARITY:
            print("\n*** HALTED at a singularity. Press SPACE, then 'h' to auto-home. ***")
            self._last_status_print = now
        elif msg.code == ServoStatus.DECELERATE_FOR_APPROACHING_SINGULARITY:
            print("Approaching a singularity -- Servo is decelerating. Consider a different direction.")
            self._last_status_print = now

    def auto_home(self):
        """Leave Servo's Cartesian path entirely and drive straight to the
        known-safe bent 'home' pose using the joint trajectory controller,
        same idea as the reference doc's A2 auto-home escape."""
        print("Auto-homing... (bypassing Servo, using direct joint control)")
        self.current = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._halted = True
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [HOME_POSITIONS[j] for j in JOINT_NAMES]
        point.time_from_start = Duration(sec=3, nanosec=0)
        msg.points = [point]
        self.traj_pub.publish(msg)

        def resume():
            time.sleep(3.5)
            self._halted = False
            print("Auto-home complete. Servo control resumed.")

        threading.Thread(target=resume, daemon=True).start()


def main():
    settings = termios.tcgetattr(sys.stdin.fileno())
    rclpy.init()
    node = KeyboardToServo()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(__doc__)

    try:
        while rclpy.ok():
            key = get_key(settings)
            if key == 'z':
                node.current = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                break
            elif key == ' ':
                node.current = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                print("Stopped")
            elif key == 'h':
                node.auto_home()
            elif key in KEY_MAP:
                node.current = KEY_MAP[key]
                print(f"Moving: {node.current}")
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
