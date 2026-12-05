#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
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

AXIS_TO_JOINT = {
    0: 0,
    1: 1,
    2: 2,
    3: 3,
}

STEP_SIZE = 0.02
DEADZONE = 0.15
JOINT_LIMIT = 1.5


class JoyToArm(Node):
    def __init__(self):
        super().__init__('joy_to_arm')
        self.positions = [0.0] * len(JOINT_NAMES)
        self.sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_trajectory_controller/joint_trajectory', 10)
        self.timer = self.create_timer(0.1, self.publish_trajectory)
        self.get_logger().info('joy_to_arm bridge started. Move the joystick!')

    def joy_callback(self, msg: Joy):
        for axis_index, joint_index in AXIS_TO_JOINT.items():
            if axis_index >= len(msg.axes):
                continue
            value = msg.axes[axis_index]
            if abs(value) < DEADZONE:
                continue
            self.positions[joint_index] += value * STEP_SIZE
            self.positions[joint_index] = max(-JOINT_LIMIT,
                                               min(JOINT_LIMIT, self.positions[joint_index]))

    def publish_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = list(self.positions)
        point.time_from_start = Duration(sec=0, nanosec=150_000_000)
        msg.points = [point]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = JoyToArm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
