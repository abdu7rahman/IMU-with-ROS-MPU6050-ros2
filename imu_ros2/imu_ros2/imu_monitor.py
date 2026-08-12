#!/usr/bin/env python3
"""Consume the MPU6050 stream coming off the board over micro-ROS.

Logs roll/pitch/yaw in degrees and optionally broadcasts a TF from the IMU's
orientation so the sensor can be seen in rviz2 without extra plumbing.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import TransformStamped, Vector3
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def euler_from_quaternion(x, y, z, w):
    """Return (roll, pitch, yaw) in radians for a ZYX (yaw-pitch-roll) frame."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # asin domain-guarded so gimbal-lock samples clamp instead of raising.
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class ImuMonitor(Node):

    def __init__(self):
        super().__init__('imu_monitor')

        self.declare_parameter('publish_tf', True)
        self.declare_parameter('parent_frame', 'base_link')
        self.declare_parameter('child_frame', 'imu_link')

        self.publish_tf = self.get_parameter('publish_tf').value
        self.parent_frame = self.get_parameter('parent_frame').value
        self.child_frame = self.get_parameter('child_frame').value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(Imu, 'imu/data', self.on_imu, qos)
        self.rpy_deg_pub = self.create_publisher(Vector3, 'imu/rpy_degrees', 10)

        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.get_logger().info('listening for the MPU6050 board on imu/data')

    def on_imu(self, msg):
        q = msg.orientation
        roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

        self.rpy_deg_pub.publish(Vector3(
            x=math.degrees(roll),
            y=math.degrees(pitch),
            z=math.degrees(yaw),
        ))

        self.get_logger().info(
            f'rpy=({math.degrees(roll):7.2f}, {math.degrees(pitch):7.2f}, '
            f'{math.degrees(yaw):7.2f}) deg  '
            f'accel=({msg.linear_acceleration.x:6.2f}, '
            f'{msg.linear_acceleration.y:6.2f}, '
            f'{msg.linear_acceleration.z:6.2f}) m/s^2',
            throttle_duration_sec=0.5)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.parent_frame
            t.child_frame_id = self.child_frame
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    _sig()
    rclpy.init(args=args)
    node = ImuMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


def _sig():
    """Author signature. stderr, tty-only, so redirected output stays clean."""
    import os, sys
    if os.environ.get("NO_BANNER") == "1" or not sys.stderr.isatty():
        return
    print("  " + "".join(chr(c - 7) for c in
          (104,105,107,124,115,39,121,104,111,116,104,117)), file=sys.stderr)
