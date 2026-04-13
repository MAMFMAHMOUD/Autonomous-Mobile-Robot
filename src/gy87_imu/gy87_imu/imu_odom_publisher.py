#!/usr/bin/env python3
"""
TEMPORARY TEST NODE - IMU dead reckoning odometry.
Integrates acceleration -> velocity -> position with gravity removal and damping.
Do not use in production.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import numpy as np


def quat_to_rotation_matrix(x, y, z, w):
    """Convert quaternion to 3x3 rotation matrix."""
    R = np.array([
        [1 - 2*(y**2 + z**2),     2*(x*y - z*w),         2*(x*z + y*w)],
        [2*(x*y + z*w),            1 - 2*(x**2 + z**2),   2*(y*z - x*w)],
        [2*(x*z - y*w),            2*(y*z + x*w),         1 - 2*(x**2 + y**2)]
    ])
    return R


class ImuOdomPublisher(Node):

    def __init__(self):
        super().__init__('imu_odom_publisher')

        # State
        self.pos  = np.zeros(3)   # x, y, z
        self.vel  = np.zeros(3)   # vx, vy, vz
        self.last_stamp = None

        # Damping — bleeds off velocity when no real acceleration detected
        # Prevents unbounded drift from bias. Tune between 0.95 - 0.99.
        self.vel_damping = 0.97

        # Acceleration threshold — ignore tiny accelerations (sensor noise floor)
        self.accel_threshold = 0.15  # m/s²

        self.pub = self.create_publisher(Odometry, '/odometry/imu', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.get_logger().info('IMU odometry publisher started')

    def imu_callback(self, msg):
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.last_stamp is None:
            self.last_stamp = now_sec
            return

        dt = now_sec - self.last_stamp
        self.last_stamp = now_sec

        if dt <= 0.0 or dt > 1.0:
            return

        # Get orientation quaternion
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        # Rotate body-frame acceleration to world frame
        R = quat_to_rotation_matrix(qx, qy, qz, qw)
        a_body = np.array([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ])
        a_world = R @ a_body

        # Remove gravity (world Z)
        g = np.array([0.0, 0.0, 9.81])
        a_world -= g

        # Zero out small accelerations below noise floor
        a_world[np.abs(a_world) < self.accel_threshold] = 0.0

        # Integrate: acceleration -> velocity -> position
        self.vel += a_world * dt
        self.vel *= self.vel_damping   # apply damping every step
        self.pos += self.vel * dt

        # Build odometry message
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'imu_link'
        odom.pose.pose.position.x = float(self.pos[0])
        odom.pose.pose.position.y = float(self.pos[1])
        odom.pose.pose.position.z = float(self.pos[2])
        odom.pose.pose.orientation = msg.orientation
        odom.twist.twist.linear.x = float(self.vel[0])
        odom.twist.twist.linear.y = float(self.vel[1])
        odom.twist.twist.linear.z = float(self.vel[2])
        odom.twist.twist.angular = msg.angular_velocity
        self.pub.publish(odom)

        # Broadcast odom -> imu_link TF
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'imu_link'
        t.transform.translation.x = float(self.pos[0])
        t.transform.translation.y = float(self.pos[1])
        t.transform.translation.z = float(self.pos[2])
        t.transform.rotation = msg.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = ImuOdomPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
