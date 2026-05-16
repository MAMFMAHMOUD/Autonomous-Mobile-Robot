#!/usr/bin/env python3
"""
odom_visualizer.py  —  yahboom_rosmaster_bringup
─────────────────────────────────────────────────
Converts raw Odometry messages into nav_msgs/Path streams so RViz can
draw colour-coded trails for each odometry source simultaneously.
Also publishes a PoseStamped "IMU heading arrow" that sits at the EKF
position but rotates with the IMU yaw — useful for spotting IMU drift
vs the fused estimate.

Published topics
────────────────
  /viz/path_encoders   nav_msgs/Path   orange  — wheel encoder dead-reckoning
  /viz/path_laser      nav_msgs/Path   blue    — rf2o laser odometry
  /viz/path_ekf        nav_msgs/Path   green   — robot_localization EKF output
  /viz/imu_heading     PoseStamped     yellow  — IMU yaw pinned at EKF position

Subscribed topics
─────────────────
  /mecanum_drive_controller/odom  nav_msgs/Odometry
  /odom_rf2o                      nav_msgs/Odometry
  /odometry/filtered              nav_msgs/Odometry
  /imu/data                       sensor_msgs/Imu

Parameters
──────────
  max_path_length  int   (default 5000)  — max poses kept per path before trimming
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu

import math


# ── QoS that works for both reliable (controller) and best-effort (rf2o) sources
_QOS_SENSOR = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

_QOS_RELIABLE = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)


class OdomVisualizer(Node):

    def __init__(self):
        super().__init__('odom_visualizer')

        self.declare_parameter('max_path_length', 5000)
        self._max_len: int = self.get_parameter('max_path_length').value

        # ── Path state ────────────────────────────────────────────────────────
        self._paths: dict[str, Path] = {
            'encoders': Path(),
            'laser':    Path(),
            'ekf':      Path(),
        }

        # ── EKF pose cache (for IMU heading arrow position) ───────────────────
        self._ekf_pose: PoseStamped | None = None

        # ── Publishers ───────────────────────────────────────────────────────
        self._path_pubs = {
            'encoders': self.create_publisher(Path, '/viz/path_encoders', 10),
            'laser':    self.create_publisher(Path, '/viz/path_laser',    10),
            'ekf':      self.create_publisher(Path, '/viz/path_ekf',      10),
        }
        self._imu_pub = self.create_publisher(PoseStamped, '/viz/imu_heading', 10)

        # ── Subscriptions ─────────────────────────────────────────────────────
        self.create_subscription(
            Odometry,
            '/mecanum_drive_controller/odom',
            lambda msg: self._odom_cb(msg, 'encoders'),
            _QOS_RELIABLE,
        )
        self.create_subscription(
            Odometry,
            '/odom_rf2o',
            lambda msg: self._odom_cb(msg, 'laser'),
            _QOS_SENSOR,
        )
        self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self._ekf_cb,
            _QOS_RELIABLE,
        )
        self.create_subscription(
            Imu,
            '/imu/data',
            self._imu_cb,
            _QOS_SENSOR,
        )

        self.get_logger().info('odom_visualizer started — publishing to /viz/*')

    # ── Odometry → Path ───────────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry, key: str) -> None:
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose   = msg.pose.pose

        path = self._paths[key]
        path.header = msg.header
        path.poses.append(ps)

        if len(path.poses) > self._max_len:
            path.poses = path.poses[-self._max_len:]

        self._path_pubs[key].publish(path)

    # ── EKF odom → Path + cache position for IMU arrow ───────────────────────

    def _ekf_cb(self, msg: Odometry) -> None:
        self._odom_cb(msg, 'ekf')

        ps = PoseStamped()
        ps.header = msg.header
        ps.pose   = msg.pose.pose
        self._ekf_pose = ps

    # ── IMU → heading arrow at EKF position ──────────────────────────────────

    def _imu_cb(self, msg: Imu) -> None:
        if self._ekf_pose is None:
            return  # no EKF position yet, nothing to anchor to

        arrow = PoseStamped()
        arrow.header.stamp    = msg.header.stamp
        arrow.header.frame_id = 'odom'

        # Position: use EKF x,y so the arrow tracks the robot
        arrow.pose.position.x = self._ekf_pose.pose.position.x
        arrow.pose.position.y = self._ekf_pose.pose.position.y
        arrow.pose.position.z = 0.05   # tiny Z lift so it doesn't clip the floor

        # Orientation: take it purely from the IMU (Madgwick output)
        # This lets you see IMU yaw vs EKF yaw directly in RViz
        arrow.pose.orientation = msg.orientation

        self._imu_pub.publish(arrow)


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = OdomVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
