#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

TIMEOUT = 3.0   # seconds of silence before zeroing
RATE    = 50.0  # Hz — matches controller_manager update_rate

class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')
        self._last_cmd  = Twist()
        self._last_time = None

        self.create_subscription(Twist, '/cmd_vel', self._cb, 10)
    
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(
            TwistStamped, '/mecanum_drive_controller/reference', qos)

        self.create_timer(1.0 / RATE, self._tick)

    def _cb(self, msg: Twist):
        self._last_cmd  = msg
        self._last_time = self.get_clock().now()

    def _tick(self):
        now = self.get_clock().now()

        if self._last_time is not None:
            age = (now - self._last_time).nanoseconds / 1e9
            if age > TIMEOUT:
                self._last_cmd = Twist()   # zero out after timeout

        out = TwistStamped()
        out.header.stamp    = now.to_msg()
        out.header.frame_id = 'base_footprint'

        out.twist.linear.x  =  self._last_cmd.linear.x
        out.twist.linear.y  = -self._last_cmd.linear.y
        out.twist.linear.z  =  self._last_cmd.linear.z
        out.twist.angular.x =  self._last_cmd.angular.x
        out.twist.angular.y =  self._last_cmd.angular.y
        out.twist.angular.z = -self._last_cmd.angular.z

        self._pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CmdVelRelay())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
