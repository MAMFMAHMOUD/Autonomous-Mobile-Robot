#!/usr/bin/env python3
"""
mode_manager_node.py
--------------------
قلب الـ package. يدير المود ويوجّه الأوامر للـ ESP32.

المودات:
  RC   (0) → يمرّر /rc_car/rc_cmd_vel  للـ ESP32
  AUTO (1) → يمرّر /cmd_vel (Nav2)     للـ ESP32

يستقبل:
  /rc_car/rc_cmd_vel   [geometry_msgs/Twist]  أوامر الـ RC receiver
  /cmd_vel             [geometry_msgs/Twist]  أوامر Nav2
  /rc_car/mode_switch  [std_msgs/Bool]        طلب تحويل مود من مفتاح الـ RC

يبعت:
  /rc_car/motor_cmd    [geometry_msgs/Twist]  للـ serial_bridge_node
  /rc_car/current_mode [std_msgs/String]      للمراقبة

Services:
  /rc_car/set_mode     [std_srvs/SetBool]     True=AUTO, False=RC
                                               (بتستعملها من الـ terminal أو nav2)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from std_srvs.srv import SetBool


class Mode:
    RC   = 0
    AUTO = 1
    NAMES = {RC: 'RC', AUTO: 'AUTO'}


class ModeManagerNode(Node):
    def __init__(self):
        super().__init__('mode_manager_node')

        # ── Parameters ─────────────────────────────────────────────────────
        self.declare_parameter('initial_mode',           Mode.RC)
        self.declare_parameter('cmd_vel_timeout',        0.5)    # ثانية
        self.declare_parameter('rc_cmd_timeout',         0.5)
        self.declare_parameter('safety_stop_on_timeout', True)

        self._mode                = self.get_parameter('initial_mode').value
        self._cmd_vel_timeout     = self.get_parameter('cmd_vel_timeout').value
        self._rc_timeout          = self.get_parameter('rc_cmd_timeout').value
        self._safety_stop         = self.get_parameter('safety_stop_on_timeout').value

        # ── State ──────────────────────────────────────────────────────────
        self._last_rc_twist       = Twist()   # صفر = وقفة
        self._last_nav2_twist     = Twist()
        self._last_rc_time        = self.get_clock().now()
        self._last_nav2_time      = self.get_clock().now()

        # ── QoS للـ Nav2 ───────────────────────────────────────────────────
        nav2_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # ── Subscribers ────────────────────────────────────────────────────
        self.create_subscription(
            Twist, '/rc_car/rc_cmd_vel',
            self._rc_callback, 10)

        self.create_subscription(
            Twist, '/cmd_vel',                  # Nav2 standard topic
            self._nav2_callback, nav2_qos)

        self.create_subscription(
            Bool, '/rc_car/mode_switch',
            self._mode_switch_callback, 10)

        # ── Publishers ─────────────────────────────────────────────────────
        self.motor_pub = self.create_publisher(
            Twist, '/rc_car/motor_cmd', 10)

        self.mode_status_pub = self.create_publisher(
            String, '/rc_car/current_mode', 10)

        # ── Service: set_mode ──────────────────────────────────────────────
        self.set_mode_srv = self.create_service(
            SetBool, '/rc_car/set_mode', self._set_mode_callback)

        # ── Timers ─────────────────────────────────────────────────────────
        self.output_timer = self.create_timer(0.02, self._publish_motor_cmd)   # 50 Hz
        self.status_timer = self.create_timer(1.0,  self._publish_status)      # 1  Hz

        self.get_logger().info(
            f'Mode Manager جاهز — المود الابتدائي: {Mode.NAMES[self._mode]}'
        )
        self.get_logger().info(
            'تحويل المود يدوياً:\n'
            '  ros2 service call /rc_car/set_mode std_srvs/srv/SetBool "{data: true}"   # AUTO\n'
            '  ros2 service call /rc_car/set_mode std_srvs/srv/SetBool "{data: false}"  # RC'
        )

    # ── Callbacks ──────────────────────────────────────────────────────────

    def _rc_callback(self, msg: Twist):
        self._last_rc_twist = msg
        self._last_rc_time  = self.get_clock().now()

    def _nav2_callback(self, msg: Twist):
        self._last_nav2_twist = msg
        self._last_nav2_time  = self.get_clock().now()

    def _mode_switch_callback(self, msg: Bool):
        """مفتاح المود من قناة الـ RC."""
        new_mode = Mode.AUTO if msg.data else Mode.RC
        self._switch_mode(new_mode, source='RC Switch')

    def _set_mode_callback(self, request: SetBool.Request, response: SetBool.Response):
        """Service للتحويل اليدوي من الـ terminal أو Nav2 lifecycle."""
        new_mode = Mode.AUTO if request.data else Mode.RC
        self._switch_mode(new_mode, source='Service Call')
        response.success = True
        response.message = f'المود: {Mode.NAMES[self._mode]}'
        return response

    # ── Core logic ─────────────────────────────────────────────────────────

    def _switch_mode(self, new_mode: int, source: str = ''):
        if new_mode != self._mode:
            old = Mode.NAMES[self._mode]
            self._mode = new_mode
            new = Mode.NAMES[self._mode]
            self.get_logger().warn(f'[{source}] تحويل المود: {old} → {new}')

            # لو بنرجع لـ RC، وقّف الحركة فوراً لأمان
            if self._mode == Mode.RC:
                self._publish_stop()

    def _is_rc_alive(self) -> bool:
        """هل الـ RC بيبعت إشارة؟"""
        elapsed = (self.get_clock().now() - self._last_rc_time).nanoseconds / 1e9
        return elapsed < self._rc_timeout

    def _is_nav2_alive(self) -> bool:
        """هل Nav2 بيبعت أوامر؟"""
        elapsed = (self.get_clock().now() - self._last_nav2_time).nanoseconds / 1e9
        return elapsed < self._cmd_vel_timeout

    def _publish_stop(self):
        self.motor_pub.publish(Twist())   # كل القيم صفر = وقفة

    def _publish_motor_cmd(self):
        """50 Hz — يختار الأمر الصح حسب المود."""
        if self._mode == Mode.RC:
            if self._is_rc_alive():
                self.motor_pub.publish(self._last_rc_twist)
            elif self._safety_stop:
                self._publish_stop()
                self.get_logger().warn(
                    'RC signal انقطع! إيقاف تلقائي للأمان', throttle_duration_sec=2.0)

        elif self._mode == Mode.AUTO:
            if self._is_nav2_alive():
                self.motor_pub.publish(self._last_nav2_twist)
            elif self._safety_stop:
                self._publish_stop()
                self.get_logger().warn(
                    '/cmd_vel انقطع من Nav2! إيقاف تلقائي للأمان', throttle_duration_sec=2.0)

    def _publish_status(self):
        msg = String()
        msg.data = (
            f'mode={Mode.NAMES[self._mode]} | '
            f'rc_alive={self._is_rc_alive()} | '
            f'nav2_alive={self._is_nav2_alive()}'
        )
        self.mode_status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ModeManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
