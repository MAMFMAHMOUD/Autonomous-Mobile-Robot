#!/usr/bin/env python3
"""
serial_bridge_node.py
---------------------
يحوّل /rc_car/motor_cmd (Twist) لبروتوكول serial يفهمه الـ ESP32.

البروتوكول (ASCII, newline-terminated):
  إرسال (RPi → ESP32):
    $CMD,<throttle>,<steering>,<mode>\n
    throttle:  -100 → +100  (int)
    steering:  -100 → +100  (int)
    mode:       0=RC, 1=AUTO

  استقبال (ESP32 → RPi) — اختياري للمراقبة:
    $STAT,<speed_left>,<speed_right>,<battery_mv>\n
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import serial
import serial.tools.list_ports
import threading
import time


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # ── Parameters ─────────────────────────────────────────────────────
        self.declare_parameter('serial_port',       '/dev/ttyUSB0')
        self.declare_parameter('baud_rate',         115200)
        self.declare_parameter('max_linear_speed',  1.0)   # m/s للتطبيع
        self.declare_parameter('max_angular_speed', 2.0)   # rad/s للتطبيع
        self.declare_parameter('reconnect_delay',   2.0)   # ثانية

        self.port      = self.get_parameter('serial_port').value
        self.baud      = self.get_parameter('baud_rate').value
        self.max_lin   = self.get_parameter('max_linear_speed').value
        self.max_ang   = self.get_parameter('max_angular_speed').value

        # ── State ──────────────────────────────────────────────────────────
        self._serial: serial.Serial | None = None
        self._current_mode = 0   # يُحدَّث من mode_manager عبر status topic
        self._lock = threading.Lock()

        # ── Subscribers ────────────────────────────────────────────────────
        self.create_subscription(
            Twist, '/rc_car/motor_cmd',
            self._motor_cmd_callback, 10)

        self.create_subscription(
            String, '/rc_car/current_mode',
            self._mode_status_callback, 10)

        # ── Publishers ─────────────────────────────────────────────────────
        self.esp32_status_pub = self.create_publisher(
            String, '/rc_car/esp32_status', 10)

        # ── Connect to ESP32 ───────────────────────────────────────────────
        self._connect()

        # ── Read thread (for ESP32 → RPi data) ────────────────────────────
        self._read_thread = threading.Thread(
            target=self._read_loop, daemon=True)
        self._read_thread.start()

        self.get_logger().info(f'Serial Bridge جاهز على {self.port}@{self.baud}')

    # ── Serial connection ──────────────────────────────────────────────────

    def _connect(self):
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=0.1,
                write_timeout=0.1,
            )
            time.sleep(2.0)   # انتظار الـ ESP32 يكمّل الـ boot
            self.get_logger().info(f'متصل بـ ESP32 على {self.port}')
        except serial.SerialException as e:
            self.get_logger().error(f'فشل الاتصال بـ {self.port}: {e}')
            self.get_logger().error(
                'تحقق من الـ port بـ: ls /dev/ttyUSB* أو ls /dev/ttyACM*'
            )
            self._serial = None

    def _ensure_connected(self) -> bool:
        if self._serial and self._serial.is_open:
            return True
        self.get_logger().warn('محاولة إعادة الاتصال بـ ESP32...')
        self._connect()
        return self._serial is not None

    # ── Twist → serial ────────────────────────────────────────────────────

    def _motor_cmd_callback(self, msg: Twist):
        if not self._ensure_connected():
            return

        # تطبيع القيم لـ -100 → +100
        throttle = int(
            max(-100.0, min(100.0, (msg.linear.x  / self.max_lin) * 100.0))
        )
        steering = int(
            max(-100.0, min(100.0, (msg.angular.z / self.max_ang) * 100.0))
        )

        packet = f'$CMD,{throttle},{steering},{self._current_mode}\n'

        try:
            with self._lock:
                self._serial.write(packet.encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().error(f'خطأ في الإرسال: {e}')
            self._serial = None

    # ── ESP32 → RPi read loop ─────────────────────────────────────────────

    def _read_loop(self):
        while rclpy.ok():
            if not self._serial or not self._serial.is_open:
                time.sleep(1.0)
                continue
            try:
                with self._lock:
                    line = self._serial.readline()
                if line:
                    decoded = line.decode('ascii', errors='ignore').strip()
                    if decoded.startswith('$STAT'):
                        msg = String()
                        msg.data = decoded
                        self.esp32_status_pub.publish(msg)
            except serial.SerialException:
                self._serial = None
                time.sleep(1.0)

    # ── Mode tracking ──────────────────────────────────────────────────────

    def _mode_status_callback(self, msg: String):
        """يقرأ المود الحالي من status topic."""
        if 'mode=AUTO' in msg.data:
            self._current_mode = 1
        elif 'mode=RC' in msg.data:
            self._current_mode = 0

    # ── Cleanup ───────────────────────────────────────────────────────────

    def destroy_node(self):
        if self._serial and self._serial.is_open:
            # وقّف العربية عند الإغلاق
            try:
                self._serial.write(b'$CMD,0,0,0\n')
                self._serial.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
