#!/usr/bin/env python3
"""
rc_reader_node.py
-----------------
يقرأ إشارات PWM من الـ RC Receiver المتوصل بـ GPIO الراسبيري.

القنوات:
  CH1 → Steering   (GPIO pin)
  CH2 → Throttle   (GPIO pin)
  CH5 → Mode Switch (GPIO pin) — لو > 1700µs → طلب تحويل للـ AUTO mode

يبعت:
  /rc_car/rc_cmd_vel  [geometry_msgs/Twist]
  /rc_car/mode_switch [std_msgs/Bool]  — True = طلب AUTO، False = طلب RC
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

try:
    import pigpio
    PIGPIO_AVAILABLE = True
except ImportError:
    PIGPIO_AVAILABLE = False


# ── خريطة تحويل PWM ──────────────────────────────────────────────────────────
PWM_MIN   = 1000   # µs
PWM_MID   = 1500   # µs
PWM_MAX   = 2000   # µs
DEADBAND  = 50     # µs حول الـ center مش بنعمل حاجة


def pwm_to_float(pwm: int, min_val: float = -1.0, max_val: float = 1.0) -> float:
    """يحوّل قيمة PWM (1000-2000 µs) لـ float (-1.0 → +1.0)."""
    pwm = max(PWM_MIN, min(PWM_MAX, pwm))
    if abs(pwm - PWM_MID) < DEADBAND:
        return 0.0
    if pwm < PWM_MID:
        return min_val * (PWM_MID - pwm) / (PWM_MID - PWM_MIN)
    else:
        return max_val * (pwm - PWM_MID) / (PWM_MAX - PWM_MID)


class RCReaderNode(Node):
    def __init__(self):
        super().__init__('rc_reader_node')

        # ── Parameters ─────────────────────────────────────────────────────
        self.declare_parameter('gpio_ch1_steering',  18)   # BCM numbering
        self.declare_parameter('gpio_ch2_throttle',  23)
        self.declare_parameter('gpio_ch5_mode',      24)
        self.declare_parameter('max_linear_speed',   1.0)  # m/s
        self.declare_parameter('max_angular_speed',  2.0)  # rad/s
        self.declare_parameter('publish_rate',       50.0) # Hz
        self.declare_parameter('mode_threshold',     1700) # µs فوقه = AUTO

        self.pin_steering = self.get_parameter('gpio_ch1_steering').value
        self.pin_throttle = self.get_parameter('gpio_ch2_throttle').value
        self.pin_mode     = self.get_parameter('gpio_ch5_mode').value
        self.max_linear   = self.get_parameter('max_linear_speed').value
        self.max_angular  = self.get_parameter('max_angular_speed').value
        self.mode_thresh  = self.get_parameter('mode_threshold').value

        # ── Publishers ──────────────────────────────────────────────────────
        self.cmd_pub  = self.create_publisher(Twist, '/rc_car/rc_cmd_vel',  10)
        self.mode_pub = self.create_publisher(Bool,  '/rc_car/mode_switch', 10)

        # ── PWM values (updated by pigpio callbacks) ────────────────────────
        self._pwm = {
            self.pin_steering: PWM_MID,
            self.pin_throttle: PWM_MID,
            self.pin_mode:     PWM_MIN,
        }
        self._last_tick = {}

        # ── pigpio setup ───────────────────────────────────────────────────
        if PIGPIO_AVAILABLE:
            self.pi = pigpio.pi()
            if not self.pi.connected:
                self.get_logger().error('pigpio daemon غير شغال! شغّل: sudo pigpiod')
            else:
                for pin in [self.pin_steering, self.pin_throttle, self.pin_mode]:
                    self.pi.set_mode(pin, pigpio.INPUT)
                    self.pi.callback(pin, pigpio.EITHER_EDGE, self._pwm_callback)
                self.get_logger().info('pigpio متصل، بيقرأ GPIO pins')
        else:
            self.get_logger().warn('pigpio مش موجود — هشتغل بقيم وهمية للتجربة')
            self.pi = None

        # ── Timer ──────────────────────────────────────────────────────────
        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self._publish)

        self._prev_mode_request = None   # عشان منبعتش رسايل تكرار

    # ── pigpio edge callback ────────────────────────────────────────────────
    def _pwm_callback(self, gpio, level, tick):
        if level == 1:                              # rising edge
            self._last_tick[gpio] = tick
        elif level == 0 and gpio in self._last_tick: # falling edge
            pulse = pigpio.tickDiff(self._last_tick[gpio], tick)
            if PWM_MIN - 100 < pulse < PWM_MAX + 100:   # sanity check
                self._pwm[gpio] = pulse

    # ── Publish loop ───────────────────────────────────────────────────────
    def _publish(self):
        throttle_pwm  = self._pwm[self.pin_throttle]
        steering_pwm  = self._pwm[self.pin_steering]
        mode_pwm      = self._pwm[self.pin_mode]

        # — Twist message —
        twist = Twist()
        twist.linear.x  =  pwm_to_float(throttle_pwm) * self.max_linear
        twist.angular.z = -pwm_to_float(steering_pwm)  * self.max_angular
        self.cmd_pub.publish(twist)

        # — Mode switch signal —
        want_auto = (mode_pwm > self.mode_thresh)
        if want_auto != self._prev_mode_request:
            msg = Bool()
            msg.data = want_auto
            self.mode_pub.publish(msg)
            self._prev_mode_request = want_auto
            self.get_logger().info(
                f'RC طلب تحويل المود لـ: {"AUTO" if want_auto else "RC"}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = RCReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.pi:
            node.pi.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
