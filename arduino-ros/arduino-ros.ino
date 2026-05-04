#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

// ── Motor driver pins (adjust to your wiring) ──────────────
#define FL_PWM 2;   #define FL_DIR 22
#define FR_PWM 3;   #define FR_DIR 23
#define RL_PWM 4;   #define RL_DIR 24
#define RR_PWM 5;   #define RR_DIR 25

// ── Encoder pins ────────────────────────────────────────────
#define ENC_FL_A 18; #define ENC_FL_B 19  // INT pins on Mega
#define ENC_FR_A 20; #define ENC_FR_B 21
// (RL/RR use pin-change interrupts or software polling)

volatile long enc_fl = 0, enc_fr = 0, enc_rl = 0, enc_rr = 0;

// ── micro-ROS handles ────────────────────────────────────────
rcl_node_t node;
rcl_subscription_t cmd_vel_sub;
rcl_publisher_t odom_pub;
geometry_msgs__msg__Twist cmd_vel_msg;
nav_msgs__msg__Odometry odom_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;

// ── Mecanum kinematics ───────────────────────────────────────
// For a mecanum drive, each wheel speed (rad/s) is:
//   vFL = (vx - vy - (lx+ly)*wz) / r
//   vFR = (vx + vy + (lx+ly)*wz) / r
//   vRL = (vx + vy - (lx+ly)*wz) / r
//   vRR = (vx - vy + (lx+ly)*wz) / r
// where lx = half wheelbase, ly = half track width, r = wheel radius

const float WHEEL_RADIUS  = 0.05;   // metres
const float LX            = 0.15;   // half wheelbase (front-back)
const float LY            = 0.18;   // half track width (left-right)
const float MAX_RPM       = 200.0;
const int   MAX_PWM       = 255;

void setMotor(int pwmPin, int dirPin, float speed_rads) {
  int pwm = constrain((int)(abs(speed_rads) / (MAX_RPM*2*PI/60) * MAX_PWM),
                       0, MAX_PWM);
  digitalWrite(dirPin, speed_rads >= 0 ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
}

void cmd_vel_callback(const void* msg_in) {
  const geometry_msgs__msg__Twist* msg =
      (const geometry_msgs__msg__Twist*) msg_in;

  float vx = msg->linear.x;
  float vy = msg->linear.y;
  float wz = msg->angular.z;
  float L  = LX + LY;

  float vFL = (vx - vy - L * wz) / WHEEL_RADIUS;
  float vFR = (vx + vy + L * wz) / WHEEL_RADIUS;
  float vRL = (vx + vy - L * wz) / WHEEL_RADIUS;
  float vRR = (vx - vy + L * wz) / WHEEL_RADIUS;

  setMotor(FL_PWM, FL_DIR, vFL);
  setMotor(FR_PWM, FR_DIR, vFR);
  setMotor(RL_PWM, RL_DIR, vRL);
  setMotor(RR_PWM, RR_DIR, vRR);
}

void setup() {
  // micro-ROS serial transport over USB
  set_microros_serial_transports(Serial);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "arduino_motor_node", "", &support);

  // Subscriber
  rclc_subscription_init_default(
    &cmd_vel_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/cmd_vel");

  // Publisher
  rclc_publisher_init_default(
    &odom_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "/odom");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(
    &executor, &cmd_vel_sub, &cmd_vel_msg,
    &cmd_vel_callback, ON_NEW_DATA);

  // Motor pins
  pinMode(FL_PWM, OUTPUT); pinMode(FL_DIR, OUTPUT);
  pinMode(FR_PWM, OUTPUT); pinMode(FR_DIR, OUTPUT);
  pinMode(RL_PWM, OUTPUT); pinMode(RL_DIR, OUTPUT);
  pinMode(RR_PWM, OUTPUT); pinMode(RR_DIR, OUTPUT);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  // TODO: read encoders, compute odometry, publish odom_msg
}
