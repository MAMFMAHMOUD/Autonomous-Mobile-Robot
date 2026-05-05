// ⚠ NOTE: micro_ros_arduino does NOT officially support AVR (ATmega2560).
// If this fails to link or crashes at runtime, switch to an ESP32 or use
// rosserial_arduino instead (fully AVR-compatible).

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <rosidl_runtime_c/string_functions.h>

// ── Motor pins ────────────────────────────────────────────────
#define M1_PWM  5    // Front Left
#define M1_IN1  6
#define M1_IN2  7

// #define M2_PWM  3    // Front Right
// #define M2_IN1  24
// #define M2_IN2  25
//
// #define M3_PWM  4    // Rear Left
// #define M3_IN1  26
// #define M3_IN2  27
//
// #define M4_PWM  2    // Rear Right
// #define M4_IN1  28
// #define M4_IN2  29

// ── Encoder pins (A = interrupt, B = direction sense) ─────────
// Mega interrupt-capable pins: 2,3,18,19,20,21
#define ENC1_A  18
#define ENC1_B  17

// #define ENC2_A  19
// #define ENC2_B  39
//
// #define ENC3_A  20
// #define ENC3_B  40
//
// #define ENC4_A  21
// #define ENC4_B  41

// ── Tuning constants ──────────────────────────────────────────
const int    TICKS_PER_REV  = 374;
const double MAX_SPEED_RADS = 20.9332;

// ── Encoder state ─────────────────────────────────────────────
volatile long enc_ticks[4] = {0, 0, 0, 0};

void isr0() { enc_ticks[0] += (digitalRead(ENC1_B) == HIGH) ? 1 : -1; }
// void isr1() { enc_ticks[1] += (digitalRead(ENC2_B) == HIGH) ? 1 : -1; }
// void isr2() { enc_ticks[2] += (digitalRead(ENC3_B) == HIGH) ? 1 : -1; }
// void isr3() { enc_ticks[3] += (digitalRead(ENC4_B) == HIGH) ? 1 : -1; }

// ── micro-ROS handles ─────────────────────────────────────────
rcl_node_t       node;
rclc_support_t   support;
rcl_allocator_t  allocator;
rclc_executor_t  executor;

rcl_subscription_t               wheel_cmd_sub;
rcl_publisher_t                  joint_state_pub;
std_msgs__msg__Float64MultiArray wheel_cmd_msg;
sensor_msgs__msg__JointState     joint_state_msg;

double cmd_speeds[4]      = {0};
double actual_speeds[4]   = {0};
double joint_positions[4] = {0};
long   prev_ticks[4]      = {0};
unsigned long prev_time_us = 0;

// ── Motor driver ──────────────────────────────────────────────
void driveMotor(int pwm_pin, int in1, int in2, double speed_rads) {
  int pwm = constrain((int)(fabs(speed_rads) / MAX_SPEED_RADS * 255), 0, 255);
  if (speed_rads >= 0.0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else                   { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  analogWrite(pwm_pin, pwm);
}

// ── Wheel command callback ────────────────────────────────────
void wheelCmdCallback(const void* msg_in) {
  const std_msgs__msg__Float64MultiArray* msg =
      (const std_msgs__msg__Float64MultiArray*)msg_in;
  if (msg->data.size < 1) return;
  cmd_speeds[0] = msg->data.data[0];
  driveMotor(M1_PWM, M1_IN1, M1_IN2, cmd_speeds[0]); // FL
  // driveMotor(M2_PWM, M2_IN1, M2_IN2, cmd_speeds[1]); // FR
  // driveMotor(M3_PWM, M3_IN1, M3_IN2, cmd_speeds[2]); // RL
  // driveMotor(M4_PWM, M4_IN1, M4_IN2, cmd_speeds[3]); // RR
}

// ── Setup ─────────────────────────────────────────────────────
void setup() {
  int motor_pins[] = { M1_PWM, M1_IN1, M1_IN2 };
  for (int i = 0; i < 3; i++) pinMode(motor_pins[i], OUTPUT);

  pinMode(ENC1_A, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(ENC1_A), isr0, RISING);
  // pinMode(ENC2_A, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(ENC2_A), isr1, RISING);
  // pinMode(ENC3_A, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(ENC3_A), isr2, RISING);
  // pinMode(ENC4_A, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(ENC4_A), isr3, RISING);
  pinMode(ENC1_B, INPUT_PULLUP);
  // pinMode(ENC2_B, INPUT_PULLUP);
  // pinMode(ENC3_B, INPUT_PULLUP);
  // pinMode(ENC4_B, INPUT_PULLUP);

  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "arduino_mecanum_node", "", &support);

  rclc_subscription_init_default(
    &wheel_cmd_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
    "wheel_velocity_commands");

  rclc_publisher_init_default(
    &joint_state_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "wheel_joint_states");

  static double pos[4], vel[4], eff[4];
  joint_state_msg.position.data     = pos; joint_state_msg.position.size     = 4; joint_state_msg.position.capacity = 4;
  joint_state_msg.velocity.data     = vel; joint_state_msg.velocity.size     = 4; joint_state_msg.velocity.capacity = 4;
  joint_state_msg.effort.data       = eff; joint_state_msg.effort.size       = 4; joint_state_msg.effort.capacity   = 4;

  static rosidl_runtime_c__String name_arr[4];
  static char n0[] = "front_left_wheel_joint";
  static char n1[] = "front_right_wheel_joint";
  static char n2[] = "back_left_wheel_joint";
  static char n3[] = "back_right_wheel_joint";
  name_arr[0] = {n0, strlen(n0), strlen(n0)+1};
  name_arr[1] = {n1, strlen(n1), strlen(n1)+1};
  name_arr[2] = {n2, strlen(n2), strlen(n2)+1};
  name_arr[3] = {n3, strlen(n3), strlen(n3)+1};
  joint_state_msg.name.data     = name_arr;
  joint_state_msg.name.size     = 4;
  joint_state_msg.name.capacity = 4;

  static double cmd_data[4] = {0, 0, 0, 0};
  wheel_cmd_msg.data.data     = cmd_data;
  wheel_cmd_msg.data.size     = 4;
  wheel_cmd_msg.data.capacity = 4;

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(
    &executor, &wheel_cmd_sub, &wheel_cmd_msg, &wheelCmdCallback, ON_NEW_DATA);

  prev_time_us = micros();
}

// ── Loop ──────────────────────────────────────────────────────
void loop() {
  unsigned long now = micros();
  double dt = (now - prev_time_us) / 1e6;

  if (dt >= 0.02) {  // 50 Hz
    for (int i = 0; i < 4; i++) {
      long delta         = enc_ticks[i] - prev_ticks[i];
      actual_speeds[i]   = (delta / (double)TICKS_PER_REV) * TWO_PI / dt;
      joint_positions[i] += actual_speeds[i] * dt;
      prev_ticks[i]      = enc_ticks[i];

      joint_state_msg.velocity.data[i] = actual_speeds[i];
      joint_state_msg.position.data[i] = joint_positions[i];
      joint_state_msg.effort.data[i]   = 0.0;
    }
    joint_state_msg.header.stamp.sec     = (uint32_t)(now / 1000000UL);
    joint_state_msg.header.stamp.nanosec = (now % 1000000UL) * 1000UL;

    rcl_publish(&joint_state_pub, &joint_state_msg, NULL);
    prev_time_us = now;
  }

  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
}
