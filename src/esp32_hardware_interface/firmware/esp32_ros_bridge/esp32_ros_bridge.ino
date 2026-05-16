/**
 * esp32_ros_bridge.ino  —  ROS2 ↔ ESP32 hardware bridge
 *
 * Changes vs original:
 *   - Added per-motor direction inversion flags  (MOTOR_INVERT[])
 *   - Added velocity PID with encoder feedback   (VelocityPID class)
 *   - Added minimum PWM threshold                (PWM_MIN) to beat stiction
 *   - Added anti-windup on integral term
 *   - Fixed malformed ENC+LOG line on startup    (Bug 9)
 *   - PID runs at ENC_REPORT_INTERVAL_MS (100 Hz)
 *
 * ── TUNING GUIDE ─────────────────────────────────────────────────────────────
 *  1. Direction:  if a motor spins backward, flip its MOTOR_INVERT[] entry.
 *     Wheel order:  0=front-left  1=front-right  2=rear-left  3=rear-right
 *
 *  2. Stiction (motor stalls at low speed):
 *     Increase PWM_MIN until all 4 motors just barely start spinning from rest.
 *     Typical range: 30–70 out of 255.
 *
 *  3. PID gains  (start with only P, then add I, then D):
 *     Kp:  increase until motor reaches target quickly without oscillating
 *     Ki:  increase until steady-state error disappears (motors hold speed)
 *     Kd:  usually 0 for DC motors; add small value if Kp overshoots badly
 *     Use Serial monitor with LOG: lines to observe behaviour.
 *
 * ── SERIAL PROTOCOL (unchanged) ─────────────────────────────────────────────
 *   Pi  → ESP32:  "VEL:+01.234,-00.567,+00.891,-01.234\n"  (rad/s per wheel)
 *   Pi  → ESP32:  "RESET\n"
 *   ESP32 → Pi:   "ENC:+0001234,+0002345,-0003456,+0004567\n"
 *   ESP32 → Pi:   "LOG:some debug text\n"
 * ─────────────────────────────────────────────────────────────────────────────
 */

#include <ESP32Encoder.h>

// ── Constants ──────────────────────────────────────────────────────────────────

static constexpr uint8_t  NUM_MOTORS              = 4;
static constexpr int      PWM_FREQ                = 1000;    // Hz
static constexpr int      PWM_RES                 = 8;       // bits (0–255)
static constexpr int      SERIAL_BAUD             = 115200;
static constexpr float    COUNTS_PER_REV          = 748.0f;  // 2 × 11 × 34
static constexpr float    MAX_WHEEL_RAD_S         = 14.66f;  // ~140 RPM
static constexpr uint32_t ENC_REPORT_INTERVAL_MS  = 10;      // 100 Hz

// ── Minimum PWM to overcome stiction ──────────────────────────────────────────
// Raise this if any motor fails to start spinning from rest.
// Lower it if motors jerk at low speeds.  Typical range: 30–70.
// Per-motor minimum PWM to overcome stiction.
// Wheel order: 0=front-left  1=back-left  2=front-right  3=back-right
// Raise if a motor stalls at low speed; lower if it jerks.
static const int PWM_MIN[NUM_MOTORS] = {
  40,   // 0  front-left
  38,   // 1  back-left   (runs fast — lower floor gives PID more headroom)
  44,   // 2  front-right (runs slow — higher floor helps it start)
  42,   // 3  back-right
};

// ── Per-motor direction inversion ─────────────────────────────────────────────
// Wheel order:  0=front-left  1=back-left  2=front-right  3=back-right
static const bool MOTOR_INVERT[NUM_MOTORS] = {
  false,    // 0  front-left
  false,    // 1  back-left
  true,     // 2  front-right
  false,    // 3  back-right
};

// Per-motor velocity trim factors applied to the setpoint before PID.
// < 1.0 slows the motor, > 1.0 speeds it up.
// Computed from measured averages: BL +13%, FR -7%, BR -4%.
// Fine-tune by driving straight and watching /joint_states.
static const float MOTOR_TRIM[NUM_MOTORS] = {
  1.000f,   // 0  front-left   (nominal)
  0.880f,   // 1  back-left    (was 13% fast)
  1.075f,   // 2  front-right  (was 7% slow)
  1.040f,   // 3  back-right   (was 4% slow)
};

// ── PID gains (same for all motors — tune per-motor if needed) ────────────────
static constexpr float PID_KP            = 8.0f;   // proportional
static constexpr float PID_KI            = 12.0f;  // integral
static constexpr float PID_KD            = 0.1f;   // derivative
static constexpr float PID_INTEGRAL_MAX  = 100.0f; // anti-windup clamp

// ── Pin maps ───────────────────────────────────────────────────────────────────
static const int MOTOR_PINS[NUM_MOTORS][2] = {
  {16, 17},  // Motor 0 — Front Left  : IN1, IN2
  {18, 19},  // Motor 1 — Back Left   : IN1, IN2
  {21, 22},  // Motor 2 — Front Right : IN1, IN2
  {23, 25},  // Motor 3 — Back Right  : IN1, IN2
};
static const int ENC_PINS[NUM_MOTORS][2] = {
  {32, 33},  // Motor 0 — Front Left  : A, B
  {26, 27},  // Motor 1 — Back Left   : A, B
  {34, 35},  // Motor 2 — Front Right : A, B
  { 4, 13},  // Motor 3 — Back Right  : A, B
};

// ── VelocityPID ───────────────────────────────────────────────────────────────
/**
 * Discrete PID controller that outputs a PWM duty cycle (0–255).
 * The integral is clamped for anti-windup.
 * Call update() at a fixed dt.
 */
class VelocityPID {
public:
  VelocityPID() {}

  /** Reset internal state (e.g. after a stop or re-enable). */
  void reset() {
    integral_   = 0.0f;
    prev_error_ = 0.0f;
  }

  /**
   * Compute PWM magnitude for the given setpoint and measured velocity.
   * @param setpoint_rad_s  Desired wheel speed in rad/s (magnitude, ≥ 0).
   * @param measured_rad_s  Measured wheel speed in rad/s (magnitude, ≥ 0).
   * @param dt_s            Time step in seconds.
   * @return PWM duty cycle in [PWM_MIN, 255] when setpoint > 0; else 0.
   */
  int update(float setpoint_rad_s, float measured_rad_s, float dt_s, int pwm_min = 40) {
    if (setpoint_rad_s < 0.01f) {
      reset();
      return 0;
    }

    float error = setpoint_rad_s - measured_rad_s;

    // Integral with anti-windup clamp
    integral_ += error * dt_s;
    integral_  = constrain(integral_, -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);

    // Derivative
    float derivative = (dt_s > 0.0f) ? (error - prev_error_) / dt_s : 0.0f;
    prev_error_ = error;

    float output = PID_KP * error + PID_KI * integral_ + PID_KD * derivative;

    // Map PID output to PWM range.
    // output is in rad/s units; scale relative to MAX_WHEEL_RAD_S.
    int pwm = static_cast<int>(output / MAX_WHEEL_RAD_S * 255.0f);
    pwm = constrain(pwm, 0, 255);

    // Apply per-motor minimum PWM to beat stiction
    if (pwm > 0) {
      pwm = max(pwm, pwm_min);
    }

    return pwm;
  }

private:
  float integral_   = 0.0f;
  float prev_error_ = 0.0f;
};

// ── MotorChannel ──────────────────────────────────────────────────────────────
/**
 * Owns one pair of PWM-controlled L298N half-bridge pins plus a PID loop.
 * Direction inversion is applied here.
 */
class MotorChannel {
public:
  MotorChannel(uint8_t idx, int pinA, int pinB, bool invert,
               float trim, int pwm_min)
    : index_(idx), pinA_(pinA), pinB_(pinB), invert_(invert),
      trim_(trim), pwm_min_(pwm_min) {}

  void begin() {
    ledcAttach(pinA_, PWM_FREQ, PWM_RES);
    ledcAttach(pinB_, PWM_FREQ, PWM_RES);
    stop();
  }

  /** Set desired velocity in rad/s.  Trim applied; stored; used in update(). */
  void setSetpoint(float rad_s) {
    setpoint_ = rad_s * trim_;
  }

  /**
   * PID update step.  Call at fixed dt with the current measured velocity.
   * @param measured_rad_s  Velocity estimated from encoder (signed, rad/s).
   * @param dt_s            Time step in seconds.
   */
  void update(float measured_rad_s, float dt_s) {
    // Apply inversion to the measured velocity for PID comparison
    float measured = invert_ ? -measured_rad_s : measured_rad_s;

    float magnitude = fabsf(setpoint_);
    float direction  = (setpoint_ >= 0.0f) ? 1.0f : -1.0f;

    // Dead-band: avoid jittering at near-zero setpoints
    if (magnitude < 0.05f) {
      pid_.reset();
      stop();
      return;
    }

    int pwm = pid_.update(magnitude, fabsf(measured), dt_s, pwm_min_);

    applyPWM(direction, pwm);
  }

  void stop() {
    pid_.reset();
    ledcWrite(pinA_, 0);
    ledcWrite(pinB_, 0);
  }

private:
  void applyPWM(float direction, int pwm) {
    pwm = constrain(pwm, 0, 255);
    // Combine logical direction with physical inversion
    bool forward = (direction > 0) ^ invert_;
    if (forward) {
      ledcWrite(pinA_, pwm);
      ledcWrite(pinB_, 0);
    } else {
      ledcWrite(pinA_, 0);
      ledcWrite(pinB_, pwm);
    }
  }

  uint8_t      index_;
  int          pinA_, pinB_;
  bool         invert_;
  float        trim_;
  int          pwm_min_;
  float        setpoint_ = 0.0f;
  VelocityPID  pid_;
};

// ── EncoderChannel ────────────────────────────────────────────────────────────
class EncoderChannel {
public:
  EncoderChannel(int pinA, int pinB) : pinA_(pinA), pinB_(pinB) {}

  void begin() {
    enc_.attachHalfQuad(pinA_, pinB_);
    enc_.setCount(0);
  }

  void reset() {
    enc_.setCount(0);
    offset_      = 0;
    prevCount_   = 0;
    measuredVel_ = 0.0f;
  }

  /** Cumulative signed count since last reset(). */
  int32_t count() {
    return static_cast<int32_t>(enc_.getCount()) + offset_;
  }

  /**
   * Estimate instantaneous velocity in rad/s.
   * Call once per PID interval with the elapsed dt.
   */
  float updateVelocity(float dt_s) {
    int32_t current = count();
    int32_t delta   = current - prevCount_;
    prevCount_      = current;
    if (dt_s > 0.0f) {
      // counts/dt → rev/s → rad/s
      measuredVel_ = (static_cast<float>(delta) / COUNTS_PER_REV)
                     * (2.0f * PI) / dt_s;
    }
    return measuredVel_;
  }

  float measuredVelocity() const { return measuredVel_; }

private:
  ESP32Encoder enc_;
  int          pinA_, pinB_;
  int32_t      offset_      = 0;
  int32_t      prevCount_   = 0;
  float        measuredVel_ = 0.0f;
};

// ── Robot ─────────────────────────────────────────────────────────────────────
class Robot {
public:
  Robot() {
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      motors_[i]   = new MotorChannel(i,
                                      MOTOR_PINS[i][0],
                                      MOTOR_PINS[i][1],
                                      MOTOR_INVERT[i],
                                      MOTOR_TRIM[i],
                                      PWM_MIN[i]);
      encoders_[i] = new EncoderChannel(ENC_PINS[i][0], ENC_PINS[i][1]);
    }
  }

  void begin() {
    Serial.begin(SERIAL_BAUD);
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      motors_[i]->begin();
      encoders_[i]->begin();
    }
    lastReportMs_ = millis();
    lastPidMs_    = millis();
    Serial.println("LOG:ESP32 ready. Waiting for commands.");
  }

  void update() {
    // ── 1. Parse incoming serial ─────────────────────────────────────────────
    while (Serial.available()) {
      char c = static_cast<char>(Serial.read());
      if (c == '\n') {
        processLine(rxBuf_);
        rxBuf_ = "";
      } else if (c != '\r') {
        rxBuf_ += c;
      }
    }

    uint32_t now = millis();

    // ── 2. PID update ────────────────────────────────────────────────────────
    uint32_t pidElapsed = now - lastPidMs_;
    if (pidElapsed >= ENC_REPORT_INTERVAL_MS) {
      float dt_s = pidElapsed / 1000.0f;
      lastPidMs_ = now;

      // Watchdog: stop all motors if no VEL command within timeout
      if ((now - lastVelCmdMs_) > VEL_TIMEOUT_MS) {
        stopAll();
      }

      for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
        float vel = encoders_[i]->updateVelocity(dt_s);
        motors_[i]->update(vel, dt_s);
      }
    }

    // ── 3. Send encoder report at fixed interval ─────────────────────────────
    if (now - lastReportMs_ >= ENC_REPORT_INTERVAL_MS) {
      lastReportMs_ = now;
      sendEncoders();
    }
  }

private:
  MotorChannel*   motors_[NUM_MOTORS];
  EncoderChannel* encoders_[NUM_MOTORS];
  String          rxBuf_;
  uint32_t        lastReportMs_ = 0;
  uint32_t        lastPidMs_    = 0;
  uint32_t        lastVelCmdMs_ = 0;
  static constexpr uint32_t VEL_TIMEOUT_MS = 500;

  // ── Serial line parser ───────────────────────────────────────────────────
  void processLine(const String & line) {
    // Bug 9 fix: strip any embedded "ENC:..." fragment that got merged in
    // (ESP32 startup sometimes concatenates LOG: onto an ENC: line)
    String cleanLine = line;
    int logPos = cleanLine.indexOf("LOG:");
    if (logPos > 0) {
      cleanLine = cleanLine.substring(0, logPos);
    }

    if (cleanLine.startsWith("VEL:")) {
      parseVelocityCmd(cleanLine.substring(4));
    } else if (cleanLine == "RESET") {
      resetEncoders();
    }
    // Unknown lines silently ignored (forward-compatible)
  }

  void parseVelocityCmd(const String & payload) {
    int   start = 0;
    float vals[NUM_MOTORS];
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      int comma = (i < NUM_MOTORS - 1)
                  ? payload.indexOf(',', start)
                  : static_cast<int>(payload.length());
      if (comma < 0) {
        Serial.println("LOG:Malformed VEL command — stopping all motors.");
        stopAll();
        return;
      }
      vals[i] = payload.substring(start, comma).toFloat();
      start   = comma + 1;
    }
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      motors_[i]->setSetpoint(vals[i]);
    }
    lastVelCmdMs_ = millis();  // watchdog keepalive
  }

  void resetEncoders() {
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      encoders_[i]->reset();
    }
    Serial.println("LOG:Encoders reset.");
  }

  void stopAll() {
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
      motors_[i]->setSetpoint(0.0f);
      motors_[i]->stop();
    }
  }

  // ── Encoder report ───────────────────────────────────────────────────────
  void sendEncoders() {
    char buf[64];
    snprintf(buf, sizeof(buf),
      "ENC:%+08d,%+08d,%+08d,%+08d",
      encoders_[0]->count(),
      encoders_[1]->count(),
      encoders_[2]->count(),
      encoders_[3]->count());
    Serial.println(buf);
  }
};

// ── Entry points ──────────────────────────────────────────────────────────────
static Robot robot;
void setup() { robot.begin(); }
void loop()  { robot.update(); }
