// ============================================================
//  Mecanum Wheel — Single Motor PID Speed Control
//  Arduino Mega + L298N + GA25-370 Encoder Motor
//
//  This module controls ONE mecanum wheel. Duplicate and
//  assign unique pins for each of the other 3 wheels.
//
//  Wheel ID: FL (Front-Left) ← change per instance
//
//  CONNECTIONS:
//    Pin 9  → L298N ENA  (remove jumper!)
//    Pin 7  → L298N IN1
//    Pin 8  → L298N IN2
//    Pin 2  → Encoder A  (INT0) ← must stay pin 2
//    Pin 3  → Encoder B  (INT1) ← must stay pin 3
//    5V     → Encoder VCC (Blue)
//    GND    → Encoder GND (Black)
//    GND    → L298N GND (common with 12V supply)
//
//  Serial Plotter columns: Target_RPM  Actual_RPM  PWM
// ============================================================

// ─── PIN DEFINITIONS ────────────────────────────────────────
#define MOTOR_PWM_PIN   9
#define MOTOR_DIR_PIN1  7
#define MOTOR_DIR_PIN2  8
#define ENCODER_A_PIN   2    // INT0 — fixed
#define ENCODER_B_PIN   3    // INT1 — fixed

// ─── ENCODER & WHEEL CONSTANTS ──────────────────────────────
// GA25-370: 11 PPR × 2 edges (CHANGE on both channels) × 2 channels = 44 counts/motor rev
// × 34:1 gearbox = 1496 counts per output shaft revolution
// ⚠️ Change 34.0 to your actual gear ratio (printed on motor label)
const float GEAR_RATIO     = 34.0;
const float MOTOR_PPR      = 11.0;
const float COUNTS_PER_REV = MOTOR_PPR * GEAR_RATIO * 4.0;  // 4x for full quadrature

// Mecanum wheel physical parameters
const float WHEEL_DIAMETER_MM    = 96.0;
const float WHEEL_CIRCUMFERENCE_MM = WHEEL_DIAMETER_MM * PI;

// Max RPM — tune to your supply voltage & load
const float MAX_RPM = 200.0;

// ─── MOTOR DEADBAND ─────────────────────────────────────────
// Motors don't move below a threshold PWM — measure yours by
// slowly increasing PWM until the wheel just starts spinning
const int PWM_MIN = 50;    // ⚠️ tune this to your motor
const int PWM_MAX = 255;

// ─── DIRECTION FLAG ─────────────────────────────────────────
// FL: +1  |  FR: -1  |  RL: +1  |  RR: -1
const int WHEEL_DIRECTION = 1;

// ─── PID PARAMETERS ─────────────────────────────────────────
// Tuning guide (do in order):
//   1. Set Ki=0, Kd=0. Raise Kp until it oscillates, then halve it.
//   2. Add Kd slowly until oscillation damps out.
//   3. Add Ki slowly until steady-state error disappears.
float Kp = 0.8;    // was 2.0 — reduced to prevent overshoot
float Ki = 0.3;    // was 1.2 — slower integral buildup
float Kd = 0.05;   // was 0.02 — more derivative damping

// ─── TIMING ─────────────────────────────────────────────────
const unsigned long PID_INTERVAL_MS   = 50;    // 20 Hz
const unsigned long PRINT_INTERVAL_MS = 100;   // 10 Hz

// ─── GLOBALS ────────────────────────────────────────────────
volatile long encoderCount = 0;

float targetRPM    = 0.0;
float actualRPM    = 0.0;
float pidIntegral  = 0.0;
float pidLastError = 0.0;
int   pwmOutput    = 0;
int   motorDir     = 1;

long  lastCount    = 0;
unsigned long lastPIDTime   = 0;
unsigned long lastPrintTime = 0;

bool debugMode   = false;
bool plotterMode = true;

// ─── ISR — Channel A ────────────────────────────────────────
void ENCODER_ISR_A() {
  int a = digitalRead(ENCODER_A_PIN);
  int b = digitalRead(ENCODER_B_PIN);
  encoderCount += (a == HIGH) ? ((b == LOW)  ? 1 : -1)
                               : ((b == HIGH) ? 1 : -1);
}

// ─── ISR — Channel B ────────────────────────────────────────
void ENCODER_ISR_B() {
  int a = digitalRead(ENCODER_A_PIN);
  int b = digitalRead(ENCODER_B_PIN);
  encoderCount += (b == HIGH) ? ((a == HIGH) ? 1 : -1)
                               : ((a == LOW)  ? 1 : -1);
}

// ─── MOTOR DRIVE ────────────────────────────────────────────
void setMotor(int pwm, int dir) {
  int applied = dir * WHEEL_DIRECTION;
  if (applied >= 0) {
    digitalWrite(MOTOR_DIR_PIN1, HIGH);
    digitalWrite(MOTOR_DIR_PIN2, LOW);
  } else {
    digitalWrite(MOTOR_DIR_PIN1, LOW);
    digitalWrite(MOTOR_DIR_PIN2, HIGH);
  }
  analogWrite(MOTOR_PWM_PIN, constrain(pwm, 0, PWM_MAX));
}

// ─── SETUP ──────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  pinMode(MOTOR_PWM_PIN,  OUTPUT);
  pinMode(MOTOR_DIR_PIN1, OUTPUT);
  pinMode(MOTOR_DIR_PIN2, OUTPUT);
  pinMode(ENCODER_A_PIN,  INPUT_PULLUP);
  pinMode(ENCODER_B_PIN,  INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), ENCODER_ISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), ENCODER_ISR_B, CHANGE);

  setMotor(0, 1);

  lastPIDTime   = millis();
  lastPrintTime = millis();

  Serial.println("Target_RPM Actual_RPM PWM");
  Serial.println(">> Mecanum Wheel Controller Ready");
  Serial.print(">> Send: -");
  Serial.print((int)MAX_RPM);
  Serial.print(" to ");
  Serial.print((int)MAX_RPM);
  Serial.println(" RPM  |  debug  |  plotter  |  stop");
}

// ─── SAFE ENCODER READ ──────────────────────────────────────
long getCount() {
  noInterrupts();
  long c = encoderCount;
  interrupts();
  return c;
}

// ─── LOOP ───────────────────────────────────────────────────
void loop() {

  // ── Serial input ─────────────────────────────────────────
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.equalsIgnoreCase("debug")) {
      debugMode   = !debugMode;
      plotterMode = !debugMode;
      Serial.println(debugMode ? ">> Debug ON" : ">> Debug OFF");
      return;
    }
    if (input.equalsIgnoreCase("plotter")) {
      plotterMode = true;
      debugMode   = false;
      Serial.println("Target_RPM Actual_RPM PWM");
      return;
    }
    if (input.equalsIgnoreCase("stop")) {
      targetRPM    = 0;
      pidIntegral  = 0;
      pidLastError = 0;
      setMotor(0, 1);
      Serial.println(">> STOP");
      return;
    }

    if (input.length() > 0) {
      float newTarget = constrain(input.toFloat(), -MAX_RPM, MAX_RPM);
      int   newDir    = (newTarget >= 0) ? 1 : -1;

      // Reset integrator on large jumps or direction change
      if (abs(abs(newTarget) - targetRPM) > 30.0 || newDir != motorDir) {
        pidIntegral  = 0.0;
        pidLastError = 0.0;
      }

      targetRPM = abs(newTarget);
      motorDir  = newDir;

      if (!plotterMode) {
        Serial.print(">> Target: ");
        Serial.print(newTarget, 1);
        Serial.println(" RPM");
      }
    }
  }

  unsigned long now = millis();

  // ── PID loop ─────────────────────────────────────────────
  if (now - lastPIDTime >= PID_INTERVAL_MS) {
    float dt    = (now - lastPIDTime) / 1000.0;
    lastPIDTime = now;

    long currentCount = getCount();
    long delta        = currentCount - lastCount;
    lastCount         = currentCount;

    // RPM = (counts / CPR / dt) × 60
    actualRPM = fabs(((float)delta / COUNTS_PER_REV) / dt * 60.0);

    if (debugMode) {
      Serial.print("[DEBUG] cnt=");   Serial.print(currentCount);
      Serial.print(" Δ=");            Serial.print(delta);
      Serial.print(" RPM=");          Serial.print(actualRPM, 2);
      Serial.print(" spd=");
      Serial.print(actualRPM * WHEEL_CIRCUMFERENCE_MM / 60.0, 1);
      Serial.println(" mm/s");
    }

    // ── PID compute ────────────────────────────────────────
    if (targetRPM < 0.5) {
      pwmOutput    = 0;
      pidIntegral  = 0.0;
      pidLastError = 0.0;

    } else {
      float error      = targetRPM - actualRPM;
      pidIntegral     += error * dt;
      float derivative = (error - pidLastError) / dt;
      pidLastError     = error;

      // ✅ Tighter anti-windup clamp (was 200/Ki = ~166, now 50/Ki)
      float maxIntegral = 50.0 / Ki;
      pidIntegral = constrain(pidIntegral, -maxIntegral, maxIntegral);

      float pidOut = Kp * error + Ki * pidIntegral + Kd * derivative;

      // ✅ Map PID output to PWM with deadband compensation
      // Motor won't move below PWM_MIN, so we map the useful range
      int rawPWM = (int)((pidOut / MAX_RPM) * 255.0);
      if (rawPWM > 0)
        pwmOutput = constrain(map(rawPWM, 0, 255, PWM_MIN, PWM_MAX), PWM_MIN, PWM_MAX);
      else
        pwmOutput = 0;
    }

    setMotor(pwmOutput, motorDir);
  }

  // ── Serial output ────────────────────────────────────────
  if (!debugMode && (now - lastPrintTime >= PRINT_INTERVAL_MS)) {
    lastPrintTime = now;
    float displayRPM = targetRPM * motorDir;

    if (plotterMode) {
      Serial.print(displayRPM, 1);
      Serial.print(" ");
      Serial.print(actualRPM * motorDir, 1);
      Serial.print(" ");
      Serial.println(pwmOutput);
    } else {
      Serial.print("Target: ");    Serial.print(displayRPM, 1);
      Serial.print(" RPM | Actual: "); Serial.print(actualRPM, 1);
      Serial.print(" RPM | PWM: ");    Serial.print(pwmOutput);
      Serial.print(" | Speed: ");
      Serial.print(actualRPM * WHEEL_CIRCUMFERENCE_MM / 60.0, 1);
      Serial.println(" mm/s");
    }
  }
}

// ============================================================
//  SERIAL COMMANDS (115200 baud, Newline ending):
//    -200 to 200  → direct RPM (+forward / -reverse)
//    0            → stop
//    stop         → immediate stop + integrator reset
//    debug        → raw encoder + speed in mm/s
//    plotter      → Arduino Serial Plotter mode
//
//  PID TUNING GUIDE:
//    1. Set Ki=0, Kd=0. Raise Kp until oscillation, then halve it.
//    2. Add Kd slowly until oscillation damps out.
//    3. Add Ki slowly until steady-state error disappears.
//    4. Tune PWM_MIN: send 10%, find lowest PWM where motor moves.
//
//  GEAR RATIO:
//    Check label on your motor: GA25-370-[NUMBER]
//    Update GEAR_RATIO constant to match.
//
//  TO SCALE FOR 4 WHEELS:
//    Duplicate per motor. Change WHEEL_DIRECTION sign:
//      FL: +1  |  FR: -1  |  RL: +1  |  RR: -1
//    Assign unique PWM + DIR pins (9,10,11,12 for PWM).
//    Mega interrupt pins: 2,3,18,19,20,21
// ============================================================
