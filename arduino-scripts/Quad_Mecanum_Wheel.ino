// ============================================================
//  Mecanum Robot — 4-Wheel PID Speed Controller
//  Arduino Mega + 4× L298N + 4× GA25-370 Encoder Motor
//
//  Wheel Layout (top view):
//         FRONT
//    FL ─────────── FR
//    |               |
//    RL ─────────── RR
//
//  ── WIRING SUMMARY ─────────────────────────────────────────
//         FL    FR    RL    RR
//  ENA:    9    10    11    12   (PWM — remove L298N jumper!)
//  IN1:    4     6    24    27
//  IN2:    5     7    25    28
//  ENC_A:  2     3    18    19   (hardware interrupt pins)
//  ENC_B: 22    23    26    29   (any digital pins)
//
//  5V  → all Encoder VCC
//  GND → all Encoder GND + L298N GND (common with 12V supply)
//
//  ── SERIAL COMMANDS (115200 baud, newline ending) ───────────
//    rpm <fl> <fr> <rl> <rr>  — individual RPM per wheel
//    move <vx> <vy> <w>       — mecanum: mm/s, mm/s, deg/s CCW
//    stop                     — immediate stop, reset integrators
//    debug                    — toggle raw encoder/speed output
//    plotter                  — Arduino Serial Plotter mode
//
//  Serial Plotter columns (8):
//    T_FL T_FR T_RL T_RR  A_FL A_FR A_RL A_RR
// ============================================================

// ─── WHEEL INDICES ──────────────────────────────────────────
#define FL 0
#define FR 1
#define RL 2
#define RR 3
#define NUM_WHEELS 4

// ─── PIN DEFINITIONS ────────────────────────────────────────
//                              FL   FR   RL   RR
const uint8_t PWM_PIN[4]  = {  9,  10,  11,  12 };
const uint8_t DIR1_PIN[4] = {  4,   6,  24,  27 };
const uint8_t DIR2_PIN[4] = {  5,   7,  25,  28 };
const uint8_t ENC_A[4]    = {  2,   3,  18,  19 };  // ← interrupt pins only
const uint8_t ENC_B[4]    = { 22,  23,  26,  29 };  // ← any digital pins

// ─── DIRECTION SIGN ─────────────────────────────────────────
// Flip if a wheel spins the wrong way after assembly.
// Default: FL/RL face left, FR/RR face right (standard mecanum)
//                                FL   FR   RL   RR
const int8_t WHEEL_DIR[4] = {  1,  -1,   1,  -1 };

// ─── ENCODER & MOTOR CONSTANTS ──────────────────────────────
// GA25-370: 11 PPR × 2 edges (CHANGE on A only) × gear ratio
// ⚠️ Update GEAR_RATIO to match your motor label (GA25-370-XX)
const float GEAR_RATIO     = 34.0;
const float MOTOR_PPR      = 11.0;
const float COUNTS_PER_REV = MOTOR_PPR * 2.0 * GEAR_RATIO;  // 748 counts/rev

const float WHEEL_DIAMETER_MM      = 96.0;
const float WHEEL_CIRCUMFERENCE_MM = WHEEL_DIAMETER_MM * PI;
const float MAX_RPM                = 200.0;

// ─── ROBOT DIMENSIONS ───────────────────────────────────────
// ⚠️ Measure centre-to-centre between wheel pairs
const float WHEEL_BASE_MM  = 200.0;   // front axle ↔ rear axle
const float TRACK_WIDTH_MM = 180.0;   // left wheel  ↔ right wheel
// Combined radius used in kinematic equations
const float KINEMATIC_R = (WHEEL_BASE_MM + TRACK_WIDTH_MM) / 2.0;

// ─── PWM LIMITS ─────────────────────────────────────────────
// PWM_MIN: lowest PWM where motors overcome stiction — tune per motor.
// Slowly increase PWM from 0; PWM_MIN = value where wheel just starts.
const int PWM_MIN = 50;
const int PWM_MAX = 255;

// ─── PID PARAMETERS ─────────────────────────────────────────
// Tuning order:
//   1. Ki=0, Kd=0 → raise Kp until oscillation → halve it
//   2. Add Kd until oscillation damps out
//   3. Add Ki until steady-state error disappears
float Kp = 0.8;
float Ki = 0.3;
float Kd = 0.05;

// ─── TIMING ─────────────────────────────────────────────────
const unsigned long PID_INTERVAL_MS   = 50;   // 20 Hz
const unsigned long PRINT_INTERVAL_MS = 100;  // 10 Hz

// ─── PER-WHEEL STATE ────────────────────────────────────────
volatile long encoderCount[4] = {0, 0, 0, 0};

float targetRPM[4]   = {0, 0, 0, 0};
float actualRPM[4]   = {0, 0, 0, 0};
float pidIntegral[4] = {0, 0, 0, 0};
float pidLastErr[4]  = {0, 0, 0, 0};
int   pwmOut[4]      = {0, 0, 0, 0};
int8_t motorDir[4]   = {1, 1, 1, 1};
long   lastCount[4]  = {0, 0, 0, 0};

unsigned long lastPIDTime   = 0;
unsigned long lastPrintTime = 0;
bool debugMode   = false;
bool plotterMode = true;

// ─── ENCODER ISRs ───────────────────────────────────────────
// One ISR per wheel — Channel A CHANGE, direction from Channel B.
// Quadrature convention: A≠B on rising A → forward (+1)
void ISR_FL() {
  bool a = digitalRead(ENC_A[FL]);
  bool b = digitalRead(ENC_B[FL]);
  encoderCount[FL] += (a != b) ? 1 : -1;
}
void ISR_FR() {
  bool a = digitalRead(ENC_A[FR]);
  bool b = digitalRead(ENC_B[FR]);
  encoderCount[FR] += (a != b) ? 1 : -1;
}
void ISR_RL() {
  bool a = digitalRead(ENC_A[RL]);
  bool b = digitalRead(ENC_B[RL]);
  encoderCount[RL] += (a != b) ? 1 : -1;
}
void ISR_RR() {
  bool a = digitalRead(ENC_A[RR]);
  bool b = digitalRead(ENC_B[RR]);
  encoderCount[RR] += (a != b) ? 1 : -1;
}

// ─── HELPERS ────────────────────────────────────────────────
long getCount(int w) {
  noInterrupts();
  long c = encoderCount[w];
  interrupts();
  return c;
}

void setMotor(int w, int pwm, int dir) {
  int applied = dir * WHEEL_DIR[w];
  digitalWrite(DIR1_PIN[w], applied >= 0 ? HIGH : LOW);
  digitalWrite(DIR2_PIN[w], applied >= 0 ? LOW  : HIGH);
  analogWrite(PWM_PIN[w], constrain(pwm, 0, PWM_MAX));
}

// Set target RPM for one wheel. Resets integrator on direction
// change or large setpoint jump (>30 RPM) to prevent windup.
void setWheelRPM(int w, float rpm) {
  int8_t newDir = (rpm >= 0) ? 1 : -1;
  if (fabs(fabs(rpm) - targetRPM[w]) > 30.0 || newDir != motorDir[w]) {
    pidIntegral[w] = 0.0;
    pidLastErr[w]  = 0.0;
  }
  targetRPM[w] = fabs(rpm);
  motorDir[w]  = newDir;
}

void stopAll() {
  for (int w = 0; w < 4; w++) {
    targetRPM[w] = pidIntegral[w] = pidLastErr[w] = 0;
    setMotor(w, 0, 1);
  }
}

// ─── MECANUM KINEMATICS ─────────────────────────────────────
// Standard mecanum inverse kinematics.
//   vx     : forward/backward speed (mm/s)  +forward
//   vy     : lateral strafe speed   (mm/s)  +right
//   w_deg  : rotation speed (deg/s)         +CCW (left turn)
//
// Wheel speed equations (all in mm/s tangential):
//   FL =  vx - vy - ω·r
//   FR =  vx + vy + ω·r
//   RL =  vx + vy - ω·r
//   RR =  vx - vy + ω·r
//
// Speeds are normalised if any wheel exceeds MAX_RPM.
void setMecanumVelocity(float vx, float vy, float w_deg) {
  float wRad  = (w_deg * PI / 180.0) * KINEMATIC_R;  // rot → mm/s at rim

  float v[4];
  v[FL] =  vx - vy - wRad;
  v[FR] =  vx + vy + wRad;
  v[RL] =  vx + vy - wRad;
  v[RR] =  vx - vy + wRad;

  // Normalise so no wheel exceeds the speed limit
  float maxV = 0;
  for (int w = 0; w < 4; w++) maxV = max(maxV, fabs(v[w]));
  const float maxSpeedMmS = MAX_RPM * WHEEL_CIRCUMFERENCE_MM / 60.0;
  if (maxV > maxSpeedMmS) {
    float scale = maxSpeedMmS / maxV;
    for (int w = 0; w < 4; w++) v[w] *= scale;
  }

  // mm/s → RPM
  for (int w = 0; w < 4; w++)
    setWheelRPM(w, (v[w] / WHEEL_CIRCUMFERENCE_MM) * 60.0);
}

// ─── SETUP ──────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  for (int w = 0; w < 4; w++) {
    pinMode(PWM_PIN[w],  OUTPUT);
    pinMode(DIR1_PIN[w], OUTPUT);
    pinMode(DIR2_PIN[w], OUTPUT);
    pinMode(ENC_A[w], INPUT_PULLUP);
    pinMode(ENC_B[w], INPUT_PULLUP);
    setMotor(w, 0, 1);
  }

  attachInterrupt(digitalPinToInterrupt(ENC_A[FL]), ISR_FL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[FR]), ISR_FR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[RL]), ISR_RL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[RR]), ISR_RR, CHANGE);

  lastPIDTime = lastPrintTime = millis();

  Serial.println("=== Mecanum 4-Wheel PID Controller Ready ===");
  Serial.println("Commands (115200 baud, newline):");
  Serial.println("  rpm <fl> <fr> <rl> <rr>   e.g. rpm 100 -100 100 -100");
  Serial.println("  move <vx> <vy> <w>         mm/s fwd, mm/s right, deg/s CCW");
  Serial.println("  stop | debug | plotter");
  Serial.println("Plotter: T_FL T_FR T_RL T_RR A_FL A_FR A_RL A_RR");
}

// ─── SERIAL PARSING HELPER ──────────────────────────────────
// Reads up to maxVals space-separated floats from a String.
int parseFloats(const String& s, float* out, int maxVals) {
  int count = 0;
  int pos   = 0;
  while (count < maxVals && pos < (int)s.length()) {
    while (pos < (int)s.length() && s[pos] == ' ') pos++;  // skip spaces
    int sp = s.indexOf(' ', pos);
    String token = (sp >= 0) ? s.substring(pos, sp) : s.substring(pos);
    if (token.length() == 0) break;
    out[count++] = token.toFloat();
    pos = (sp >= 0) ? sp + 1 : s.length();
  }
  return count;
}

// ─── LOOP ───────────────────────────────────────────────────
void loop() {

  // ── Serial Input ─────────────────────────────────────────
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    String lc = input; lc.toLowerCase();

    if (lc == "stop") {
      stopAll();
      Serial.println(">> STOP");

    } else if (lc == "debug") {
      debugMode   = !debugMode;
      plotterMode = !debugMode;
      Serial.println(debugMode ? ">> Debug ON" : ">> Debug OFF");

    } else if (lc == "plotter") {
      plotterMode = true;
      debugMode   = false;
      Serial.println("T_FL T_FR T_RL T_RR A_FL A_FR A_RL A_RR");

    } else if (lc.startsWith("rpm ")) {
      float vals[4] = {0, 0, 0, 0};
      parseFloats(input.substring(4), vals, 4);
      for (int w = 0; w < 4; w++)
        setWheelRPM(w, constrain(vals[w], -MAX_RPM, MAX_RPM));
      if (!plotterMode) {
        Serial.print(">> RPM: FL="); Serial.print(vals[FL]);
        Serial.print(" FR=");        Serial.print(vals[FR]);
        Serial.print(" RL=");        Serial.print(vals[RL]);
        Serial.print(" RR=");        Serial.println(vals[RR]);
      }

    } else if (lc.startsWith("move ")) {
      float vals[3] = {0, 0, 0};
      parseFloats(input.substring(5), vals, 3);
      setMecanumVelocity(vals[0], vals[1], vals[2]);
      if (!plotterMode) {
        Serial.print(">> Move: vx="); Serial.print(vals[0]);
        Serial.print(" vy=");         Serial.print(vals[1]);
        Serial.print(" w=");          Serial.println(vals[2]);
      }
    }
  }

  unsigned long now = millis();

  // ── PID Loop (20 Hz) ─────────────────────────────────────
  if (now - lastPIDTime >= PID_INTERVAL_MS) {
    float dt    = (now - lastPIDTime) / 1000.0f;
    lastPIDTime = now;

    for (int w = 0; w < 4; w++) {
      long cur   = getCount(w);
      long delta = cur - lastCount[w];
      lastCount[w] = cur;

      actualRPM[w] = fabs(((float)delta / COUNTS_PER_REV) / dt * 60.0f);

      if (debugMode) {
        const char* wName[] = {"FL","FR","RL","RR"};
        Serial.print("[DBG "); Serial.print(wName[w]);
        Serial.print("] cnt="); Serial.print(cur);
        Serial.print(" Δ=");    Serial.print(delta);
        Serial.print(" RPM="); Serial.print(actualRPM[w], 1);
        Serial.print(" spd=");
        Serial.print(actualRPM[w] * WHEEL_CIRCUMFERENCE_MM / 60.0f, 1);
        Serial.println(" mm/s");
      }

      // ── PID Compute ──────────────────────────────────────
      if (targetRPM[w] < 0.5f) {
        pwmOut[w] = 0;
        pidIntegral[w] = pidLastErr[w] = 0.0f;

      } else {
        float err  = targetRPM[w] - actualRPM[w];
        pidIntegral[w] += err * dt;

        // Anti-windup clamp
        float maxInt = 50.0f / Ki;
        pidIntegral[w] = constrain(pidIntegral[w], -maxInt, maxInt);

        float deriv   = (err - pidLastErr[w]) / dt;
        pidLastErr[w] = err;

        float pidVal  = Kp * err + Ki * pidIntegral[w] + Kd * deriv;
        int   rawPWM  = (int)((pidVal / MAX_RPM) * 255.0f);

        pwmOut[w] = (rawPWM > 0)
          ? constrain(map(rawPWM, 0, 255, PWM_MIN, PWM_MAX), PWM_MIN, PWM_MAX)
          : 0;
      }

      setMotor(w, pwmOut[w], motorDir[w]);
    }
  }

  // ── Serial Output (10 Hz) ────────────────────────────────
  if (!debugMode && (now - lastPrintTime >= PRINT_INTERVAL_MS)) {
    lastPrintTime = now;

    if (plotterMode) {
      // 4 target columns, then 4 actual columns
      for (int w = 0; w < 4; w++) {
        Serial.print(targetRPM[w] * motorDir[w], 1);
        Serial.print(' ');
      }
      for (int w = 0; w < 4; w++) {
        Serial.print(actualRPM[w] * motorDir[w], 1);
        if (w < 3) Serial.print(' ');
      }
      Serial.println();

    } else {
      const char* wName[] = {"FL","FR","RL","RR"};
      for (int w = 0; w < 4; w++) {
        Serial.print(wName[w]);
        Serial.print(": T=");    Serial.print(targetRPM[w] * motorDir[w], 1);
        Serial.print(" A=");     Serial.print(actualRPM[w] * motorDir[w], 1);
        Serial.print(" RPM | PWM="); Serial.print(pwmOut[w]);
        Serial.print(" | ");
        Serial.print(actualRPM[w] * WHEEL_CIRCUMFERENCE_MM / 60.0f, 1);
        Serial.println(" mm/s");
      }
    }
  }
}

// ============================================================
//  QUICK-REFERENCE
//
//  COMMAND EXAMPLES:
//    rpm 100 100 100 100      → all wheels forward at 100 RPM
//    rpm 100 -100 100 -100    → strafe right
//    rpm 100 -100 -100 100    → spin in place
//    move 200 0 0             → 200 mm/s forward
//    move 0 150 0             → 150 mm/s strafe right
//    move 0 0 45              → rotate 45 deg/s CCW
//    move 150 150 30          → diagonal + rotation
//    stop                     → halt all wheels
//
//  PID TUNING GUIDE:
//    1. Ki=0, Kd=0 → raise Kp until oscillation → halve it
//    2. Add Kd until oscillation damps out
//    3. Add Ki until steady-state error disappears
//    4. PWM_MIN: raise slowly until wheel just starts moving
//
//  GEAR RATIO:
//    Read from motor label: GA25-370-[RATIO]
//    Update GEAR_RATIO at the top of the file.
//
//  WHEEL DIRECTION:
//    If a wheel spins backwards, flip its WHEEL_DIR[] sign.
//    Test with: rpm 50 50 50 50 — all wheels should spin forward.
//
//  ROBOT DIMENSIONS:
//    Update WHEEL_BASE_MM and TRACK_WIDTH_MM before using
//    the 'move' command or kinematics will be inaccurate.
//
//  ENCODER RESOLUTION:
//    Currently uses 2× counting (Channel A, both edges).
//    COUNTS_PER_REV = 11 × 2 × 34 = 748 counts/output rev
//    For 4× (A + B, both edges): multiply COUNTS_PER_REV × 2
//    and add CHANGE interrupts on ENC_B pins using PCINT.
// ============================================================
