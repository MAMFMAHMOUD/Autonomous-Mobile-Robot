/*
 * esp32_car_controller.ino
 * ─────────────────────────────────────────────────────────────────────────
 * يستقبل أوامر السرعة من الراسبيري عبر Serial (USB)
 * ويتحكم في الموتورات.
 *
 * البروتوكول (استقبال):
 *   $CMD,<throttle>,<steering>,<mode>\n
 *   throttle:  -100 → +100
 *   steering:  -100 → +100
 *   mode:       0=RC, 1=AUTO
 *
 * البروتوكول (إرسال - كل 100ms):
 *   $STAT,<pwm_left>,<pwm_right>,<mode>\n
 *
 * الـ Wiring:
 *   Motor Driver (L298N أو مشابه):
 *     IN1 = GPIO 25  |  IN2 = GPIO 26  |  ENA (PWM) = GPIO 32   ← موتور يسار
 *     IN3 = GPIO 27  |  IN4 = GPIO 14  |  ENB (PWM) = GPIO 33   ← موتور يمين
 *
 *   (أو Servo للـ steering):
 *     Servo Signal = GPIO 18
 * ─────────────────────────────────────────────────────────────────────────
 */

#include <Arduino.h>

// ── Motor Driver Pins (L298N example) ─────────────────────────────────────
#define MOTOR_L_IN1   25
#define MOTOR_L_IN2   26
#define MOTOR_L_PWM   32   // ENA

#define MOTOR_R_IN3   27
#define MOTOR_R_IN4   14
#define MOTOR_R_PWM   33   // ENB

// ── PWM channels (ESP32 LEDC) ──────────────────────────────────────────────
#define PWM_FREQ       1000   // Hz
#define PWM_RESOLUTION    8   // bits → 0-255
#define CHANNEL_L         0
#define CHANNEL_R         1

// ── Safety ────────────────────────────────────────────────────────────────
#define CMD_TIMEOUT_MS  600   // لو مفيش أوامر أكتر من كده → إيقاف تلقائي
#define SERIAL_BAUD   115200

// ── State ─────────────────────────────────────────────────────────────────
int  g_throttle     = 0;
int  g_steering     = 0;
int  g_mode         = 0;
bool g_connected    = false;
unsigned long g_last_cmd_ms = 0;

// ─────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_BAUD);

  // Motor pins
  pinMode(MOTOR_L_IN1, OUTPUT);
  pinMode(MOTOR_L_IN2, OUTPUT);
  pinMode(MOTOR_R_IN3, OUTPUT);
  pinMode(MOTOR_R_IN4, OUTPUT);

  // LEDC PWM
  ledcSetup(CHANNEL_L, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(CHANNEL_R, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_L_PWM, CHANNEL_L);
  ledcAttachPin(MOTOR_R_PWM, CHANNEL_R);

  stopMotors();
  Serial.println("$BOOT,RC_CAR_ESP32,READY");
}

// ─────────────────────────────────────────────────────────────────────────
void loop() {
  // ── قراءة أوامر من الـ RPi ──────────────────────────────────────────
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    parseCommand(line);
  }

  // ── Safety timeout ────────────────────────────────────────────────────
  if (millis() - g_last_cmd_ms > CMD_TIMEOUT_MS) {
    stopMotors();
  } else {
    applyMotors(g_throttle, g_steering);
  }

  // ── Status report كل 100ms ────────────────────────────────────────────
  static unsigned long last_stat = 0;
  if (millis() - last_stat > 100) {
    last_stat = millis();
    sendStatus();
  }
}

// ─────────────────────────────────────────────────────────────────────────
// parseCommand: يحلّل الـ packet من الراسبيري
// Format: $CMD,<throttle>,<steering>,<mode>
// ─────────────────────────────────────────────────────────────────────────
void parseCommand(const String &line) {
  if (!line.startsWith("$CMD,")) return;

  // استخراج القيم
  int idx1 = line.indexOf(',');
  int idx2 = line.indexOf(',', idx1 + 1);
  int idx3 = line.indexOf(',', idx2 + 1);

  if (idx1 < 0 || idx2 < 0 || idx3 < 0) return;

  int throttle = line.substring(idx1 + 1, idx2).toInt();
  int steering = line.substring(idx2 + 1, idx3).toInt();
  int mode     = line.substring(idx3 + 1).toInt();

  // sanity checks
  throttle = constrain(throttle, -100, 100);
  steering = constrain(steering, -100, 100);
  mode     = constrain(mode,       0,   1);

  g_throttle    = throttle;
  g_steering    = steering;
  g_mode        = mode;
  g_last_cmd_ms = millis();
}

// ─────────────────────────────────────────────────────────────────────────
// applyMotors: يحوّل throttle/steering لأوامر موتور يمين/يسار
// (Tank / Differential Drive)
// ─────────────────────────────────────────────────────────────────────────
void applyMotors(int throttle, int steering) {
  // Mixing
  int left  = throttle + steering;
  int right = throttle - steering;

  // تطبيع (لو الجمع تجاوز 100)
  int maxVal = max(abs(left), abs(right));
  if (maxVal > 100) {
    left  = left  * 100 / maxVal;
    right = right * 100 / maxVal;
  }

  setMotor(MOTOR_L_IN1, MOTOR_L_IN2, CHANNEL_L, left);
  setMotor(MOTOR_R_IN3, MOTOR_R_IN4, CHANNEL_R, right);
}

// ─────────────────────────────────────────────────────────────────────────
// setMotor: يضبط اتجاه + سرعة موتور واحد
// value: -100 → +100
// ─────────────────────────────────────────────────────────────────────────
void setMotor(int pinA, int pinB, int pwmChannel, int value) {
  int pwm = map(abs(value), 0, 100, 0, 255);

  if (value > 0) {          // للأمام
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  } else if (value < 0) {   // للخلف
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  } else {                  // وقفة
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
    pwm = 0;
  }
  ledcWrite(pwmChannel, pwm);
}

void stopMotors() {
  setMotor(MOTOR_L_IN1, MOTOR_L_IN2, CHANNEL_L, 0);
  setMotor(MOTOR_R_IN3, MOTOR_R_IN4, CHANNEL_R, 0);
}

// ─────────────────────────────────────────────────────────────────────────
void sendStatus() {
  // حساب الـ PWM الحالي للإرسال
  int pwm_l = ledcRead(CHANNEL_L);
  int pwm_r = ledcRead(CHANNEL_R);
  Serial.printf("$STAT,%d,%d,%d\n", pwm_l, pwm_r, g_mode);
}
