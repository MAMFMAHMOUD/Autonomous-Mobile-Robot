const int motorPins[4][2] = {
  {16, 17},  // Motor 1: IN1, IN2
  {18, 19},  // Motor 2
  {21, 22},  // Motor 3
  {23, 25}   // Motor 4
};

const int PWM_FREQ  = 1000;
const int PWM_RES   = 8;
const int SPEED     = 180;
const int RUN_TIME  = 2000;  // ms forward or reverse
const int PAUSE     = 500;   // ms between each action

void setup() {
  Serial.begin(115200);
  for (int m = 0; m < 4; m++) {
    ledcAttach(motorPins[m][0], PWM_FREQ, PWM_RES);
    ledcAttach(motorPins[m][1], PWM_FREQ, PWM_RES);
    ledcWrite(motorPins[m][0], 0);
    ledcWrite(motorPins[m][1], 0);
  }
}

void motorForward(int m, int speed) {
  ledcWrite(motorPins[m][1], speed);
  ledcWrite(motorPins[m][0], 0);
}

void motorReverse(int m, int speed) {
  ledcWrite(motorPins[m][1], 0);
  ledcWrite(motorPins[m][0], speed);
}

void motorStop(int m) {
  ledcWrite(motorPins[m][0], 0);
  ledcWrite(motorPins[m][1], 0);
}

void loop() {
  for (int m = 0; m < 4; m++) {

    // --- Forward ---
    Serial.printf("Motor %d: FORWARD\n", m + 1);
    motorForward(m, SPEED);
    delay(RUN_TIME);

    motorStop(m);
    delay(PAUSE);

    // --- Reverse ---
    Serial.printf("Motor %d: REVERSE\n", m + 1);
    motorReverse(m, SPEED);
    delay(RUN_TIME);

    motorStop(m);
    Serial.printf("Motor %d: STOP\n\n", m + 1);
    delay(PAUSE);
  }
}