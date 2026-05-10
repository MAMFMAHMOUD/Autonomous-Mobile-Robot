#include <ESP32Encoder.h>

// ── Pin assignments (no conflict with motor pins 16,17,18,19,21,22,23,25) ──
// GPIO 34,35,36,39 are input-only — perfect for encoder signals
const int ENC_PINS[4][2] = {
  {32, 33},  // Motor 1: A, B
  {26, 27},  // Motor 2
  {34, 35},  // Motor 3
  { 4, 13}   // Motor 4
};

const int   PPR            = 11;   // 11 pulses per motor shaft revolution (pre-gearbox)
const int   GEAR_RATIO     = 34;   // 34:1 metal gearbox
const float COUNTS_PER_REV = PPR * GEAR_RATIO * 2.0f;  // = 748 counts per OUTPUT shaft revolution
                                                         // (× 4.0f if you switch to attachFullQuad)
const int   PRINT_INTERVAL = 500;  // ms between Serial prints

// ── EncoderChannel: wraps one ESP32Encoder with RPM and delta tracking ──
class EncoderChannel {
public:
  ESP32Encoder enc;
  const int  index;

private:
  long          _lastCount = 0;
  unsigned long _lastTime  = 0;

public:
  EncoderChannel(int idx, int pinA, int pinB) : index(idx) {
    enc.attachHalfQuad(pinA, pinB);  // 2x resolution; use attachFullQuad for 4x
    enc.setCount(0);
  }

  void begin() {
    _lastTime = millis();
  }

  // Returns RPM — call only when you want to sample (updates internal state)
  float sampleRPM() {
    long count        = enc.getCount();
    unsigned long now = millis();
    float dt          = (now - _lastTime) / 1000.0f;
    float rpm         = 0;

    if (dt > 0) {
      float delta = count - _lastCount;
      rpm = (delta / COUNTS_PER_REV) / dt * 60.0f;
    }

    _lastCount = count;
    _lastTime  = now;
    return rpm;
  }

  long  totalCount()  { return enc.getCount(); }
  void  reset()       { enc.setCount(0); _lastCount = 0; }
};

// ── EncoderTest: manages all 4 channels and Serial output ──
class EncoderTest {
private:
  EncoderChannel* _channels[4];
  unsigned long   _lastPrint = 0;

public:
  EncoderTest() {
    for (int i = 0; i < 4; i++)
      _channels[i] = new EncoderChannel(i, ENC_PINS[i][0], ENC_PINS[i][1]);
  }

  void begin() {
    Serial.begin(115200);
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    for (auto* ch : _channels) ch->begin();
    Serial.println("\n=== Encoder Test ===\nSpin motors manually or run motor test code.");
    Serial.printf("PPR: %d | Gear: %d:1 | Counts/Rev: %.0f | Mode: half-quad\n\n",
                  PPR, GEAR_RATIO, COUNTS_PER_REV);
    _lastPrint = millis();
  }

  void update() {
    if (millis() - _lastPrint < PRINT_INTERVAL) return;
    _lastPrint = millis();

    Serial.println("─────────────────────────────────────────────────");
    for (auto* ch : _channels) {
      float rpm   = ch->sampleRPM();
      long  total = ch->totalCount();
      const char* dir = (rpm >  0.5f) ? "FWD"
                       : (rpm < -0.5f) ? "REV"
                       :                  "---";
      Serial.printf("M%d | Count: %7ld | RPM: %7.1f | Dir: %s\n",
                    ch->index + 1, total, rpm, dir);
    }
  }

  void resetAll() {
    for (auto* ch : _channels) ch->reset();
  }
};

EncoderTest encoderTest;

void setup() { encoderTest.begin(); }
void loop()  { encoderTest.update(); }