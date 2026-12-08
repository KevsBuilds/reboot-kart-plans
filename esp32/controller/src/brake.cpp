#include "brake.h"
#include "config.h"
#include <Arduino.h>

#if BRAKE_INPUT == BRAKE_INPUT_LOADCELL

// HX711 on J8: DOUT -> R7 10k -> GPIO33 (INPUT_PULLUP), SCK = GPIO15. JP4 on 1-2 (3V3), R8/C5 not fitted.
// A cut cable or a missing HX711 reads HIGH (not ready) -> timeout -> fault.
static int32_t tareCounts = 0;
static bool tared = false;
static float lastBrake = 1.0f;  // treat as full brake until the first good sample
static uint32_t lastReadyMs = 0;
static portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;
// Sample interval check: the HX711 has the 80 Hz RATE mod (12.5 ms). Logged once after 16 samples;
// a warning if slower than HX711_EXPECT_MS (mod missing -> 10 Hz, 100 ms, right at the timeout).
static uint32_t prevSampleMs = 0, intervalSumMs = 0;
static uint8_t intervalN = 0;
static bool intervalLogged = false;

static int32_t readHx711Raw() {
  uint32_t raw = 0;
  // SCK high for > 60 us powers the HX711 down, so no interrupts during the 25 clocks (~50 us).
  portENTER_CRITICAL(&hxMux);
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_BRK_SCK, HIGH);
    delayMicroseconds(1);
    raw = (raw << 1) | (digitalRead(PIN_BRK_IN) ? 1U : 0U);
    digitalWrite(PIN_BRK_SCK, LOW);
    delayMicroseconds(1);
  }
  // 25th pulse: channel A, gain 128 for the next conversion
  digitalWrite(PIN_BRK_SCK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_BRK_SCK, LOW);
  portEXIT_CRITICAL(&hxMux);

  if (raw & 0x800000U) raw |= 0xFF000000U;  // sign-extend 24-bit two's complement
  return (int32_t)raw;
}

void brakeInit() {
  pinMode(PIN_BRK_IN, INPUT_PULLUP);
  pinMode(PIN_BRK_SCK, OUTPUT);
  digitalWrite(PIN_BRK_SCK, LOW);
  lastReadyMs = millis();
}

float brakeReadNormalized(bool *fault) {
  uint32_t now = millis();
  if (digitalRead(PIN_BRK_IN) == LOW) {  // data ready
    int32_t raw = readHx711Raw();
    lastReadyMs = now;
    if (!intervalLogged) {
      if (prevSampleMs) {
        intervalSumMs += now - prevSampleMs;
        if (++intervalN >= 16) {
          float avg = (float)intervalSumMs / intervalN;
          Serial.printf("brake: HX711 sample interval %.1f ms%s\n", avg,
                        avg > HX711_EXPECT_MS ? "  WARNING: slower than 20 ms (80 Hz RATE mod missing?)" : "");
          intervalLogged = true;
        }
      }
      prevSampleMs = now;
    }
    if (!tared) {
      // Zero = average of HX711_TARE_MS of samples that stay within HX711_TARE_SPREAD (Dec 8; was the first
      // sample). A foot moving on the pedal restarts the window; until it settles the brake reads as a
      // fault (full brake, no arming). A foot resting perfectly still at power-up can't be told apart from
      // zero: the bench sheet checks the zero against the logged value.
      static int64_t tareSum = 0;
      static int32_t tareMin = 0, tareMax = 0;
      static uint16_t tareN = 0;
      static uint32_t tareStartMs = 0;
      if (tareN == 0) {
        tareSum = 0;
        tareMin = tareMax = raw;
        tareStartMs = now;
      }
      tareSum += raw;
      tareN++;
      if (raw < tareMin) tareMin = raw;
      if (raw > tareMax) tareMax = raw;
      if (tareMax - tareMin > HX711_TARE_SPREAD) {
        tareN = 0;  // moving: start over
      } else if (now - tareStartMs >= HX711_TARE_MS) {
        tareCounts = (int32_t)(tareSum / tareN);
        tared = true;
        Serial.printf("brake: HX711 zero %ld (%u samples, spread %ld)\n", (long)tareCounts, tareN,
                      (long)(tareMax - tareMin));
      }
    }
    float norm = (float)(raw - tareCounts) / (float)HX711_FULL_SCALE;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    lastBrake = norm;
  }

  if (!tared || now - lastReadyMs > HX711_TIMEOUT_MS) {
    *fault = true;
    return 1.0f;  // safe stop
  }
  *fault = false;
  return lastBrake;
}

#elif BRAKE_INPUT == BRAKE_INPUT_HALL

// Hall trigger on J8: 5 V via JP4 2-3, SIG -> R7 10k -> BRK_IN, R8 12k + C5 100n to GND (fitted).
void brakeInit() {
  pinMode(PIN_BRK_IN, INPUT);  // no INPUT_PULLUP on GPIO33 in Hall mode
}

float brakeReadNormalized(bool *fault) {
  float v = analogReadMilliVolts(PIN_BRK_IN) / 1000.0f;
  if (v < HALL_MIN_V || v > HALL_MAX_V) {
    *fault = true;
    return 1.0f;  // safe stop
  }
  *fault = false;
  float norm = (v - BRK_HALL_MIN_V) / (BRK_HALL_MAX_V - BRK_HALL_MIN_V);
  if (norm < 0.0f) norm = 0.0f;
  if (norm > 1.0f) norm = 1.0f;
  return norm;
}

#endif
