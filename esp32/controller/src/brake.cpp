#include "brake.h"
#include "config.h"
#include <Arduino.h>

#if BRAKE_INPUT == BRAKE_INPUT_LOADCELL

static int32_t tareCounts = 0;
static float lastBrake = 0.0f;
static uint32_t lastReadyMs = 0;

static int32_t readHx711Raw() {
  uint32_t raw = 0;
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_BRK_SCK, HIGH);
    delayMicroseconds(1);
    raw = (raw << 1) | (digitalRead(PIN_BRK_IN) ? 1U : 0U);
    digitalWrite(PIN_BRK_SCK, LOW);
    delayMicroseconds(1);
  }
  // 25th pulse: channel A, gain 128
  digitalWrite(PIN_BRK_SCK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_BRK_SCK, LOW);
  delayMicroseconds(1);

  if (raw & 0x800000U) {
    raw |= 0xFF000000U;  // sign-extend 24-bit two's complement
  }
  return (int32_t)raw;
}

void brakeInit() {
  pinMode(PIN_BRK_IN, INPUT_PULLUP);
  pinMode(PIN_BRK_SCK, OUTPUT);
  digitalWrite(PIN_BRK_SCK, LOW);
  lastReadyMs = millis();
  if (digitalRead(PIN_BRK_IN) == LOW) {
    tareCounts = readHx711Raw();
  }
}

float brakeReadNormalized(bool *fault) {
  uint32_t now = millis();
  if (digitalRead(PIN_BRK_IN) == LOW) {
    int32_t delta = readHx711Raw() - tareCounts;
    lastReadyMs = now;
    float norm = (float)delta / (float)HX711_FULL_SCALE;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    lastBrake = norm;
  }

  if (now - lastReadyMs > HX711_TIMEOUT_MS) {
    *fault = true;
    return 1.0f;  // safe stop
  }
  *fault = false;
  return lastBrake;
}

#elif BRAKE_INPUT == BRAKE_INPUT_HALL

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
