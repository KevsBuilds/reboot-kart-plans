#include <Arduino.h>
#include "config.h"
#include "brake.h"

HardwareSerial Bus(2);

static uint8_t modeIdx = 0;  // boot in 4 mph mode
static bool lastModeBtn = HIGH;
static uint32_t lastModeChangeMs = 0;

static uint32_t lastFrameMs = 0;
static uint32_t lastPrintMs = 0;
static uint32_t lastReplyMs[2] = { 0, 0 };
static bool nextLeft = true;
static bool invertRight = true;

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
  }
  return crc;
}

static void sendSpeed(uint8_t id, int16_t speed) {
  uint8_t f[8];
  f[0] = '/';
  f[1] = 0;
  f[2] = id;
  f[3] = speed & 0xFF;
  f[4] = (speed >> 8) & 0xFF;
  f[5] = 0;  // WSTATE: never set bits 64 or 128
  uint16_t c = crc16(f, 6);
  f[6] = c & 0xFF;
  f[7] = c >> 8;
  Bus.write(f, sizeof f);
}

static void pollBusReplies() {
  static uint8_t buf[15];
  static size_t pos = 0;
  while (Bus.available()) {
    uint8_t b = (uint8_t)Bus.read();
    if (pos == 0 && b != 0xCD) continue;
    if (pos == 1 && b != 0xAB) { pos = (b == 0xCD) ? 1 : 0; continue; }
    buf[pos++] = b;
    if (pos == sizeof buf) {
      uint16_t got = (uint16_t)buf[13] | ((uint16_t)buf[14] << 8);
      if (crc16(buf, 13) == got) {
        uint8_t id = buf[2];
        if (id < 2) lastReplyMs[id] = millis();
      }
      pos = 0;
    }
  }
}

static float readThrottleNormalized(bool *fault) {
  float v = analogReadMilliVolts(PIN_THR_ADC) / 1000.0f;
  if (v < HALL_MIN_V || v > HALL_MAX_V) {
    *fault = true;
    return 0.0f;
  }
  *fault = false;
  float norm = (v - THR_ACTIVE_MIN_V) / (THR_ACTIVE_MAX_V - THR_ACTIVE_MIN_V);
  if (norm < 0.0f) norm = 0.0f;
  if (norm > 1.0f) norm = 1.0f;
  return norm;
}

void setup() {
  Serial.begin(115200);
  Bus.begin(BUS_BAUD, SERIAL_8N1, PIN_BUS_RX, PIN_BUS_TX);

  pinMode(PIN_THR_ADC, INPUT);
  pinMode(PIN_ESTOP, INPUT);
  pinMode(PIN_MODE, INPUT);
  pinMode(PIN_DIR, INPUT);
  brakeInit();

  uint32_t now = millis();
  lastReplyMs[0] = now;
  lastReplyMs[1] = now;
  Serial.printf("ReKart controller ready (BRAKE_INPUT=%s, cap=%.0f mph)\n",
                BRAKE_INPUT == BRAKE_INPUT_LOADCELL ? "LOADCELL" : "HALL",
                SPEED_CAP_MPH);
}

void loop() {
  pollBusReplies();
  uint32_t now = millis();

  // Mode button (momentary to GND, debounced)
  bool modeBtn = digitalRead(PIN_MODE);
  if (lastModeBtn == HIGH && modeBtn == LOW && (now - lastModeChangeMs > 200)) {
    modeIdx = (modeIdx + 1) % NUM_SPEED_MODES;
    lastModeChangeMs = now;
  }
  lastModeBtn = modeBtn;

  bool thrFault = false;
  bool brkFault = false;
  float thr = readThrottleNormalized(&thrFault);
  float brk = brakeReadNormalized(&brkFault);
  bool estop = (digitalRead(PIN_ESTOP) == HIGH);  // NC to GND: HIGH = pressed/cut
  bool linkLost = (now - lastReplyMs[0] > LINK_TIMEOUT_MS) ||
                  (now - lastReplyMs[1] > LINK_TIMEOUT_MS);

  bool anyFault = thrFault || brkFault || estop || linkLost;
  bool braking = (brk > BRAKE_OVERRIDE_THRESH);

  int16_t cmdSpeed = 0;
  if (!anyFault && !braking) {
    float modeScale = SPEED_MODES_MPH[modeIdx] / SPEED_CAP_MPH;
    float dir = (digitalRead(PIN_DIR) == LOW) ? -1.0f : 1.0f;
    cmdSpeed = (int16_t)(thr * modeScale * dir * (float)BUS_MAX_SPEED);
  }

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    if (nextLeft) {
      sendSpeed(ID_LEFT, cmdSpeed);
    } else {
      sendSpeed(ID_RIGHT, invertRight ? -cmdSpeed : cmdSpeed);
    }
    nextLeft = !nextLeft;
  }

  if (now - lastPrintMs >= 200) {
    lastPrintMs = now;
    Serial.printf("mode=%.0fmph thr=%.2f brk=%.2f estop=%d fault(t=%d,b=%d,l=%d) cmd=%d\n",
                  SPEED_MODES_MPH[modeIdx], thr, brk, estop,
                  thrFault, brkFault, linkLost, cmdSpeed);
  }
}
