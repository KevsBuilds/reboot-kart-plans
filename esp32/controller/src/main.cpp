// ReKart main controller (ESP32, Freenove WROVER on ELEC-control-board).
// Build: pio run -e loadcell | -e hall  (compile only on the OptiPlex; flash on Kevin's PC).
//
// Safety rules in this file:
//  - Boots disarmed in 4 mph mode. Arms only when both wheels answer, no fault is active,
//    and the throttle is released. Any fault disarms; re-arming needs the throttle released again.
//  - Faults (instant 0): e-stop / end-of-travel brake switch open (GPIO34 HIGH), throttle outside
//    0.30-2.45 V, brake fault (HX711 timeout or Hall window), wheel link lost > 300 ms,
//    master battery < 34.8 V (after the first 10 s).
//  - Brake > 5 % overrides throttle (ramps to 0 at RAMP_DOWN).
//  - Direction switch only takes effect at standstill.
//  - Overspeed governor: either wheel above the mode cap (bus-reply km/h) ramps the command down.
//  - Battery < 36.0 V: limp, mode forced to 4 mph.
// Not here yet: AS5600 steering mix, proportional brake ramp, wireless kill switch, screen, LEDs.

#include <Arduino.h>
#include "config.h"
#include "brake.h"

HardwareSerial Bus(2);

struct Feedback {
  float kmh = 0, volts = 0;
  uint32_t lastMs = 0;  // 0 = never heard
};
static Feedback fb[2];

static uint8_t modeIdx = 0;  // boot in 4 mph mode
static bool lastModeBtn = HIGH;
static uint32_t lastModeChangeMs = 0;

static bool armed = false;
static float dirSign = 1.0f;
static int16_t speedNow = 0;
static bool invertRight = true;  // motors are mirror-mounted (same as bench-keyboard)

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

static void sendSpeed(uint8_t id, int16_t speed) {
  uint8_t f[8];
  f[0] = '/';
  f[1] = 0;                 // type 0 = speed command
  f[2] = id;
  f[3] = speed & 0xFF;
  f[4] = (speed >> 8) & 0xFF;
  f[5] = 0;                 // wState: bits 64 (disable) and 128 (shut off) never set
  uint16_t c = crc16(f, 6);
  f[6] = c & 0xFF;          // low byte first
  f[7] = c >> 8;
  Bus.write(f, sizeof f);
}

// Reply: 0xCD 0xAB, id, int16 km/h x100, uint16 V x100, int16 A x100, int32 odom, CRC16
static void pollBusReplies() {
  static uint8_t buf[15];
  static size_t pos = 0;
  while (Bus.available()) {
    uint8_t b = (uint8_t)Bus.read();
    if (pos == 0 && b != 0xCD) continue;
    if (pos == 1 && b != 0xAB) { pos = (b == 0xCD) ? 1 : 0; continue; }
    buf[pos++] = b;
    if (pos < sizeof buf) continue;
    pos = 0;
    uint8_t id = buf[2];
    if (id > 1) continue;
    uint16_t got = (uint16_t)buf[13] | ((uint16_t)buf[14] << 8);
    if (crc16(buf, 13) != got) continue;
    fb[id].kmh = (int16_t)(buf[3] | (buf[4] << 8)) / 100.0f;
    fb[id].volts = (uint16_t)(buf[5] | (buf[6] << 8)) / 100.0f;
    fb[id].lastMs = millis();
  }
}

static bool linkUp(uint32_t now) {
  for (int i = 0; i < 2; i++)
    if (!fb[i].lastMs || now - fb[i].lastMs > LINK_TIMEOUT_MS) return false;
  return true;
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

static int16_t rampToward(int16_t now, int16_t target, int16_t step) {
  if (target > now) return min<int16_t>(target, now + step);
  if (target < now) return max<int16_t>(target, now - step);
  return now;
}

void setup() {
  Serial.begin(115200);
  Bus.begin(BUS_BAUD, SERIAL_8N1, PIN_BUS_RX, PIN_BUS_TX);

  pinMode(PIN_THR_ADC, INPUT);
  pinMode(PIN_ESTOP, INPUT);   // external 10k pull-up (R13)
  pinMode(PIN_MODE, INPUT);    // external 10k pull-up (R14)
  pinMode(PIN_DIR, INPUT);     // external 10k pull-up (R15) via R16
  brakeInit();

  Serial.printf("ReKart controller (BRAKE_INPUT=%s, cap %.0f mph). Disarmed.\n",
                BRAKE_INPUT == BRAKE_INPUT_LOADCELL ? "LOADCELL" : "HALL", SPEED_CAP_MPH);
}

void loop() {
  static uint32_t lastFrameMs = 0, lastPrintMs = 0;
  static bool sendLeft = true;

  pollBusReplies();
  uint32_t now = millis();

  // Mode button (momentary to GND, 200 ms debounce)
  bool modeBtn = digitalRead(PIN_MODE);
  if (lastModeBtn == HIGH && modeBtn == LOW && now - lastModeChangeMs > 200) {
    modeIdx = (modeIdx + 1) % NUM_SPEED_MODES;
    lastModeChangeMs = now;
  }
  lastModeBtn = modeBtn;

  bool thrFault = false, brkFault = false;
  float thr = readThrottleNormalized(&thrFault);
  float brk = brakeReadNormalized(&brkFault);
  bool estop = (digitalRead(PIN_ESTOP) == HIGH);  // NC to GND: HIGH = pressed, end-of-travel, or cut
  bool linkLost = !linkUp(now);

  float vbat = fb[ID_LEFT].volts;                  // log voltage from the master only (SPEC)
  bool vbatValid = !linkLost && now > VBAT_IGNORE_MS;
  bool battStop = vbatValid && vbat < VBAT_STOP_V;
  bool battLimp = vbatValid && vbat < VBAT_LIMP_V;
  bool battWarn = vbatValid && vbat < VBAT_WARN_V;
  if (battLimp) modeIdx = 0;

  bool fault = thrFault || brkFault || estop || linkLost || battStop;
  if (fault) {
    armed = false;
  } else if (!armed && thr < THR_ARM_MAX) {
    armed = true;  // needs throttle released after boot and after every fault
  }

  // Direction: only at standstill
  float dirReq = (digitalRead(PIN_DIR) == LOW) ? -1.0f : 1.0f;
  if (speedNow == 0) dirSign = dirReq;

  float capMph = SPEED_MODES_MPH[modeIdx];
  int16_t target = 0;
  int16_t step = RAMP_UP;
  bool braking = brk > BRAKE_OVERRIDE_THRESH;
  if (armed && !braking && dirSign == dirReq) {
    target = (int16_t)(thr * (capMph / SPEED_CAP_MPH) * dirSign * (float)BUS_MAX_SPEED);
  }
  // Overspeed governor: measured wheel speed above the mode cap -> ramp down
  float wheelKmh = max(fabsf(fb[0].kmh), fabsf(fb[1].kmh));
  if (!linkLost && wheelKmh > capMph * KMH_PER_MPH) {
    int16_t mag = max<int16_t>(0, abs(speedNow) - RAMP_DOWN);
    target = (speedNow >= 0) ? mag : -mag;
  }
  if (abs(target) < abs(speedNow) || (target > 0) != (speedNow > 0)) step = RAMP_DOWN;

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    if (sendLeft) {  // update once per full cycle (both wheels)
      speedNow = fault ? 0 : rampToward(speedNow, target, step);
    }
    int16_t right = invertRight ? -speedNow : speedNow;
    if (sendLeft) sendSpeed(ID_LEFT, speedNow);
    else sendSpeed(ID_RIGHT, right);
    sendLeft = !sendLeft;
  }

  if (now - lastPrintMs >= 200) {
    lastPrintMs = now;
    Serial.printf("%s mode=%.0fmph thr=%.2f brk=%.2f cmd=%d | estop=%d thrF=%d brkF=%d link=%d "
                  "vbat=%.1f%s | km/h L%.1f R%.1f\n",
                  armed ? "ARMED" : "SAFE ", capMph, thr, brk, speedNow, estop, thrFault, brkFault,
                  !linkLost, vbat, battStop ? " STOP" : battLimp ? " LIMP" : battWarn ? " LOW" : "",
                  fb[0].kmh, fb[1].kmh);
  }
}
