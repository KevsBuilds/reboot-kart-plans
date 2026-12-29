// Reboot Kart main controller (ESP32, Freenove WROVER on ELEC-control-board).
// Build: pio run -e loadcell | -e hall  (compile only on the OptiPlex; flash on Kevin's PC).
// Host tests + kart sim of the same control code: esp32/controller/host/ (make -C host).
//
// This file is hardware glue. The decisions (arming, faults, braking, steering) are in control.cpp,
// every limit is in limits.h (approved Dec 7, docs/braking.md). Summary:
//  - Boot: Disable frames (wState 64 = the boards' own soft brake) until both boards answer; if the
//    wheels are turning > 0.5 mph the kart does a gentle 0.10 g stop and stays stopped until speed 0
//    and throttle 0. esp_reset_reason() is logged every boot; a watchdog or panic reboot needs a
//    manual reset (hold mode 3 s while stopped).
//  - Arming: both boards answering, no fault, throttle released, wheels stopped, and the master's
//    resting voltage (1 s average, stopped) <= 40.8 V, else "PACK TOO FULL".
//  - Every slow-down is a jerk-limited profile (1.5 g/s pedal / faults / low battery, 0.5 g/s lift, governor,
//    reboot stop and acceleration), with a closed-loop decel trim on the brake lead (starts at 0.85 each boot):
//    pedal 0.10-0.18 g, lift / governor 0.10 g,
//    low battery 0.10 g, faults and kill switch 0.18 g. Never an instant 0. Brake > 5 % overrides
//    throttle (throttleTargetMps(), the only source of a speed target).
//  - Hard faults (ramped stop, curvature slews to straight): e-stop / kill / end-of-travel switch,
//    throttle or brake fault, AS5600 (STATUS MD/ML/MH on 2 reads, AGC pinned > 60 ms, no good read > 100 ms),
//    gyro yaw rate vs v x kappa mismatch > 0.25 s. Re-arm: stopped + throttle released.
//  - Motor-board fault (one board silent > 300 ms, or left/right speed far from the commanded split
//    > 0.3 s): Disable bit to BOTH boards, latched until the manual reset.
//  - Steering: kappa capped by TURN_CAP_G / max(v,1)^2 and the 30 deg lock, shrunk by the braking
//    friction ellipse (braking wins), slewed at 0.9 1/m/s. Yaw hold only reduces braking while braking.
//  - Speed modes 4 / 7 / 7.5 mph (sport 7.5 since Dec 10); SPEED_CAP_MPH 10 is only a ceiling.
//    Bench build BENCH_REGEN_OFF (pio env bench_regen_off): pedal/lift coast, 3 mph cap, never a ride build.
//  - Battery (debounced 1.5 s): < 37.2 warn, < 36.0 limp 4 mph, < 34.8 stop; sport locked > 42 V;
//    peak voltage logged, flagged > 43.5 V.

#include <Arduino.h>
#include "config.h"
#include "brake.h"
#include "steering.h"
#include "lights.h"
#include "control.h"
#if PAD_SWITCHES_FITTED
#error "PAD_SWITCHES_FITTED: no pins for the pad switches yet. Wire CtrlIn::padOpen and speedFresh first."
#endif
#include <esp_system.h>
#include <esp_task_wdt.h>

HardwareSerial Bus(2);

struct Feedback {
  float kmh = 0, volts = 0;
  uint32_t lastMs = 0;  // 0 = never heard
};
static Feedback fb[2];

static CtrlState ctl;
static CtrlOut out;
static bool invertRight = true;  // motors are mirror-mounted (same as bench-keyboard)

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

static void sendSpeed(uint8_t id, int16_t speed, uint8_t wState) {
  uint8_t f[8];
  f[0] = '/';
  f[1] = 0;                 // type 0 = speed command
  f[2] = id;
  f[3] = speed & 0xFF;
  f[4] = (speed >> 8) & 0xFF;
  f[5] = wState & WSTATE_DISABLE;  // only bit 64 (Disable = board soft brake) is ever sent; never 128 (shut off)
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
    uint32_t m = millis();
    fb[id].lastMs = m ? m : 1;  // 0 means never heard: avoid it at the 49.7-day millis() wrap (Dec 8)
  }
}

static bool boardLink(int i, uint32_t now) { return fb[i].lastMs && now - fb[i].lastMs <= LINK_TIMEOUT_MS; }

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

static const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_EXT: return "external pin";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INTERRUPT WATCHDOG";
    case ESP_RST_TASK_WDT: return "TASK WATCHDOG";
    case ESP_RST_WDT: return "WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "SDIO";
    default: return "unknown";
  }
}

void setup() {
  Serial.begin(115200);
  Bus.begin(BUS_BAUD, SERIAL_8N1, PIN_BUS_RX, PIN_BUS_TX);

  pinMode(PIN_THR_ADC, INPUT);
  pinMode(PIN_ESTOP, INPUT);   // external 10k pull-up (R13)
  pinMode(PIN_MODE, INPUT);    // external 10k pull-up (R14)
  pinMode(PIN_DIR, INPUT);     // external 10k pull-up (R15) via R16

  esp_reset_reason_t rr = esp_reset_reason();
  bool wdReset = rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT;
  Serial.printf("reset reason: %s (%d)%s\n", resetReasonName(rr), (int)rr,
                wdReset ? " -> manual reset needed: hold mode 3 s while stopped" : "");
  controlInit(ctl, wdReset);

  brakeInit();
  sensorsInit();
  lightsInit();

  // Loop watchdog: loop stuck > LOOP_WDT_TIMEOUT_MS (1 s) -> task watchdog panic + reboot (the boards
  // soft-brake after 200 ms anyway). Reconfigures the IDF task WDT (5 s by default); CPU0 idle stays watched.
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = LOOP_WDT_TIMEOUT_MS;
  wdt.idle_core_mask = 1 << 0;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) Serial.println("WARNING: task watchdog reconfigure failed");
  enableLoopWDT();

  Serial.printf("Reboot Kart controller (BRAKE_INPUT=%s). Modes: beginner %g / normal %g / sport %g mph "
                "(ceiling %.0f). Disarmed; waiting for both boards.\n",
                BRAKE_INPUT == BRAKE_INPUT_LOADCELL ? "LOADCELL" : "HALL", ctl.modeCapMph[0], ctl.modeCapMph[1],
                ctl.modeCapMph[2], SPEED_CAP_MPH);
#if BENCH_REGEN_OFF
  Serial.printf("*** BENCH BUILD: REGEN OFF for pedal/lift (scrub pads only), all modes %.0f mph. NOT FOR RIDING. ***\n",
                BENCH_SPEED_CAP_MPH);
#endif
}

void loop() {
  static uint32_t lastFrameMs = 0, lastPrintMs = 0;
  static bool sendLeft = true;
  static bool thrFault = false, brkFault = false, estop = false;
  static float thr = 0.0f, brk = 1.0f;

  pollBusReplies();
  uint32_t now = millis();

  thr = readThrottleNormalized(&thrFault);
  brk = brakeReadNormalized(&brkFault);
  estop = (digitalRead(PIN_ESTOP) == HIGH);  // NC to GND: HIGH = pressed, end-of-travel, or cut
  bool linkL = boardLink(ID_LEFT, now), linkR = boardLink(ID_RIGHT, now);
  bool wheelsStopped = linkL && linkR && ctl.vRef == 0.0f && fabsf(fb[0].kmh) < STOPPED_KMH &&
                       fabsf(fb[1].kmh) < STOPPED_KMH;
  sensorsPoll(now, wheelsStopped, !ctl.armed);

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    if (sendLeft) {  // one control step per full cycle (both wheels), 50 ms
      CtrlIn in;
      in.nowMs = now;
      in.thr = thr;
      in.thrFault = thrFault;
      in.brk = brk;
      in.brkFault = brkFault;
      in.estop = estop;
      in.linkL = linkL;
      in.linkR = linkR;
      in.kmhL = fb[ID_LEFT].kmh;
      in.kmhR = fb[ID_RIGHT].kmh;
      in.vbat = fb[ID_LEFT].volts;  // master only (SPEC)
      static bool vbatSettled = false;  // latched, so the millis() wrap can't re-open the ignore window
      if (now > VBAT_IGNORE_MS) vbatSettled = true;
      in.vbatValid = linkL && vbatSettled;
      in.steerDeg = steerWheelDeg();
      in.steerFault = steerFault(now);
      in.gyroOk = gyroOk();
      in.yawRadS = in.gyroOk ? gyroZRadS() : 0.0f;
      in.modeBtn = digitalRead(PIN_MODE) == LOW;
      in.dirReq = (digitalRead(PIN_DIR) == LOW) ? -1.0f : 1.0f;
      controlStep(ctl, in, out);
    }
    uint8_t ws = out.disable ? WSTATE_DISABLE : 0;
    int16_t right = invertRight ? -out.cmdR : out.cmdR;
    if (sendLeft) sendSpeed(ID_LEFT, out.disable ? 0 : out.cmdL, ws);
    else sendSpeed(ID_RIGHT, out.disable ? 0 : right, ws);
    sendLeft = !sendLeft;
  }

  {
    LightsIn li;
    li.fault = out.hardFault || out.battStop || out.boardFault || ctl.rebootStop || ctl.faultStop;
    li.moving = ctl.vRef != 0.0f || fabsf(fb[0].kmh) > 0.5f || fabsf(fb[1].kmh) > 0.5f;
    li.armed = ctl.armed;
    li.pedalBrake = out.pedal;
    li.slowG = out.decelG;
    li.reverse = ctl.dirSign < 0;
    lightsUpdate(now, li);
  }

  if (now - lastPrintMs >= 200) {  // ~300 chars at 115200 = 26 ms of TX buffer, well under the 1 s watchdog
    lastPrintMs = now;
    static const char *const MODE_NAME[NUM_SPEED_MODES] = {"BEG", "NORM", "SPORT"};
    Serial.printf("%s%s %s %gmph thr=%.2f brk=%.2f dec=%.2fg vref=%.2f | estop=%d thrF=%d brkF=%d L%d R%d yawF=%d bdF=%d "
                  "vbat=%.1f rest=%s pk=%.1f%s%s | km/h L%.1f R%.1f | k=%.3f/%.3f lim=%.3f yaw=%.2f/%.2f gyro=%d stF=%d "
                  "i2cErr=%u trim=%.2f aEst=%.3f yaw=%s lt=%c L%d R%d%s\n",
                  BENCH_REGEN_OFF ? "[BENCH REGEN OFF] " : "", out.status, MODE_NAME[ctl.mode], ctl.modeCapMph[ctl.mode], thr, brk, out.decelG, ctl.vRef, estop, thrFault, brkFault,
                  boardLink(ID_LEFT, now), boardLink(ID_RIGHT, now), out.yawFault, out.boardFault,
                  fb[ID_LEFT].volts, out.restValid ? (out.packTooFull ? "FULL" : "ok") : "--", ctl.vbatPeak,
                  ctl.vbatPeak > VBAT_PEAK_FLAG_V ? " PEAK>43.5!" : "",
                  out.battStop ? " STOP" : out.battLimp ? " LIMP" : out.battWarn ? " LOW" : "",
                  fb[0].kmh, fb[1].kmh, ctl.kappa, out.kappaReq, out.kappaLim, out.yawTarget,
                  gyroOk() ? gyroZRadS() : 0.0f, gyroOk(), steerFault(now), (unsigned)i2cErrorCount(), out.leadScale, out.aEstG, ctl.yawClosedLoop ? "PI" : "P", lightsState(),
                  out.cmdL, out.cmdR, out.disable ? " DISABLE" : "");
  }
}
