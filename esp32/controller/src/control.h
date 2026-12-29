#pragma once
// Pure control logic for the Reboot Kart controller (no Arduino). main.cpp feeds it sensor readings
// once per 50 ms command cycle; the host tests and the kart sim (esp32/controller/host/) call the
// same controlStep(). All limits come from limits.h.

#include <stdint.h>
#include "params.h"

struct CtrlIn {
  uint32_t nowMs = 0;
  float thr = 0;  bool thrFault = false;   // throttle 0..1
  float brk = 0;  bool brkFault = false;   // brake 0..1 (a brake fault reads 1.0)
  bool estop = false;                      // kill switch / e-stop / end-of-travel switch (NC loop open)
  bool linkL = false, linkR = false;       // reply from that board within LINK_TIMEOUT_MS
  float kmhL = 0, kmhR = 0;                // bus-reply wheel speeds, sign as the board reports it
  float vbat = 0; bool vbatValid = false;  // master's bus-reply voltage; valid = link up, past VBAT_IGNORE_MS
  float steerDeg = 0; bool steerFault = false;
  bool gyroOk = false; float yawRadS = 0;  // + = counter-clockwise from above
  bool modeBtn = false;                    // pressed
  float dirReq = 1.0f;                     // +1 forward / -1 reverse switch
  // Scrub pads [left, right], read only when CtrlState::padsFitted. Defaults are the safe reading.
  bool padOpen[2] = {true, true};          // NC pad switch open = pad on, or broken wire
  bool speedFresh[2] = {false, false};     // new speed reply since the last step (else no regen refill)
};

// Debounce: output follows the raw condition only after it has held for ms (both set and clear).
struct Debounce {
  bool state = false, pending = false;
  uint32_t since = 0;
  bool update(bool raw, uint32_t now, uint32_t ms);
};

// Condition that must hold continuously for longer than ms.
struct HoldTimer {
  bool active = false;
  uint32_t since = 0;
  bool update(bool cond, uint32_t now, uint32_t ms);
};

// Resting-voltage average: samples only while the wheels are stopped; valid after VBAT_REST_AVG_MS.
struct RestAvg {
  bool collecting = false, valid = false;
  uint32_t start = 0;
  float sum = 0, avg = 0;
  uint16_t n = 0;
  void update(bool resting, float v, uint32_t now);
};

struct CtrlState {
  bool bootChecked = false;   // first replies from both boards read
  bool everLinked = false;
  uint8_t mode = 0;           // boot in 4 mph mode
  bool armed = false;
  float dirSign = 1.0f;
  float vRef = 0, aRef = 0;   // speed profile: signed command speed (m/s), accel (m/s^2)
  bool decelPrev = false;
  bool tail = false;           // profile reached 0 while the wheels still roll: current-limited finish (Dec 8)
  float kappa = 0;            // commanded curvature (1/m), slew-limited
  bool faultStop = false;     // latched: stop at FAULT_DECEL_G until stopped
  bool yawFaultLatched = false;
  bool manualReset = false;   // latched: watchdog/panic reboot or motor-board fault -> hold mode 3 s
  bool boardsDisabled = false;// motor-board fault: Disable bit to both boards
  bool rebootStop = false;    // rolling when the ESP32 booted -> gentle stop
  Debounce dbWarn, dbLimp, dbStop;
  RestAvg rest;
  HoldTimer yawBad, wheelBad;
  bool lastModeBtn = false;
  uint32_t modeDownMs = 0, lastModeChangeMs = 0;
  int16_t prevCmdL = 0, prevCmdR = 0;
  float vbatPeak = 0;
  uint16_t boardFaultCount = 0;
  // Runtime settings (firmware keeps the defaults; the host sim varies them)
  float brakeCapG = BRAKE_CAP_G;          // set with controlSetBrakeCap(): never above BRAKE_CAP_CEILING_G
  bool yawClosedLoop = YAW_CLOSED_LOOP;
  float modeCapMph[NUM_SPEED_MODES] = {SPEED_MODES_MPH[0], SPEED_MODES_MPH[1], SPEED_MODES_MPH[2]};  // controlSetModeCap()
  // Decel trim
  bool estInit = false;
  float vFilt = 0, aEst = 0;              // filtered wheel speed (m/s), estimated decel (m/s^2, + = slowing)
  float leadScale = LEAD_SCALE_BOOT;
  HoldTimer decelOver, decelSteady;
  // Closed-loop yaw integrator (m/s per side)
  float yawI = 0;
  // Scrub pads [left, right]
  bool padsFitted = PAD_SWITCHES_FITTED;  // host tests and sim set it directly
  bool padOpen[2] = {false, false};       // debounced: opens at once, closes after PAD_RELEASE_MS
  HoldTimer padClosed[2];
  bool padStop = false;                   // a switch opened: no throttle until stopped, closed and released
  bool padLimited[2] = {false, false};    // this wheel's regen was cut
  float padRegenG[2] = {PAD_WHEEL_SHARE_G, PAD_WHEEL_SHARE_G};  // most regen allowed (g of the whole kart)
  uint32_t padCutMs = 0;
  uint8_t padOverReads = 0;
  uint8_t padFreshRun = 0;                // steps in a row with both replies fresh
  uint8_t padStale[2] = {0, 0};           // steps since each wheel's last reply
  bool padForceSeen = false;              // pedal force read while the switches were open
  float padStartMps = 0;                  // faster wheel when the pad stop began
  uint32_t padStartMs = 0;
  bool padRested = false;        // came to rest during this pad stop
  bool padBackstop = false;               // latched until the stop is over
  HoldTimer padPairBad, padCellBad;
  uint8_t stompPhase = 0;                 // 0 = want both closed, 1 = want the stomp, 2 = want the release
  bool stompOk = false;                   // one full stomp at standstill seen since boot / the last pad fault
};

struct CtrlOut {
  int16_t cmdL = 0, cmdR = 0;   // after the steering mix, before the right-wheel inversion
  bool disable = false;         // send wState Disable to both boards
  float decelG = 0;             // slow-down being commanded (g), 0 when not slowing
  bool decelerating = false, braking = false, pedal = false;
  bool hardFault = false, battWarn = false, battLimp = false, battStop = false;
  bool packTooFull = false, restValid = false, sportLocked = false;
  bool regenOff = false;          // BENCH_REGEN_OFF build
  bool yawFault = false, boardFault = false;
  float vMs = 0, kappaReq = 0, kappaLim = 0, yawTarget = 0;
  float aEstG = 0, leadScale = 1.0f, yawCorrMs = 0;
  bool padStop = false, padBackstop = false, needStomp = false;
  const char *status = "";
};

void controlInit(CtrlState &st, bool watchdogReset);
void controlSetBrakeCap(CtrlState &st, float g);  // clamped to (0, BRAKE_CAP_CEILING_G]
void controlSetModeCap(CtrlState &st, uint8_t mode, float mph);  // clamped to SPEED_CAP_MPH (bench: BENCH_SPEED_CAP_MPH)
void controlStep(CtrlState &st, const CtrlIn &in, CtrlOut &out);

// ---- Pure helpers (unit-tested) ----
bool brakeOverridesThrottle(float brk);                    // the ONE brake-vs-throttle rule
float throttleTargetMps(bool armed, float thr, float brk, float capMph, float dirSign, float unitsPerMps);
float latCapG(float brakeG, float brakeCapG = BRAKE_CAP_G);    // friction ellipse: lateral g left at this braking
float kappaLimit(float vMs, float brakeG, float brakeCapG = BRAKE_CAP_G);  // min(ellipse lat / max(v,1)^2, 30 deg lock)
float kappaFromWheelDeg(float wheelDeg);
float slewToward(float x, float target, float maxStep);
float unitsPerMps(float vRamp);
