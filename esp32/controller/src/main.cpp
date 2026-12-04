// Reboot Kart main controller (ESP32, Freenove WROVER on ELEC-control-board).
// Build: pio run -e loadcell | -e hall  (compile only on the OptiPlex; flash on Kevin's PC).
//
// Safety rules in this file:
//  - Boots disarmed in 4 mph mode. Arms only when both wheels answer, no fault is active,
//    and the throttle is released. Any fault disarms; re-arming needs the throttle released again.
//  - Faults (ramped stop at FAULT_DECEL_G, never an instant 0): e-stop / end-of-travel brake switch
//    open (GPIO34 HIGH), throttle outside 0.30-2.45 V, brake fault (HX711 timeout or Hall window),
//    wheel link lost > 300 ms. Master battery < 34.8 V (after the first 10 s) stops at LIFT_DECEL_G.
//  - Brake > 5 % overrides throttle. Proportional: BRAKE_MIN_G .. BRAKE_MAX_G with brake input,
//    with speed feedforward (BRAKE_LEAD_PER_G) so braking starts at once.
//  - Every slow-down is softened above 42 V master voltage (full pack); peak voltage is logged.
//  - Direction switch only takes effect at standstill.
//  - Overspeed governor: either wheel above the mode cap (bus-reply km/h) ramps the command down.
//  - Battery < 36.0 V: limp, mode forced to 4 mph.
//  - Steering (Dec 2, docs/steering.md): front swivel casters, steering = rear wheel speed difference.
//    AS5600 wheel angle -> curvature kappa, limited by lateral grip (LAT_G_MAX, or the COMBINED_G_MAX
//    friction circle only when braking with the pedal or in a hard fault) and the virtual 30 deg lock.
//    The limit rises at once but falls with tau ~0.25 s, so braking mid-turn opens the turn smoothly.
//    Mix runs after ramps/feedforward on speedNow; no pivot turns (speedNow 0 -> both wheels 0).
//    AS5600 fault (no magnet, or no good read > 100 ms, or never) = hard fault: ramped stop at
//    FAULT_DECEL_G; on any hard fault kappa ramps from its last value (last good angle) to 0 in ~0.3 s.
//  - Lights (Dec 2, docs/lights.md, J13 strip, display only): tail 20 % red always; brake 100 % red on the pedal or
//    a commanded slow-down >= 0.13 g (off < 0.07 g, held >= 0.3 s; throttle lift 0.10 g and the governor stay dark);
//    fault while moving = red 4 Hz flash; stopped + disarmed after a fault = 1 Hz pulse; reverse = 2 white center LEDs.
//  - MPU6050 yaw-rate hold is optional: missing / bad read -> open-loop mix, logged, NOT a fault.
// Not here yet: wireless kill switch, screen, LEDs.

#include <Arduino.h>
#include "config.h"
#include "brake.h"
#include "steering.h"
#include "lights.h"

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
static int16_t cmdLeft = 0, cmdRight = 0;  // after the steering mix, before invertRight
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

// Ramp step (command units per 50 ms cycle) for a deceleration in g at pack voltage v.
static int16_t stepForDecel(float g, float v) {
  float mphPerUnit = v * MPH_PER_VOLT / (float)BUS_MAX_SPEED;
  float unitsPerS = g * 9.80665f / 0.44704f / mphPerUnit;
  return max<int16_t>(1, (int16_t)lroundf(unitsPerS * CMD_PERIOD_S));
}

// Steering mix: split speedNow into wheel commands for curvature kappa (1/m, + = left with STEER_DIR
// set right) plus a yaw-hold correction (command units, + = more counter-clockwise).
static void mixWheels(int16_t base, float kappa, float corrUnits, int16_t *l, int16_t *r) {
  float b = (float)base;
  float half = kappa * TRACK_M * 0.5f;
  float lf = b * (1.0f - half);
  float rf = b * (1.0f + half);
  float cMax = YAW_CORR_MAX * fabsf(b);  // 0 at standstill
  float c = isfinite(corrUnits) ? constrain(corrUnits, -cMax, cMax) : 0.0f;
  rf += c;
  lf -= c;
  float peak = max(fabsf(lf), fabsf(rf));
  if (peak > (float)BUS_MAX_SPEED) {  // keep the ratio, scale both down
    float k = (float)BUS_MAX_SPEED / peak;
    lf *= k;
    rf *= k;
  }
  *l = (int16_t)constrain(lroundf(lf), -(long)BUS_MAX_SPEED, (long)BUS_MAX_SPEED);
  *r = (int16_t)constrain(lroundf(rf), -(long)BUS_MAX_SPEED, (long)BUS_MAX_SPEED);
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
  sensorsInit();
  lightsInit();

  Serial.printf("Reboot Kart controller (BRAKE_INPUT=%s, cap %.0f mph). Disarmed.\n",
                BRAKE_INPUT == BRAKE_INPUT_LOADCELL ? "LOADCELL" : "HALL", SPEED_CAP_MPH);
}

void loop() {
  static uint32_t lastFrameMs = 0, lastPrintMs = 0;
  static bool sendLeft = true;
  static bool sportLocked = false;

  pollBusReplies();
  uint32_t now = millis();

  // Mode button (momentary to GND, 200 ms debounce)
  bool modeBtn = digitalRead(PIN_MODE);
  if (lastModeBtn == HIGH && modeBtn == LOW && now - lastModeChangeMs > 200) {
    modeIdx = (modeIdx + 1) % NUM_SPEED_MODES;
    if (sportLocked && modeIdx > 1) modeIdx = 0;  // full pack: skip sport, cycle 4 <-> 7
    lastModeChangeMs = now;
  }
  lastModeBtn = modeBtn;

  bool thrFault = false, brkFault = false;
  float thr = readThrottleNormalized(&thrFault);
  float brk = brakeReadNormalized(&brkFault);
  bool estop = (digitalRead(PIN_ESTOP) == HIGH);  // NC to GND: HIGH = pressed, end-of-travel, or cut
  bool linkLost = !linkUp(now);
  bool wheelsStopped = !linkLost && speedNow == 0 && fabsf(fb[0].kmh) < 0.1f && fabsf(fb[1].kmh) < 0.1f;
  sensorsPoll(now, wheelsStopped, !armed);
  bool stFault = steerFault(now);

  float vbat = fb[ID_LEFT].volts;                  // log voltage from the master only (SPEC)
  bool vbatValid = !linkLost && now > VBAT_IGNORE_MS;
  bool battStop = vbatValid && vbat < VBAT_STOP_V;
  bool battLimp = vbatValid && vbat < VBAT_LIMP_V;
  bool battWarn = vbatValid && vbat < VBAT_WARN_V;
  if (battLimp) modeIdx = 0;
  sportLocked = vbatValid && vbat > VBAT_REGEN_SOFT_V;  // full pack: regen softened -> no sport (cap 7)
  if (sportLocked && modeIdx > 1) modeIdx = 1;

  static float vbatPeak = 0.0f;
  if (vbatValid && vbat > vbatPeak) vbatPeak = vbat;
  float vRamp = (vbatValid && vbat > 20.0f) ? vbat : VBAT_DEFAULT_V;

  bool hardFault = thrFault || brkFault || estop || linkLost || stFault;
  bool fault = hardFault || battStop;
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

  // How hard to slow down if the command has to drop (g).
  float decelG = LIFT_DECEL_G;
  if (braking) decelG = BRAKE_MIN_G + brk * (BRAKE_MAX_G - BRAKE_MIN_G);
  if (hardFault) decelG = FAULT_DECEL_G;
  if (vbatValid && vbat > VBAT_REGEN_SOFT_V) {
    float k = (VBAT_REGEN_HARD_V - vbat) / (VBAT_REGEN_HARD_V - VBAT_REGEN_SOFT_V);
    decelG *= constrain(k, REGEN_SOFT_FLOOR, 1.0f);
  }
  int16_t downStep = stepForDecel(decelG, vRamp);
  bool activeBrake = braking || hardFault;
  float wheelMph = 0.5f * (fabsf(fb[0].kmh) + fabsf(fb[1].kmh)) / KMH_PER_MPH;
  float wheelUnits = constrain(wheelMph / (vRamp * MPH_PER_VOLT) * (float)BUS_MAX_SPEED, 0.0f,
                               (float)BUS_MAX_SPEED);  // clamp: garbage replies must not overflow int16
  if (armed && !braking && dirSign == dirReq) {
    target = (int16_t)(thr * (capMph / SPEED_CAP_MPH) * dirSign * (float)BUS_MAX_SPEED);
  }
  // Overspeed governor: measured wheel speed above the mode cap -> ramp down
  float wheelKmh = max(fabsf(fb[0].kmh), fabsf(fb[1].kmh));
  if (!linkLost && wheelKmh > capMph * KMH_PER_MPH) {
    int16_t mag = max<int16_t>(0, abs(speedNow) - downStep);
    target = (speedNow >= 0) ? mag : -mag;
  }
  bool dropping = abs(target) < abs(speedNow) || (target > 0) != (speedNow > 0);
  if (dropping) step = downStep;

  // Steering: wheel angle -> curvature, limited by grip at the measured speed.
  // Friction circle only for real braking (pedal or hard fault); throttle lift and the governor use
  // LAT_G_MAX, so the limit doesn't flip every time the target dips below speedNow.
  float vMs = min(wheelMph * 0.44704f, 15.0f);  // m/s; clamp so a garbage reply can't do odd math
  float wheelDeg = steerWheelDeg();             // last good angle (AS5600)
  float kappaReq = tanf(wheelDeg / WHEEL_LOCK_DEG * VIRTUAL_LOCK_DEG * DEG_TO_RAD) / WHEELBASE_M;
  float aLatG = activeBrake ? sqrtf(max(0.0f, COMBINED_G_MAX * COMBINED_G_MAX - decelG * decelG)) : LAT_G_MAX;
  float kMax = min(aLatG * 9.80665f / max(vMs * vMs, V2_FLOOR),
                   tanf(VIRTUAL_LOCK_DEG * DEG_TO_RAD) / WHEELBASE_M);
  // Slewed state, updated once per 50 ms command cycle (below) so the time constants hold.
  static float kMaxUsed = 0.0f, kappa = 0.0f, kappaFault0 = 0.0f, yawTarget = 0.0f, yawMeas = 0.0f;
  static bool wasHardFault = false;
  static bool gOk = false;

  {
    LightsIn li;
    li.fault = fault;
    li.moving = speedNow != 0 || fabsf(fb[0].kmh) > 0.5f || fabsf(fb[1].kmh) > 0.5f;
    li.armed = armed;
    li.pedalBrake = braking;
    li.slowG = (dropping || activeBrake) ? decelG : 0.0f;
    li.reverse = dirSign < 0;
    lightsUpdate(now, li);
  }

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    if (sendLeft) {  // update once per full cycle (both wheels)
      int16_t next = rampToward(speedNow, target, step);  // faults: target is 0 (disarmed), ramped
      if (activeBrake && speedNow != 0 && !linkLost) {
        // Feedforward: hold the command 'lead' below the measured wheel speed so braking current
        // builds now instead of after the motor catches up. Never drop more than one lead per cycle.
        int16_t lead = (int16_t)min(decelG * BRAKE_LEAD_PER_G * VBAT_DEFAULT_V / vRamp, (float)BUS_MAX_SPEED);
        int16_t ff = max<int16_t>(0, (int16_t)wheelUnits - lead);
        int16_t floorMag = max<int16_t>(0, abs(speedNow) - lead);
        int16_t mag = max<int16_t>(floorMag, min<int16_t>(abs(next), ff));
        next = (speedNow > 0) ? mag : -mag;
      }
      speedNow = next;

      // Curvature limit: rises at once, falls with tau ~STEER_LIMIT_TAU_S (brake on mid-turn).
      if (kMax >= kMaxUsed) kMaxUsed = kMax;
      else kMaxUsed += (kMax - kMaxUsed) * STEER_LIMIT_FALL;
      if (hardFault) {
        // Ramp kappa from its last value (last good angle on a steering-sensor fault) to 0.
        if (!wasHardFault) kappaFault0 = fabsf(kappa);
        float dk = kappaFault0 * CMD_PERIOD_S / STEER_FAULT_SLEW_S;
        kappa = (kappa > 0.0f) ? max(0.0f, kappa - dk) : min(0.0f, kappa + dk);
      } else {
        kappa = kappaReq;
      }
      wasHardFault = hardFault;
      kappa = constrain(kappa, -kMaxUsed, kMaxUsed);

      // Gyro yaw-rate hold: target yaw = v * kappa (signed with the direction of travel, car-like
      // reverse). Off during hard-fault stops.
      float vSigned = (speedNow < 0) ? -vMs : vMs;
      yawTarget = vSigned * kappa;
      gOk = gyroOk();
      yawMeas = gOk ? gyroZRadS() : 0.0f;
      float corrUnits = 0.0f;
      if (gOk && !hardFault && vMs > YAW_MIN_SPEED_MS) {
        float corrMs = YAW_KP * (yawTarget - yawMeas) * TRACK_M * 0.5f;  // m/s added right, taken left
        float mphPerUnit = vRamp * MPH_PER_VOLT / (float)BUS_MAX_SPEED;   // same as stepForDecel()
        corrUnits = corrMs / 0.44704f / mphPerUnit;                       // clamped in mixWheels()
      }
      mixWheels(speedNow, kappa, corrUnits, &cmdLeft, &cmdRight);  // both wheels from the same cycle
    }
    int16_t right = invertRight ? -cmdRight : cmdRight;
    if (sendLeft) sendSpeed(ID_LEFT, cmdLeft);
    else sendSpeed(ID_RIGHT, right);
    sendLeft = !sendLeft;
  }

  if (now - lastPrintMs >= 200) {
    lastPrintMs = now;
    Serial.printf("%s mode=%.0fmph thr=%.2f brk=%.2f dec=%.2fg cmd=%d | estop=%d thrF=%d brkF=%d link=%d "
                  "vbat=%.1f pk=%.1f%s%s | km/h L%.1f R%.1f | st=%.0f k=%.3f yaw=%.2f/%.2f gyro=%d stF=%d lt=%c L%d R%d\n",
                  armed ? "ARMED" : "SAFE ", capMph, thr, brk, decelG, speedNow, estop, thrFault, brkFault,
                  !linkLost, vbat, vbatPeak, vbatPeak > VBAT_OV_FLAG_V ? " OV!" : "",
                  battStop ? " STOP" : battLimp ? " LIMP" : battWarn ? " LOW" : "",
                  fb[0].kmh, fb[1].kmh, wheelDeg, kappa, yawTarget, yawMeas, gOk, stFault, lightsState(), cmdLeft, cmdRight);
  }
}
