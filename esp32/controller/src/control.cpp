#include "control.h"
#include <math.h>

static constexpr float DEG2RAD = 0.017453293f;
static constexpr float KAPPA_LOCK = 0.48354f;  // tan(30 deg) / 1.194 m, checked below
static_assert(VIRTUAL_LOCK_DEG == 30.0f && WHEELBASE_M == 1.194f, "update KAPPA_LOCK");

static float clampf(float x, float lo, float hi) { return !(x > lo) ? lo : (x > hi ? hi : x); }  // NaN -> lo
static float signf(float x) { return x < 0.0f ? -1.0f : 1.0f; }

// ---------------- helpers ----------------

bool Debounce::update(bool raw, uint32_t now, uint32_t ms) {
  if (raw == state) {
    pending = false;
  } else if (!pending) {
    pending = true;
    since = now;
  } else if (now - since >= ms) {
    state = raw;
    pending = false;
  }
  return state;
}

bool HoldTimer::update(bool cond, uint32_t now, uint32_t ms) {
  if (!cond) {
    active = false;
    return false;
  }
  if (!active) {
    active = true;
    since = now;
  }
  return now - since > ms;
}

void RestAvg::update(bool resting, float v, uint32_t now) {
  if (!resting) {
    collecting = valid = false;
    return;
  }
  if (!collecting) {
    collecting = true;
    valid = false;
    start = now;
    sum = 0;
    n = 0;
  }
  sum += v;
  n++;
  if (now - start >= VBAT_REST_AVG_MS) {  // rolling: keep the latest ~1 s
    avg = sum / (float)n;
    valid = true;
    start = now;
    sum = 0;
    n = 0;
  }
}

bool brakeOverridesThrottle(float brk) { return !isfinite(brk) || brk > BRAKE_OVERRIDE_THRESH; }  // non-finite = brake

// The only source of a non-zero speed target. Brake above the threshold -> 0, whatever the throttle says.
float throttleTargetMps(bool armed, float thr, float brk, float capMph, float dirSign, float upm) {
  if (!armed || brakeOverridesThrottle(brk)) return 0.0f;
  thr = clampf(thr, 0.0f, 1.0f);
  float units = thr * (capMph / SPEED_CAP_MPH) * (float)BUS_MAX_SPEED;
  return dirSign * units / upm;
}

float latCapG(float brakeG, float capG) {
  float b = clampf(brakeG, 0.0f, capG) / capG;
  return TURN_CAP_G * sqrtf(fmaxf(0.0f, 1.0f - b * b));
}

float kappaLimit(float vMs, float brakeG, float capG) {
  float v = fmaxf(fabsf(vMs), CURV_V_FLOOR_MPS);
  return fminf(latCapG(brakeG, capG) * G_MPS2 / (v * v), KAPPA_LOCK);
}

float kappaFromWheelDeg(float wheelDeg) {
  float d = clampf(wheelDeg, -WHEEL_LOCK_DEG, WHEEL_LOCK_DEG);
  return tanf(d / WHEEL_LOCK_DEG * VIRTUAL_LOCK_DEG * DEG2RAD) / WHEELBASE_M;
}

float slewToward(float x, float target, float maxStep) {
  if (target > x) return fminf(target, x + maxStep);
  if (target < x) return fmaxf(target, x - maxStep);
  return x;
}

float unitsPerMps(float vRamp) { return (float)BUS_MAX_SPEED / (vRamp * MPH_PER_VOLT * MPS_PER_MPH); }

// ---------------- scrub pads ----------------

// Switch debounce, pad stop latch, power-up stomp check and the switch / load cell / backstop faults.
static void padInputs(CtrlState &st, const CtrlIn &in, bool stopped, bool atRest) {
  const uint32_t now = in.nowMs;
  const bool wasOpen = st.padOpen[0] || st.padOpen[1], wasStop = st.padStop;
  for (int i = 0; i < 2; i++) {
    bool released = st.padClosed[i].update(!in.padOpen[i], now, PAD_RELEASE_MS);
    if (in.padOpen[i]) {
      if (!st.padOpen[i]) {  // contact: this wheel's regen goes to 0 at once
        st.padLimited[i] = true;
        st.padRegenG[i] = 0.0f;
        st.padCutMs = now;
      }
      st.padOpen[i] = true;
    } else if (released) {
      st.padOpen[i] = false;
    }
  }
  const bool anyOpen = st.padOpen[0] || st.padOpen[1], bothOpen = st.padOpen[0] && st.padOpen[1];
  if (anyOpen) st.padStop = true;
  // Opened and closed with no pedal force at all: a loose wire or a dead load cell, however short.
  if (anyOpen) st.padForceSeen = (wasOpen && st.padForceSeen) || brakeOverridesThrottle(in.brk);
  else if (wasOpen && !st.padForceSeen) {
    st.stompOk = false;
    st.stompPhase = 0;
  }

  // Pads behind a stuck-closed switch look like strong regen to the decel trim. Every stop starts from at
  // least the boot value, so what it learned from them never weakens the next one.
  if (atRest) st.leadScale = fmaxf(st.leadScale, LEAD_SCALE_BOOT);

  // Measured decel far above anything regen is asked for: pads are on and a switch didn't say so. Counts
  // only after a run of fresh replies (a late one makes the next speed drop look twice as big, and the
  // filters carry that on).
  // Not needed with both switches open: both wheels are limited already.
  for (int i = 0; i < 2; i++) st.padStale[i] = in.speedFresh[i] ? 0 : (uint8_t)(st.padStale[i] < 255 ? st.padStale[i] + 1 : 255);
  const bool fresh = in.speedFresh[0] && in.speedFresh[1];
  st.padFreshRun = fresh ? (uint8_t)(st.padFreshRun < 255 ? st.padFreshRun + 1 : 255) : 0;
  const bool over = !bothOpen && st.vRef != 0.0f && st.padFreshRun >= PAD_FRESH_READS && st.aEst > PAD_BACKSTOP_G * G_MPS2;
  st.padOverReads = over ? (uint8_t)(st.padOverReads < 255 ? st.padOverReads + 1 : 255) : 0;
  if (st.padOverReads == PAD_BACKSTOP_READS) {
    st.padBackstop = st.padStop = true;
    st.padLimited[0] = st.padLimited[1] = true;
    st.padRegenG[0] = st.padRegenG[1] = 0.0f;
    st.padCutMs = now;
    st.leadScale = fmaxf(st.leadScale, LEAD_SCALE_BOOT);  // the trim may have learned the pads as regen
    st.stompOk = false;
    st.stompPhase = 0;
  }
  if (st.padPairBad.update(anyOpen && !bothOpen, now, PAD_PAIR_MS)) {
    st.stompOk = false;
    st.stompPhase = 0;
  }
  if (st.padCellBad.update(anyOpen && !brakeOverridesThrottle(in.brk), now, PAD_CELL_DEAD_MS)) {
    st.manualReset = true;
    st.stompOk = false;
    st.stompPhase = 0;
  }

  if (st.padStop && !wasStop) {
    st.padStartMps = fmaxf(fabsf(in.kmhL), fabsf(in.kmhR)) / 3.6f;
    st.padStartMs = now;
    st.padRested = false;
  }
  if (st.padStop && atRest) st.padRested = true;

  // Stomp check, all at standstill: both closed, then both open with real pedal force, then released.
  const bool idle = !anyOpen && !brakeOverridesThrottle(in.brk);
  if (!stopped || !atRest) st.stompPhase = 0;
  else if (st.stompPhase == 0 && idle) st.stompPhase = 1;
  else if (st.stompPhase == 1 && bothOpen && in.brk >= PAD_STOMP_MIN) st.stompPhase = 2;
  else if (st.stompPhase == 2 && idle) st.stompOk = true;

  if (st.padStop && atRest && !anyOpen && in.thr < THR_ARM_MAX) {
    st.padStop = st.padBackstop = false;
    for (int i = 0; i < 2; i++) {
      st.padLimited[i] = false;
      st.padRegenG[i] = PAD_WHEEL_SHARE_G;
    }
  }
}

// A pad can lock its wheel: that looks like a board fault, but Disable would add the boards' own brake to
// the pads. It counts as a lock only for a wheel whose switch is open now, not rolling backward, and only while
// the other wheel slows down the way a braking kart does (a board driving its wheel does not).
// Returns 0 = left, 1 = right, -1 = none.
static int padLockedWheel(const CtrlState &st, float vL, float vR, uint32_t now) {
  if (!st.padsFitted || !st.padStop) return -1;
  const float travel = st.vRef != 0.0f ? signf(st.vRef) : st.dirSign;
  const float v[2] = {travel * vL, travel * vR};
  const int slow = v[0] < v[1] ? 0 : 1;
  const float maxMps = st.padStartMps + PAD_LOCK_MARGIN_MPS - PAD_LOCK_DECEL_G * G_MPS2 * (float)(now - st.padStartMs) / 1000.0f;
  return (st.padOpen[slow] && v[slow] > -0.1f && v[1 - slow] < maxMps) ? slow : -1;
}

// Regen allowed on each limited wheel: any excess over targetG comes off at once, room is refilled slowly.
// The wheel whose switch never opened keeps its share: with one pad on, its braking is what stops the kart
// from spinning. With both switches closed again no pad is on, so the share comes back at any speed.
// A locked wheel gets none; the other wheel still refills, or the kart pivots around the locked one.
static void padRefill(CtrlState &st, const CtrlIn &in, const float vAlong[2], float targetG, int locked) {
  const int n = (int)st.padLimited[0] + (int)st.padLimited[1];
  if (n == 0) return;
  const float roomG = targetG - st.aEst / G_MPS2;
  const float vMin = PAD_REFILL_MIN_MPH * MPS_PER_MPH;
  const bool ready = in.speedFresh[0] && in.speedFresh[1] && in.nowMs - st.padCutMs > PAD_SETTLE_MS;
  const bool noPads = !st.padOpen[0] && !st.padOpen[1] && !st.padBackstop;
  for (int i = 0; i < 2; i++) {
    if (!st.padLimited[i]) continue;
    float stepG = 0.0f;
    if (roomG < 0.0f) stepG = roomG / n;
    else if (ready && (vAlong[i] > vMin || noPads)) stepG = fminf(PAD_REFILL_G_PER_S, PAD_REFILL_GAIN_PER_S * roomG / n) * CMD_PERIOD_S;
    st.padRegenG[i] = i == locked ? 0.0f : clampf(st.padRegenG[i] + stepG, 0.0f, PAD_WHEEL_SHARE_G);
  }
}

// ---------------- controller ----------------

void controlInit(CtrlState &st, bool watchdogReset) {
  st = CtrlState();
  st.manualReset = watchdogReset;
  for (uint8_t m = 0; m < NUM_SPEED_MODES; m++) controlSetModeCap(st, m, SPEED_MODES_MPH[m]);
}

void controlSetModeCap(CtrlState &st, uint8_t mode, float mph) {
  if (mode >= NUM_SPEED_MODES) return;
  float ceil = BENCH_BUILD ? fminf(SPEED_CAP_MPH, BENCH_SPEED_CAP_MPH) : SPEED_CAP_MPH;
  st.modeCapMph[mode] = clampf(mph, 0.0f, ceil);
}

void controlSetBrakeCap(CtrlState &st, float g) { st.brakeCapG = clampf(g, 0.01f, BRAKE_CAP_CEILING_G); }

void controlStep(CtrlState &st, const CtrlIn &in, CtrlOut &out) {
  const float dt = CMD_PERIOD_S;
  const uint32_t now = in.nowMs;
  out = CtrlOut();

  const bool bothLinks = in.linkL && in.linkR;
  const float vMs = fminf(0.5f * (fabsf(in.kmhL) + fabsf(in.kmhR)) / 3.6f, 15.0f);  // clamp garbage
  out.vMs = vMs;
  // Real decel from the wheel speeds: low-pass, derivative, low-pass (+ = slowing down)
  {
    const float k = dt / (DECEL_EST_TAU_S + dt);
    if (!st.estInit) {
      st.vFilt = vMs;
      st.aEst = 0.0f;
      st.estInit = true;
    }
    float vPrev = st.vFilt;
    st.vFilt += (vMs - st.vFilt) * k;
    st.aEst += ((vPrev - st.vFilt) / dt - st.aEst) * k;
  }
  out.aEstG = st.aEst / G_MPS2;
  const float vRamp = (in.vbatValid && isfinite(in.vbat) && in.vbat > 20.0f && in.vbat < 60.0f) ? in.vbat : VBAT_DEFAULT_V;
  const float upm = unitsPerMps(vRamp);

  // ---- Boot: Disable frames until both boards answer, then check for rolling ----
  if (!st.bootChecked) {
    if (!bothLinks) {
      out.disable = true;
      out.status = "WAIT BUS";
      return;
    }
    st.bootChecked = true;
    st.everLinked = true;
    if (vMs / MPS_PER_MPH > REBOOT_ROLLING_MPH) {
      // Direction from the replies; both boards must agree, otherwise stay on the boards' soft brake.
      float sL = signf(in.kmhL * BUS_KMH_SIGN_L), sR = signf(in.kmhR * BUS_KMH_SIGN_R);
      st.rebootStop = true;
      if (sL == sR) {
        st.dirSign = sL;
        st.vRef = sL * vMs;
        st.decelPrev = true;  // already at the wheel speed: no snap needed
      } else {
        st.boardsDisabled = true;
        st.manualReset = true;
      }
    }
  }
  if (bothLinks) st.everLinked = true;
  const bool stopped = bothLinks && fabsf(in.kmhL) < STOPPED_KMH && fabsf(in.kmhR) < STOPPED_KMH;

  // ---- Battery ----
  out.battWarn = st.dbWarn.update(in.vbatValid && in.vbat < VBAT_WARN_V, now, VBAT_DEBOUNCE_MS);
  out.battLimp = st.dbLimp.update(in.vbatValid && in.vbat < VBAT_LIMP_V, now, VBAT_DEBOUNCE_MS);
  out.battStop = st.dbStop.update(in.vbatValid && in.vbat < VBAT_STOP_V, now, VBAT_DEBOUNCE_MS);
  out.sportLocked = in.vbatValid && in.vbat > VBAT_SPORT_LOCK_V;
  if (in.vbatValid && in.vbat > st.vbatPeak) st.vbatPeak = in.vbat;

  // ---- Mode button: press = next mode; while a reset latch is set, hold 3 s stopped = reset ----
  if (in.modeBtn && !st.lastModeBtn) st.modeDownMs = now;
  if (st.manualReset) {
    if (!in.modeBtn || !stopped) st.modeDownMs = now;
    else if (now - st.modeDownMs >= MANUAL_RESET_HOLD_MS) {
      st.manualReset = false;
      st.boardsDisabled = false;
      st.rebootStop = false;
    }
  } else if (in.modeBtn && !st.lastModeBtn && now - st.lastModeChangeMs > 200) {
    st.mode = (uint8_t)((st.mode + 1) % NUM_SPEED_MODES);
    if (out.sportLocked && st.mode == MODE_SPORT) st.mode = 0;  // full pack: cycle 4 <-> 7
    st.lastModeChangeMs = now;
  }
  st.lastModeBtn = in.modeBtn;
  if (out.battLimp) st.mode = 0;
  if (out.sportLocked && st.mode == MODE_SPORT) st.mode = 1;

  // ---- Motor-board fault: a board stopped answering, or left/right speed far from the commanded split ----
  bool boardMissing = st.everLinked && !bothLinks;
  bool mismatch = false;
  const float vLs = in.kmhL * BUS_KMH_SIGN_L / 3.6f, vRs = in.kmhR * BUS_KMH_SIGN_R / 3.6f;  // signed, + = forward
  if (!st.boardsDisabled && bothLinks && fmaxf(fabsf(vLs), fabsf(vRs)) > WHEEL_CHECK_MIN_MPS) {
    // Expected split = the kinematic one for the commanded curvature (vR - vL = v kappa track, signed with
    // the direction of travel). Not the command itself: on the voltage-mode boards a yaw correction shows
    // up as force, not as wheel speed. Signed (Dec 8): wheels spinning opposite ways are caught; gated on
    // the faster wheel so a locked wheel at 4 mph (mean < 1 m/s) is caught too. Needs BUS_KMH_SIGN_L/R
    // right (Dec 13 bench): a wrong sign trips a board fault on the first run (fails safe).
    float measDiff = vRs - vLs;
    float expDiff = ((st.vRef < 0.0f) ? -1.0f : 1.0f) * vMs * st.kappa * TRACK_M;
    mismatch = fabsf(measDiff - expDiff) > fmaxf(WHEEL_MISMATCH_MPS, WHEEL_MISMATCH_FRAC * vMs);
  }
  bool mismatchFault = st.wheelBad.update(mismatch, now, WHEEL_MISMATCH_MS);
  const int padLocked = mismatch ? padLockedWheel(st, vLs, vRs, now) : -1;
  if (padLocked >= 0) {
    if (mismatchFault) st.manualReset = true;
    mismatchFault = false;
  }
  if ((boardMissing || mismatchFault) && !st.boardsDisabled) {
    st.boardsDisabled = true;
    st.manualReset = true;
    st.boardFaultCount++;
  }
  out.boardFault = st.boardsDisabled;

  // Stopped with the profile at 0: a fault stop is over; the yaw fault (needs > 1 m/s) can be re-armed.
  const bool atRest = stopped && st.vRef == 0.0f;
  if (atRest) st.yawFaultLatched = false;
  if (st.padsFitted) padInputs(st, in, stopped, atRest);
  const bool padFullBrake = st.padsFitted && (st.padOpen[0] || st.padOpen[1]);
  const bool padBlock = st.padsFitted && (st.padStop || !st.stompOk);
  const float brk = padFullBrake ? 1.0f : in.brk;  // an open pad switch is a full brake request
  out.padStop = st.padsFitted && st.padStop;
  out.padBackstop = st.padsFitted && st.padBackstop;
  out.needStomp = st.padsFitted && !st.stompOk;

  // ---- Gyro yaw-rate check: measured vs commanded (v x kappa from the last cycle) ----
  float vSigned = (st.vRef < 0.0f) ? -vMs : vMs;
  float yawTargetPrev = vSigned * st.kappa;
  bool yawBad = in.gyroOk && vMs > YAW_CHECK_MIN_MPS && !st.boardsDisabled &&
                fabsf(in.yawRadS - yawTargetPrev) > YAW_MISMATCH_RAD_S + YAW_MISMATCH_FRAC * fabsf(yawTargetPrev);
  if (st.yawBad.update(yawBad, now, YAW_MISMATCH_MS)) st.yawFaultLatched = true;
  out.yawFault = st.yawFaultLatched;

  // ---- Faults and arming ----
  out.hardFault = in.thrFault || in.brkFault || in.estop || in.steerFault || st.yawFaultLatched;
  st.faultStop = out.hardFault || (st.faultStop && !atRest);  // latched until stopped
  if (out.hardFault || out.battStop || st.boardsDisabled || st.manualReset || st.rebootStop || padBlock)
    st.armed = false;
  if (st.rebootStop && atRest && in.thr < THR_ARM_MAX && !st.manualReset) st.rebootStop = false;
  // Resting voltage: averaged only while everything else is ready to arm, so every arm (boot or
  // re-arm) is checked against a fresh 1 s average taken with the wheels stopped.
  bool readyButVolts = !st.armed && !out.hardFault && !out.battStop && !st.boardsDisabled && !st.manualReset &&
                       !st.rebootStop && !padBlock && in.thr < THR_ARM_MAX && atRest;
  st.rest.update(readyButVolts && in.vbatValid, in.vbat, now);
  out.restValid = st.rest.valid;
  out.packTooFull = st.rest.valid && st.rest.avg > VBAT_ARM_MAX_V;
  // Also a dead pack: the 1 s rest average is ready before the 1.5 s low-battery debounce (Dec 8).
  bool canArm = readyButVolts && st.rest.valid && !out.packTooFull && st.rest.avg >= VBAT_STOP_V;
  if (!st.armed && canArm) st.armed = true;

  // Direction: only at standstill
  if (atRest && !st.rebootStop) st.dirSign = in.dirReq;

  // ---- Boards disabled: Disable bit to both, nothing driven, state reset ----
  if (st.boardsDisabled) {
    st.vRef = st.aRef = st.kappa = 0.0f;
    st.decelPrev = false;
    st.prevCmdL = st.prevCmdR = 0;
    out.disable = true;
    out.status = st.manualReset ? "BOARD FAULT: hold mode 3 s" : "BOARD FAULT";
    return;
  }

  // ---- Speed target (brake override lives in throttleTargetMps) ----
  out.pedal = brakeOverridesThrottle(brk);
  float capMph = st.modeCapMph[st.mode];
  float dirOk = (st.dirSign == in.dirReq) ? 1.0f : 0.0f;
  float vTgt = dirOk * throttleTargetMps(st.armed, in.thr, brk, capMph, st.dirSign, upm);
  // Overspeed governor: measured wheel speed above the mode cap lowers the target by the excess.
  float capMs = capMph * MPS_PER_MPH;
  float wheelMax = fmaxf(fabsf(in.kmhL), fabsf(in.kmhR)) / 3.6f;
  if (wheelMax > capMs) {
    float mag = fmaxf(0.0f, fabsf(st.vRef) - (wheelMax - capMs));
    if (fabsf(vTgt) > mag) vTgt = signf(vTgt) * mag;
  }

  // Deceleration in use if the profile has to come down (g)
  const float capG = st.brakeCapG;  // = BRAKE_CAP_G in the firmware; pedal max and fault decel scale with it
  const float pedalMaxG = BRAKE_PEDAL_MAX_G / BRAKE_CAP_G * capG, faultG = FAULT_DECEL_G / BRAKE_CAP_G * capG;
  float decelG = out.pedal ? BRAKE_PEDAL_MIN_G + clampf(brk, 0.0f, 1.0f) * fmaxf(0.0f, pedalMaxG - BRAKE_PEDAL_MIN_G)
                           : LIFT_DECEL_G;
  if (out.battStop) decelG = fmaxf(decelG, LOWBATT_STOP_DECEL_G);
  if (st.rebootStop) decelG = fmaxf(decelG, REBOOT_STOP_DECEL_G);
  if (st.faultStop) decelG = faultG;
  decelG = fminf(decelG, capG);
  // Jerk: firm for the pedal, faults / kill switch and the low-battery stop; gentle otherwise.
  const bool firmStop = out.pedal || st.faultStop || out.battStop;
  const float jerk = (firmStop ? JERK_BRAKE_G_PER_S : JERK_DRIVE_G_PER_S) * G_MPS2;

  // ---- Jerk-limited speed profile ----
  bool decelerating = st.vRef != 0.0f && (vTgt * st.vRef <= 0.0f || fabsf(vTgt) < fabsf(st.vRef));
  if (vTgt * st.vRef < 0.0f) vTgt = 0.0f;  // never reverse through zero
  if (decelerating && !st.decelPrev && bothLinks) {
    // Start of a slow-down: the profile starts from the measured wheel speed (if lower), so braking
    // current builds now instead of after the motor catches up with a profile that ran ahead.
    if (vMs < fabsf(st.vRef)) st.vRef = signf(st.vRef) * vMs;
  }
  if (decelerating && st.aRef * st.vRef > 0.0f) st.aRef = 0.0f;  // drop drive at once on any slow-down
  float limit = (decelerating ? decelG : MODE_ACCEL_G[st.mode]) * G_MPS2;
  float e = vTgt - st.vRef;
  float aDes = (e == 0.0f) ? 0.0f : signf(e) * fminf(limit, sqrtf(2.0f * jerk * fabsf(e)));
  st.aRef = slewToward(st.aRef, aDes, jerk * dt);
  float vNew = st.vRef + st.aRef * dt;
  if ((e > 0.0f && vNew >= vTgt) || (e < 0.0f && vNew <= vTgt) || e == 0.0f) {
    vNew = vTgt;
    if (fabsf(st.aRef) <= jerk * dt * 2.0f || vTgt == 0.0f) st.aRef = 0.0f;
  }
  if (decelerating && st.vRef != 0.0f && vNew == 0.0f && st.aRef * st.vRef <= 0.0f) st.tail = true;
  if (vNew != 0.0f || atRest) st.tail = false;
  st.vRef = vNew;
  st.decelPrev = decelerating;
  out.decelerating = decelerating;
  out.decelG = decelerating ? decelG : 0.0f;
  bool braking = decelerating && st.aRef * st.vRef < 0.0f;
  out.braking = braking;

  // ---- Command (units) with brake feedforward ----
  float leadUnits = 0.0f;
  float magCmd = fabsf(st.vRef) * upm;
  // Decel trim: real decel > 5 % over the requested decel for > 100 ms -> shrink the lead; creep back when under.
  // Not in fault stops (Dec 8): full pedal travel opens the e-stop chain and engages the scrub pads, so the
  // extra decel there is the pads; trimming on it would cut regen during the stop and carry a too-small
  // lead into later regen-only stops. Same in a pad stop.
  if (braking && bothLinks && !st.faultStop && !out.padStop) {
    bool over = st.aEst > decelG * G_MPS2 * (1.0f + DECEL_TRIM_OVER_FRAC);
    if (st.decelOver.update(over, now, DECEL_TRIM_OVER_MS)) {
      st.leadScale = fmaxf(DECEL_TRIM_MIN, st.leadScale - DECEL_TRIM_DOWN_PER_S * dt);
      st.decelSteady.update(false, now, DECEL_TRIM_SETTLE_MS);  // re-settle before any trim-up
    }
    // Up only on the steady part of a stop and > 5 % under (Dec 7c fix): the profile has been at the full
    // requested decel for DECEL_TRIM_SETTLE_MS (motor + board lag over) and the command is not clipped at 0
    // (below ~0.8 m/s the lead can't act; the shorted-winding tail is always "under").
    else {
      float leadNow = fabsf(st.aRef) / G_MPS2 * BRAKE_LEAD_PER_G * st.leadScale * VBAT_DEFAULT_V / vRamp;
      bool steady = st.decelSteady.update(fabsf(st.aRef) >= 0.98f * decelG * G_MPS2, now, DECEL_TRIM_SETTLE_MS);
      if (steady && fabsf(st.vRef) * upm > leadNow && st.aEst < decelG * G_MPS2 * (1.0f - DECEL_TRIM_OVER_FRAC))
        st.leadScale = fminf(1.0f, st.leadScale + DECEL_TRIM_UP_PER_S * dt);
    }
  } else {
    st.decelOver.update(false, now, DECEL_TRIM_OVER_MS);
    st.decelSteady.update(false, now, DECEL_TRIM_SETTLE_MS);
  }
  out.leadScale = st.leadScale;
  if (braking) {
    leadUnits = fabsf(st.aRef) / G_MPS2 * BRAKE_LEAD_PER_G * st.leadScale * VBAT_DEFAULT_V / vRamp;
    float leadCeil = BRAKE_CAP_CEILING_G * BRAKE_LEAD_PER_G * VBAT_DEFAULT_V / vRamp;
    float lo = fmaxf(0.0f, vMs * upm - leadCeil);  // wheel running ahead: braking current capped at the ceiling
    // Upper bound (Dec 8): the measured wheel speed while both boards answer, else the profile. Never above
    // the wheel = never driving against the pads or a slope; not capped at the profile any more, because
    // when the wheel runs more than one ceiling lead ahead of the profile that cap overrode 'lo' and let the
    // braking current exceed the 0.30 g ceiling. A stale reply (<= ~0.2 m/s high) only weakens braking;
    // only a CRC-valid reply > 1.6 m/s too high could drive (the wheel-mismatch check covers one side).
    float hi = bothLinks ? vMs * upm : magCmd;
    float prof = magCmd;
    magCmd = fminf(fmaxf(magCmd - leadUnits, lo), hi);
    leadUnits = fmaxf(0.0f, prof - magCmd);  // lead actually applied (bounds the yaw-hold release below)
  } else if (st.vRef == 0.0f) {
    magCmd = 0.0f;
  }
  float base = signf(st.vRef) * fminf(magCmd, (float)BUS_MAX_SPEED);
  if (st.vRef == 0.0f) base = 0.0f;
  // Tail (Dec 8): the profile has reached 0 but the wheels still roll (heavy rider, slope). A plain 0
  // command is shorted-winding braking with current ~ wheel speed (above the ceiling at speed); instead
  // keep braking at the requested decel's lead, referenced to the measured wheel speed. Only straight
  // after a braking stop, only while both wheels still roll in the travel direction, never above them.
  if (st.vRef == 0.0f && braking == false && st.tail) {
    bool rolling = bothLinks && vMs > 0.05f && signf(vLs) == st.dirSign && signf(vRs) == st.dirSign;
    if (!rolling || vTgt != 0.0f) {
      st.tail = false;
    } else {
      leadUnits = fminf(decelG, capG) * BRAKE_LEAD_PER_G * st.leadScale * VBAT_DEFAULT_V / vRamp;  // decelG is in g
      magCmd = fmaxf(0.0f, vMs * upm - leadUnits);
      base = st.dirSign * fminf(magCmd, (float)BUS_MAX_SPEED);
      braking = true;  // yaw hold may only reduce braking
    }
  }
  bool benchCoast = false;
#if BENCH_REGEN_OFF
  // Bench only: pedal / lift slow-downs coast (command = measured wheel speed -> ~no motor current) so
  // the scrub pads do the braking. Faults, kill switch, low battery and reboot stops keep regen braking.
  // Never above the bench speed cap, never above the profile when it is still moving.
  out.regenOff = true;
  // Dec 8: only while armed (a pushed, disarmed kart gets 0 like a ride build), and only while both wheels
  // roll in the travel direction (never a command against the roll). Each wheel gets its own measured
  // speed (zero current on both sides in a turn), capped at the bench speed.
  const float travel = st.vRef != 0.0f ? signf(st.vRef) : st.dirSign;
  bool coastOk = st.armed && !st.faultStop && !out.battStop && !st.rebootStop && bothLinks &&
                 signf(vLs) == travel && signf(vRs) == travel;
  if (coastOk && (decelerating || (st.vRef == 0.0f && vMs > 0.05f))) {
    base = travel;  // non-zero marker; the per-wheel commands are set after the mix
    braking = false;
    leadUnits = 0.0f;
    benchCoast = true;  // and no yaw correction: lowering one side would regen it
  }
#endif

  // ---- Steering: curvature cap (grip ellipse + 30 deg lock), slewed ----
  float kappaReq = kappaFromWheelDeg(in.steerDeg);
  float kLim = kappaLimit(vMs, decelerating ? decelG : 0.0f, capG);
  float kTgt = st.faultStop ? 0.0f : clampf(kappaReq, -kLim, kLim);  // fault: straighten while braking
  st.kappa = slewToward(st.kappa, kTgt, KAPPA_SLEW_PER_M_PER_S * dt);
  out.kappaReq = kappaReq;
  out.kappaLim = kLim;

  // ---- Yaw hold: normal = +-c; while braking it may only REDUCE braking on one side ----
  float yawTarget = ((st.vRef < 0.0f) ? -vMs : vMs) * st.kappa;
  out.yawTarget = yawTarget;
  const bool gyroUse = in.gyroOk && vMs > YAW_HOLD_MIN_MPS && !st.yawFaultLatched;
  const float yawErr = yawTarget - in.yawRadS;
  float corrMs = 0.0f, clampFrac = YAW_HOLD_CLAMP_FRAC;
  if (st.yawClosedLoop) {
    // PI on the yaw rate, output m/s per side on top of the curvature split.
    clampFrac = YAW_CL_CLAMP_FRAC;
    if (!gyroUse || st.faultStop || braking) st.yawI = 0.0f;  // Dec 8: no stored turn integral in a stop
    if (gyroUse) {
      float uMax = clampFrac * fabsf(base) / upm;
      float p = YAW_CL_KP * yawErr;
      bool sat = fabsf(p + st.yawI) >= uMax;
      // Anti-windup: integrate only when not saturated toward the error, not braking, not in a fault stop.
      if (!st.faultStop && !braking && !(sat && (p + st.yawI) * yawErr > 0.0f))
        st.yawI = clampf(st.yawI + YAW_CL_KI * yawErr * dt, -YAW_CL_I_MAX_MPS, YAW_CL_I_MAX_MPS);
      corrMs = p + st.yawI;
    }
  } else if (gyroUse) {
    corrMs = YAW_HOLD_KP * yawErr * TRACK_M * 0.5f;
  }
  out.yawCorrMs = corrMs;
  float corr = corrMs * upm;
  float h = st.kappa * TRACK_M * 0.5f;
  float lf = base * (1.0f - h), rf = base * (1.0f + h);
  float cMax = clampFrac * fabsf(base);
  float c = isfinite(corr) ? clampf(corr, -cMax, cMax) : 0.0f;
  if (base != 0.0f && c != 0.0f && !benchCoast) {
    if (!braking) {
      rf += c;
      lf -= c;
    } else {
      // Same differential (2c) on the one side where it means less braking, at most that side's lead.
      float adjR = c, adjL = -c;
      if (signf(adjR) == signf(rf)) rf += signf(adjR) * fminf(2.0f * fabsf(c), leadUnits * (1.0f + h));
      else lf += signf(adjL) * fminf(2.0f * fabsf(c), leadUnits * (1.0f - h));
    }
  }
  float peak = fmaxf(fabsf(lf), fabsf(rf));
  // Scale both only when driving; while braking each side is clamped alone, so a released (raised) side
  // can never pull the other side down into more braking (Dec 8).
  if (peak > (float)BUS_MAX_SPEED && !braking) {
    float k = (float)BUS_MAX_SPEED / peak;
    lf *= k;
    rf *= k;
  }
#if BENCH_REGEN_OFF
  if (benchCoast) {
    const float capU = BENCH_SPEED_CAP_MPH * MPS_PER_MPH * upm;
    lf = travel * fminf(fabsf(vLs) * upm, capU);
    rf = travel * fminf(fabsf(vRs) * upm, capU);
  }
#endif
  // Pad stop: each wheel's command is held within its allowed regen of its own speed, and never above that
  // speed (a locked wheel is not driven). The reply is old by the time the board
  // acts, so the speed is taken PAD_LAG_S ahead: without that, "zero regen" pushes the kart against the pads.
  // Not while the measured decel is over the total: that may be a wheel starting to lock, and predicting
  // from it would add regen to it. With replies missing, the speed is assumed to fall at PAD_TOTAL_G: if the
  // kart slows less than that the difference is regen, so the sum stays near the total and never pushes.
  if (out.padStop) {
    const float travel = st.vRef != 0.0f ? signf(st.vRef) : st.dirSign;
    const float vAlong[2] = {travel * vLs, travel * vRs};
    padRefill(st, in, vAlong, fminf(PAD_TOTAL_G, decelG), padLocked);
    const float aLag = (st.aEst > 0.0f && st.aEst <= PAD_TOTAL_G * G_MPS2) ? st.aEst : 0.0f;
    float *cmd[2] = {&lf, &rf};
    for (int i = 0; i < 2; i++) {
      // BRAKE_LEAD_PER_G is for both wheels together; one wheel gives half the g
      float lead = 2.0f * st.padRegenG[i] * BRAKE_LEAD_PER_G * st.leadScale * VBAT_DEFAULT_V / vRamp;
      const uint8_t late = st.padStale[i];
      float vNow = vAlong[i] - (late ? PAD_TOTAL_G * G_MPS2 * (PAD_LAG_S + late * CMD_PERIOD_S) : aLag * PAD_LAG_S);
      float least = fminf(vNow * upm, (float)BUS_MAX_SPEED) - lead;
      if (!bothLinks) continue;
      // Parked with a switch open: a slow creep gets the normal command 0, so the motors hold it back.
      if (st.padRested && vAlong[i] < PAD_REFILL_MIN_MPH * MPS_PER_MPH) continue;
      if (least > 0.0f) *cmd[i] = travel * fmaxf(travel * *cmd[i], least);
      *cmd[i] = travel * fminf(travel * *cmd[i], fmaxf(0.0f, vAlong[i] * upm));
    }
  }
  out.cmdL = (int16_t)lroundf(clampf(lf, -(float)BUS_MAX_SPEED, (float)BUS_MAX_SPEED));
  out.cmdR = (int16_t)lroundf(clampf(rf, -(float)BUS_MAX_SPEED, (float)BUS_MAX_SPEED));
  st.prevCmdL = out.cmdL;
  st.prevCmdR = out.cmdR;

  if (st.manualReset) out.status = "RESET: hold mode 3 s";
  else if (st.rebootStop) out.status = "REBOOT STOP";
  else if (out.padBackstop) out.status = "PADS ON, SWITCH CLOSED";
  else if (st.armed) out.status = "ARMED";
  else if (out.packTooFull) out.status = "PACK TOO FULL";
  else if (st.faultStop || out.hardFault) out.status = "FAULT";
  else if (out.padStop) out.status = "PAD STOP";
  else if (out.needStomp) out.status = "STOMP BRAKE TO ARM";
  else if (!st.rest.valid) out.status = "SAFE (vbat)";
  else out.status = "SAFE";
}
