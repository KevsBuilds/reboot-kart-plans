// Host unit tests for esp32/controller/src/control.cpp. Build + run: make -C esp32/controller/host test
#include <cmath>
#include <cstdio>
#include <cstring>
#include "control.h"

static int fails = 0, checks = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    checks++;                                                            \
    if (!(c)) {                                                          \
      fails++;                                                           \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c);           \
    }                                                                    \
  } while (0)

// Ideal plant: wheel speeds follow the profile (m/s), reported with the board signs.
struct Rig {
  CtrlState st;
  CtrlIn in;
  CtrlOut out;
  uint32_t t = 0;
  bool follow = true;  // wheels = vRef
  explicit Rig(bool wd = false) {
    controlInit(st, wd);
    in.linkL = in.linkR = true;
    in.vbat = 40.0f;
    in.vbatValid = true;
    in.thr = 0;
    in.brk = 0;
  }
  void setWheels(float vMs) {
    in.kmhL = BUS_KMH_SIGN_L * vMs * 3.6f;
    in.kmhR = BUS_KMH_SIGN_R * vMs * 3.6f;
  }
  void step() {
    t += CMD_PERIOD_MS;
    in.nowMs = t;
    controlStep(st, in, out);
    if (follow) setWheels(st.vRef);
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms / CMD_PERIOD_MS; i++) step();
  }
  // Boot, arm, and cruise at about vMs in the given mode.
  void cruise(float vMs, uint8_t mode = 2) {
    run(1200);
    st.mode = mode;
    float upm = unitsPerMps(in.vbat);
    in.thr = vMs * upm / ((st.modeCapMph[mode] / SPEED_CAP_MPH) * BUS_MAX_SPEED);
    run(6000);
  }
};

static void testEllipse() {
  CHECK(std::fabs(latCapG(0.0f) - TURN_CAP_G) < 1e-6f);
  CHECK(latCapG(BRAKE_CAP_G) == 0.0f);
  CHECK(latCapG(0.30f) == 0.0f);  // beyond the cap: clamped, still 0
  for (int i = 0; i <= 100; i++) {
    float b = BRAKE_CAP_G * i / 100.0f, l = latCapG(b);
    float e = (b / BRAKE_CAP_G) * (b / BRAKE_CAP_G) + (l / TURN_CAP_G) * (l / TURN_CAP_G);
    CHECK(e <= 1.0f + 1e-5f);
    CHECK(l <= TURN_CAP_CEILING_G);
  }
  // In the loop: full pedal at 4 m/s with full lock requested -> curvature limit 0, curvature slews to 0.
  Rig r;
  r.cruise(3.3f);
  r.in.steerDeg = 90.0f;
  r.run(3000);
  CHECK(r.st.kappa > 0.05f);
  r.in.brk = 1.0f;
  float k0 = r.st.kappa;
  r.step();
  CHECK(r.out.kappaLim == 0.0f);
  CHECK(k0 - r.st.kappa <= KAPPA_SLEW_PER_M_PER_S * CMD_PERIOD_S + 1e-5f);  // reduced at the slew limit
  // Lateral g actually commanded never exceeds the lateral cap at this braking (after the slew catches up)
  bool ok = true;
  for (int i = 0; i < 60; i++) {
    r.step();
    float v = r.out.vMs, lat = std::fabs(r.st.kappa) * v * v / G_MPS2;
    if (i > 10 && lat > latCapG(r.out.decelG) + 1e-4f) ok = false;
  }
  CHECK(ok);
}

static void testCurvature() {
  const float lock = std::tan(30.0f * 3.14159265f / 180.0f) / WHEELBASE_M;
  CHECK(std::fabs(kappaLimit(0.0f, 0.0f) - lock) < 1e-4f);
  CHECK(std::fabs(kappaLimit(1.5f, 0.0f) - lock) < 1e-4f);  // 1.37/2.25 > lock -> lock
  float v = 10.0f * MPS_PER_MPH;
  CHECK(std::fabs(kappaLimit(v, 0.0f) - TURN_CAP_G * G_MPS2 / (v * v)) < 1e-5f);
  // floor: below 1 m/s the cap uses 1 m/s (checked where the lock does not bind)
  CHECK(std::fabs(kappaLimit(0.3f, 0.17f) - kappaLimit(1.0f, 0.17f)) < 1e-6f);
  CHECK(std::fabs(kappaLimit(0.3f, 0.17f) - latCapG(0.17f) * G_MPS2) < 1e-5f);
  CHECK(kappaLimit(-v, 0.0f) == kappaLimit(v, 0.0f));
  // never above the turn cap at any speed
  for (int i = 1; i <= 50; i++) {
    float vv = 0.1f * i;
    float lat = kappaLimit(vv, 0.0f) * std::fmax(vv, CURV_V_FLOOR_MPS) * std::fmax(vv, CURV_V_FLOOR_MPS) / G_MPS2;
    CHECK(lat <= TURN_CAP_G + 1e-5f);
  }
  // slew: lock-to-lock at walking pace takes >= 1.0 s
  Rig r;
  r.cruise(1.3f, 0);
  r.in.steerDeg = -90.0f;
  r.run(3000);
  CHECK(std::fabs(r.st.kappa + lock) < 1e-3f);
  r.in.steerDeg = 90.0f;
  int steps = 0;
  while (r.st.kappa < lock - 1e-3f && steps < 200) {
    float k0 = r.st.kappa;
    r.step();
    CHECK(r.st.kappa - k0 <= KAPPA_SLEW_PER_M_PER_S * CMD_PERIOD_S + 1e-5f);
    steps++;
  }
  CHECK(steps * CMD_PERIOD_S >= 1.0f);
  std::printf("  lock-to-lock at 1.3 m/s: %.2f s\n", steps * CMD_PERIOD_S);
}

static void testArmingBlock() {
  {  // full pack: never arms
    Rig r;
    r.in.vbat = 41.0f;
    r.run(3000);
    CHECK(!r.st.armed);
    CHECK(r.out.packTooFull);
    CHECK(std::strcmp(r.out.status, "PACK TOO FULL") == 0);
  }
  {  // exactly 40.8 arms, after the 1 s average
    Rig r;
    r.in.vbat = 40.8f;
    r.run(900);
    CHECK(!r.st.armed);
    r.run(300);
    CHECK(r.st.armed);
  }
  {  // no valid reading yet (first 10 s) -> no arming
    Rig r;
    r.in.vbatValid = false;
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // wheels turning (pushed): no resting average -> no arming
    Rig r;
    r.follow = false;
    r.setWheels(0.5f);
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // before each arm: fault, stop, pack now reads high -> re-arm blocked
    Rig r;
    r.run(1200);
    CHECK(r.st.armed);
    r.in.estop = true;
    r.step();
    CHECK(!r.st.armed);
    r.in.estop = false;
    r.in.vbat = 41.2f;
    r.run(3000);
    CHECK(!r.st.armed);
    CHECK(r.out.packTooFull);
    r.in.vbat = 40.6f;
    r.run(1200);
    CHECK(r.st.armed);
  }
}

static void testDebounce() {
  Rig r;
  r.run(1200);
  r.in.vbat = 34.0f;
  r.run(1400);
  CHECK(!r.out.battStop && !r.out.battLimp && !r.out.battWarn);
  r.run(200);
  CHECK(r.out.battStop && r.out.battLimp && r.out.battWarn);
  CHECK(!r.st.armed);
  // clear is debounced too
  r.in.vbat = 38.0f;
  r.run(1400);
  CHECK(r.out.battStop);
  r.run(200);
  CHECK(!r.out.battStop && !r.out.battWarn);
  // short dips never trip
  Rig q;
  q.run(1200);
  for (int i = 0; i < 5; i++) {
    q.in.vbat = 34.0f;
    q.run(1000);
    q.in.vbat = 40.0f;
    q.run(100);
  }
  CHECK(!q.out.battStop && !q.out.battWarn);
  // limp forces 4 mph mode
  Rig p;
  p.run(1200);
  p.st.mode = 2;
  p.in.vbat = 35.5f;
  p.run(1600);
  CHECK(p.out.battLimp && !p.out.battStop && p.st.mode == 0);
}

static void testBrakeOverridesThrottle() {
  float upm = unitsPerMps(40.0f);
  CHECK(!brakeOverridesThrottle(BRAKE_OVERRIDE_THRESH));
  CHECK(brakeOverridesThrottle(BRAKE_OVERRIDE_THRESH + 0.001f));
  for (int i = 0; i <= 20; i++)
    for (int j = 1; j <= 20; j++) {
      float thr = i / 20.0f, brk = BRAKE_OVERRIDE_THRESH + j * 0.0475f;
      CHECK(throttleTargetMps(true, thr, brk, 10.0f, 1.0f, upm) == 0.0f);
      CHECK(throttleTargetMps(true, thr, brk, 10.0f, -1.0f, upm) == 0.0f);
    }
  CHECK(throttleTargetMps(false, 1.0f, 0.0f, 10.0f, 1.0f, upm) == 0.0f);
  CHECK(throttleTargetMps(true, 1.0f, 0.0f, 10.0f, 1.0f, upm) > 0.0f);
  // In the loop: full throttle held, brake pressed -> profile only goes down, command never rises.
  Rig r;
  r.cruise(3.3f);
  r.in.thr = 1.0f;
  r.in.brk = 0.3f;
  float v0 = r.st.vRef;
  int16_t c0 = r.out.cmdL;
  bool ok = true;
  for (int i = 0; i < 100; i++) {
    r.step();
    if (r.st.vRef > v0 + 1e-6f || r.out.cmdL > c0) ok = false;
    v0 = r.st.vRef;
    c0 = r.out.cmdL;
  }
  CHECK(ok);
  CHECK(r.st.vRef == 0.0f);
  // brake fault reads 1.0 -> same
  Rig f;
  f.cruise(3.3f);
  f.in.thr = 1.0f;
  f.in.brk = 1.0f;
  f.in.brkFault = true;
  f.run(5000);
  CHECK(f.st.vRef == 0.0f && !f.st.armed);
}

static void testFaultRamp() {
  Rig r;
  r.cruise(7.5f * MPS_PER_MPH);  // sport cap (Dec 10)
  r.in.steerDeg = 20.0f;
  r.run(3000);
  float k0 = std::fabs(r.st.kappa);
  CHECK(k0 > 0.01f);
  r.in.estop = true;
  float a0 = r.st.aRef;
  bool ok = true, kOk = true;
  float peakA = 0;
  for (int i = 0; i < 200; i++) {
    float kPrev = r.st.kappa;
    r.step();
    if (std::fabs(r.st.aRef - a0) > JERK_BRAKE_G_PER_S * G_MPS2 * CMD_PERIOD_S + 1e-4f && r.st.aRef != 0.0f) ok = false;
    if (std::fabs(r.st.kappa) > std::fabs(kPrev) + 1e-6f) kOk = false;
    peakA = std::fmax(peakA, std::fabs(r.st.aRef));
    a0 = r.st.aRef;
  }
  CHECK(ok);   // jerk-limited
  CHECK(kOk);  // curvature only goes toward straight
  CHECK(r.st.kappa == 0.0f);
  CHECK(peakA <= FAULT_DECEL_G * G_MPS2 + 1e-4f && peakA > 0.95f * FAULT_DECEL_G * G_MPS2);
  CHECK(r.st.vRef == 0.0f && !r.st.armed);
  // re-arm: e-stop released, throttle still held -> no; throttle released -> yes
  r.in.estop = false;
  r.run(2000);
  CHECK(!r.st.armed);
  r.in.thr = 0.0f;
  r.run(1200);
  CHECK(r.st.armed);
}

static void testRebootWhileRolling() {
  {  // no replies yet: Disable frames, nothing armed
    Rig r;
    r.in.linkL = r.in.linkR = false;
    r.run(500);
    CHECK(r.out.disable && !r.st.armed && !r.st.bootChecked);
  }
  {  // booted at 5 mph: gentle stop, then stays down until speed 0 and throttle 0
    Rig r;
    r.setWheels(5.0f * MPS_PER_MPH);
    r.in.thr = 0.4f;  // rider still holding throttle
    r.step();
    CHECK(r.st.rebootStop && !r.st.armed && !r.out.disable);
    CHECK(std::fabs(r.st.vRef - 5.0f * MPS_PER_MPH) < 0.05f);
    float v0 = r.st.vRef, peak = 0;
    for (int i = 0; i < 200; i++) {
      r.step();
      peak = std::fmax(peak, (v0 - r.st.vRef) / CMD_PERIOD_S);
      v0 = r.st.vRef;
    }
    CHECK(peak <= REBOOT_STOP_DECEL_G * G_MPS2 + 1e-3f);
    CHECK(r.st.vRef == 0.0f);
    CHECK(r.st.rebootStop && !r.st.armed);  // throttle still held
    r.in.thr = 0.0f;
    r.run(1200);
    CHECK(!r.st.rebootStop && r.st.armed);
  }
  {  // below 0.5 mph at boot: normal
    Rig r;
    r.follow = false;
    r.setWheels(0.4f * MPS_PER_MPH);
    r.step();
    CHECK(!r.st.rebootStop);
  }
  {  // reverse at boot: stop profile has the reverse sign
    Rig r;
    r.setWheels(-3.0f * MPS_PER_MPH);
    r.step();
    CHECK(r.st.rebootStop && r.st.vRef < 0.0f);
  }
  {  // wheels disagree on direction: stay on the boards' soft brake, latched
    Rig r;
    r.in.kmhL = 5.0f;
    r.in.kmhR = 5.0f;  // right board reports + = backward
    r.step();
    CHECK(r.out.disable && r.st.manualReset);
  }
  {  // watchdog reboot: manual reset (3 s hold, stopped) before arming
    Rig r(true);
    r.run(3000);
    CHECK(!r.st.armed && r.st.manualReset);
    r.in.modeBtn = true;
    r.run(2900);
    CHECK(r.st.manualReset);
    r.run(200);
    CHECK(!r.st.manualReset);
    CHECK(r.st.mode == 0);  // the hold did not change mode
    r.in.modeBtn = false;
    r.run(1200);
    CHECK(r.st.armed);
  }
}

static void testBoardFault() {
  Rig r;
  r.cruise(3.0f);
  r.in.linkR = false;
  r.step();
  CHECK(r.out.disable && r.st.manualReset && !r.st.armed);
  r.in.linkR = true;
  r.follow = false;
  r.setWheels(0);
  r.run(2000);
  CHECK(r.out.disable && !r.st.armed);  // still latched
  r.in.thr = 0;
  r.in.modeBtn = true;
  r.run(3100);
  r.in.modeBtn = false;
  r.follow = true;
  r.run(1200);
  CHECK(!r.out.disable && r.st.armed);
  // left/right speed mismatch (one wheel dead) for > 0.3 s
  Rig m;
  m.cruise(3.0f);
  m.follow = false;
  m.in.kmhR = 0.0f;
  m.run(250);
  CHECK(!m.out.disable);
  m.run(200);
  CHECK(m.out.disable && m.st.manualReset);
}

static void testYawHold() {
  // While braking, the gyro may only make a side brake LESS (|command| up), never more.
  for (int sgn = -1; sgn <= 1; sgn += 2) {
    Rig a, b;
    a.cruise(3.0f);
    b.cruise(3.0f);
    a.in.brk = b.in.brk = 1.0f;
    a.in.gyroOk = false;
    b.in.gyroOk = true;
    bool ok = true, differs = false;
    for (int i = 0; i < 20; i++) {
      b.in.yawRadS = sgn * 0.3f;  // kart pulling one way
      a.step();
      b.step();
      if (b.out.braking) {
        if (std::abs(b.out.cmdL) < std::abs(a.out.cmdL) || std::abs(b.out.cmdR) < std::abs(a.out.cmdR)) ok = false;
        if (b.out.cmdL != a.out.cmdL || b.out.cmdR != a.out.cmdR) differs = true;
      }
    }
    CHECK(ok);
    CHECK(differs);
  }
  // Yaw mismatch fault after 0.25 s, not before
  Rig r;
  r.cruise(3.0f);
  r.in.gyroOk = true;
  r.in.yawRadS = 1.0f;  // spinning, commanded straight
  r.run(250);
  CHECK(!r.out.yawFault);
  r.run(100);
  CHECK(r.out.yawFault && !r.st.armed && r.st.faultStop);
}

// Largest |change in aRef| per step over n steps
static float maxJerk(Rig &r, int n) {
  float m = 0, a0 = r.st.aRef;
  for (int i = 0; i < n; i++) {
    r.step();
    if (r.st.vRef != 0.0f) m = std::fmax(m, std::fabs(r.st.aRef - a0) / CMD_PERIOD_S);
    a0 = r.st.aRef;
  }
  return m / G_MPS2;  // g/s
}

static void testJerkSplit() {
  const float eps = 1e-3f;
  {  // pedal: firm
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    float j = maxJerk(r, 10);
    CHECK(j <= JERK_BRAKE_G_PER_S + eps && j > JERK_DRIVE_G_PER_S + eps);
  }
  {  // kill switch: firm
    Rig r;
    r.cruise(3.3f);
    r.in.estop = true;
    float j = maxJerk(r, 10);
    CHECK(j <= JERK_BRAKE_G_PER_S + eps && j > JERK_DRIVE_G_PER_S + eps);
  }
  {  // low-battery stop: firm
    Rig r;
    r.cruise(3.3f);
    r.in.vbat = 34.0f;
    r.run(1500);
    float j = maxJerk(r, 20);
    CHECK(r.out.battStop);
    CHECK(j <= JERK_BRAKE_G_PER_S + eps);
  }
  {  // throttle lift: gentle
    Rig r;
    r.cruise(3.3f);
    r.in.thr = 0.0f;
    float j = maxJerk(r, 20);
    CHECK(j <= JERK_DRIVE_G_PER_S + eps && j > 0.0f);
  }
  {  // acceleration: gentle
    Rig r;
    r.run(1200);
    r.in.thr = 1.0f;
    float j = maxJerk(r, 20);
    CHECK(j <= JERK_DRIVE_G_PER_S + eps && j > 0.0f);
  }
}

static void testPedalMin() {
  Rig r;
  r.cruise(3.3f);
  r.in.thr = 1.0f;
  r.in.brk = BRAKE_OVERRIDE_THRESH + 0.001f;
  r.step();
  CHECK(r.out.pedal);
  CHECK(r.out.decelG >= LIFT_DECEL_G - 1e-6f);
  CHECK(std::fabs(r.out.decelG - BRAKE_PEDAL_MIN_G) < 0.005f);  // 0.10 + 0.051 x 0.08
  r.in.brk = 1.0f;
  r.step();
  CHECK(std::fabs(r.out.decelG - BRAKE_PEDAL_MAX_G) < 1e-5f);
}

// Plant whose wheels slow at 'gain' x the profile rate while braking
static void runPlant(Rig &r, float gain, int n) {
  r.follow = false;
  float v = r.out.vMs;
  for (int i = 0; i < n && v > 0.05f; i++) {
    r.setWheels(v);
    r.step();
    if (r.out.braking) v = std::fmax(0.0f, v - gain * std::fabs(r.st.aRef) * CMD_PERIOD_S);
  }
}

static void testDecelTrim() {
  {  // kart brakes 25 % harder than asked -> lead scale comes down
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    runPlant(r, 1.25f, 60);
    CHECK(r.st.leadScale < LEAD_SCALE_BOOT - 0.05f);
    CHECK(r.st.leadScale >= DECEL_TRIM_MIN);
  }
  {  // kart brakes 10 % softer -> never scaled down; a low scale creeps back up, slowly
    Rig r;
    r.cruise(3.3f);
    r.st.leadScale = 0.7f;
    r.in.brk = 1.0f;
    runPlant(r, 0.9f, 60);
    CHECK(r.st.leadScale > 0.7f && r.st.leadScale < 0.7f + DECEL_TRIM_UP_PER_S * 3.0f + 1e-4f);
  }
  {  // exactly as asked (within 5 %) -> untouched
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    runPlant(r, 1.03f, 60);
    CHECK(r.st.leadScale >= LEAD_SCALE_BOOT - 1e-6f);  // never scaled down
  }
}

static void testYawClosedLoop() {
  // Authority clamp and anti-windup: big error while driving straight-ish
  Rig r;
  r.st.yawClosedLoop = true;
  r.cruise(3.0f);
  r.in.gyroOk = true;
  r.in.yawRadS = 1.0f;  // way off (no steering asked)
  bool clampOk = true;
  for (int i = 0; i < 4; i++) {  // < 0.25 s: before the yaw-mismatch fault
    r.step();
    float base = 0.5f * (r.out.cmdL + r.out.cmdR);
    if (std::fabs(r.out.cmdR - base) > YAW_CL_CLAMP_FRAC * std::fabs(base) + 1.5f) clampOk = false;
  }
  CHECK(clampOk);
  CHECK(std::fabs(r.st.yawI) < 1e-6f);  // saturated toward the error from the start -> no integration
  CHECK(r.out.cmdR != r.out.cmdL);
  // Integrator bounded with a small persistent error (not saturated)
  Rig q;
  q.st.yawClosedLoop = true;
  q.cruise(3.0f);
  q.in.gyroOk = true;
  q.in.yawRadS = 0.1f;
  q.run(200);
  float i1 = q.st.yawI;
  q.run(5000);
  CHECK(std::fabs(q.st.yawI) <= YAW_CL_I_MAX_MPS + 1e-6f);
  CHECK(std::fabs(q.st.yawI) >= std::fabs(i1));
  // Never adds braking (closed loop too)
  for (int sgn = -1; sgn <= 1; sgn += 2) {
    Rig a, b;
    a.st.yawClosedLoop = b.st.yawClosedLoop = true;
    a.cruise(3.0f);
    b.cruise(3.0f);
    a.in.brk = b.in.brk = 1.0f;
    a.in.gyroOk = false;
    b.in.gyroOk = true;
    bool ok = true;
    for (int i = 0; i < 20; i++) {
      b.in.yawRadS = sgn * 0.3f;
      a.step();
      b.step();
      if (b.out.braking &&
          (std::abs(b.out.cmdL) < std::abs(a.out.cmdL) || std::abs(b.out.cmdR) < std::abs(a.out.cmdR)))
        ok = false;
    }
    CHECK(ok);
  }
  // Off by default
  CtrlState d;
  controlInit(d, false);
  CHECK(d.yawClosedLoop == YAW_CLOSED_LOOP && !YAW_CLOSED_LOOP);
}

static void testBrakeCapRuntime() {
  CtrlState s;
  controlInit(s, false);
  controlSetBrakeCap(s, 0.50f);
  CHECK(s.brakeCapG == BRAKE_CAP_CEILING_G);  // never above the ceiling
  controlSetBrakeCap(s, 0.25f);
  CHECK(std::fabs(s.brakeCapG - 0.25f) < 1e-6f);
}

static void testSpeedModes() {
  CtrlState s;
  controlInit(s, false);
  CHECK(s.modeCapMph[0] == 4.0f && s.modeCapMph[1] == 7.0f && s.modeCapMph[2] == 7.5f);  // sport 7.5 (Dec 10)
  controlSetModeCap(s, MODE_SPORT, 12.0f);
  CHECK(s.modeCapMph[MODE_SPORT] == SPEED_CAP_MPH);  // never above the 10 mph ceiling
  // Full throttle in sport targets 7.5 mph, not 10
  float upm = unitsPerMps(40.0f);
  float v = throttleTargetMps(true, 1.0f, 0.0f, SPEED_MODES_MPH[MODE_SPORT], 1.0f, upm);
  CHECK(std::fabs(v * upm - 0.75f * BUS_MAX_SPEED) < 0.5f);  // 7.5/10 of full scale
  // Governor holds sport at 7.5 mph: wheels report 8, then 9 mph with full throttle -> profile comes down
  Rig r;
  r.run(1200);
  r.st.mode = MODE_SPORT;
  r.in.thr = 1.0f;
  r.run(8000);
  r.follow = false;
  float v0 = r.st.vRef;
  r.setWheels(8.0f * MPS_PER_MPH);  // the old sport speed is now overspeed
  r.run(500);
  CHECK(r.st.vRef < v0);
  r.setWheels(9.0f * MPS_PER_MPH);
  v0 = r.st.vRef;
  r.run(500);
  CHECK(r.st.vRef < v0);
  // Mode button cycles 4 -> 7 -> 7.5 -> 4
  Rig m;
  m.run(1200);
  float seen[3];
  for (int i = 0; i < 3; i++) {
    m.in.modeBtn = true;
    m.step();
    m.in.modeBtn = false;
    m.run(300);
    seen[i] = m.st.modeCapMph[m.st.mode];
  }
  CHECK(seen[0] == 7.0f && seen[1] == 7.5f && seen[2] == 4.0f);
}

static void testLeadBoot() {
  CtrlState s;
  controlInit(s, false);
  CHECK(std::fabs(s.leadScale - LEAD_SCALE_BOOT) < 1e-6f && LEAD_SCALE_BOOT == 0.85f);
  // A heavy kart (brakes 15 % softer than asked at the boot scale) learns back up toward 1.0, slowly
  Rig r;
  r.cruise(3.3f);
  r.in.brk = 1.0f;
  runPlant(r, 0.85f, 60);
  CHECK(r.st.leadScale > LEAD_SCALE_BOOT && r.st.leadScale <= 1.0f);
}

// Wheels slow at 'gain' x the profile rate, then (tail) keep rolling at 'tailDecel' m/s^2 after the profile hits 0
static void runPlant2(Rig &r, float gain, float tailDecel, int n, bool &okAbove, bool &okCeil) {
  r.follow = false;
  float v = r.out.vMs;
  float upm = unitsPerMps(r.in.vbat);
  float leadCeil = BRAKE_CAP_CEILING_G * BRAKE_LEAD_PER_G * VBAT_DEFAULT_V / r.in.vbat;
  for (int i = 0; i < n && v > 0.0f; i++) {
    r.setWheels(v);
    r.step();
    float wU = v * upm;
    if (r.out.cmdL > wU + 1.0f || r.out.cmdR > wU + 1.0f) okAbove = false;            // motor driving
    if (v > 0.1f && (r.out.cmdL < wU - leadCeil - 2.0f || r.out.cmdR < wU - leadCeil - 2.0f)) {
      if (okCeil) std::printf("  ceil: step %d v=%.3f wU=%.0f cmd=%d vRef=%.3f aRef=%.2f tail=%d braking=%d st=%s\n", i, v, wU, r.out.cmdL, r.st.vRef, r.st.aRef, r.st.tail, r.out.braking, r.out.status);
      okCeil = false;  // over ceiling
    }
    float a = r.st.vRef != 0.0f ? gain * std::fabs(r.st.aRef) : tailDecel;
    v = std::fmax(0.0f, v - a * CMD_PERIOD_S);
  }
}

static void testDec8Fixes() {
  {  // F1: no trim in a fault stop (pads + e-stop chain) even when the kart decelerates 40 % harder
    Rig r;
    r.cruise(3.3f);
    float s0 = r.st.leadScale;
    r.in.estop = true;
    runPlant(r, 1.4f, 60);
    CHECK(r.st.leadScale == s0);
  }
  {  // F2: pads slow the wheels 1.8x faster than the profile -> never a command above the wheel speed
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    bool okAbove = true, okCeil = true;
    runPlant2(r, 1.8f, 1.0f, 200, okAbove, okCeil);
    CHECK(okAbove);
  }
  {  // F3: heavy kart / slope: wheels lag the profile -> after the profile hits 0 the command keeps braking
     //     referenced to the wheel, current never above the ceiling, never above the wheel
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    bool okAbove = true, okCeil = true;
    runPlant2(r, 0.5f, 0.6f, 300, okAbove, okCeil);
    CHECK(okAbove);
    CHECK(okCeil);
    CHECK(!r.st.tail);
  }
  {  // F3: tail never commands against the roll (pushed backward after a stop)
    Rig r;
    r.cruise(3.3f);
    r.in.brk = 1.0f;
    r.run(4000);
    r.follow = false;
    r.st.tail = true;  // worst case: flag still set
    r.setWheels(-1.0f);
    r.step();
    CHECK(r.out.cmdL == 0 && r.out.cmdR == 0 && !r.st.tail);
  }
  {  // F4: locked wheel at 4 mph (mean speed < 1 m/s) -> board fault
    Rig r;
    r.st.mode = 0;
    r.cruise(1.79f, 0);
    r.follow = false;
    r.in.kmhL = 0.0f;
    r.in.kmhR = BUS_KMH_SIGN_R * 1.79f * 3.6f;
    r.run(450);
    CHECK(r.out.disable && r.st.manualReset);
  }
  {  // F4: wheels spinning opposite ways (same magnitude) -> board fault
    Rig r;
    r.cruise(2.0f, 1);
    r.follow = false;
    r.in.kmhL = BUS_KMH_SIGN_L * 2.0f * 3.6f;
    r.in.kmhR = -BUS_KMH_SIGN_R * 2.0f * 3.6f;
    r.run(450);
    CHECK(r.out.disable);
  }
  {  // F8: dead pack never arms, even in the 0.5 s before the low-battery debounce
    Rig r;
    r.in.vbat = 34.0f;
    bool everArmed = false;
    for (int i = 0; i < 60; i++) {
      r.step();
      if (r.st.armed) everArmed = true;
    }
    CHECK(!everArmed);
  }
  {  // F10: non-finite brake reads as brake; non-finite voltage falls back to the default
    float upm = unitsPerMps(40.0f);
    CHECK(brakeOverridesThrottle(NAN) && brakeOverridesThrottle(INFINITY));
    CHECK(throttleTargetMps(true, 1.0f, NAN, 7.5f, 1.0f, upm) == 0.0f);
    Rig r;
    r.cruise(3.0f);
    r.in.vbat = NAN;
    r.run(500);
    CHECK(std::isfinite(r.st.vRef) && std::abs(r.out.cmdL) <= BUS_MAX_SPEED);
  }
}

int main() {
  testEllipse();
  testCurvature();
  testArmingBlock();
  testDebounce();
  testBrakeOverridesThrottle();
  testFaultRamp();
  testRebootWhileRolling();
  testBoardFault();
  testYawHold();
  testJerkSplit();
  testPedalMin();
  testDecelTrim();
  testYawClosedLoop();
  testBrakeCapRuntime();
  testSpeedModes();
  testLeadBoot();
  testDec8Fixes();
  std::printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
